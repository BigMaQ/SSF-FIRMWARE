#!/usr/bin/env python3
"""OTA-Update für Anzeige-Clients — sucht im (öffentlichen) GitLab-Repo nach Updates.

Der Client holt ein Manifest (``version.json``) über HTTPS, vergleicht die
Versionsnummer mit der eigenen und lädt bei Bedarf die einzelnen Dateien nach.
Kein git auf dem Client, keine Anmeldung: das Repo ist öffentlich, das Manifest
enthält je Datei eine SHA-256-Summe.

Ablauf beim Installieren:

1. jede Datei nach ``/opt/fdc.new/…`` laden und die Summe prüfen
2. ``/opt/fdc`` → ``/opt/fdc.alt`` (Sicherung), ``/opt/fdc.new`` → ``/opt/fdc``
3. Dienste neu starten; schlägt das fehl, zurückrollen

Das Ganze läuft als root (schreibt nach ``/opt/fdc``), gestartet als Dienst
``fdc-ota.service``.  Ergebnis landet in ``/run/fdc-ota.json`` — von dort lesen
der Agent (Anzeige im FDC) und der Viewer (Popup) mit.
"""
from __future__ import annotations

import argparse
import fcntl
import hashlib
import json
import os
import shutil
import subprocess
import sys
import time
import urllib.error
import urllib.request
from pathlib import Path
from typing import Optional

try:                                    # als Paket (Tests, FDC-Tools)
    from tools import os_update
except ImportError:                     # direkt aus /opt/fdc/tools gestartet
    import os_update                    # type: ignore

STANDARD_ZIEL = "/opt/fdc"
STANDARD_STATE = "/run/fdc-ota.json"
STANDARD_KONFIG = "/etc/fdc/ota.json"
STANDARD_DIENSTE = ("fdc-panel", "fdc-agent")
#: Ziel für Units, die im Paket unter ``units/`` mitkommen (OTA läuft als root)
UNIT_VERZEICHNIS = "/etc/systemd/system"
#: Hier liegen Layout, Gerät, Power und Auto-Update-Regeln. Der Agent läuft als
#: ``ssf``, der Installer legt die Dateien aber als root an — dann scheitert
#: jedes Speichern mit „Permission denied".
ETC_VERZEICHNIS = "/etc/fdc"
BESITZER = ("ssf", "ssf")


def meldung_text(schluessel: str, **werte: object) -> str:
    """Meldung in der Sprache des Clients (panel_lang), deutsch als Rueckfall."""
    try:
        try:
            from tools import panel_lang
        except ImportError:
            import panel_lang
        return panel_lang.text(schluessel, **werte)
    except Exception:                                    # noqa: BLE001
        return schluessel


def zeit_einrichten(ziel: str = STANDARD_ZIEL,
                    timesyncd_pfad: str = "/etc/systemd/timesyncd.conf") -> list[str]:
    """NTP-Zeitquelle auf dem Client einrichten (läuft als root).

    Warum: mit leerer CMOS-Batterie startet die Box in der Vergangenheit, und
    ohne NTP bleibt sie dort — dann ist jedes TLS-Zertifikat „noch nicht gültig"
    und weder OTA noch apt funktionieren. Der Router (UDM) antwortet nicht auf
    UDP 123, deshalb stehen öffentliche Pools in der Vorlage.
    """
    geaendert: list[str] = []
    quelle = Path(ziel) / "timesyncd.conf"
    if not quelle.is_file():
        return geaendert
    try:
        inhalt = quelle.read_bytes()
    except OSError:
        return geaendert
    try:
        alt = Path(timesyncd_pfad).read_bytes()
    except OSError:
        alt = b""
    if alt != inhalt:
        try:
            Path(timesyncd_pfad).parent.mkdir(parents=True, exist_ok=True)
            Path(timesyncd_pfad).write_bytes(inhalt)
            os.chmod(timesyncd_pfad, 0o644)
            geaendert.append(timesyncd_pfad)
        except OSError:
            pass
    # Site-eigener Zeitserver (z. B. der DC eines Homelabs) als Drop-in. Die
    # Vorlage im Paket bleibt bewusst neutral: fremde Netze haben keinen DC.
    lokal = Path(ziel) / "timesyncd-lokal.conf"
    if lokal.is_file():
        ziel_drop = Path(timesyncd_pfad).parent / "timesyncd.conf.d" / "90-lokal.conf"
        try:
            if not ziel_drop.is_file() or ziel_drop.read_bytes() != lokal.read_bytes():
                ziel_drop.parent.mkdir(parents=True, exist_ok=True)
                ziel_drop.write_bytes(lokal.read_bytes())
                os.chmod(ziel_drop, 0o644)
                geaendert.append(str(ziel_drop))
        except OSError:
            pass
    for befehl in (["systemctl", "enable", "--now", "systemd-timesyncd"],
                   ["timedatectl", "set-ntp", "true"]):
        try:
            fertig = subprocess.run(befehl, capture_output=True, timeout=30)
        except (OSError, subprocess.SubprocessError):
            continue
        if fertig.returncode == 0:
            geaendert.append(" ".join(befehl[1:]))
    return geaendert


def rechte_reparieren(etc: str = ETC_VERZEICHNIS,
                      besitzer: tuple[str, str] = BESITZER) -> list[str]:
    """``/etc/fdc`` samt JSON-Dateien dem Agent-Benutzer geben (idempotent).

    Grund: ``install-offline.sh`` schreibt ``panels.json``/``power.json``/
    ``auto.json``/``ota.json`` als root mit 644. Der Agent und der Viewer laufen
    als ``ssf`` — ein ``PUT /config`` endet dann in
    ``PermissionError: [Errno 13] Permission denied: '/etc/fdc/panels.json.tmp'``.
    Läuft als root (OTA-Installation, Firstboot) und meldet, was es geändert hat.

    ``agent.token`` bleibt unangetastet (root:ssf 640 — der Agent braucht nur
    Lesen, das Geheimnis soll nicht dem Dienst-Benutzer gehören).
    """
    import grp
    import pwd

    try:
        uid = pwd.getpwnam(besitzer[0]).pw_uid
        gid = grp.getgrnam(besitzer[1]).gr_gid
    except KeyError:
        return []                                   # Benutzer fehlt: nichts tun
    geaendert: list[str] = []
    if not os.path.isdir(etc):
        return geaendert

    def _besitzer_setzen(pfad: str) -> None:
        try:
            st = os.stat(pfad)
        except OSError:
            return
        if (st.st_uid, st.st_gid) == (uid, gid):
            return
        try:
            os.chown(pfad, uid, gid)
            geaendert.append(pfad)
        except OSError:
            pass                                    # ohne root: still weiter

    _besitzer_setzen(etc)
    for name in sorted(os.listdir(etc)):
        pfad = os.path.join(etc, name)
        if not name.endswith(".json") or not os.path.isfile(pfad):
            continue
        _besitzer_setzen(pfad)
        try:
            st = os.stat(pfad)
            if not st.st_mode & 0o200:              # Schreibrecht für den Besitzer
                os.chmod(pfad, 0o644)
                geaendert.append(pfad + " (chmod 644)")
        except OSError:
            pass
    return geaendert
MAX_DATEI_BYTES = 8 * 1024 * 1024
#: Sperrdatei gegen zwei gleichzeitige Installationen (Ausweichorte siehe
#: ``_sperre_holen``). Aenderbar, damit Tests nicht nach /run schreiben.
SPERR_DATEI = "/run/fdc-ota.lock"
#: Voreinstellung: öffentliches Repo mit den Client-Dateien.
STANDARD_MANIFEST = ("https://gitlab.pcq-online.com/BigMaQ/fdc-thinclient/"
                     "-/raw/main/version.json")


# ---------------------------------------------------------------------------
# Versionen
# ---------------------------------------------------------------------------
def version_zerlegen(text: str) -> tuple[int, ...]:
    """``"0.2.1"`` → ``(0, 2, 1)``; Unfug wird zu ``(0,)``."""
    zahlen = []
    for teil in str(text or "").strip().lstrip("vV").split("."):
        ziffern = "".join(zeichen for zeichen in teil if zeichen.isdigit())
        if not ziffern:
            break
        zahlen.append(int(ziffern))
    return tuple(zahlen) or (0,)


def ist_neuer(neu: str, alt: str) -> bool:
    """Ist ``neu`` echt neuer als ``alt``? Gleiche Version = kein Update."""
    neu_t, alt_t = version_zerlegen(neu), version_zerlegen(alt)
    laenge = max(len(neu_t), len(alt_t))
    neu_t += (0,) * (laenge - len(neu_t))
    alt_t += (0,) * (laenge - len(alt_t))
    return neu_t > alt_t


def lokale_version(ziel: str = STANDARD_ZIEL) -> str:
    for pfad in (Path(ziel) / "VERSION", Path(ziel) / "version.txt"):
        try:
            text = pfad.read_text(encoding="utf-8").strip()
        except OSError:
            continue
        if text:
            return text.splitlines()[0].strip()
    return "0.0.0"


# ---------------------------------------------------------------------------
# Netz
# ---------------------------------------------------------------------------
def _zertifikat_hinweis(text: str) -> str:
    """Aus einem TLS-Fehler eine verständliche Ursache machen.

    Feldbefund 15.11.: ein Client stand 216 Tage in der Vergangenheit (leere
    CMOS-Batterie, kein NTP). Jedes Manifest war unerreichbar, gemeldet wurde
    nur ``[SSL: CERTIFICATE_VERIFY_FAILED] certificate is not yet valid``.
    """
    unten = str(text or "").lower()
    if "not yet valid" in unten or "not valid yet" in unten:
        return ("Uhrzeit des Clients liegt in der VERGANGENHEIT — das Zertifikat "
                "ist aus seiner Sicht noch nicht gültig. Uhr stellen "
                "(fdc-clock.service / clock-fix.sh), dann erneut prüfen.")
    if "certificate has expired" in unten or "notafter" in unten:
        return ("Uhrzeit des Clients liegt WEIT in der Zukunft — das Zertifikat "
                "gilt als abgelaufen. Uhr stellen (fdc-clock.service).")
    if "certificate_verify_failed" in unten or "certificate verify failed" in unten:
        return "TLS-Zertifikat nicht vertrauenswürdig (Uhrzeit prüfen, CA-Stand)"
    return ""


def hole(url: str, timeout: float = 20.0) -> bytes:
    anfrage = urllib.request.Request(url, headers={"Cache-Control": "no-cache",
                                                   "User-Agent": "FDC-Client-OTA"})
    try:
        with urllib.request.urlopen(anfrage, timeout=timeout) as antwort:
            return antwort.read(MAX_DATEI_BYTES)
    except urllib.error.HTTPError as exc:
        # Klartext statt „Expecting value": im FDC-Fenster landet das wortwoertlich.
        hinweis = {404: "Datei nicht gefunden — Repo oeffentlich? Pfad/Branch richtig?",
                   401: "Anmeldung verlangt — Repo ist nicht oeffentlich",
                   403: "Zugriff verboten"}.get(exc.code, "unerwartete Antwort")
        raise ValueError(f"HTTP {exc.code} bei {url}: {hinweis}") from exc
    except urllib.error.URLError as exc:
        # HTTPError ist selbst ein URLError — deshalb steht dieser Zweig DANACH.
        hinweis = _zertifikat_hinweis(f"{exc} {getattr(exc, 'reason', '')}")
        if hinweis:
            raise ValueError(hinweis) from exc
        raise


def manifest_holen(url: str, timeout: float = 20.0) -> dict:
    roh = hole(url, timeout)
    text = roh.decode("utf-8", "replace").lstrip("\ufeff \t\r\n")
    if text[:1] not in ("{", "["):
        # GitLab schickt bei privaten Repos eine Login-Seite statt 401.
        raise ValueError("Manifest ist HTML statt JSON — Repo nicht öffentlich "
                         "oder Pfad/Branch falsch")
    try:
        daten = json.loads(text)
    except ValueError as exc:
        raise ValueError(f"Manifest ist kein JSON: {exc}") from exc
    if not isinstance(daten, dict) or not str(daten.get("version") or "").strip():
        raise ValueError("Manifest ohne Version")
    if not isinstance(daten.get("dateien"), list) or not daten["dateien"]:
        raise ValueError("Manifest ohne Dateiliste")
    return daten


def datei_url(manifest_url: str, basis: Optional[str], pfad: str) -> str:
    """Adresse einer Einzeldatei bilden.

    ``basis`` im Manifest (oder als Parameter) hat Vorrang; sonst wird von der
    Manifest-Adresse auf das Raw-Verzeichnis umgehängt.
    """
    if basis:
        return basis.rstrip("/") + "/" + pfad.lstrip("/")
    if "/-/raw/" in manifest_url:
        return manifest_url.split("/-/raw/")[0] + "/-/raw/" + \
            manifest_url.split("/-/raw/")[1].rsplit("/", 1)[0] + "/" + pfad.lstrip("/")
    return manifest_url.rsplit("/", 1)[0] + "/" + pfad.lstrip("/")


# ---------------------------------------------------------------------------
# Zustand für Agent und Viewer
# ---------------------------------------------------------------------------
def zustand_schreiben(pfad: str, daten: dict) -> None:
    daten = dict(daten)
    daten["geprueft"] = int(time.time())
    try:
        ziel = Path(pfad)
        ziel.parent.mkdir(parents=True, exist_ok=True)
        tmp = ziel.with_suffix(ziel.suffix + ".tmp")
        tmp.write_text(json.dumps(daten, indent=2, ensure_ascii=False) + "\n",
                       encoding="utf-8")
        os.chmod(tmp, 0o644)
        tmp.replace(ziel)
    except OSError:
        pass


def zustand_lesen(pfad: str = STANDARD_STATE) -> dict:
    try:
        return json.loads(Path(pfad).read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return {}


def konfiguration_lesen(pfad: str = STANDARD_KONFIG) -> dict:
    try:
        daten = json.loads(Path(pfad).read_text(encoding="utf-8"))
        return daten if isinstance(daten, dict) else {}
    except (OSError, ValueError):
        return {}


# ---------------------------------------------------------------------------
# Prüfen und Installieren
# ---------------------------------------------------------------------------
def pruefen(manifest_url: str, ziel: str = STANDARD_ZIEL,
            timeout: float = 20.0) -> dict:
    """Manifest holen und mit der lokalen Version vergleichen."""
    aktuell = lokale_version(ziel)
    try:
        manifest = manifest_holen(manifest_url, timeout)
    except (urllib.error.URLError, OSError, ValueError) as exc:
        return {"verfuegbar": False, "aktuell": aktuell, "version": aktuell,
                "fehler": f"{type(exc).__name__}: {exc}"[:200]}
    neu = str(manifest.get("version") or "").strip()
    ergebnis = {"verfuegbar": ist_neuer(neu, aktuell), "aktuell": aktuell,
                "version": neu, "hinweis": str(manifest.get("hinweis") or ""),
                "datum": str(manifest.get("datum") or ""),
                "manifest": manifest_url}
    if ergebnis["verfuegbar"]:
        ergebnis["dateien"] = [str(d.get("pfad") or "") for d in manifest["dateien"]
                               if isinstance(d, dict)]
    return ergebnis


#: apt-Pakete, ohne die der Viewer kein Bild bekommt.  ``python3-websocket``
#: fehlte auf jeder Box, die vor dem Preseed-Fix installiert wurde — Symptom:
#: schwarzes Panel, im Journal „[stream] websocket-client fehlt".  Das OTA kann
#: Programmdateien tauschen, aber keine Debian-Pakete — deshalb zieht es sie hier
#: selbst nach (läuft als root in der Installations-Unit).
MODUL_PAKETE = (("websocket", "python3-websocket"),)


def module_installieren(pakete: tuple[tuple[str, str], ...] = MODUL_PAKETE,
                        laufen=None) -> list[str]:
    """Fehlende Python-Module per apt nachziehen (idempotent, root nötig).

    Rückgabe: Liste der Pakete, die nachinstalliert wurden.  Schlägt apt fehl
    (kein Netz, kein root), bleibt es bei ``[]`` — der OTA-Lauf darf daran nicht
    scheitern, der Befund steht dann im Journal und in der Selbstauskunft.
    """
    import importlib.util
    import subprocess

    laufen = laufen or (lambda befehl, **kw: subprocess.run(
        befehl, capture_output=True, text=True, timeout=kw.get("timeout", 240)))
    nachinstalliert: list[str] = []
    for modul, paket in pakete:
        try:
            if importlib.util.find_spec(modul) is not None:
                continue
        except (ImportError, ValueError):
            continue
        try:
            lauf = laufen(["apt-get", "install", "-y", "-q",
                           "-o", "Dpkg::Options::=--force-confdef",
                           "-o", "Dpkg::Options::=--force-confold", paket],
                          timeout=240)
            ok = int(getattr(lauf, "returncode", 1)) == 0
        except (OSError, subprocess.SubprocessError):
            ok = False
        if ok:
            importlib.invalidate_caches()
            nachinstalliert.append(paket)
        print(f"[ota] Modul {modul}: "
              f"{'nachinstalliert (' + paket + ')' if ok else 'fehlt weiterhin'}",
              flush=True)
    return nachinstalliert


def installieren(manifest_url: str, ziel: str = STANDARD_ZIEL,
                 dienste: tuple[str, ...] = STANDARD_DIENSTE,
                 state_pfad: str = STANDARD_STATE,
                 timeout: float = 25.0,
                 neustart: bool = True,
                 unit_verzeichnis: str = UNIT_VERZEICHNIS) -> dict:
    """Dateien laden, prüfen, austauschen.  Bei Fehler bleibt alles wie es war."""
    ergebnis = pruefen(manifest_url, ziel, timeout)
    if not ergebnis.get("verfuegbar"):
        # Eine gescheiterte Prüfung ist KEIN „kein Update nötig": auf der Box
        # stand danach genau das im Zustand, das FDC zeigte es an — und eine
        # falsche Uhr (TLS scheitert) sah wie „alles aktuell" aus.
        fehler = str(ergebnis.get("fehler") or "")
        # Auch wenn nichts zu installieren ist: Umgebung in Ordnung bringen.
        # Ein OTA-Start ist der einzige Weg, auf dem ein Client als root
        # aufräumen darf — Rechte in /etc/fdc und NTP gehören dazu.
        rechte = rechte_reparieren()
        zeit = zeit_einrichten(ziel)
        # Fehlende Python-Module auch hier nachziehen: „kein Update nötig" ist der
        # Normalfall, und ein OTA-Start ist der einzige root-Weg auf der Box.
        module = module_installieren()
        zustand_schreiben(state_pfad, {"verfuegbar": False,
                                       "aktuell": ergebnis.get("aktuell"),
                                       "version": ergebnis.get("version"),
                                       "meldung": "" if fehler else "kein Update nötig",
                                       "rechte": rechte,
                                       "zeit": zeit,
                                       "module": module,
                                       "fehler": fehler})
        return ergebnis

    manifest = manifest_holen(manifest_url, timeout)
    basis = str(manifest.get("basis") or konfiguration_lesen().get("dateien_basis") or "")
    # Nur EINE Installation gleichzeitig. Zwei Laeufe teilen sich ``<ziel>.new``
    # und loeschen sich gegenseitig die halb geschriebenen Dateien weg — real
    # passiert (18.11.): OTA per POST /update und von Hand gestartet, danach
    # fehlten panel_agent.py und panel_viewer.py, der Status sagte trotzdem
    # „aktualisiert".
    sperre = _sperre_holen(ziel)
    if sperre is None:
        zustand_schreiben(state_pfad, {"verfuegbar": True,
                                       "aktuell": lokale_version(ziel),
                                       "version": str(manifest.get("version")),
                                       "meldung": "Installation laeuft bereits",
                                       "fehler": "eine andere Installation haelt die Sperre"})
        return {"verfuegbar": True, "aktuell": lokale_version(ziel),
                "version": str(manifest.get("version")),
                "meldung": "Installation laeuft bereits — nicht doppelt gestartet"}
    try:
        return _installieren_gesperrt(manifest, manifest_url, basis, ziel,
                                      state_pfad=state_pfad, timeout=timeout,
                                      neustart=neustart, dienste=dienste,
                                      unit_verzeichnis=unit_verzeichnis)
    finally:
        _sperre_freigeben(sperre)


def rechte_fuer(pfad: str) -> int:
    """Dateimodus fuer ein aus dem OTA geladenes Ziel.

    Der Transport ist HTTP, nicht tar — der Modus aus dem Quellbaum existiert am
    Client nicht.  Skripte muessen ausfuehrbar ankommen (fdc-clock, fdc-ident,
    firstboot laufen als Dienst), alles andere bleibt 0644.
    """
    return 0o755 if str(pfad).endswith(".sh") else 0o644


def fehlende_dateien(ziel: str, manifest: dict) -> list:
    """Welche Dateien aus dem Manifest fehlen in der Installation?

    Getrennt und fuer sich pruefbar — an dieser Liste haengt die Entscheidung,
    ob eine Installation als gelungen gilt oder zurueckgerollt wird.
    """
    fehlen = []
    for eintrag in manifest.get("dateien") or []:
        pfad = str((eintrag or {}).get("pfad") or "").strip()
        if pfad and not (Path(ziel) / pfad).is_file():
            fehlen.append(pfad)
    return fehlen


class _OhneSperre:
    """Platzhalter, wenn nirgends eine Sperrdatei angelegt werden kann.

    Dann laeuft das Update weiter — ein nicht moegliches Update waere schlimmer
    als ein theoretisch doppeltes.
    """

    def close(self) -> None:
        return None


def _sperre_holen(ziel: str):
    """Exklusive Sperre fuer die Installation.

    ``None`` = eine andere Installation laeuft schon. ``/run`` ist nur fuer root
    schreibbar, deshalb eine Kette: erster Ort, der sich oeffnen laesst, gewinnt.
    """
    kandidaten = [SPERR_DATEI, "/var/lock/fdc-ota.lock",
                  str(Path(str(ziel) + ".new").parent / ".fdc-ota.lock")]
    for pfad in kandidaten:
        try:
            Path(pfad).parent.mkdir(parents=True, exist_ok=True)
            griff = open(pfad, "w")                               # noqa: SIM115
        except OSError:
            continue
        try:
            fcntl.flock(griff, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except OSError:
            griff.close()
            return None                     # jemand anderes haelt die Sperre
        try:
            griff.write(str(os.getpid()))
            griff.flush()
        except OSError:
            pass
        return griff
    return _OhneSperre()


def _sperre_freigeben(griff) -> None:
    try:
        fcntl.flock(griff, fcntl.LOCK_UN)
    except (OSError, ValueError, TypeError):
        pass
    try:
        griff.close()
    except (OSError, ValueError, TypeError):
        pass


def _installieren_gesperrt(manifest: dict, manifest_url: str, basis: str, ziel: str,
                           state_pfad: str, timeout: float,
                           neustart: bool, dienste, unit_verzeichnis) -> dict:
    ergebnis = {"ziel": str(ziel), "verfuegbar": True,
                "aktuell": lokale_version(ziel),
                "version": str(manifest.get("version"))}
    staging = Path(str(ziel) + ".new")
    if staging.exists():
        shutil.rmtree(staging, ignore_errors=True)
    # Die bestehende Installation als Grundlage kopieren: im Manifest stehen nur
    # die Programmdateien.  Ein leeres Staging hätte alles andere gelöscht
    # (real passiert: /opt/fdc/wait-for-x.sh fehlte danach, der Viewer lief in
    # eine Neustart-Schleife).
    if Path(ziel).exists():
        shutil.copytree(ziel, staging)
    else:
        staging.mkdir(parents=True)

    try:
        for eintrag in manifest["dateien"]:
            pfad = str(eintrag.get("pfad") or "").strip()
            summe = str(eintrag.get("sha256") or "").strip().lower()
            if not pfad or pfad.startswith("/") or ".." in pfad.split("/"):
                raise ValueError(f"unsicherer Pfad im Manifest: {pfad!r}")
            daten = hole(datei_url(manifest_url, basis, pfad), timeout)
            if summe and hashlib.sha256(daten).hexdigest() != summe:
                raise ValueError(f"Prüfsumme falsch: {pfad}")
            ziel_datei = staging / pfad
            ziel_datei.parent.mkdir(parents=True, exist_ok=True)
            ziel_datei.write_bytes(daten)
            # Rechte explizit setzen: der OTA laedt ueber HTTP, Dateimodi kommen
            # dabei nicht mit.  Ohne +x scheitert nach dem naechsten Boot jeder
            # Skript-Dienst ("clock-fix.sh: Permission denied", real auf
            # fdc-ecd476 nach dem Update passiert, 18.11.) — und zwar erst beim
            # Reboot, also lange nach dem scheinbar erfolgreichen Update.
            os.chmod(ziel_datei, rechte_fuer(pfad))
        (staging / "VERSION").write_text(str(manifest["version"]).strip() + "\n",
                                        encoding="utf-8")
    except Exception as exc:                                # noqa: BLE001
        shutil.rmtree(staging, ignore_errors=True)
        zustand_schreiben(state_pfad, {"verfuegbar": True,
                                       "aktuell": lokale_version(ziel),
                                       "version": str(manifest.get("version")),
                                       "meldung": "Installation abgebrochen",
                                       "fehler": f"{type(exc).__name__}: {exc}"[:250]})
        raise

    # Vor dem Austausch melden, dass es läuft: der Dienst fdc-panel wird gleich
    # neu gestartet und der Viewer soll „Update wird installiert" zeigen.
    zustand_schreiben(state_pfad, {"laeuft": True, "verfuegbar": True,
                                   "aktuell": lokale_version(ziel),
                                   "version": str(manifest["version"])})

    sicherung = Path(str(ziel) + ".alt")
    if sicherung.exists():
        shutil.rmtree(sicherung, ignore_errors=True)
    if Path(ziel).exists():
        Path(ziel).rename(sicherung)
    staging.rename(ziel)

    # Vollstaendigkeit pruefen, BEVOR die Installation als gelungen gilt:
    # ein Ordner ohne panel_agent.py sieht im Status wie ein erfolgreiches
    # Update aus, der Agent startet aber nicht (real passiert 18.11.).
    fehlend = fehlende_dateien(ziel, manifest)
    if fehlend:
        shutil.rmtree(ziel, ignore_errors=True)
        if sicherung.exists():
            sicherung.rename(ziel)
        dienste_neu_starten(dienste)
        zustand_schreiben(state_pfad, {
            "verfuegbar": True, "aktuell": lokale_version(ziel),
            "version": str(manifest.get("version")),
            "meldung": "Installation unvollstaendig — alte Version wiederhergestellt",
            "fehler": "fehlende Dateien: " + ", ".join(fehlend)[:180]})
        return {"verfuegbar": True, "aktuell": lokale_version(ziel),
                "version": str(manifest.get("version")),
                "meldung": "Installation unvollstaendig", "fehlend": fehlend}

    # Neue/geänderte Dienste aus dem Paket übernehmen (läuft als root)
    try:
        units = units_installieren(ziel, unit_verzeichnis)
    except Exception:                                   # noqa: BLE001 — nie kippen
        units = []
    neustart_ok, meldung = True, ""
    if neustart:
        neustart_ok, meldung = dienste_neu_starten(dienste)
        if not neustart_ok:
            # Rollback: ein halb laufender Client ist schlimmer als eine alte Version.
            shutil.rmtree(ziel, ignore_errors=True)
            if sicherung.exists():
                sicherung.rename(ziel)
            dienste_neu_starten(dienste)
            zustand_schreiben(state_pfad, {
                "verfuegbar": True, "aktuell": lokale_version(ziel),
                "version": str(manifest.get("version")),
                "meldung": meldung_text("ota_zurueckgerollt"),
                "fehler": meldung[:250]})
            return {**ergebnis, "installiert": False, "zurueckgerollt": True,
                    "fehler": meldung[:250]}

    # Rechte in /etc/fdc nachziehen: der Installer legte die JSON-Dateien als
    # root an, gespeichert wird aber als ssf (sonst „Permission denied").
    rechte = rechte_reparieren()
    # NTP einrichten (leere CMOS-Batterie ⇒ Box startet in der Vergangenheit)
    zeit = zeit_einrichten(ziel)
    # Fehlende Python-Module nachziehen (z. B. python3-websocket): ohne das
    # bleibt das Panel schwarz, und ein OTA allein kann es nicht reparieren.
    module = module_installieren()
    # Wyse 3040: Haenger bei shutdown/reboot (Halb-Aus) — gehoert auf jede Kiste,
    # auch auf die schon betankten (die kommen hierueber ran, nicht ueber firstboot).
    netzteil = netzteil_fix()
    # SDIO-WLAN hochziehen (Werkskarte im M.2-Steckplatz) + Befund ablegen
    wlan_treiber = wlan_treiber_wecken()
    zustand_schreiben(state_pfad, {"stand": time.time(),
                                   "verfuegbar": False,
                                   "aktuell": str(manifest["version"]),
                                   "version": str(manifest["version"]),
                                   "meldung": meldung_text("ota_aktualisiert", version=manifest["version"]),
                                   "units": units,
                                   "rechte": rechte,
                                   "zeit": zeit,
                                   "module": module,
                                   "netzteil": netzteil,
                                   "wlan_treiber": wlan_treiber,
                                   "fehler": ""})
    return {**ergebnis, "installiert": True, "aktuell": str(manifest["version"]),
            "units": units, "rechte": rechte, "zeit": zeit, "module": module,
            "netzteil": netzteil, "wlan_treiber": wlan_treiber}


#: Merker + Zieldateien des Wyse-3040-Netzteil-Fixes.
WYSE_MARKE = "/etc/fdc/.wyse-power-fix"
WYSE_MODPROBE = "/etc/modprobe.d/fdc-wyse3040.conf"
GRUB_DATEI = "/etc/default/grub"
WYSE_MODPROBE_TEXT = (
    "# Dell Wyse 3040 / Intel Cherry Trail: dw_dmac haengt bei shutdown/reboot\n"
    "blacklist dw_dmac_core\n"
    "install dw_dmac /bin/true\n"
    "install dw_dmac_core /bin/true\n"
)


def netzteil_fix(marke: str = WYSE_MARKE, modprobe: str = WYSE_MODPROBE,
                 grub: str = GRUB_DATEI) -> str:
    """Wyse 3040: Haenger bei Neustart/Abschalten wegnehmen (Befund 19./20.12.).

    Der Client bleibt im „Halb-Aus" stehen — System unten, Rechner an, Schirm
    schwarz, nur Netzschalter-Reset hilft.  Ursache ist der HSUART/DMA-Treiber
    (``dw_dmac``) der Cherry-Trail-Kisten (Wyse 3040 / UP Board).  Loesung aus
    der Community: Modul blacklisten, ``acpi=force`` in die Kernelzeile,
    initramfs neu bauen.

    Laeuft beim OTA-Einbau mit (also auch auf schon betankten Clients); die
    frisch betankten bekommen es in ``firstboot.sh`` vor dem ersten Neustart.
    Rueckgabe: ``"gesetzt"``, ``"schon da"`` oder ``""`` (nichts passiert).
    """
    try:
        if Path(marke).exists():
            return "schon da"
        mod = Path(modprobe)
        mod.parent.mkdir(parents=True, exist_ok=True)
        if not mod.exists() or "dw_dmac_core" not in mod.read_text(errors="ignore"):
            mod.write_text(WYSE_MODPROBE_TEXT, encoding="utf-8")
        g = Path(grub)
        if g.exists():
            text = g.read_text(encoding="utf-8", errors="ignore")
            if "acpi=force" not in text:
                zeilen = []
                for zeile in text.splitlines():
                    if zeile.startswith("GRUB_CMDLINE_LINUX_DEFAULT="):
                        rumpf = zeile.split("=", 1)[1].strip().strip('"')
                        zeile = f'GRUB_CMDLINE_LINUX_DEFAULT="{rumpf} acpi=force"'.replace(
                            '=" ', '="')
                    zeilen.append(zeile)
                if not any(z.startswith("GRUB_CMDLINE_LINUX_DEFAULT=") for z in zeilen):
                    zeilen.append('GRUB_CMDLINE_LINUX_DEFAULT="quiet acpi=force"')
                g.write_text("\n".join(zeilen) + "\n", encoding="utf-8")
        for befehl in (["update-initramfs", "-u"], ["update-grub"]):
            try:
                subprocess.run(befehl, timeout=180, check=False,
                               stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
            except (OSError, subprocess.SubprocessError):
                continue
        Path(marke).parent.mkdir(parents=True, exist_ok=True)
        Path(marke).write_text("dw_dmac blacklistet, acpi=force\n", encoding="utf-8")
        return "gesetzt"
    except (OSError, ValueError):
        return ""


WLAN_BERICHT = "/etc/fdc/wlan-treiber.json"
#: Firmware der Werks-WLAN-Karte (Marvell 88W8897, SDIO) — fehlt sie, laedt
#: mwifiex_sdio zwar, legt aber kein Netdev an ("failed to load ... -2").
WLAN_FIRMWARE_NAME = "sd8897_uapsta.bin"
WLAN_FIRMWARE_ZIEL = "/lib/firmware/mrvl/sd8897_uapsta.bin"
#: Notnagel, wenn das Paket nicht installierbar ist (non-free-firmware fehlt in
#: den Quellen): direkt aus dem linux-firmware-Baum holen.
WLAN_FIRMWARE_URL = ("https://git.kernel.org/pub/scm/linux/kernel/git/firmware/"
                     "linux-firmware.git/plain/mrvl/sd8897_uapsta.bin")
#: Kurzprotokoll der Firmware-Beschaffung (landet im /wlan-Bericht).
WLAN_FIRMWARE_LOG: list = []


def wlan_firmware_nachziehen(ziel: str = WLAN_FIRMWARE_ZIEL) -> str:
    """Firmware der SDIO-WLAN-Karte besorgen (Befund 21.12.).

    Auf der Kiste lud ``mwifiex_sdio`` sauber, aber im Kernel-Log stand
    ``Direct firmware load for mrvl/sd8897_uapsta.bin failed with error -2``:
    ``firmware-misc-nonfree`` war nicht installiert.  Erst der Paketweg, dann
    die Datei direkt.  Rueckgabe: was geklappt hat ("" = nichts getan).
    """
    datei = Path(ziel)
    try:
        if datei.exists() and datei.stat().st_size > 1000:
            return "schon da"
    except OSError:
        pass
    # 1) Paketweg (bringt auch die Nachbardateien mit)
    for befehl in (["apt-get", "update", "-qq"],
                   ["apt-get", "install", "-y", "-qq", "firmware-misc-nonfree"]):
        try:
            lauf = subprocess.run(befehl, timeout=240, check=False,
                                  capture_output=True,
                                  env={**os.environ, "DEBIAN_FRONTEND": "noninteractive"})
            WLAN_FIRMWARE_LOG.append("apt rc=%s %s" % (
                lauf.returncode,
                ((lauf.stderr or b"").decode("utf-8", "replace").strip()[-120:])))
        except (OSError, subprocess.SubprocessError) as exc:
            WLAN_FIRMWARE_LOG.append("apt %s: %s" % (befehl[0], str(exc)[:80]))
            continue
        if datei.exists() and datei.stat().st_size > 1000:
            return "per apt"
    # 2) Aus dem eigenen Paket kopieren (kommt mit dem OTA mit, kein Netz noetig)
    try:
        neben = Path(__file__).resolve().parent.parent / "firmware" / "mrvl" / WLAN_FIRMWARE_NAME
        if neben.exists() and neben.stat().st_size > 1000:
            datei.parent.mkdir(parents=True, exist_ok=True)
            datei.write_bytes(neben.read_bytes())
            return "aus dem OTA-Paket"
    except OSError as exc:
        WLAN_FIRMWARE_LOG.append("paket: " + str(exc)[:100])
    # 3) Datei direkt holen
    try:
        datei.parent.mkdir(parents=True, exist_ok=True)
        with urllib.request.urlopen(WLAN_FIRMWARE_URL, timeout=60) as antwort:
            inhalt = antwort.read()
        if inhalt and len(inhalt) > 1000:
            datei.write_bytes(inhalt)
            return "direkt geholt"
        WLAN_FIRMWARE_LOG.append("download: nur %d Bytes" % len(inhalt or b""))
    except (OSError, urllib.error.URLError, ValueError) as exc:
        WLAN_FIRMWARE_LOG.append("download: " + str(exc)[:120])
    return ""


def wlan_autoload_setzen(pfad: str = "/etc/modules-load.d/fdc-wlan.conf") -> str:
    """mwifiex_sdio beim Booten laden lassen.

    Nach einem Tastatur-/Lampe-Test (22.12.) kam die Karte erst per modprobe
    hoch; ohne Autoload fehlt mlan0 nach dem Neustart.  Die Datei ist
    idempotent — sie wird nur geschrieben, wenn sie fehlt.
    """
    ziel = Path(pfad)
    try:
        if ziel.exists() and "mwifiex_sdio" in ziel.read_text(encoding="utf-8"):
            return "schon da"
        ziel.parent.mkdir(parents=True, exist_ok=True)
        ziel.write_text("mwifiex_sdio\n", encoding="utf-8")
        return "gesetzt"
    except OSError as exc:
        WLAN_FIRMWARE_LOG.append("autoload: " + str(exc)[:100])
        return ""


def wlan_netdev_vorhanden() -> bool:
    """Laeuft schon ein WLAN-Netdev (mlan0/wlan0)?  Dann nichts anfassen."""
    try:
        return any(p.name.startswith(("mlan", "wlan"))
                   for p in Path("/sys/class/net").glob("*"))
    except OSError:
        return False


def wlan_modul_neu_laden() -> None:
    """mwifiex_sdio neu laden, damit eine nachgezogene Firmware greift.

    Fasst die Karte NICHT an, wenn schon ein WLAN-Netdev laeuft: entladen im
    Betrieb endet in ``probe ... failed with error -16`` (EBUSY) und die Karte
    ist weg, bis der Client neu startet (Befund 22.12. mit 0.12.42).
    """
    if wlan_netdev_vorhanden():
        return
    for befehl in (["modprobe", "mwifiex_sdio"],):
        try:
            subprocess.run(befehl, timeout=30, check=False,
                           stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        except (OSError, subprocess.SubprocessError):
            continue


def wlan_karte_anbinden() -> str:
    """SDIO-Karte wieder an mwifiex_sdio binden (Rettung nach Fehl-Probe).

    Nach ``probe failed with error -16`` steht die Karte als "card is removed"
    da.  Ein Schreibzugriff auf .../drivers/mwifiex_sdio/bind loest den Probe
    erneut aus.  Rueckgabe: kurzer Befund ("" = nichts versucht).
    """
    if wlan_netdev_vorhanden():
        return "Netdev laeuft"
    bind = Path("/sys/bus/sdio/drivers/mwifiex_sdio/bind")
    if not bind.exists():
        return ""
    for geraet in sorted(Path("/sys/bus/sdio/devices").glob("*")):
        try:
            bind.write_text(geraet.name, encoding="utf-8")
        except OSError as exc:
            WLAN_FIRMWARE_LOG.append("bind %s: %s" % (geraet.name, str(exc)[:80]))
            continue
        if wlan_netdev_vorhanden():
            return "gebunden: " + geraet.name
    return ""


def wlan_treiber_wecken(bericht: str = WLAN_BERICHT) -> str:
    """SDIO-WLAN hochziehen und den Befund ablegen (Wyse 3040, Marvell 88W8897).

    Die Werks-Karte sitzt im M.2-Steckplatz und spricht SDIO — sie steht weder
    in lspci noch in lsusb, deshalb blieb sie bisher unentdeckt.  Ohne
    ``mwifiex_sdio`` und ``mrvl/sd8897_uapsta.bin`` gibt es kein wlanX, und die
    Oberflaeche meldet faelschlich „keine WLAN-Karte".  Laeuft als root beim
    OTA-Einbau mit; der Befund landet in einer JSON, die /wlan mitliefert.
    Rueckgabe: kurze Zusammenfassung (leer, wenn nichts zu tun war).
    """
    daten = {"zeit": time.time()}
    try:
        basis = Path("/sys/bus/sdio/devices")
        geraete = []
        if basis.exists():
            for g in sorted(basis.glob("*")):
                def lies(name: str, g=g) -> str:
                    try:
                        return (g / name).read_text().strip()
                    except OSError:
                        return ""
                geraete.append({"id": g.name, "vendor": lies("vendor"),
                                "device": lies("device")})
        daten["sdio"] = geraete
        if not geraete:
            daten["ergebnis"] = "kein SDIO-Modul auf dem Bus"
        # Treiber beim Booten laden lassen (sonst fehlt mlan0 nach dem Neustart)
        daten["autoload"] = wlan_autoload_setzen()
        # Firmware zuerst: ohne sie laedt das Modul, legt aber kein Netdev an.
        daten["firmware_aktion"] = wlan_firmware_nachziehen()
        daten["firmware_log"] = list(WLAN_FIRMWARE_LOG[-8:])
        # NUR neu laden, wenn wirklich etwas dazukam.  "schon da" ist auch ein
        # Text — damit hat der Reload die laufende Karte entladen (EBUSY, -16).
        if daten["firmware_aktion"] in ("per apt", "aus dem OTA-Paket", "direkt geholt"):
            wlan_modul_neu_laden()
        # Treiber laden (zwei Namen: der Bus-Treiber und der gemeinsame Teil)
        geladen = []
        for modul in ("mwifiex_sdio", "mwifiex"):
            try:
                r = subprocess.run(["modprobe", modul], timeout=25, check=False,
                                   capture_output=True)
                geladen.append({"modul": modul, "rc": r.returncode,
                                "fehler": (r.stderr or b"").decode("utf-8", "replace")
                                .strip()[:200]})
            except (OSError, subprocess.SubprocessError) as exc:
                geladen.append({"modul": modul, "rc": -1, "fehler": str(exc)[:200]})
        daten["modprobe"] = geladen
        if not wlan_netdev_vorhanden() and geraete:
            daten["anbinden"] = wlan_karte_anbinden()
        # Firmware vorhanden?
        daten["firmware"] = sorted(
            p.name for p in Path("/lib/firmware/mrvl").glob("*8897*")
        ) if Path("/lib/firmware/mrvl").exists() else []
        # Netdevs jetzt
        netz = Path("/sys/class/net")
        daten["netdevs"] = sorted(p.name for p in netz.glob("*")) if netz.exists() else []
        # Kernel-Log (hier sind wir root — der Agent sieht dmesg oft nicht)
        try:
            r = subprocess.run(["dmesg"], timeout=10, check=False, capture_output=True)
            zeilen = (r.stdout or b"").decode("utf-8", "replace").splitlines()
            daten["dmesg"] = [z.strip()[-180:] for z in zeilen
                              if any(w in z.lower() for w in ("mwifiex", "sdio", "8897",
                                                              "firmware", "mmc1"))][-12:]
        except (OSError, subprocess.SubprocessError):
            daten["dmesg"] = []
        daten["ergebnis"] = "mwifiex geladen" if any(
            g["rc"] == 0 for g in geladen) else "mwifiex nicht ladbar"
        Path(bericht).parent.mkdir(parents=True, exist_ok=True)
        Path(bericht).write_text(json.dumps(daten, ensure_ascii=False, indent=1),
                                 encoding="utf-8")
        return daten["ergebnis"]
    except (OSError, ValueError) as exc:
        return ""


def units_installieren(ziel: str = STANDARD_ZIEL,
                       verzeichnis: str = UNIT_VERZEICHNIS) -> list[str]:
    """Units aus dem Paket nach ``/etc/systemd/system`` bringen.

    Der OTA-Lauf läuft als root — damit erreichen neue Dienste (z. B.
    ``fdc-clock.service``) auch schon installierte Clients. Das Manifest
    transportiert sie unter ``units/``; ohne diesen Schritt müsste man jede Box
    anfassen, sobald ein Dienst dazukommt.
    """
    quelle = Path(ziel) / "units"
    if not quelle.is_dir():
        return []
    zielordner = Path(verzeichnis)
    geaendert: list[str] = []
    for datei in sorted(quelle.glob("*.service")):
        try:
            text = datei.read_text(encoding="utf-8")
        except OSError:
            continue
        ziel_datei = zielordner / datei.name
        try:
            alt: Optional[str] = ziel_datei.read_text(encoding="utf-8")
        except OSError:
            alt = None
        if alt == text:
            continue
        try:
            zielordner.mkdir(parents=True, exist_ok=True)
            ziel_datei.write_text(text, encoding="utf-8")
            os.chmod(ziel_datei, 0o644)
            geaendert.append(str(ziel_datei))
        except OSError:
            continue
    if geaendert:
        try:
            subprocess.run(["systemctl", "daemon-reload"], check=False,
                           capture_output=True, timeout=30)
        except (OSError, subprocess.SubprocessError):
            pass
        # Nur Dienste mit [Install]-Abschnitt aktivieren — reine Timer/Helfer
        # ohne [Install] sollen nicht plötzlich beim Start laufen.
        for pfad in geaendert:
            name = Path(pfad).name
            try:
                if "[Install]" in Path(pfad).read_text(encoding="utf-8"):
                    subprocess.run(["systemctl", "enable", name], check=False,
                                   capture_output=True, timeout=30)
                    # Ein NEUER Dienst muss auch anlaufen — enable allein startet
                    # ihn erst beim naechsten Neustart (Befund 25.12.:
                    # fdc-powertaste.service lag still, der Netzschalter ging
                    # weiter an logind).  Laufende Dienste nicht anfassen.
                    laeuft = subprocess.run(["systemctl", "is-active", name],
                                            capture_output=True, text=True, timeout=15)
                    if (laeuft.stdout or "").strip() != "active":
                        subprocess.run(["systemctl", "start", name], check=False,
                                       capture_output=True, timeout=60)
            except (OSError, subprocess.SubprocessError):
                continue
    return geaendert


def dienste_neu_starten(dienste: tuple[str, ...]) -> tuple[bool, str]:
    """Dienste neu starten; Rückgabe (ok, Meldung)."""
    meldungen = []
    for dienst in dienste:
        try:
            ergebnis = subprocess.run(["systemctl", "restart", dienst],
                                      capture_output=True, timeout=90)
        except (OSError, subprocess.TimeoutExpired) as exc:
            return False, f"{dienst}: {type(exc).__name__}: {exc}"
        if ergebnis.returncode != 0:
            meldungen.append((ergebnis.stderr or b"").decode("utf-8", "replace").strip())
    if meldungen:
        return False, "; ".join(meldungen)[:250]
    return True, "Dienste neu gestartet"


# ---------------------------------------------------------------------------
# Dienst-Schleife
# ---------------------------------------------------------------------------
class Waechter:
    """Prüft zyklisch auf Updates (ohne zu installieren)."""

    # Default-Abstand der eigenen Nachfrage: 30 min statt 6 h — sonst steht im
    # Feld nach einer Veroeffentlichung stundenlang „aktuell".
    def __init__(self, manifest_url: str, state_pfad: str = STANDARD_STATE,
                 ziel: str = STANDARD_ZIEL, intervall_s: float = 1800.0) -> None:
        self.manifest_url = manifest_url
        self.state_pfad = state_pfad
        self.ziel = ziel
        self.intervall_s = intervall_s
        self._laufen = True

    def einmal(self) -> dict:
        ergebnis = pruefen(self.manifest_url, self.ziel)
        alt = zustand_lesen(self.state_pfad)
        # Ein gemeldeter Stand bleibt sichtbar, solange die Prüfung nicht
        # erfolgreich war: sonst blinkt „Update verfügbar" nach einem
        # Netzaussetzer weg und niemand sieht es wieder.
        if ergebnis.get("fehler") and alt.get("verfuegbar"):
            zustand_schreiben(self.state_pfad, alt)
            ergebnis = alt
        else:
            zustand_schreiben(self.state_pfad, ergebnis)
        try:
            self._automaten(ergebnis)
        except Exception as exc:                        # noqa: BLE001 - nie sterben
            print(f"[ota] Automatik: {exc}", file=sys.stderr, flush=True)
        return ergebnis

    # -- Automatik: Firmware und OS getrennt -------------------------------
    def _automaten(self, ergebnis: dict) -> None:
        """Schalter aus ``/etc/fdc/auto.json`` ausfuehren.

        ``firmware_auto``  — verfuegbares Update sofort einspielen
        ``os_auto``        — OS-Updates hoechstens alle ``os_auto_abstand_h``
                             Stunden einspielen (eigene Unit, damit ein
                             Dienst-Neustart mitten im Lauf nichts abbricht)
        Der OS-Stand wird immer mitgeschrieben, damit das FDC zeigen kann, ob
        Sicherheitsupdates anstehen — unabhaengig von der Automatik.
        """
        cfg = os_update.auto_config_lesen()
        try:
            os_update.pruefen(schreiben=True)
        except Exception:                                # noqa: BLE001
            pass
        if cfg.get("firmware_auto") and ergebnis.get("verfuegbar"):
            print(f"[ota] Automatik: installiere {ergebnis.get('version')}", flush=True)
            installieren(self.manifest_url, self.ziel, state_pfad=self.state_pfad)
            return
        if cfg.get("os_auto"):
            stand = os_update.zustand_lesen()
            anzahl = int(stand.get("anzahl") or 0)
            abstand = float(cfg.get("os_auto_abstand_h") or 24.0) * 3600.0
            letzte = float(stand.get("auto_zeit") or 0.0)
            if anzahl > 0 and (time.time() - letzte) > abstand:
                print(f"[ota] Automatik: {anzahl} OS-Updates einspielen", flush=True)
                os_update.zustand_schreiben({"laeuft": True, "auto_zeit": time.time()})
                try:
                    subprocess.Popen(["systemd-run", "--unit=fdc-os-install",
                                      "--collect", "--description=FDC OS-Update",
                                      sys.executable, "/opt/fdc/tools/os_update.py",
                                      "--installieren"],
                                     stdout=subprocess.DEVNULL,
                                     stderr=subprocess.DEVNULL,
                                     stdin=subprocess.DEVNULL, close_fds=True)
                except OSError as exc:
                    print(f"[ota] OS-Update nicht gestartet: {exc}", flush=True)

    def laufen(self) -> None:
        while self._laufen:
            try:
                self.einmal()
            except Exception as exc:                        # noqa: BLE001 - nie sterben
                print(f"[ota] Prüfung fehlgeschlagen: {exc}", file=sys.stderr, flush=True)
            for _ in range(int(max(60.0, self.intervall_s))):
                if not self._laufen:
                    break
                time.sleep(1.0)

    def stoppen(self) -> None:
        self._laufen = False


def main(argv: Optional[list[str]] = None) -> int:
    konfig = konfiguration_lesen()
    zerleger = argparse.ArgumentParser(description="OTA-Update für Anzeige-Clients")
    zerleger.add_argument("--manifest", default=konfig.get("manifest") or STANDARD_MANIFEST)
    zerleger.add_argument("--ziel", default=STANDARD_ZIEL)
    zerleger.add_argument("--state", default=STANDARD_STATE)
    zerleger.add_argument("--intervall", type=float,
                          default=float(konfig.get("pruefintervall_s") or 1800))
    zerleger.add_argument("--pruefen", action="store_true",
                          help="nur prüfen, Zustand schreiben, beenden")
    zerleger.add_argument("--installieren", action="store_true",
                          help="sofort installieren")
    zerleger.add_argument("--rechte", action="store_true",
                          help="nur Schreibrechte in /etc/fdc reparieren (als root)")
    zerleger.add_argument("--zeit", action="store_true",
                          help="nur NTP-Zeitquelle einrichten (als root)")
    zerleger.add_argument("--module", action="store_true",
                          help="nur fehlende Python-Module nachziehen (als root)")
    args = zerleger.parse_args(argv)

    if args.rechte:
        geaendert = rechte_reparieren()
        print(json.dumps({"ok": True, "geaendert": geaendert}, ensure_ascii=False))
        return 0

    if args.zeit:
        geaendert = zeit_einrichten(args.ziel)
        print(json.dumps({"ok": True, "geaendert": geaendert}, ensure_ascii=False))
        return 0

    if args.module:
        pakete = module_installieren()
        print(json.dumps({"ok": True, "installiert": pakete}, ensure_ascii=False))
        return 0

    if args.installieren:
        try:
            ergebnis = installieren(args.manifest, args.ziel, state_pfad=args.state)
        except Exception as exc:                            # noqa: BLE001
            print(json.dumps({"ok": False, "fehler": f"{type(exc).__name__}: {exc}"},
                             ensure_ascii=False))
            return 1
        print(json.dumps(ergebnis, ensure_ascii=False))
        return 0

    waechter = Waechter(args.manifest, args.state, args.ziel, args.intervall)
    if args.pruefen:
        print(json.dumps(waechter.einmal(), ensure_ascii=False))
        return 0

    print(f"[ota] prüfe {args.manifest} alle {int(args.intervall)} s", flush=True)
    try:
        waechter.laufen()
    except KeyboardInterrupt:
        pass
    finally:
        waechter.stoppen()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
