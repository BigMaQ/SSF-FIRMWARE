"""Auto-Power-off fuer die Anzeige-Clients (hinter dem Pit kommt man nicht ran).

Regeln — so abgestimmt mit Markus:

* **Eine Uhr, eine Zahl:** ``auto_off_min`` Minuten **ohne Bild und ohne
  FDC-Beacon** (UDP 5011) ⇒ herunterfahren.  Solange eines von beiden da ist,
  laeuft keine Uhr; kommt eines zurueck, faengt sie von vorn an.
* Frueher lagen zwei Schwellen davor (``leerlauf_min`` *plus* Abschaltuhr).
  Wer 2 Minuten einstellte, wartete real 32 — das war niemandem zu erklaeren
  (Fehlerbericht Markus, 15.11.).  ``leerlauf_min`` wird nur noch gelesen und
  gespeichert, damit alte ``power.json`` nicht kaputtgeht; es zaehlt nicht mehr.

Das Programm laeuft als root (``fdc-poweroff.service``), weil es am Ende
``systemctl poweroff`` ruft.  Die Entscheidung selbst steckt in ``tick()`` —
eine reine Funktion mit injizierbarer Zeit, damit sie ohne Timer testbar ist.
"""
from __future__ import annotations

import json
import os
import socket
import subprocess
import sys
import threading
import time
from pathlib import Path
from typing import Any, Callable, Optional

try:                                    # als Paket (Tests, FDC-Tools)
    from tools import panel_lang
except ImportError:                     # direkt aus /opt/fdc/tools gestartet
    try:
        import panel_lang                                     # type: ignore
    except ImportError:
        panel_lang = None                                     # type: ignore

BEACON_PORT = 5011
#: Das Bild-Alter schreibt der Viewer.  Nach ``/tmp``, weil der Viewer als
#: ``ssf`` laeuft und in ``/run`` (root, 0755) nichts anlegen darf.
STREAM_STATE = Path("/tmp/fdc-stream.json")
POWER_CONFIG = Path("/etc/fdc/power.json")
POWER_STATE = Path("/run/fdc-power.json")

#: Defaults: 30 min Ruhe, danach 60 min Gnadenfrist.
DEFAULTS: dict[str, Any] = {"an": True, "leerlauf_min": 30, "auto_off_min": 60}

TICK_S = 30.0


# --------------------------------------------------------------------------- io
def _zahl(wert: Any, standard: float) -> float:
    try:
        return float(str(wert).replace(",", "."))
    except (TypeError, ValueError):
        return float(standard)


def config_lesen(pfad: Path | str = POWER_CONFIG) -> dict:
    """Power-Konfiguration lesen; fehlende/defekte Datei ⇒ Defaults."""
    cfg = dict(DEFAULTS)
    try:
        daten = json.loads(Path(pfad).read_text(encoding="utf-8-sig"))
    except (OSError, ValueError):
        return cfg
    if not isinstance(daten, dict):
        return cfg
    cfg["an"] = bool(daten.get("an", DEFAULTS["an"]))
    cfg["leerlauf_min"] = max(0.0, _zahl(daten.get("leerlauf_min"),
                                         DEFAULTS["leerlauf_min"]))
    cfg["auto_off_min"] = max(0.0, _zahl(daten.get("auto_off_min"),
                                         DEFAULTS["auto_off_min"]))
    return cfg


def config_schreiben(cfg: dict, pfad: Path | str = POWER_CONFIG) -> dict:
    """Konfiguration ablegen (atomar); gibt die geschriebenen Werte zurueck."""
    sauber = {
        "an": bool(cfg.get("an", DEFAULTS["an"])),
        "leerlauf_min": max(0.0, _zahl(cfg.get("leerlauf_min"),
                                        DEFAULTS["leerlauf_min"])),
        "auto_off_min": max(0.0, _zahl(cfg.get("auto_off_min"),
                                        DEFAULTS["auto_off_min"])),
    }
    ziel = Path(pfad)
    try:
        ziel.parent.mkdir(parents=True, exist_ok=True)
        temp = ziel.with_suffix(ziel.suffix + ".tmp")
        temp.write_text(json.dumps(sauber, indent=2), encoding="utf-8")
        os.chmod(temp, 0o644)
        temp.replace(ziel)
    except OSError:
        pass
    return sauber


def letztes_bild(datei: Path | str = STREAM_STATE) -> Optional[float]:
    """Zeitstempel des letzten Bildes (None = unbekannt, wird als 'alt' gewertet)."""
    try:
        daten = json.loads(Path(datei).read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return None
    wert = daten.get("letztes_bild")
    return _zahl(wert, 0.0) if wert is not None else None


def zustand_schreiben(zustand: dict, datei: Path | str = POWER_STATE) -> None:
    try:
        ziel = Path(datei)
        ziel.write_text(json.dumps(zustand, indent=2), encoding="utf-8")
        os.chmod(ziel, 0o644)
    except OSError:
        pass


def zustand_lesen(datei: Path | str = POWER_STATE) -> dict:
    try:
        daten = json.loads(Path(datei).read_text(encoding="utf-8"))
        return daten if isinstance(daten, dict) else {}
    except (OSError, ValueError):
        return {}


# ------------------------------------------------------------------- Entscheidung
def tick(jetzt: float, letztes_bild_ts: Optional[float],
         letzter_beacon_ts: Optional[float], cfg: dict,
         ruhe_seit: Optional[float] = None) -> dict:
    """Eine Runde der Abschaltlogik — reine Funktion.

    ``auto_off_min`` Minuten ohne Bild **und** ohne Beacon ⇒ ``poweroff``.
    ``ruhe_seit`` ist der Beginn der Ruhe: der Zeitpunkt der letzten Aktivität
    (Bild oder Beacon) — die Uhr zählt also ab „es ist gerade still geworden",
    nicht ab „ich habe es bemerkt".  Ohne jeden Zeitstempel startet sie beim
    ersten Durchlauf.

    Rueckgabe: ``ruhe_seit``, ``aus_in_s`` (Sekunden bis zum Herunterfahren,
    None = keine Uhr), ``wartet`` (True solange noch Aktivität da ist) und
    ``aktion`` = ``"poweroff"``, wenn es jetzt so weit ist.
    """
    ergebnis: dict[str, Any] = {"ruhe_seit": ruhe_seit, "aus_in_s": None,
                                "aktion": None, "an": bool(cfg.get("an", True))}
    if not ergebnis["an"]:
        ergebnis["ruhe_seit"] = None
        return ergebnis

    frist = _zahl(cfg.get("auto_off_min"), DEFAULTS["auto_off_min"]) * 60.0
    if frist <= 0:
        # 0 = Abschalten aus
        ergebnis["ruhe_seit"] = None
        return ergebnis

    aktivitaeten = [ts for ts in (letztes_bild_ts, letzter_beacon_ts) if ts]
    letzte = max(aktivitaeten) if aktivitaeten else None
    if letzte is None:
        # Nichts bekannt (kein Bild, kein Beacon) ⇒ Uhr ab jetzt
        letzte = ergebnis["ruhe_seit"] if ergebnis["ruhe_seit"] is not None else jetzt
    ergebnis["ruhe_seit"] = letzte
    rest = frist - (jetzt - letzte)
    if rest > 0 and aktivitaeten:
        ergebnis["wartet"] = True
    ergebnis["aus_in_s"] = max(0.0, round(rest, 1))
    if rest <= 0:
        ergebnis["aktion"] = "poweroff"
    return ergebnis


# ------------------------------------------------------ FDC-Adresse für Rücksendung
#: bewusst unter /etc/fdc: /run ist nach dem Neustart leer, und ohne bekannte
#: FDC-Adresse findet eine Box in einem fremden VLAN nicht zurueck (Broadcast
#: bleibt im eigenen Netz).
FDC_ADRESSE_DATEI = "/etc/fdc/fdc-server.json"
#: wie viele zuletzt gesehene FDC-Adressen gemerkt werden (Diagnose-Werkzeuge
#: klopfen mit demselben Token an und wuerden sonst den echten FDC verdraengen)
FDC_ADRESSEN_MAX = 4


#: Der Agent schreibt bei jeder Anfrage mit gueltigem Token einen Zeitstempel
#: hierher (siehe ``panel_agent.herzschlag_schreiben``).
HERZSCHLAG_DATEI = "/tmp/fdc-heartbeat"
#: So lange darf der letzte FDC-Kontakt her sein, damit er noch als „da" gilt.
FDC_FRISCH_S = 120.0


def fdc_erreichbar(pfad: Optional[str] = None, max_alter: Optional[float] = None) -> bool:
    """Hat sich der FDC kuerzlich gemeldet?

    Grundlage ist der Herzschlag, den der Agent bei jeder Anfrage mit gueltigem
    Token schreibt. Fehlt die Datei (kein FDC, alter Stand), gilt „nicht da" —
    der Bildschirmschoner darf dann greifen.
    """
    ziel = Path(pfad or HERZSCHLAG_DATEI)
    grenze = FDC_FRISCH_S if max_alter is None else float(max_alter)
    try:
        roh = ziel.read_text(encoding="utf-8").strip()
    except OSError:
        return False
    try:
        letzter = float(roh)
    except ValueError:
        try:
            letzter = ziel.stat().st_mtime          # Fallback: Dateizeit
        except OSError:
            return False
    return (time.time() - letzter) <= grenze


def fdc_adresse_schreiben(adresse: str, pfad: Optional[str] = None) -> None:
    """Adresse eines FDC merken (aus Beacon **oder** aus einer Anfrage mit Token).

    Bewusst eine kleine Liste (neueste zuerst, max. ``FDC_ADRESSEN_MAX``):
    wer mit gültigem Token anfragt, ist plausibel das FDC — aber während einer
    Diagnose kann das auch ein anderes Werkzeug sein. Mit mehreren Zielen
    verliert der Client den echten FDC nicht, und die neueste Adresse steht vorn.
    """
    adresse = str(adresse or "").strip()
    if not adresse:
        return
    ziel = Path(pfad or FDC_ADRESSE_DATEI)
    liste = [adresse] + [a for a in fdc_adressen_lesen(pfad) if a != adresse]
    daten = {"ips": liste[:FDC_ADRESSEN_MAX], "ip": adresse,
             "seit": int(time.time())}
    try:
        ziel.parent.mkdir(parents=True, exist_ok=True)
        ziel.write_text(json.dumps(daten) + "\n", encoding="utf-8")
        os.chmod(ziel, 0o644)          # der Agent laeuft als ssf und liest mit
    except OSError:
        pass


def fdc_adressen_lesen(pfad: Optional[str] = None) -> list[str]:
    """Alle bekannten FDC-Adressen, neueste zuerst (leer, wenn keine bekannt)."""
    ziel = Path(pfad or FDC_ADRESSE_DATEI)
    try:
        daten = json.loads(ziel.read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return []
    if isinstance(daten.get("ips"), list):
        return [str(a) for a in daten["ips"] if a]
    if daten.get("ip"):                  # ältere Ablage mit nur einer Adresse
        return [str(daten["ip"])]
    return []


def fdc_adresse_lesen(pfad: Optional[str] = None) -> str:
    """Zuletzt bekannte FDC-Adresse (leer, wenn nie eine ankam).

    ``pfad`` wird zur Laufzeit aufgeloest, nicht als Default gebunden: sonst
    ignoriert die Funktion jede Aenderung an ``FDC_ADRESSE_DATEI`` (in Tests
    und beim Umstellen des Ablageorts).
    """
    adressen = fdc_adressen_lesen(pfad)
    return adressen[0] if adressen else ""

# ------------------------------------------------------------------- Beacon-Lauscher
class BeaconLauscher(threading.Thread):
    """Hoert auf den FDC-Beacon (UDP) und merkt sich den letzten Empfang."""

    def __init__(self, port: int = BEACON_PORT) -> None:
        super().__init__(daemon=True, name="FdcBeacon")
        self.port = int(port)
        self.letzter: Optional[float] = None
        self.text = ""
        self._laufen = True
        self._sock: Optional[socket.socket] = None

    def run(self) -> None:
        try:
            sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            sock.bind(("", self.port))
            sock.settimeout(5.0)
            self._sock = sock
        except OSError:
            return
        while self._laufen:
            try:
                daten, von = sock.recvfrom(1024)
            except (socket.timeout, OSError):
                continue
            text = daten.decode("utf-8", "replace").strip()
            if text.upper().startswith("FDC"):
                self.letzter = time.time()
                self.text = text
                # Absenderadresse merken: der Client schickt sein IDENT dann
                # dorthin zurueck (unicast) — Broadcast bleibt im eigenen VLAN
                # und erreicht ein FDC in einem anderen Netz nie.
                fdc_adresse_schreiben(von[0] if von else "")

    def stoppen(self) -> None:
        self._laufen = False
        if self._sock is not None:
            try:
                self._sock.close()
            except OSError:
                pass


# ------------------------------------------------------- Wann NICHT abschalten
WLAN_STATE = "/run/fdc-wlan-setup.json"


def _hat_uplink() -> bool:
    """Steht eine Standardroute? Ohne Uplink kommt nie ein Beacon — und ohne
    Uplink laesst sich die Box auch nicht einrichten."""
    try:
        lauf = subprocess.run(["ip", "route", "show", "default"],
                              capture_output=True, text=True, timeout=6)
    except (OSError, subprocess.SubprocessError):
        return True                      # im Zweifel: nicht sperren
    return bool(lauf.stdout.strip())


def _setup_ap_laeuft() -> Optional[bool]:
    """Laeuft der Einrichtungs-AP gerade?  ``None`` = nicht zu klaeren."""
    modul = None
    try:                                    # als Paket (Tests, FDC-Tools)
        from tools import wlan_setup as modul
    except ImportError:
        try:
            import wlan_setup as modul                           # type: ignore
        except ImportError:
            modul = None
    if modul is None:
        return None
    try:
        return bool(modul.ap_laeuft())
    except Exception:                       # nmcli fehlt, Rechte, ...
        return None


def abschalt_sperre(state_pfad: str = WLAN_STATE,
                    uplink: Optional[Callable[[], bool]] = None) -> Optional[str]:
    """Grund, warum der Client jetzt NICHT abschalten darf (``None`` = darf).

    Zwei Faelle, beide real aufgetreten:

    * ``einrichtung`` — der Einrichtungs-AP laeuft, jemand steht mit dem Handy
      davor. Abschalten waere hier besonders bloed: der AP ist der einzige Weg,
      die Box zu erreichen.
    * ``kein_netz`` — kein LAN, kein WLAN, also kein Beacon und kein Bild. Genau
      so sieht ein Client aus, der auf seine Einrichtung wartet (Kabel gezogen,
      WLAN noch nicht gesetzt). Frueher fuhr er nach ``auto_off_min`` herunter —
      mitten in der Einrichtung, und niemand kam mehr dran.
    """
    try:
        daten = json.loads(Path(state_pfad).read_text(encoding="utf-8"))
        gemeldet = str(daten.get("stand", "")).strip().lower()
    except (OSError, ValueError):
        gemeldet = ""
    if gemeldet == "setup":
        # Die Datei kann veraltet sein: der Einrichtungs-AP war einmal offen und
        # „setup" blieb stehen, obwohl die Box laengst im Kunden-WLAN haengt
        # (Befund 24.12.: „Flag fuer Einrichtung laeuft noch, verhindert
        # shutdown").  Deshalb live nachfragen — nur wenn der AP WIRKLICH
        # laeuft (oder die Frage nicht zu beantworten ist) wird gewartet.
        live = _setup_ap_laeuft()
        if live is not False:
            return "einrichtung"
    pruefer = uplink or _hat_uplink
    try:
        if not pruefer():
            return "kein_netz"
    except Exception:                    # eine kaputte Pruefung darf nie abschalten
        return "kein_netz"
    return None


# ------------------------------------------------------------------------- Ablauf
#: Nach so vielen Sekunden ohne Abschaltung wird der harte Weg genommen.
NOTNAGEL_SEK = 45.0
#: So lange steht der Abschiedsbildschirm, bevor abgeschaltet wird.
ABSCHIED_SEK = 5.0


def _notnagel(befehl: str, warten: float) -> None:
    """Zweiter Versuch, wenn die Kiste nach dem normalen Abschalten stehen bleibt.

    Befund 19.12. (zwei Geraete): der normale Befehl faehrt das System herunter,
    aber der Rechner bleibt an — schwarzer Schirm, Monitor im Standby, keine
    Tastatur, nur langes Druecken am Netzschalter hilft. Entweder haengt der
    Shutdown an einer Unit (systemd wartet je Unit bis zu 90 s), oder das
    Firmware-ACPI liefert S5 nicht. ``-ff`` ueberspringt systemd und ruft direkt
    reboot(RB_POWER_OFF) — der einzige Weg, der ohne Hardware-Knospe noch etwas
    bewirken kann.
    """
    try:
        time.sleep(max(1.0, warten))
    except Exception:
        pass
    for kommandos in (["systemctl", befehl, "-ff"], ["/sbin/" + befehl, "-f"]):
        try:
            subprocess.run(kommandos, timeout=20, check=False)
            return
        except (OSError, subprocess.SubprocessError):
            continue


def herunterfahren(befehl: str = "poweroff", notnagel_nach: float = NOTNAGEL_SEK) -> bool:
    """Client herunterfahren bzw. neu starten.

    Normaler Weg zuerst; laeuft der nicht durch (Kiste bleibt an), schiebt ein
    Hintergrund-Thread nach ``notnagel_nach`` Sekunden den harten Weg nach. Der
    Thread lebt nur, solange der Prozess lebt — schaltet der normale Weg sauber
    ab, ist er einfach weg.
    """
    gestartet = False
    for kommandos in (["systemctl", befehl], ["/sbin/" + befehl]):
        try:
            subprocess.run(kommandos, timeout=20, check=False)
            gestartet = True
            break
        except (OSError, subprocess.SubprocessError):
            continue
    if not gestartet:
        return False
    try:
        threading.Thread(target=_notnagel, args=(befehl, notnagel_nach),
                         daemon=True).start()
    except Exception:
        pass
    return True


def einmal(lauscher: Optional[BeaconLauscher], cfg: dict,
           jetzt: Optional[float] = None,
           ausschalten: Callable[[str], object] = herunterfahren) -> dict:
    """Eine Runde: Aktivitaet lesen, entscheiden, Zustand melden, ggf. aus."""
    jetzt = time.time() if jetzt is None else jetzt
    alter = zustand_lesen()
    # Quasi-Beacon: der Agent-Herzschlag zaehlt wie ein Beacon (UDP-Broadcast
    # kommt zwischen VLANs nie an, der FDC ist aber offen).
    beacon_ts = getattr(lauscher, "letzter", None)
    try:
        quasi = float(Path(HERZSCHLAG_DATEI).read_text(encoding="utf-8").split()[0])
    except (OSError, ValueError):
        quasi = None
    if quasi is not None:
        beacon_ts = max(beacon_ts, quasi) if beacon_ts else quasi
    ergebnis = tick(jetzt, letztes_bild(), beacon_ts, cfg,
                    ruhe_seit=alter.get("ruhe_seit"))
    # Sprache aus dem Beacon merken („…;LANG:de;") — das Panel läuft damit auch
    # dann in der richtigen Sprache, wenn das FDC beim nächsten Start fehlt.
    try:
        if panel_lang is not None:
            code = panel_lang.aus_beacon(getattr(lauscher, "text", ""))
            if code and code != panel_lang.cache_lesen():
                panel_lang.cache_schreiben(code)
    except Exception:                       # Sprache darf nie den Dienst kippen
        pass
    ergebnis.update({
        "zeit": jetzt,
        "letztes_bild": letztes_bild(),
        "letzter_beacon": getattr(lauscher, "letzter", None),
        "config": cfg,
    })
    if ergebnis.get("aktion") == "poweroff":
        sperre = abschalt_sperre()
        if sperre:
            # Warten statt abschalten: Einrichtung laeuft oder es gibt keinen
            # Weg hierher. Grund steht im Zustand (und damit im FDC).
            ergebnis["aktion"] = None
            ergebnis["aus_in_s"] = None
            ergebnis["gesperrt"] = sperre
            zustand_schreiben(ergebnis)
            return ergebnis
        zustand_schreiben(ergebnis)
        # Abschiedsbildschirm ankuendigen und ihn ABSCHIED_SEK stehen lassen
        # (der Viewer zeigt ihn in dieser Zeit im Vollbild).
        try:
            Path("/tmp/fdc-shutdown.json").write_text(
                json.dumps({"aktion": "poweroff", "grund": "auto", "zeit": time.time()}),
                encoding="utf-8")
            time.sleep(ABSCHIED_SEK)
        except OSError:
            pass
        ausschalten("poweroff")
    else:
        zustand_schreiben(ergebnis)
    return ergebnis


def main(argv: list[str] | None = None) -> int:
    teile = list(argv if argv is not None else sys.argv[1:])
    if "--pruefen" in teile or "--status" in teile:
        cfg = config_lesen()
        jetzt = time.time()
        lauf = zustand_lesen()
        print(json.dumps({"config": cfg, "letztes_bild": letztes_bild(),
                          "letzter_beacon": lauf.get("letzter_beacon"),
                          "aus_in_s": lauf.get("aus_in_s"),
                          "ruhe_seit": lauf.get("ruhe_seit"),
                          "jetzt": jetzt}, indent=2))
        return 0
    lauscher = BeaconLauscher()
    lauscher.start()
    print(f"[power] wache ueber Auto-Power-off (Beacon-Port {BEACON_PORT})", flush=True)
    while True:
        try:
            ergebnis = einmal(lauscher, config_lesen())
            if ergebnis.get("aus_in_s") is not None:
                print(f"[power] kein Bild/Beacon seit {ergebnis['ruhe_seit']:.0f} — "
                      f"aus in {ergebnis['aus_in_s'] / 60:.1f} min", flush=True)
        except Exception as fehler:            # Dienst darf nicht sterben
            print(f"[power] Fehler: {fehler}", flush=True)
        time.sleep(TICK_S)


if __name__ == "__main__":
    raise SystemExit(main())