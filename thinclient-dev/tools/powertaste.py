#!/usr/bin/env python3
"""Netzschalter des Thin Clients (Vorgabe 24.12.).

Laeuft als **root** (``fdc-powertaste.service``), denn logind soll den Knopf
nicht mehr selbst auswerten:

* ``HandlePowerKey=ignore`` per Drop-in — sonst faehrt logind sofort herunter,
  ohne Abschiedsbildschirm und ohne Ruecksicht auf laufende Einrichtung.
* Dieses Skript liest das ACPI-Power-Button-Ereignis aus ``/dev/input`` und
  entscheidet:
  - Erstinstallation / OS-Update / Firmware-Update laeuft  →
    Meldung „Gesperrt" mit Grund (der Viewer zeigt sie im Vollbild),
  - sonst → Abschiedsbildschirm ankuendigen, ``ABSCHIED_SEK`` warten, dann
    ``systemctl poweroff``.
"""
from __future__ import annotations

import json
import os
import struct
import subprocess
import time
from pathlib import Path

#: Wie lange der Abschiedsbildschirm stehen bleibt, bevor abgeschaltet wird.
ABSCHIED_SEK = 5.0
#: So lange steht die „Gesperrt\"-Meldung auf dem Schirm.
MELDUNG_SEK = 8.0
#: Kein zweiter Knopfdruck innerhalb dieser Zeit (Prellen, Doppeldruck).
RUHE_SEK = 2.0

ABSCHIED_DATEI = Path("/tmp/fdc-shutdown.json")
MELDUNG_DATEI = Path("/tmp/fdc-meldung.json")
FIRSTBOOT_MARKER = "/var/lib/fdc/.firstboot-laeuft"
LOGIND_DROPIN = Path("/etc/systemd/logind.conf.d/50-fdc-power.conf")

#: Linux-Eingabeereignisse (linux/input-event-codes.h)
EV_KEY = 1
KEY_POWER = 116
EVENT_GROESSE = struct.calcsize("llHHi")


# --------------------------------------------------------------- logind stumm
def logind_ignore_setzen(pfad: Path = LOGIND_DROPIN) -> bool:
    """``HandlePowerKey=ignore`` setzen — der Knopf geht dann an uns."""
    inhalt = ("# FDC: Netzschalter wertet fdc-powertaste.service aus\n"
              "[Login]\nHandlePowerKey=ignore\n"
              "HandlePowerKeyLongPress=poweroff\n")
    try:
        if pfad.exists() and pfad.read_text(encoding="utf-8") == inhalt:
            return False
        pfad.parent.mkdir(parents=True, exist_ok=True)
        pfad.write_text(inhalt, encoding="utf-8")
    except OSError:
        return False
    try:
        subprocess.run(["systemctl", "restart", "systemd-logind"], check=False,
                       capture_output=True, timeout=30)
    except (OSError, subprocess.SubprocessError):
        pass
    return True


# ------------------------------------------------------------- Eingabegeraet
def power_event_pfad(devices: Path = Path("/proc/bus/input/devices")) -> str:
    """``/dev/input/eventN`` des ACPI-Power-Buttons suchen."""
    try:
        text = devices.read_text(encoding="utf-8", errors="replace")
    except OSError:
        return ""
    # Zwei Kandidaten auf dem Wyse: PNP0C0C (echter ACPI-Knopf, feuert beim
    # Druecken) und LNXPWRBN (Kernel-Notknopf).  PNP0C0C bevorzugen.
    treffer = []
    for block in text.split("\n\n"):
        if "Power Button" not in block:
            continue
        pfad = ""
        for zeile in block.splitlines():
            if zeile.startswith("H: Handlers="):
                for feld in zeile.split("=", 1)[1].split():
                    if feld.startswith("event"):
                        pfad = f"/dev/input/{feld}"
        if pfad:
            treffer.append(("PNP0C0C" in block, pfad))
    for bevorzugt, pfad in treffer:
        if bevorzugt:
            return pfad
    return treffer[0][1] if treffer else ""


# ----------------------------------------------------------------- Gruende
def _prozess_laeuft(muster: tuple[str, ...]) -> bool:
    try:
        pids = os.listdir("/proc")
    except OSError:
        return False
    for pid in pids:
        if not pid.isdigit():
            continue
        try:
            with open(f"/proc/{pid}/cmdline", "rb") as datei:
                befehl = datei.read().decode("utf-8", "replace")
        except OSError:
            continue
        klein = befehl.lower()
        if any(m in klein for m in muster):
            return True
    return False


def _comm_laeuft(namen: tuple[str, ...]) -> bool:
    """Prozessname (comm) exakt vergleichen."""
    try:
        pids = os.listdir("/proc")
    except OSError:
        return False
    for pid in pids:
        if not pid.isdigit():
            continue
        try:
            with open(f"/proc/{pid}/comm", encoding="utf-8") as datei:
                if datei.read().strip() in namen:
                    return True
        except OSError:
            continue
    return False


def sperrgrund() -> str:
    """Warum darf gerade nicht abgeschaltet werden? (leer = darf)"""
    if Path(FIRSTBOOT_MARKER).exists() and _prozess_laeuft(("firstboot",)):
        return "pw_firstsetup"
    if _comm_laeuft(("apt", "apt-get", "dpkg", "unattended-upgr")):
        return "pw_os"
    if _prozess_laeuft(("ota_update", "--installieren")):
        return "pw_fw"
    return ""


# ------------------------------------------------------------------ Ausloesen
def meldung_zeigen(schluessel: str) -> None:
    try:
        MELDUNG_DATEI.write_text(
            json.dumps({"schluessel": schluessel,
                        "bis": time.time() + MELDUNG_SEK}), encoding="utf-8")
    except OSError:
        pass


def abschalten(aktion: str = "poweroff", grund: str = "knopf") -> bool:
    try:
        ABSCHIED_DATEI.write_text(
            json.dumps({"aktion": aktion, "grund": grund, "zeit": time.time()}),
            encoding="utf-8")
    except OSError:
        pass
    time.sleep(ABSCHIED_SEK)
    try:
        return subprocess.run(["systemctl", "--no-block", aktion],
                              check=False, capture_output=True,
                              timeout=30).returncode == 0
    except (OSError, subprocess.SubprocessError):
        return False


def behandeln(aktion: str = "poweroff") -> str:
    """Ein Tastendruck: sperren (mit Meldung) oder abschalten."""
    grund = sperrgrund()
    if grund:
        meldung_zeigen(grund)
        return grund
    return "abschalten" if abschalten(aktion) else "fehler"


# --------------------------------------------------------------------- Schleife
def lesen(pfad: str, einmal: bool = False) -> None:
    """Ereignisse lesen, bis der Prozess endet."""
    try:
        griff = open(pfad, "rb", buffering=0)
    except OSError:
        return
    letzte = 0.0
    with griff:
        while True:
            roh = griff.read(EVENT_GROESSE)
            if not roh:
                time.sleep(0.2)
                if einmal:
                    return
                continue
            if len(roh) < EVENT_GROESSE:
                continue
            _sek, _usek, typ, code, wert = struct.unpack("llHHi", roh)
            if typ != EV_KEY or code != KEY_POWER:
                continue
            if wert == 1 or wert == 0:            # Druck oder Loslassen zaehlt
                jetzt = time.time()
                if jetzt - letzte < RUHE_SEK:
                    continue
                letzte = jetzt
                behandeln()


def main() -> int:
    logind_ignore_setzen()
    pfad = power_event_pfad()
    if not pfad:
        return 1
    lesen(pfad)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
