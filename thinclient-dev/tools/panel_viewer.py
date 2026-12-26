#!/usr/bin/env python3
"""Schlanker Vollbild-Viewer für GlassOut-Panels (x86-Client, z. B. Wyse 3040).

Warum es das gibt
-----------------
Der Bildstrom zu den ESP-Panels läuft über JPEG-Neukodierung im FDC.  Für große
Schirme (17"/19" am Thin Client) ist das unnötig: dort läuft ein x86-Rechner, der
die Panels **direkt** von der GlassOut-Engine holen kann.  Damit ist der FDC aus
dem Pixelpfad — er macht nur noch Panel-Management.

Kein Browser, kein Node, kein Chromium: Qt dekodiert JPEG selbst, skaliert auf die
Fenstergröße und bleibt bei 2 GB RAM locker im Rahmen.

Beispiele
---------
Ein Panel, Vollbild auf dem ersten Schirm::

    panel_viewer.py --engine 192.168.40.20:8787 --panel PFD_FO

Zwei Panels nebeneinander auf dem ersten Display (PFD + ND, je 960x960)::

    panel_viewer.py --engine sim:8787 --panel PFD_FO --rect 0,0,960,960 \\
                    --panel ND_FO --rect 960,0,960,960

ECAM auf dem zweiten Display, obere und untere Hälfte::

    panel_viewer.py --engine sim:8787 --panel ECAM_UPPER --screen 1 \\
                    --rect 0,0,1280,512 --panel ECAM_LOWER --rect 0,512,1280,512

Layout aus Datei (vom FDC erzeugt, dann bleibt Panel-Management dort)::

    panel_viewer.py --layout /etc/fdc/panels.json

Layout-Datei::

    {"engine": "192.168.40.20:8787",
     "panels": [{"panel": "PFD_FO", "screen": 0, "rect": [0, 0, 960, 960],
                 "crop": [96, 96, 768, 768], "fps": 15},
                {"panel": "ND_FO",  "screen": 0, "rect": [960, 0, 960, 960],
                 "crop": [96, 96, 768, 768], "fps": 15}]}
"""
from __future__ import annotations

import argparse
import json
import math
import os
import socket
import math
import subprocess
import weakref
import sys
import time
from dataclasses import dataclass, field
from pathlib import Path
from typing import Optional

# Import auch dann ermöglichen, wenn das Skript direkt gestartet wird
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from infra.panel_stream import GlassOutSource, StreamConfig, parse_glassout_frame  # noqa: E402

from PySide6.QtCore import QBuffer, QObject, QRectF, Qt, QTimer, Signal  # noqa: E402
from PySide6.QtGui import QImage, QPainter, QPen, QPixmap  # noqa: E402
from PySide6.QtWidgets import QApplication, QWidget  # noqa: E402

try:                                     # als Paket (Tests)
    from tools.panel_diag import (DiagMonitor, abdunkeln, ausricht_zeichnen,
                                  diag_splash_zeichnen,
                                  diag_zeichnen, kante_zeichnen, os_stand,
                                  ota_popup, ota_stand,
                                  netz_hinweis, netz_zeichnen,
                                  setup_hinweis, setup_zeichnen, splash_zeichnen,
                                  problem_texte, status_popup,
                                  unavail_zeichnen, warnband_zeichnen)
    from tools import panel_lang, panel_selfcheck, power_idle, wlan_setup
except ImportError:                      # als Skript gestartet
    from panel_diag import (DiagMonitor, abdunkeln, ausricht_zeichnen,
                            diag_splash_zeichnen,
                            diag_zeichnen, kante_zeichnen, os_stand, ota_popup,
                            ota_stand,
                            netz_hinweis, netz_zeichnen,
                            setup_hinweis, setup_zeichnen, splash_zeichnen,
                            problem_texte, status_popup,
                            unavail_zeichnen, warnband_zeichnen)
    import panel_lang
    import wlan_setup
    import panel_selfcheck
    import power_idle


# ---------------------------------------------------------------------------
# Fenster für genau ein Panel
# ---------------------------------------------------------------------------
#: Schirme, die laut Auftrag existieren müssten, am Gerät aber fehlen
#: ({"panel": "pfd-fo", "schirm": 1}) — wird als Warnband gezeigt, statt die
#: Panels stillschweigend übereinander zu legen.
FEHLENDE_SCHIRME: list[dict] = []


def fehlenden_schirm_merken(panel_id: str, schirm: int) -> None:
    """Festhalten: dieses Panel gehört auf einen Schirm, den es nicht gibt."""
    eintrag = {"panel": str(panel_id), "schirm": int(schirm)}
    if eintrag not in FEHLENDE_SCHIRME:
        FEHLENDE_SCHIRME.append(eintrag)


def schirm_merker_leeren(panels) -> None:
    """Alte Befunde für diese Panels verwerfen.

    Sonst überlebt eine Meldung aus einem früheren Lauf, und nach dem
    Umkonfigurieren steht ein Warnband für einen Schirm auf dem Glas, der längst
    wieder da ist.  Es zählt nur, was das **aktuelle** Layout betrifft.
    """
    namen = {a.panel if hasattr(a, "panel") else str(a) for a in panels}
    FEHLENDE_SCHIRME[:] = [e for e in FEHLENDE_SCHIRME
                           if e.get("panel") not in namen]


def schirm_warnung(schirme_anzahl: int, panels=None) -> str:
    """Ein Satz für das Warnband (deutsch; der Viewer übersetzt nicht).

    Wichtig: das Panel wird **nicht** angezeigt (nicht auf Schirm 1 geschoben) —
    der Text sagt das auch so, sonst sucht man es am falschen Ort.

    ``panels`` grenzt ein, wen die Meldung betrifft: ein PFD-Fenster darf nicht
    das Warnband der ECAM-Leinwand tragen (und umgekehrt).  Ohne ``panels`` gilt
    alles Gemerkte.
    """
    befunde = list(FEHLENDE_SCHIRME)
    if panels is not None:
        namen = {a if isinstance(a, str) else getattr(a, "panel", "") for a in panels}
        befunde = [e for e in befunde if e.get("panel") in namen]
    if not befunde:
        return ""
    panel = befunde[0]["panel"]
    schirm = befunde[0]["schirm"]
    weitere = len(befunde) - 1
    text = (f"Schirm {schirm + 1} fehlt (Gerät meldet {schirme_anzahl}) - "
            f"{panel} wird nicht angezeigt")
    if weitere:
        text += f" (+{weitere} weiteres)"
    return text


def _bild_gedreht_zeichnen(maler: QPainter, ziel: QRectF, pix,
                           rotate: float, scale: str, zoom: float) -> None:
    """Ein Bild in ``ziel`` zeichnen — **Bild gedreht, Position unverändert**.

    ``rotate`` ist die Ausgleichsdrehung für einen schief verbauten Monitor
    (z. B. 90, weil das Gerät hochkant steht): gedreht wird das Bild um die Mitte
    seines Rechtecks, nicht die Anordnung.  Bei 90/270 tauschen Breite und Höhe
    für die Einpassung, sonst würde ein Quadrat breitgezogen.
    """
    if pix is None or pix.isNull() or ziel.width() <= 0 or ziel.height() <= 0:
        return
    grad = float(rotate or 0.0) % 360.0
    if abs(grad) < 0.01:
        breite, hoehe = ziel.width(), ziel.height()
    elif abs(grad - 180.0) < 0.01:
        breite, hoehe = ziel.width(), ziel.height()
    else:
        # beliebige Drehung: Platz ist die gedrehte Bounding-Box des Rechtecks
        bogen = math.radians(grad)
        cv, sv = abs(math.cos(bogen)), abs(math.sin(bogen))
        breite = ziel.width() * cv + ziel.height() * sv
        hoehe = ziel.width() * sv + ziel.height() * cv
    maler.save()
    maler.setRenderHint(QPainter.SmoothPixmapTransform, True)
    maler.translate(ziel.center())
    if abs(grad) > 0.01:
        maler.rotate(grad)
    # Innenrechteck in gedrehten Koordinaten: bei 90/270 sind die Kanten getauscht
    innen_w, innen_h = (ziel.height(), ziel.width()) if int(round(grad)) % 180 \
        else (ziel.width(), ziel.height())
    pw, ph = pix.width(), pix.height()
    if scale == "stretch":
        maler.drawPixmap(QRectF(-innen_w / 2, -innen_h / 2, innen_w, innen_h),
                         pix, QRectF(pix.rect()))
    else:
        faktor = ((max if scale == "cover" else min)(innen_w / max(1, pw),
                                                     innen_h / max(1, ph))
                  * max(0.1, float(zoom or 1.0)))
        w, h = pw * faktor, ph * faktor
        maler.drawPixmap(QRectF(-w / 2, -h / 2, w, h), pix, QRectF(pix.rect()))
    maler.restore()


def _gedreht_zeichnen(maler: QPainter, ziel: QRectF, rotate: float, funktion) -> None:
    """Inhalt in **derselben Drehung wie das Bild** zeichnen.

    ``rotate`` gleicht ein schief/hochkant verbautes Panel aus.  Das Bild wurde
    immer schon gedreht, die Meldungen nicht: auf einem gedreht eingestellten
    Panel stand „SYSTEMS UNAVAIL" waagerecht, während die Instrumente lagen
    (Feldbefund 18.11., ECAM).  ``funktion`` bekommt das zu benutzende Rechteck —
    bei 90/270 sind Breite und Höhe getauscht, sonst klebt der Text am Rand.
    """
    grad = float(rotate or 0.0) % 360.0
    flaeche = QRectF(ziel)
    if abs(grad) < 0.01 or flaeche.width() <= 0 or flaeche.height() <= 0:
        funktion(flaeche)
        return
    maler.save()
    maler.translate(flaeche.center())
    maler.rotate(grad)
    innen_w, innen_h = (flaeche.height(), flaeche.width()) \
        if int(round(grad)) % 180 else (flaeche.width(), flaeche.height())
    funktion(QRectF(-innen_w / 2, -innen_h / 2, innen_w, innen_h))
    maler.restore()


#: Alle offenen Panel-Fenster.  F9 muss ALLE umschalten: vorher bekam nur das
#: Fenster mit dem Tastaturfokus die Ausrichthilfen (Befund 21.12. — bei zwei
#: dargestellten Panels ging die Hilfe nur an einem auf, aus dem FDC heraus
#: an beiden).
PANEL_FENSTER: "weakref.WeakSet" = weakref.WeakSet()


def hilfen_umschalten() -> bool:
    """Ausrichthilfen in allen offenen Panel-Fenstern ein/aus. Rueckgabe: an?"""
    an = not any(bool(getattr(f, "hilfen", False)) for f in list(PANEL_FENSTER))
    for fenster in list(PANEL_FENSTER):
        try:
            fenster.hilfen = an
            fenster.update()
        except (RuntimeError, AttributeError):        # Fenster schon weg
            continue
    return an


def tastatur_holen(fenster) -> None:
    """Tasten an den Viewer holen — noetig, weil hier kein Window-Manager laeuft.

    Ohne WM setzt niemand den X-Eingabefokus: er bleibt auf ``PointerRoot``,
    und Tasten gehen an das Fenster unter dem Mauszeiger oder ins Leere.  Am
    Wyse kam deshalb weder F9 noch STRG+I an, und ein Tastendruck weckte die
    abgedunkelte Anzeige nicht (Befund 26.12.).  ``grabKeyboard`` holt die
    Tasten app-weit, unabhaengig von jeglicher Fensterverwaltung.
    """
    try:
        fenster.activateWindow()
        fenster.setFocus(Qt.OtherFocusReason)
        fenster.grabKeyboard()
    except (RuntimeError, AttributeError):            # Fenster schon weg
        pass


def _tastatur_griff_none() -> bool:
    """Hat gerade kein Fenster den Tastatur-Griff? (PySide6: QWidget, nicht QApplication.)"""
    holer = getattr(QWidget, "keyboardGrabber", None) or getattr(
        QApplication, "keyboardGrabber", None)
    if holer is None:                       # Qt-Fassung ohne die Abfrage
        return False
    try:
        return holer() is None
    except (RuntimeError, TypeError):       # kein Fenster / kein Griff
        return True


def _tastatur_wache(fenster) -> None:
    """Holt den Tastatur-Griff nach — aber nur, wenn ihn niemand hat.

    Ohne die Bedingung wuerden sich zwei Fenster den Griff alle 2 s
    gegenseitig wegnehmen (jedes will ihn zuruecknehmen); sobald eines ihn
    hat, bleibt er dort liegen.
    """
    if _tastatur_griff_none():
        tastatur_holen(fenster)


def tastatur_wachen(fenster) -> None:
    """Waechter-Uhr fuer den Tastatur-Griff — einmal je Fenster."""
    if getattr(fenster, "_tastatur_uhr", None) is not None:
        return
    uhr = QTimer(fenster)
    uhr.timeout.connect(lambda f=fenster: _tastatur_wache(f))
    uhr.start(2000)
    fenster._tastatur_uhr = uhr


class DiagFensterMixin:
    """Selbstauskunft (Diag-Tafel) und Bildschirmschoner — für beide Fensterarten.

    Panel- und Canvas-Fenster zeigen beide Bilder und beide können ohne Bild
    dastehen.  Ohne diese gemeinsame Grundlage dimmt nur die eine Hälfte ab —
    genau das war im Feld zu sehen (ECAM auf Leinwand blieb hell).
    """

    def _diag_grundwerte(self) -> None:
        # Bildschirmschoner: nach dieser Zeit ohne Bild wird alles abgedimmt
        self._dim_nach = float(os.environ.get("FDC_DIM_NACH", "45") or 45)
        self._dim_staerke = int(os.environ.get("FDC_DIM_ALPHA", "190") or 190)
        self._gestartet = time.monotonic()
        #: Letzter Tastendruck — ein Druck weckt die abgedunkelte Anzeige
        self._letzte_eingabe = time.monotonic()
        #: Selbstauskunft höchstens alle 15 s neu erheben (liest Dateien, fragt nmcli)
        self._bericht: Optional[object] = None
        self._bericht_stand = 0.0

    def _stream_aktiv(self):                     # von den Unterklassen gefüllt
        return None

    def selbstauskunft(self):
        """Diag-Bericht des Geräts (gecacht)."""
        jetzt = time.monotonic()
        if self._bericht is not None and (jetzt - self._bericht_stand) < 15.0:
            return self._bericht
        try:
            self._bericht = panel_selfcheck.laufender_bericht(
                stream_aktiv=self._stream_aktiv())
        except Exception:                        # noqa: BLE001 - Diagnose darf nie kippen
            self._bericht = None
        self._bericht_stand = jetzt
        return self._bericht

    def stream_aktiv(self) -> bool:             # noqa: D102 (Haken der Unterklasse)
        raise NotImplementedError

    def schoner_erlaubt(self) -> bool:
        """Darf der Bildschirmschoner greifen?  Nur bei echtem Ausfall.

        Bisher dimmte die Anzeige allein nach Zeit ohne Bild — im Flug also
        nebenbei, wenn ein Panel kurz nichts liefert.  Gewollt ist der Schoner
        nur bei „SYSTEMS UNAVAIL": **kein** Stream **und** **kein** FDC.  Solange
        der FDC da ist, sieht man auf dem Schirm ohnehin dessen Meldungen.
        """
        try:
            return not self.stream_aktiv() and not power_idle.fdc_erreichbar()
        except Exception:                     # noqa: BLE001 - Schoner ist Beiwerk
            return False

    def abdunkeln_wenn_noetig(self, maler, flaeche, sekunden: float) -> bool:
        if self._dim_nach <= 0 or self._dim_staerke <= 0:
            return False
        # Ein Tastendruck an der Kiste weckt die Anzeige (Wunsch 26.12.)
        letzte = float(getattr(self, "_letzte_eingabe", 0.0) or 0.0)
        if (time.monotonic() - letzte) < self._dim_nach:
            return False
        if sekunden < self._dim_nach:
            return False
        abdunkeln(maler, flaeche, self._dim_staerke)
        return True


class PanelFenster(DiagFensterMixin, QWidget):
    """Zeigt ein Panel bildschirmfüllend im zugewiesenen Rechteck."""

    #: Frame vom Netz-Thread in den GUI-Thread (Qt queued connection)
    frame_da = Signal(bytes, int, int)

    def __init__(self, panel_id: str, rect: tuple[int, int, int, int],
                 screen: int = 0, vollbild: bool = True,
                 strecken: bool = False, debug: bool = False,
                 scale: str = "contain", zoom: float = 1.0,
                 diag: bool = False, monitor: Optional["DiagMonitor"] = None,
                 rotate: float = 0.0, hilfen: bool = False) -> None:
        super().__init__()
        self.panel_id = panel_id
        #: Ausgleichsdrehung des Bildes (Monitor schief verbaut) — nicht der Ort
        self.rotate = float(rotate or 0.0)
        #: Ausrichthilfen (Rahmen/Ecken/Raster) — vom FDC geschaltet, lokal per F9
        self.hilfen = bool(hilfen)
        self._diag_sichtbar = False
        info_takt(self)
        PANEL_FENSTER.add(self)
        #: Diag-Overlay (GlassOut/Sim/FDC/Bildrate/CPU) — vom FDC geschaltet
        self.diag = diag
        self.monitor = monitor
        #: contain = ganzes Bild sichtbar (Balken), stretch = verzerrt füllen,
        #: cover = füllen und Überstand abschneiden (für Ausschnitte im Panel)
        self.scale = "stretch" if strecken else (scale or "contain")
        self.zoom = max(0.1, min(4.0, float(zoom or 1.0)))
        self.strecken = self.scale == "stretch"
        self.debug = debug
        self._pixmap: Optional[QPixmap] = None
        self._bisher = 0
        self._kb_summe = 0.0
        self._fps_fenster: list[float] = []
        self._letzte_anzeige = 0.0
        self._letzter_frame = 0.0
        #: Im Testbetrieb kommt kein Netzwerkbild - dann auch keine Wartemeldung
        self._testbetrieb = False
        self._diag_grundwerte()
        # Ohne Tastatur/Maus am Client ist eine stumme schwarze Fläche ein
        # Blindflug: der Timer lässt die Wartemeldung auch dann erscheinen,
        # wenn gar keine Frames mehr kommen (und nichts ein Neuzeichnen auslöst).
        self._wache = QTimer(self)
        self._wache.timeout.connect(self.update)
        self._wache.start(1000)
        self.setWindowTitle(f"FDC – {panel_id}")
        self.setStyleSheet("background: black;")
        # Vollbild ohne Rahmen: kein Taskbar, kein Fokusklau
        if vollbild:
            self.setWindowFlags(Qt.FramelessWindowHint | Qt.Window)
        x, y, w, h = rect
        self.setGeometry(x, y, w, h)
        schirme = QApplication.screens()
        if 0 <= screen < len(schirme):
            self.setScreen(schirme[screen])
            if vollbild and (w, h) == (0, 0):
                self.setGeometry(schirme[screen].geometry())
        elif screen > 0:
            # Auftrag sagt Schirm 2, am Gerät hängt einer.  Merken — der
            # Viewer baut solche Fenster gar nicht mehr (siehe main()).  Wer
            # dieses Fenster trotzdem erzeugt, bekommt es auf dem Hauptschirm
            # ohne Ausweich-Logik zu sehen; die Anzeige ist dann bewusst die
            # des Aufrufers, nicht unsere stille Notlösung.
            fehlenden_schirm_merken(panel_id, screen)
        self.frame_da.connect(self._frame_anzeigen, Qt.QueuedConnection)

    # -- Fenster -----------------------------------------------------------
    def showEvent(self, ereignis) -> None:             # noqa: N802 (Qt-Name)
        """Beim Erscheinen die Tastatur holen (kein Window-Manager am Client)."""
        super().showEvent(ereignis)
        tastatur_holen(self)
        tastatur_wachen(self)

    # -- vom Netz ----------------------------------------------------------
    def frame_uebernehmen(self, jpeg: bytes, breite: int, hoehe: int) -> None:
        """Wird im Netz-Thread aufgerufen — nur weiterreichen."""
        self.frame_da.emit(bytes(jpeg), int(breite), int(hoehe))

    # -- in der GUI --------------------------------------------------------
    def _frame_anzeigen(self, jpeg: bytes, breite: int, hoehe: int) -> None:
        bild = QImage.fromData(jpeg, "JPEG")
        if bild.isNull():
            return
        bild_merken(self.panel_id)
        self._pixmap = QPixmap.fromImage(bild)
        self._bisher += 1
        self._kb_summe += len(jpeg) / 1024.0
        jetzt = time.monotonic()
        self._letzter_frame = jetzt
        self._fps_fenster.append(jetzt)
        self._fps_fenster = [t for t in self._fps_fenster if jetzt - t <= 2.0]
        self.update()

    def _wartemeldung(self) -> str:
        """Text für „kein Bild" — in der Sprache des FDC (panel_lang)."""
        code = _sprache_client()
        if not self._letzter_frame:
            return f"{self.panel_id}\n{panel_lang.text('warte_erstes_bild', code)}"
        sekunden = time.monotonic() - self._letzter_frame
        if sekunden < 3.0:
            return ""
        if sekunden < 15.0:
            return (f"{self.panel_id}\n"
                    f"{panel_lang.text('kein_bild_seit', code, s=f'{sekunden:.0f}')}")
        return (f"{self.panel_id}\n"
                f"{panel_lang.text('kein_bild_seit', code, s=f'{sekunden:.0f}')}\n"
                f"{panel_lang.text('engine_frage', code)}")

    def _kein_bild_sekunden(self) -> float:
        """Sekunden ohne Bild — „nie eins bekommen" zählt ab Programmstart.

        Vorher stand hier ``0.0``, solange noch nie ein Frame ankam.  Damit
        griff der Bildschirmschoner genau dann nicht, wenn der Stream von
        Anfang an tot war (Engine aus, Modul fehlt) — also im einzigen Fall,
        für den er gedacht ist.
        """
        bezug = self._letzter_frame or self._gestartet
        return max(0.0, time.monotonic() - bezug)

    def _stream_aktiv(self):                     # noqa: D102 (Mixin-Haken)
        return bool(self._pixmap is not None and not self._pixmap.isNull()
                    and self._kein_bild_sekunden() < 5.0)

    def stream_aktiv(self) -> bool:
        """Kommt gerade Bild? (Haken für die Bildschirmschoner-Entscheidung)"""
        return bool(self._stream_aktiv())

    def keyPressEvent(self, ereignis) -> None:         # noqa: N802 (Qt-Name)
        """F9 blendet die Ausrichthilfen ein/aus.

        Der Client ist „armlos", aber beim Einrichten steht man davor — mit
        Tastatur ist das der schnellste Weg, ohne FDC-Umweg zu prüfen, ob der
        sichtbare Ausschnitt stimmt.
        """
        self._letzte_eingabe = time.monotonic()
        if ereignis.key() == Qt.Key_I and bool(ereignis.modifiers() & Qt.ControlModifier):
            # STRG+I schaltet das Support-Overlay um (ein/aus).
            info_overlay_toggle()
            self.update()
            return
        if ereignis.key() == Qt.Key_F9:
            hilfen_umschalten()
            return
        if ereignis.key() == Qt.Key_S:
            # Einrichtungsmodus von Hand: Taste S (Tastatur dran) — der AP geht
            # sofort auf, auch wenn ein WLAN-Profil eingerichtet ist.
            try:
                wlan_setup.setup_erzwingen()
            except Exception:                           # noqa: BLE001 - nie toeten
                pass
            self.update()
            return
        super().keyPressEvent(ereignis)

    def dimmen(self, maler: QPainter) -> None:
        """Bildschirmschoner: bei langer Bildlosigkeit alles abdimmen."""
        self.abdunkeln_wenn_noetig(maler, QRectF(self.rect()),
                                   self._kein_bild_sekunden())

    def zielrechteck(self) -> tuple[float, float, float, float]:
        """Wohin das Bild gezeichnet wird (x, y, w, h) im Fenster."""
        if self._pixmap is None or self._pixmap.isNull():
            return (0.0, 0.0, float(self.width()), float(self.height()))
        pw, ph = self._pixmap.width(), self._pixmap.height()
        if self.scale == "stretch":
            return (0.0, 0.0, float(self.width()), float(self.height()))
        if self.scale == "cover":
            faktor = max(self.width() / pw, self.height() / ph) * self.zoom
        else:                                    # contain
            faktor = min(self.width() / pw, self.height() / ph) * self.zoom
        w, h = pw * faktor, ph * faktor
        return ((self.width() - w) / 2.0, (self.height() - h) / 2.0, w, h)

    def paintEvent(self, _event) -> None:  # noqa: N802 (Qt-Namen)
        maler = QPainter(self)
        try:
            self._zeichnen(maler)
        finally:
            # Ohne finally bleibt der Painter nach einer Ausnahme offen: Qt
            # schreibt dann pro Frame "endPaint() called with active painter"
            # und die Fläche zeigt nichts mehr.
            maler.end()


    def _zeichnen(self, maler: QPainter) -> None:
        maler.fillRect(self.rect(), Qt.black)
        meldung = self._wartemeldung() if not self._testbetrieb else ""
        hinweis = setup_hinweis() if not self._testbetrieb else {}
        # Netz weg (aber kein Einrichtungs-AP): Meldung mit Grund auf den Schirm.
        netz = {} if (self._testbetrieb or hinweis) else netz_hinweis()
        # Kommt eine Meldung, wird das letzte Bild NICHT mehr gezeichnet: sonst
        # steht ein Standbild der Instrumente unter „SYSTEMS UNAVAIL" und das
        # Panel sieht halb funktionsfähig aus (real so gesehen, nachdem
        # GlassOut wegbricht).  Ein blankes Feld mit Meldung ist die Wahrheit.
        if (not meldung and not hinweis and not netz
                and self._pixmap is not None and not self._pixmap.isNull()):
            x, y, w, h = self.zielrechteck()
            # Überstand (cover/zoom) wird vom Fenster beschnitten - genau das
            # braucht man, wenn das Bild in einen MIP-Ausschnitt passen soll.
            # Gedreht wird nur das Bild, nie der Platz (Ausgleich für einen
            # hochkant verbauten Monitor).
            _bild_gedreht_zeichnen(maler, QRectF(x, y, w, h), self._pixmap,
                                   self.rotate, self.scale, self.zoom)
        if hinweis:
            # Kein Netz: der Client wartet auf die WLAN-Einrichtung über das
            # Handy — die Anleitung ist wichtiger als „SYSTEMS UNAVAIL".
            _gedreht_zeichnen(maler, QRectF(self.rect()), self.rotate,
                              lambda fl: setup_zeichnen(
                                  maler, fl,
                                  str(hinweis.get("ssid") or ""),
                                  str(hinweis.get("url") or ""),
                                  str(hinweis.get("fehler") or "")))
        elif netz:
            _gedreht_zeichnen(maler, QRectF(self.rect()), self.rotate,
                              lambda fl: netz_zeichnen(
                                  maler, fl,
                                  str(netz.get("meldung") or ""),
                                  str(netz.get("profil") or "")))
        elif meldung:
            # Erst prüfen, ob am Gerät selbst etwas kaputt ist (fehlendes Modul,
            # kein Schreibrecht, unplausible Uhr): dann zeigt der Bildschirm die
            # Diag-Tafel statt der knappen Meldung — ohne SSH ist das die
            # einzige Auskunft, die der Betreiber vor Ort bekommt.
            bericht = self.selbstauskunft()
            self._diag_sichtbar = bool(
                bericht is not None and (getattr(bericht, "fehler", False)
                                         or bool({c for c, _ in getattr(bericht, "codes", [])}
                                                 & {"kein_fdc", "beacon_alt"})))
            if bericht is not None and getattr(bericht, "fehler", False):
                _gedreht_zeichnen(maler, QRectF(self.rect()), self.rotate,
                                  lambda fl: diag_splash_zeichnen(
                                      maler, fl, bericht, _sprache_client()))
            else:
                code = _sprache_client()
                _gedreht_zeichnen(maler, QRectF(self.rect()), self.rotate,
                                  lambda fl: unavail_zeichnen(
                                      maler, fl, self.panel_id,
                                      self._kein_bild_sekunden(),
                                      detail=panel_lang.text(
                                          "keine_daten", code,
                                          panel=self.panel_id),
                                      titel=panel_lang.text("unavail", code)))
                if self.schoner_erlaubt():
                    self.dimmen(maler)
        elif self.diag and self.monitor is not None:
            diag_zeichnen(maler, QRectF(self.rect()), self.monitor.werte(),
                          fps=len(self._fps_fenster) / 2.0)
        if not meldung and not hinweis:
            # Bild läuft, aber am Gerät klemmt etwas (Uhr, Rechte, Module):
            # schmales Band, damit man es sieht ohne das Panel zu verdecken.
            bericht = self.selbstauskunft()
            if bericht is not None:
                code = _sprache_client()
                texte = problem_texte(bericht, code)
                # Fehlender Schirm zuerst: das erklärt, warum zwei Panels
                # übereinander liegen — dringlicher als eine schiefe Uhr.
                fehlt = schirm_warnung(len(QApplication.screens()),
                                        [self.panel_id])
                if fehlt:
                    texte.insert(0, fehlt)
                if texte:
                    warnband_zeichnen(maler, QRectF(self.rect()),
                                      panel_lang.text("diag_warnband", code,
                                                      text=texte[0]))
        if self.hilfen:
            # Ausrichthilfen GANZ oben: sie sollen die Kante zeigen, nicht hinter
            # einer Meldung verschwinden. Beim Einmessen stört die Meldung nicht.
            # Auf das BILD-Rechteck, nicht auf den Monitor (Befund 21.12.):
            # verkleinert man das Panel (contain/cover/zoom) oder steht ein
            # schiefer Monitor an, müssen Rahmen, Ecken und Raster mitwandern.
            # Die Schirmkante bekommt einen eigenen, dünnen Rahmen in Blau.
            x, y, w, h = self.zielrechteck()
            _gedreht_zeichnen(maler, QRectF(x, y, w, h), self.rotate,
                              lambda fl: ausricht_zeichnen(maler, fl, self.panel_id))
            kante_zeichnen(maler, QRectF(self.rect()))
        if not self._testbetrieb and not hinweis:
            # Update-Hinweis klein in die Ecke: es soll nicht wie eine Störung
            # des Panels aussehen, aber ohne Hinweis merkt niemand davon.
            from PySide6.QtGui import QColor as _QColor
            ota = ota_stand()
            os_zustand = os_stand()
            text = status_popup(ota, os_zustand)
            if text:
                # Grün = erledigt, Gelb = Handlung offen (Neustart/läuft), Rot = Fehler
                if "fehlgeschlagen" in text:
                    punkt = _QColor(255, 90, 90)
                elif "Neustart" in text:
                    punkt = _QColor(255, 193, 7)
                elif "fertig" in text or "installiert" in text:
                    punkt = _QColor(61, 220, 132)
                else:
                    punkt = _QColor(255, 193, 7)
                ota_popup(maler, QRectF(self.rect()), text, punkt)
        if self.debug:
            from PySide6.QtGui import QColor, QFont
            fps = len(self._fps_fenster) / 2.0
            kb = self._kb_summe / self._bisher if self._bisher else 0.0
            text = (f"{self.panel_id}   {fps:.1f} fps   {kb:.1f} KB/Bild   "
                    f"{self._bisher} Frames")
            schrift = QFont("DejaVu Sans", 16, QFont.Bold)
            maler.setFont(schrift)
            masse = maler.fontMetrics().boundingRect(text)
            kasten = masse.adjusted(-8, -6, 8, 6).translated(10, 8)
            # Dunkler Kasten dahinter: ohne den ist die Schrift über den
            # Farbbalken nicht lesbar (rot auf Weiß war der erste Versuch).
            maler.setPen(Qt.NoPen)
            maler.setBrush(QColor(0, 0, 0, 200))
            maler.drawRect(kasten)
            maler.setBrush(Qt.NoBrush)
            maler.setPen(QColor(255, 60, 60))
            maler.drawText(10, 8 + masse.height() - 2, text)
        # Support-Overlay (STRG+I / Auftrag vom FDC) ganz oben — die
        # Instrumente laufen darunter weiter.
        info_zeichnen(maler, self)


class CanvasFenster(DiagFensterMixin, QWidget):
    """Mehrere Panels auf *einer* gedrehten Fläche.

    Gedacht für den ECAM-Monitor, der physisch 45° schief im Panel sitzt: die
    Fläche trägt Upper- und Lower-ECAM in eigenen Rechtecken (oben/unten) und
    wird als Ganzes gedreht und in das Fenster eingepasst.  Nur so stimmen
    „oben" und „unten" wieder, wenn der Monitor schief hängt.

    Die Drehung wirkt auf die Fläche, nicht auf den Bildschirm: der Diag-Kasten
    wird danach im Bildschirmraum gezeichnet und bleibt gerade lesbar.
    """

    #: (panel_id, jpeg, breite, hoehe) vom Netz-Thread in den GUI-Thread
    frame_da = Signal(str, bytes, int, int)

    def __init__(self, rect: tuple[int, int, int, int], canvas_w: int, canvas_h: int,
                 rotate: float = 0.0, vollbild: bool = True, debug: bool = False,
                 monitor: Optional["DiagMonitor"] = None,
                 hilfen: bool = False, mitdrehen: bool = False) -> None:
        super().__init__()
        self.canvas_w = max(1, int(canvas_w))
        self.canvas_h = max(1, int(canvas_h))
        self.rotate = float(rotate or 0.0)
        #: Ausrichthilfen (Rahmen/Ecken/Raster) — vom FDC geschaltet, lokal per F9
        self.hilfen = bool(hilfen)
        self._diag_sichtbar = False
        info_takt(self)
        PANEL_FENSTER.add(self)
        #: Leinwand als Ganzes mitdrehen (statt nur das Bild in jedem Panel).
        #: Damit lassen sich die Panel-Rechtecke im gedrehten Raster einstellen.
        self.mitdrehen = bool(mitdrehen)
        self.zoom = 1.0
        self.debug = debug
        self.monitor = monitor
        self.teile: dict[str, dict] = {}
        self._testbetrieb = False
        self._diag_grundwerte()
        self.setWindowTitle("FDC – Canvas")
        self.setStyleSheet("background: black;")
        if vollbild:
            self.setWindowFlags(Qt.FramelessWindowHint | Qt.Window)
        self.setGeometry(*rect)
        self._wache = QTimer(self)
        self._wache.timeout.connect(self.update)
        self._wache.start(1000)
        self.frame_da.connect(self._frame_anzeigen, Qt.QueuedConnection)

    # -- Aufbau ------------------------------------------------------------
    def teil_anlegen(self, panel_id: str, rect: tuple[int, int, int, int],
                     scale: str = "contain", diag: bool = False,
                     zoom: float = 1.0, rotate: Optional[float] = None) -> None:
        self.teile[str(panel_id)] = {
            "rect": (int(rect[0]), int(rect[1]), int(rect[2]), int(rect[3])),
            "scale": scale or "contain",
            "zoom": max(0.1, min(4.0, float(zoom or 1.0))),
            # Drehung gilt dem BILD in diesem Rechteck, nicht dem Platz.  Dreht
            # die Leinwand selbst mit, ist die Bilddrehung 0 (sonst zweimal).
            "rotate": float(0.0 if (rotate is None and self.mitdrehen)
                            else (self.rotate if rotate is None else rotate)),
            "pixmap": None, "letzter": 0.0, "bisher": 0,
            "kb": 0.0, "fenster": [], "diag": bool(diag),
        }

    # -- Fenster -----------------------------------------------------------
    def showEvent(self, ereignis) -> None:             # noqa: N802 (Qt-Name)
        """Beim Erscheinen die Tastatur holen (kein Window-Manager am Client)."""
        super().showEvent(ereignis)
        tastatur_holen(self)
        tastatur_wachen(self)

    # -- Netz --------------------------------------------------------------
    def frame_uebernehmen(self, panel_id: str, jpeg: bytes,
                          breite: int, hoehe: int) -> None:
        self.frame_da.emit(str(panel_id), bytes(jpeg), int(breite), int(hoehe))

    def _frame_anzeigen(self, panel_id: str, jpeg: bytes,
                        breite: int, hoehe: int) -> None:
        teil = self.teile.get(panel_id)
        if teil is None:
            return
        bild = QImage.fromData(jpeg, "JPEG")
        if bild.isNull():
            return
        bild_merken(panel_id)
        teil["pixmap"] = QPixmap.fromImage(bild)
        teil["bisher"] += 1
        teil["kb"] = teil["kb"] + len(jpeg) / 1024.0
        jetzt = time.monotonic()
        teil["letzter"] = jetzt
        teil["fenster"].append(jetzt)
        teil["fenster"] = [t for t in teil["fenster"] if jetzt - t <= 2.0]
        self.update()

    def bildrate(self, panel_id: str) -> float:
        teil = self.teile.get(panel_id)
        return len(teil["fenster"]) / 2.0 if teil else 0.0

    def stream_aktiv(self) -> bool:
        """Liefert mindestens ein Teil gerade Bild?"""
        return any(self.keine_bild_sekunden(p) < 5.0 for p in self.teile)

    def keyPressEvent(self, ereignis) -> None:         # noqa: N802 (Qt-Name)
        """F9 blendet die Ausrichthilfen ein/aus (siehe PanelFenster)."""
        self._letzte_eingabe = time.monotonic()
        if ereignis.key() == Qt.Key_I and bool(ereignis.modifiers() & Qt.ControlModifier):
            # STRG+I schaltet das Support-Overlay um (ein/aus).
            info_overlay_toggle()
            self.update()
            return
        if ereignis.key() == Qt.Key_F9:
            hilfen_umschalten()
            return
        if ereignis.key() == Qt.Key_S:
            try:
                wlan_setup.setup_erzwingen()
            except Exception:                           # noqa: BLE001
                pass
            self.update()
            return
        super().keyPressEvent(ereignis)

    def keine_bild_sekunden(self, panel_id: str) -> float:
        """Sekunden ohne Bild für ein Teil — ohne je empfangenes Bild ab Start."""
        teil = self.teile.get(panel_id)
        if not teil:
            return 0.0
        bezug = teil["letzter"] or self._gestartet
        return max(0.0, time.monotonic() - bezug)

    def _stream_aktiv(self):                     # noqa: D102 (Mixin-Haken)
        if not self.teile:
            return None
        return any(self.keine_bild_sekunden(p) < 5.0 for p in self.teile)

    def laengste_stille(self) -> float:
        """Wie lange liefert keins der Teile mehr Bild?"""
        if not self.teile:
            return max(0.0, time.monotonic() - self._gestartet)
        return max(self.keine_bild_sekunden(p) for p in self.teile)

    # -- Zeichnen ----------------------------------------------------------
    def _transform(self, maler: QPainter) -> float:
        """Leinwand einpassen — **ohne** Drehung.

        ``rotate`` dreht nur noch das Bild in jedem Teil (Ausgleich für einen
        schief verbauten Monitor).  Vorher wurde die ganze Fläche gedreht: dann
        wanderten die Panels auf dem Schirm an andere Plätze, und genau das war
        falsch (Feldbefund 17.11.).
        """
        winkel = self.rotate if self.mitdrehen else 0.0
        # Einpassen über die Bounding-Box: nur so passt eine gedrehte Leinwand
        # vollständig ins Fenster (bei 90° sind Breite und Höhe vertauscht).
        rad = math.radians(winkel)
        cos, sin = abs(math.cos(rad)), abs(math.sin(rad))
        bb_w = self.canvas_w * cos + self.canvas_h * sin
        bb_h = self.canvas_w * sin + self.canvas_h * cos
        faktor = min(self.width() / max(1.0, bb_w),
                     self.height() / max(1.0, bb_h)) * self.zoom
        maler.translate(self.width() / 2.0, self.height() / 2.0)
        maler.rotate(winkel)
        maler.scale(faktor, faktor)
        maler.translate(-self.canvas_w / 2.0, -self.canvas_h / 2.0)
        return faktor

    @staticmethod
    def _teil_flaeche(teil: dict) -> QRectF:
        x, y, w, h = teil["rect"]
        pix = teil["pixmap"]
        if pix is None or pix.isNull() or teil["scale"] == "stretch":
            return QRectF(x, y, w, h)
        pw, ph = pix.width(), pix.height()
        if teil["scale"] == "cover":
            faktor = max(w / pw, h / ph) * teil["zoom"]
        else:
            faktor = min(w / pw, h / ph) * teil["zoom"]
        bw, bh = pw * faktor, ph * faktor
        return QRectF(x + (w - bw) / 2.0, y + (h - bh) / 2.0, bw, bh)

    def paintEvent(self, _event) -> None:  # noqa: N802 (Qt-Namen)
        maler = QPainter(self)
        try:
            self._zeichnen(maler)
        finally:
            maler.end()

    def _zeichnen(self, maler: QPainter) -> None:
        from PySide6.QtGui import QColor
        maler.fillRect(self.rect(), Qt.black)
        maler.setRenderHint(QPainter.SmoothPixmapTransform, True)
        maler.setRenderHint(QPainter.Antialiasing, True)
        maler.save()
        self._transform(maler)
        # Einmal je Bild lesen, nicht je Panel — und wie im Einzel-Panel-Pfad:
        # liegt ein Einrichtungs-Hinweis an, wird der letzte Frame NICHT mehr
        # gezeichnet. Sonst stehen die Instrumente als Standbild unter dem
        # Hinweis und das Panel sieht halb funktionsfähig aus (real passiert:
        # „kein Splash, aber die Panels sind da").
        hinweis = {} if self._testbetrieb else setup_hinweis()
        netz = {} if (self._testbetrieb or hinweis) else netz_hinweis()
        for panel_id, teil in self.teile.items():
            ziel = self._teil_flaeche(teil)
            if (not hinweis and not netz and teil["pixmap"] is not None
                    and not teil["pixmap"].isNull()):
                _bild_gedreht_zeichnen(maler, QRectF(*teil["rect"]), teil["pixmap"],
                                       teil.get("rotate", self.rotate),
                                       teil["scale"], teil["zoom"])
            elif not self._testbetrieb:
                # Meldungen drehen wie das Bild des Teils mit (bei mitdrehender
                # Leinwand ist teil["rotate"] 0 — die Leinwand hat schon gedreht).
                teil_grad = teil.get("rotate", self.rotate)
                if hinweis:
                    _gedreht_zeichnen(
                        maler, QRectF(*teil["rect"]), teil_grad,
                        lambda fl: setup_zeichnen(
                            maler, fl,
                            str(hinweis.get("ssid") or ""),
                            str(hinweis.get("url") or ""),
                            str(hinweis.get("fehler") or "")))
                elif netz:
                    _gedreht_zeichnen(
                        maler, QRectF(*teil["rect"]), teil_grad,
                        lambda fl: netz_zeichnen(
                            maler, fl,
                            str(netz.get("meldung") or ""),
                            str(netz.get("profil") or "")))
                else:
                    bericht = self.selbstauskunft()
                    codes = {c for c, _ in getattr(bericht, "codes", [])} if bericht is not None else set()
                    # Kein Bild UND kein FDC-Beacon -> DIAG-Splash mit der
                    # Beacon-Meldung.  Kein Bild, aber Beacon da (oder Stream
                    # laeuft) -> wie gewohnt SYSTEMS UNAVAIL (Vorgabe 24.12.).
                    kein_beacon = bool(codes & {"kein_fdc", "beacon_alt"})
                    self._diag_sichtbar = bool(
                        bericht is not None and (getattr(bericht, "fehler", False) or kein_beacon))
                    if bericht is not None and (getattr(bericht, "fehler", False) or kein_beacon):
                        _gedreht_zeichnen(
                            maler, QRectF(*teil["rect"]), teil_grad,
                            lambda fl: diag_splash_zeichnen(
                                maler, fl, bericht, _sprache_client()))
                    else:
                        _gedreht_zeichnen(
                            maler, QRectF(*teil["rect"]), teil_grad,
                            lambda fl: unavail_zeichnen(
                                maler, fl, panel_id,
                                self.keine_bild_sekunden(panel_id)))
            # Fuge zwischen den Teilen sichtbar machen
            maler.setPen(QPen(QColor(28, 38, 48), 3))
            maler.setBrush(Qt.NoBrush)
            maler.drawRect(QRectF(*teil["rect"]))
            if self.hilfen:
                # Ausrichthilfen IMMER je Teil, auch ohne Bild (Befund 21.12.):
                # vorher hingen sie am Bild-Zweig — stand ein Panel auf
                # „SYSTEMS UNAVAIL" (kein Stream), war es genau das Panel, das
                # man einmessen wollte, ohne Rahmen, Ecken und Raster.  Jetzt im
                # Leinwand-Raum auf dem Rechteck des Teils, mit Raster.
                ausricht_zeichnen(maler, QRectF(*teil["rect"]), str(panel_id),
                                  raster=True, mitte=True)
        maler.restore()
        info_zeichnen(maler, self)
        if not self._testbetrieb:
            for panel_id, teil in self.teile.items():
                if teil["diag"] and self.monitor is not None:
                    diag_zeichnen(maler, QRectF(self.rect()), self.monitor.werte(),
                                  fps=self.bildrate(panel_id))
                    break
            ota = ota_stand()
            os_zustand = os_stand()
            text = status_popup(ota, os_zustand)
            if text:
                if "fehlgeschlagen" in text:
                    punkt = QColor(255, 90, 90)
                elif "Neustart" in text:
                    punkt = QColor(255, 193, 7)
                elif "fertig" in text or "installiert" in text:
                    punkt = QColor(61, 220, 132)
                else:
                    punkt = QColor(255, 193, 7)
                ota_popup(maler, QRectF(self.rect()), text, punkt)
        # Geräteproblem oder fehlender Schirm: schmales Band, Bild bleibt
        bericht = self.selbstauskunft()
        texte = problem_texte(bericht, _sprache_client()) if bericht else []
        fehlt = schirm_warnung(len(QApplication.screens()), list(self.teile))
        if fehlt:
            texte.insert(0, fehlt)
        if texte:
            warnband_zeichnen(maler, QRectF(self.rect()), texte[0])
        if self.hilfen:
            # Schirmkante: der Rahmen im Panel verdeckt sie, deshalb zuletzt und
            # im Bildschirmraum (der Bild-Hinweis oben sitzt wie die übrigen
            # Popups außerhalb der Leinwand-Transformation).  Hier NUR die Kante
            # — die Ausrichthilfen je Panel stehen oben im Leinwand-Raum, sonst
            # zeigt der große Rahmen wieder den Monitor statt des Panels.
            kante_zeichnen(maler, QRectF(self.rect()))
        # Bildschirmschoner nur bei echtem Ausfall (kein Stream **und** kein FDC).
        # Vorher dimmte die Leinwand, sobald EIN Teil nichts lieferte — bei
        # teilweise belegten Layouts also mitten im Flug.
        if self.schoner_erlaubt():
            self.abdunkeln_wenn_noetig(maler, QRectF(self.rect()),
                                       self.laengste_stille())


class _Steuerung(QObject):
    """Verdrahtet je Panel eine Quelle mit ihrem Fenster."""

    def __init__(self) -> None:
        super().__init__()
        self.quellen: list[GlassOutSource] = []
        self.timer: list = []   # Testbild-Timer am Leben halten

    def anbauen(self, cfg: StreamConfig, fenster: PanelFenster) -> GlassOutSource:
        quelle = GlassOutSource(cfg.panel_id, cfg.engine_host, cfg.engine_port,
                                name=f"VIEW-{cfg.panel_id}",
                                crop=cfg.crop, target_fps=cfg.engine_fps,
                                log=lambda t: print(t, flush=True))
        quelle.start(lambda frame: fenster.frame_uebernehmen(frame.jpeg,
                                                             frame.width,
                                                             frame.height))
        self.quellen.append(quelle)
        return quelle

    def anbauen_canvas(self, cfg: StreamConfig, canvas: "CanvasFenster") -> GlassOutSource:
        """Wie ``anbauen``, aber mehrere Panels teilen sich eine Fläche."""
        quelle = GlassOutSource(cfg.panel_id, cfg.engine_host, cfg.engine_port,
                                name=f"VIEW-{cfg.panel_id}",
                                crop=cfg.crop, target_fps=cfg.engine_fps,
                                log=lambda t: print(t, flush=True))
        quelle.start(lambda frame: canvas.frame_uebernehmen(cfg.panel_id, frame.jpeg,
                                                            frame.width, frame.height))
        self.quellen.append(quelle)
        return quelle

    def testbild_anbauen(self, fenster: PanelFenster, fps: int = 15) -> QTimer:
        """Erzeugt Testbilder im Fenster — ohne Engine, ohne Netz."""
        from PySide6.QtGui import QColor, QFont, QPainter

        zaehler = {"n": 0}

        def tick() -> None:
            seite = 480
            bild = QImage(seite, seite, QImage.Format_RGB32)
            bild.fill(QColor(10, 18, 12))
            maler = QPainter(bild)
            maler.setRenderHint(QPainter.Antialiasing, True)
            # Farbbalken oben: prüft, ob Farben stimmen (der alte Fehlerbild-Test)
            farben = [(255, 255, 255), (255, 0, 255), (255, 255, 0), (255, 0, 0),
                      (0, 255, 255), (0, 0, 255), (0, 255, 0)]
            breite = seite // len(farben)
            for i, (r, g, b) in enumerate(farben):
                maler.fillRect(i * breite, 0, breite, 60, QColor(r, g, b))
            # Kreis + Zeiger: prüft Skalierung und Seitenverhältnis.
            # Der Zeiger MUSS aus der Kreismitte kommen — vorher lag der
            # Ursprung 45 px zu tief, das sah nach einem Anzeigefehler aus,
            # war aber ein Rechenfehler im Testbild.
            import math
            maler.setPen(QColor(0, 220, 255))
            cx = cy = seite // 2
            radius = (seite // 2) - 70          # lässt die Farbbalken oben frei
            maler.drawEllipse(cx - radius, cy - radius, 2 * radius, 2 * radius)
            winkel = (zaehler["n"] * 6) % 360
            maler.drawLine(cx, cy, int(cx + radius * math.sin(math.radians(winkel))),
                           int(cy - radius * math.cos(math.radians(winkel))))
            # Mitte markieren: dann sieht man sofort, ob eine Skalierung zieht
            maler.setPen(QColor(255, 255, 255))
            maler.drawLine(cx - 12, cy, cx + 12, cy)
            maler.drawLine(cx, cy - 12, cx, cy + 12)
            maler.setPen(QColor(255, 220, 0))
            maler.setFont(QFont("DejaVu Sans", 16, QFont.Bold))
            maler.drawText(20, seite - 40, f"TESTBILD {zaehler['n']:04d}")
            maler.drawText(20, seite - 14, f"{fps} fps  {seite}x{seite}")

            # Ausrichthilfen: dieselbe Geometrie wie das Overlay auf den echten
            # Panels — sonst misst man im Testbild anders ein als am Flugzeug.
            ausricht_zeichnen(maler, QRectF(0, 0, seite, seite), "TESTBILD",
                              raster=False)
            maler.end()
            puffer = QBuffer()
            puffer.open(QBuffer.WriteOnly)
            bild.save(puffer, "JPG", 85)
            zaehler["n"] += 1
            fenster.frame_uebernehmen(bytes(puffer.data()), seite, seite)

        timer = QTimer()
        timer.timeout.connect(tick)
        timer.start(max(50, int(1000 / max(1, fps))))
        tick()
        return timer

    def stop(self) -> None:
        for quelle in self.quellen:
            try:
                quelle.stop()
            except Exception:
                pass
        self.quellen.clear()


# ---------------------------------------------------------------------------
# Konfiguration
# ---------------------------------------------------------------------------
@dataclass
class PanelAuftrag:
    panel: str
    rect: tuple[int, int, int, int] = (0, 0, 0, 0)
    screen: int = 0
    crop: Optional[tuple[int, int, int, int]] = None
    fps: int = 15
    engine_fps: int = 15
    strecken: bool = False
    #: Ausrichthilfen über das Bild legen (Rahmen, Ecken, Raster, Fadenkreuz) —
    #: zum Einmessen des sichtbaren Ausschnitts. Am Gerät auch per F9 schaltbar.
    hilfen: bool = False
    #: Kein Netz: der Viewer erzeugt selbst Testbilder.  Damit lassen sich X, Qt,
    #: Skalierung, Cursor und Blanking prüfen, wenn Sim oder Engine nicht laufen —
    #: auch für Kunden die erste Funktionskontrolle.
    test: bool = False
    #: Platzierung: full | left | right | top | bottom (rect gewinnt, wenn gesetzt)
    position: str = "full"
    #: Anteil der Bildschirmbreite/-höhe, den dieses Panel bekommt (0.1 … 1.0)
    size: float = 1.0
    #: Bildfüllung: contain (ganz sichtbar) | stretch (verzerrt) | cover (füllen, beschneiden)
    scale: str = "contain"
    #: Feinjustage der Skalierung, z. B. 1.05 um 5 % in den Ausschnitt zu zoomen
    zoom: float = 1.0
    #: Zielgröße in Pixeln; 0 = aus position/size ableiten
    width: int = 0
    height: int = 0
    #: Verschiebung in Pixeln nach dem Platzieren (Feinjustage am Ausschnitt)
    offset_x: int = 0
    offset_y: int = 0
    #: Diag-Overlay auf diesem Panel (GlassOut/Sim/FDC/Bildrate/CPU)
    diag: bool = False
    #: Ausgleichsdrehung des **Bildes** in Grad (Monitor schief verbaut):
    #: gedreht wird das Bild im Rechteck, nicht die Anordnung auf dem Schirm.
    rotate: float = 0.0
    #: Dieses Panel liegt auf der gedrehten Leinwand statt in einem eigenen Fenster
    auf_leinwand: bool = False


def rect_berechnen(auftrag: "PanelAuftrag",
                   schirm: tuple[int, int, int, int]) -> tuple[int, int, int, int]:
    """Rechteck im Bildschirm aus Position + Anteil ableiten.

    ``schirm`` ist (x, y, w, h) des Zielbildschirms — bei mehreren Monitoren
    versetzt, deshalb werden die Offsets mitgenommen.  Eine ausdrückliche
    ``rect``-Angabe schlägt Position und Anteil (volle Kontrolle).
    """
    sx, sy, sw, sh = (int(v) for v in schirm)
    if auftrag.rect and auftrag.rect[2] > 0 and auftrag.rect[3] > 0:
        return (int(auftrag.rect[0]), int(auftrag.rect[1]),
                int(auftrag.rect[2]), int(auftrag.rect[3]))
    anteil = max(0.05, min(1.0, float(auftrag.size or 1.0)))
    pos = str(auftrag.position or "full").strip().lower()
    if pos == "left":
        x, y, breite, hoehe = sx, sy, int(sw * anteil), sh
    elif pos == "right":
        breite = int(sw * anteil)
        x, y, hoehe = sx + sw - breite, sy, sh
    elif pos == "top":
        x, y, breite, hoehe = sx, sy, sw, int(sh * anteil)
    elif pos == "bottom":
        hoehe = int(sh * anteil)
        x, y, breite = sx, sy + sh - hoehe, sw
    else:
        x, y, breite, hoehe = sx, sy, sw, sh
    # Pixelmaße schlagen den Anteil: der Anwender will „960x1080", nicht „null Komma fünf"
    if auftrag.width > 0:
        breite = int(auftrag.width)
    if auftrag.height > 0:
        hoehe = int(auftrag.height)
    # Offset zuletzt: verschiebt das fertige Rechteck (Feinjustage am Ausschnitt)
    return (x + int(auftrag.offset_x), y + int(auftrag.offset_y), breite, hoehe)


@dataclass
class Layout:
    engine_host: str = "127.0.0.1"
    engine_port: int = 8787
    vollbild: bool = True
    debug: bool = False
    panels: list[PanelAuftrag] = field(default_factory=list)
    #: "windows" = je Panel ein Fenster; "canvas" = eine gedrehte Fläche
    mode: str = "windows"
    canvas_w: int = 0
    canvas_h: int = 0
    #: Drehung der Fläche in Grad (Monitor schief im Panel -> 45)
    rotate: float = 0.0
    #: Bildschirm für die Fläche (-1 = derselbe wie das erste Panel)
    canvas_screen: int = -1
    #: Mehrere Leinwände — **eine je Schirm**: [{"screen", "width", "height",
    #: "rotate"}].  Der alte Einzel-Fall (``canvas`` + ``canvas_screen``) bleibt
    #: gültig und wird wie eine Leinwand behandelt.
    leinwaende: list = field(default_factory=list)

    def rotation_fuer(self, screen: int) -> float:
        """Ausgleichsdrehung des Bildes für einen Schirm.

        Quelle ist die Leinwand dieses Schirms (``leinwaende``), sonst die alte
        Einzel-Angabe ``canvas`` — und nur, wenn sie zu diesem Schirm gehört.

        Dreht die Leinwand selbst mit (``mitdrehen``), bleibt hier 0: sonst
        würde zweimal gedreht (Leinwand **und** Bild) und das Panel stünde
        kopfüber.
        """
        for eintrag in self.leinwaende or []:
            if int(eintrag.get("screen") or 0) == int(screen):
                if eintrag.get("mitdrehen"):
                    return 0.0
                return float(eintrag.get("rotate") or 0.0)
        if int(self.canvas_screen) in (int(screen), -1):
            return float(self.rotate or 0.0)
        return 0.0


def _rect(text: str) -> tuple[int, int, int, int]:
    teile = [int(t) for t in str(text).replace(" ", "").split(",")]
    if len(teile) != 4:
        raise argparse.ArgumentTypeError("Rechteck braucht x,y,w,h")
    return (teile[0], teile[1], teile[2], teile[3])


def _crop(text: str) -> tuple[int, int, int, int]:
    return _rect(text)


def _engine(text: str) -> tuple[str, int]:
    host, _, port = str(text).partition(":")
    return (host or "127.0.0.1", int(port or 8787))


def layout_aus_datei(pfad: str) -> Layout:
    with open(pfad, encoding="utf-8") as datei:
        roh = json.load(datei)
    return layout_aus_daten(roh)


def layout_aus_daten(roh: dict) -> Layout:
    """Layout aus einem schon gelesenen JSON-Dikte bauen (auch fuer /live)."""
    host, port = _engine(str(roh.get("engine") or "127.0.0.1:8787"))
    flaeche = roh.get("canvas") or {}
    leinwaende: list = []
    for eintrag in (roh.get("leinwaende") or []):
        if not isinstance(eintrag, dict):
            continue
        try:
            rahmen = {"screen": int(eintrag.get("screen") or 0),
                      "width": int(eintrag.get("width") or 0),
                      "height": int(eintrag.get("height") or 0),
                      "rotate": float(eintrag.get("rotate") or 0.0),
                      "mitdrehen": bool(eintrag.get("mitdrehen", False))}
        except (TypeError, ValueError):
            continue
        if rahmen["width"] > 0 and rahmen["height"] > 0:
            leinwaende.append(rahmen)
    layout = Layout(engine_host=host, engine_port=port,
                    vollbild=bool(roh.get("vollbild", True)),
                    debug=bool(roh.get("debug", False)),
                    mode=str(roh.get("mode") or ("canvas" if flaeche else "windows")).lower(),
                    canvas_w=int(flaeche.get("width") or 0),
                    canvas_h=int(flaeche.get("height") or 0),
                    rotate=float(flaeche.get("rotate") or 0.0),
                    canvas_screen=int(flaeche.get("screen", -1)),
                    leinwaende=leinwaende)
    for eintrag in roh.get("panels") or []:
        layout.panels.append(PanelAuftrag(
            panel=str(eintrag["panel"]),
            rect=tuple(int(v) for v in (eintrag.get("rect") or [0, 0, 0, 0]))[:4],  # type: ignore[arg-type]
            screen=int(eintrag.get("screen") or 0),
            crop=(tuple(int(v) for v in eintrag["crop"])[:4]
                  if eintrag.get("crop") else None),
            fps=int(eintrag.get("fps") or 15),
            engine_fps=int(eintrag.get("engine_fps") or eintrag.get("fps") or 15),
            strecken=bool(eintrag.get("strecken", False)),
            hilfen=bool(eintrag.get("hilfen", False)),
            test=bool(eintrag.get("test", False)),
            position=str(eintrag.get("position") or "full"),
            rotate=float(eintrag.get("rotate") if eintrag.get("rotate") is not None
                         else 0.0),
            width=int(eintrag.get("width") or 0),
            height=int(eintrag.get("height") or 0),
            offset_x=int(eintrag.get("offset_x") or eintrag.get("x") or 0),
            offset_y=int(eintrag.get("offset_y") or eintrag.get("y") or 0),
            diag=bool(eintrag.get("diag", False)),
            auf_leinwand=bool(eintrag.get("canvas", False)),
            size=float(eintrag.get("size") or 1.0),
            scale=str(eintrag.get("scale")
                      or ("stretch" if eintrag.get("strecken") else "contain")),
            zoom=float(eintrag.get("zoom") or 1.0),
        ))
    # Alte Layouts (eine ``canvas``-Fläche, Panels ohne ``screen``): dort gehören
    # alle Teile zum Schirm dieser Leinwand — sonst landet nichts auf ihr.
    if not leinwaende and roh.get("canvas"):
        standard = max(0, int(flaeche.get("screen", -1)))
        for auftrag in layout.panels:
            if not auftrag.screen:
                auftrag.screen = standard
    # Bild-Drehung: ohne eigene Angabe am Panel gilt die Drehung der Leinwand
    # seines Schirms (Ausgleich für den schief verbauten Monitor).
    for auftrag in layout.panels:
        if not auftrag.rotate:
            auftrag.rotate = layout.rotation_fuer(auftrag.screen)
    return layout


def layout_aus_argumenten(argv: list[str]) -> Layout:
    p = argparse.ArgumentParser(description="GlassOut-Panels im Vollbild anzeigen")
    p.add_argument("--engine", type=_engine, default=("127.0.0.1", 8787),
                   metavar="HOST[:PORT]", help="Adresse der GlassOut-Engine")
    p.add_argument("--layout", help="JSON-Layoutdatei (statt --panel/--rect)")
    p.add_argument("--hilfen", action="store_true",
                   help="Ausrichthilfen einblenden (Rahmen, Ecken, Raster, Fadenkreuz) "
                        "— am Gerät auch per F9")
    p.add_argument("--panel", action="append", default=[],
                   help="Panel-ID, mehrfach für mehrere Panels")
    p.add_argument("--rect", type=_rect, action="append", default=[],
                   help="x,y,w,h je Panel (Reihenfolge wie --panel)")
    p.add_argument("--screen", type=int, action="append", default=[],
                   help="Bildschirmnummer je Panel (Default 0)")
    p.add_argument("--crop", type=_crop, action="append", default=[],
                   help="Ausschnitt in Quellpixeln je Panel: x,y,w,h")
    p.add_argument("--fps", type=int, default=15, help="Anzeige Rate (Engine: 10-120)")
    p.add_argument("--strecken", action="store_true", help="Seitenverhältnis ignorieren")
    p.add_argument("--fenster", action="store_true", help="nicht Vollbild (Debug am Desktop)")
    p.add_argument("--debug", action="store_true", help="fps/KB-Overlay einblenden")
    p.add_argument("--test", action="store_true",
                   help="Testbilder statt Netzwerk (X/Qt/Skalierung prüfen)")
    p.add_argument("--position", action="append", default=[],
                   choices=["full", "left", "right", "top", "bottom"],
                   help="Platzierung je Panel (left/right/top/bottom/full)")
    p.add_argument("--size", action="append", type=float, default=[],
                   help="Anteil des Bildschirms je Panel (0.1 … 1.0)")
    p.add_argument("--scale", action="append", default=[],
                   choices=["contain", "stretch", "cover"],
                   help="Bildfüllung: contain (ganz) / stretch (verzerrt) / cover (beschneiden)")
    p.add_argument("--zoom", action="append", type=float, default=[],
                   help="Feinjustage der Skalierung, z. B. 1.05")
    p.add_argument("--width", action="append", type=int, default=[],
                   help="Zielbreite in Pixeln")
    p.add_argument("--height", action="append", type=int, default=[],
                   help="Zielhöhe in Pixeln")
    p.add_argument("--offset-x", action="append", type=int, default=[],
                   help="Verschiebung in x (Pixel)")
    p.add_argument("--offset-y", action="append", type=int, default=[],
                   help="Verschiebung in y (Pixel)")
    args = p.parse_args(argv)

    if args.layout:
        layout = layout_aus_datei(args.layout)
        if getattr(args, "hilfen", False):
            for auftrag in layout.panels:
                auftrag.hilfen = True
        return layout

    host, port = args.engine
    layout = Layout(engine_host=host, engine_port=port,
                    vollbild=not args.fenster, debug=args.debug)
    if not args.panel:
        p.error("mindestens ein --panel oder --layout nötig")
    for i, panel in enumerate(args.panel):
        layout.panels.append(PanelAuftrag(
            panel=panel,
            rect=args.rect[i] if i < len(args.rect) else (0, 0, 0, 0),
            screen=args.screen[i] if i < len(args.screen) else 0,
            crop=args.crop[i] if i < len(args.crop) else None,
            fps=args.fps, engine_fps=args.fps, strecken=args.strecken,
            test=args.test,
            position=args.position[i] if i < len(args.position) else "full",
            size=args.size[i] if i < len(args.size) else 1.0,
            scale=args.scale[i] if i < len(args.scale)
                  else ("stretch" if args.strecken else "contain"),
            zoom=args.zoom[i] if i < len(args.zoom) else 1.0,
            width=args.width[i] if i < len(args.width) else 0,
            height=args.height[i] if i < len(args.height) else 0,
            offset_x=args.offset_x[i] if i < len(args.offset_x) else 0,
            offset_y=args.offset_y[i] if i < len(args.offset_y) else 0,
            hilfen=bool(getattr(args, "hilfen", False))))
    return layout


#: Das Auto-Power-off (fdc-poweroff.service) fragt hier nach, ob noch Bilder
#: kommen.  Bewusst /tmp: der Viewer laeuft als ``ssf`` und darf in /run nichts
#: anlegen.  Geschrieben wird hoechstens alle 5 s, nicht pro Frame.
STREAM_STATE = "/tmp/fdc-stream.json"
_letzte_merkung = 0.0


#: Bildluecken (grob „dropped frames"): Abstand zwischen zwei Bildern eines
#: Panels, der deutlich ueber dem normalen Takt liegt.
_BILD_LUECKE = {"letzte": {}, "anzahl": 0, "luecke_s": 0.6}


def bild_merken(panel: str = "") -> None:
    """Letztes ankommendes Bild vermerken (fuer Auto-Power-off)."""
    global _letzte_merkung
    jetzt = time.time()
    try:
        vorher = _BILD_LUECKE["letzte"].get(panel)
        if vorher is not None and (jetzt - vorher) > _BILD_LUECKE["luecke_s"]:
            _BILD_LUECKE["anzahl"] += 1
        _BILD_LUECKE["letzte"][panel] = jetzt
    except Exception:                                   # noqa: BLE001
        pass
    if jetzt - _letzte_merkung < 5.0:
        return
    _letzte_merkung = jetzt
    stream_stand_aktualisieren(letztes_bild=jetzt, panel=panel)


def stream_stand_aktualisieren(**felder) -> None:
    """Werte in /tmp/fdc-stream.json nachfuehren — die Datei liest power_idle.

    Lesen-Zusammenfuehren-Schreiben in einem Rutsch: `bild_merken` (alle 5 s,
    `letztes_bild`) und der fps-Takt (jede Sekunde) schreiben sonst einander
    die Felder weg.  Atomar ueber eine Zwischendatei, damit der Leser nie eine
    halbe Datei erwischt.
    """
    try:
        daten: dict = {}
        try:
            with open(STREAM_STATE, encoding="utf-8") as datei:
                geladen = json.load(datei)
            if isinstance(geladen, dict):
                daten = geladen
        except (OSError, ValueError):
            daten = {}
        daten.update(felder)
        zwischen = STREAM_STATE + ".tmp"
        with open(zwischen, "w", encoding="utf-8") as datei:
            json.dump(daten, datei)
        os.replace(zwischen, STREAM_STATE)
    except OSError:
        pass


def fps_takt(steuerung) -> None:
    """Bildrate des Viewers einmal je Sekunde nach /tmp/fdc-stream.json.

    Quelle ist `_Steuerung.bildrate(panel_id)` — die Bilder der letzten zwei
    Sekunden durch zwei.  Der Agent legt die Zahl in `/status` ab (`fps`,
    `fps_panels`), damit der FDC in der Client-Zeile eine GEMESSENE Rate zeigen
    kann statt nur der Abo-Rate aus dem Layout.
    """
    try:
        teile = getattr(steuerung, "teile", None) or {}
        panels: dict[str, float] = {}
        for panel_id in list(teile):
            try:
                panels[str(panel_id)] = round(float(steuerung.bildrate(panel_id)), 1)
            except Exception:                          # noqa: BLE001 - nie killen
                continue
        stream_stand_aktualisieren(
            fps=round(sum(panels.values()), 1),
            panels=panels,
            fps_zeit=round(time.time(), 1))
    except Exception:                                  # noqa: BLE001
        pass


def _leinwand_bauen(layout: Layout, steuerung: _Steuerung, schirme,
                    monitor: Optional[DiagMonitor]) -> list["CanvasFenster"]:
    """Leinwände bauen — **eine je Schirm**.

    Gedacht für den ECAM-Monitor, der 45° schief im Panel sitzt: eine Fläche
    trägt mehrere Panels, wird als Ganzes gedreht und eingepasst.  Zwei Monitore
    heißen zwei Leinwände (``leinwaende``), jede mit eigener Größe und Drehung;
    der alte Einzel-Fall (``canvas`` + ``screen``) bleibt gültig.

    Ein Schirm, den das Gerät nicht meldet, bekommt **keine** Leinwand: nichts
    anzeigen ist besser, als die Panels auf Schirm 1 zu überdecken.
    """
    teile = [a for a in layout.panels if a.auf_leinwand]
    schirm_merker_leeren(teile)          # nur die eigenen Panels
    if not teile:
        return []

    flaechen = list(layout.leinwaende or [])
    if not flaechen:
        flaechen = [{"screen": layout.canvas_screen if layout.canvas_screen >= 0 else 0,
                     "width": layout.canvas_w, "height": layout.canvas_h,
                     "rotate": layout.rotate}]

    gebaut: list["CanvasFenster"] = []
    for flaeche in flaechen:
        schirm_idx = int(flaeche.get("screen") or 0)
        meine = [a for a in teile if a.screen == schirm_idx]
        if not meine:
            continue
        if schirme and not (0 <= schirm_idx < len(schirme)):
            for auftrag in meine:
                fehlenden_schirm_merken(auftrag.panel, schirm_idx)
            print(f"[viewer] Schirm {schirm_idx + 1} gibt es nicht "
                  f"({len(schirme)} vorhanden) - Leinwand bleibt aus "
                  f"({', '.join(a.panel for a in meine)})", flush=True)
            continue
        idx = schirm_idx if 0 <= schirm_idx < len(schirme) else 0
        geo = schirme[idx].geometry() if schirme else None
        breite = geo.width() if geo else 1920
        hoehe = geo.height() if geo else 1080
        canvas_w = int(flaeche.get("width") or 0) or breite
        canvas_h = int(flaeche.get("height") or 0) or hoehe
        canvas = CanvasFenster(
            (geo.x(), geo.y(), breite, hoehe) if geo else (0, 0, breite, hoehe),
            canvas_w, canvas_h, rotate=float(flaeche.get("rotate") or 0.0),
            vollbild=layout.vollbild, debug=layout.debug, monitor=monitor,
            hilfen=any(a.hilfen for a in meine),
            mitdrehen=bool(flaeche.get("mitdrehen", False)))
        standard_hoehe = canvas_h // max(1, len(meine))
        for auftrag in meine:
            rect = (auftrag.offset_x, auftrag.offset_y,
                    auftrag.width or canvas_w,
                    auftrag.height or standard_hoehe)
            canvas.teil_anlegen(auftrag.panel, rect, scale=auftrag.scale,
                                diag=auftrag.diag, zoom=auftrag.zoom,
                                rotate=auftrag.rotate)
        for auftrag in meine:
            if auftrag.test:
                canvas._testbetrieb = True
                continue
            cfg = StreamConfig(slug=auftrag.panel, panel_id=auftrag.panel,
                               width=auftrag.width or 768, height=auftrag.height or 768,
                               fps=float(auftrag.fps), source="glassout",
                               engine_host=layout.engine_host,
                               engine_port=layout.engine_port,
                               engine_fps=auftrag.engine_fps, crop=auftrag.crop,
                               crop_remote=True)
            steuerung.anbauen_canvas(cfg, canvas)
        canvas.show()
        print(f"[viewer] Leinwand Schirm {schirm_idx + 1} {canvas_w}x{canvas_h} "
              f"gedreht {float(flaeche.get('rotate') or 0.0):g}° mit "
              f"{len(meine)} Teil(en): {', '.join(a.panel for a in meine)}",
              flush=True)
        gebaut.append(canvas)
    return gebaut


# -- Live-Geometrie (Insta-Edit) -------------------------------------------
#: Der Agent schreibt diese Datei auf PUT /live (kein Dienstneustart); hier
#: wird sie im kurzen Takt gelesen und im laufenden Fenster angewandt.
LIVE_DATEI = Path("/tmp/fdc-live.json")
_LIVE = {"seq": 0, "mtime": 0.0}


def _schirm_rechteck(index: int) -> tuple[int, int, int, int]:
    schirme = QApplication.screens()
    if 0 <= index < len(schirme):
        geo = schirme[index].geometry()
        return (geo.x(), geo.y(), geo.width(), geo.height())
    return (0, 0, 1920, 1080)


def live_anwenden() -> bool:
    """Geometrie aus der Live-Datei uebernehmen — ohne Neustart.

    Nur Ort/Groesse/Schalter: ein Panel, fuer das es kein Fenster gibt, bleibt
    aussen vor (Struktur-Aenderungen laufen weiter ueber PUT /config und den
    Dienstneustart).  Rueckgabe: wurde etwas geaendert?
    """
    try:
        mtime = LIVE_DATEI.stat().st_mtime
    except OSError:
        return False
    if mtime <= _LIVE["mtime"]:
        return False
    _LIVE["mtime"] = mtime
    try:
        roh = json.loads(LIVE_DATEI.read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return False
    if not isinstance(roh, dict):
        return False
    try:
        seq = int(roh.get("seq") or 0)
    except (TypeError, ValueError):
        seq = 0
    if seq and seq <= _LIVE["seq"]:
        return False
    _LIVE["seq"] = seq
    try:
        layout = layout_aus_daten(roh)
    except (KeyError, TypeError, ValueError):
        return False
    auftraege = {a.panel: a for a in layout.panels}
    geaendert = False
    for fenster in list(PANEL_FENSTER):
        try:
            if isinstance(fenster, PanelFenster):
                auftrag = auftraege.get(fenster.panel_id)
                if auftrag is None:
                    continue
                rect = rect_berechnen(auftrag, _schirm_rechteck(auftrag.screen))
                if (fenster.x(), fenster.y(), fenster.width(),
                        fenster.height()) != rect:
                    fenster.setGeometry(*rect)
                    geaendert = True
                for name, wert in (("scale", auftrag.scale), ("zoom", auftrag.zoom),
                                   ("rotate", auftrag.rotate), ("hilfen", auftrag.hilfen),
                                   ("diag", auftrag.diag)):
                    if getattr(fenster, name, None) != wert:
                        setattr(fenster, name, wert)
                        geaendert = True
                fenster.update()
            elif isinstance(fenster, CanvasFenster):
                canvas_w = int(layout.canvas_w or 0)
                canvas_h = int(layout.canvas_h or 0)
                for flaeche in layout.leinwaende or []:
                    canvas_w = int(flaeche.get("width") or canvas_w)
                    canvas_h = int(flaeche.get("height") or canvas_h)
                if canvas_w > 0 and (canvas_w, canvas_h) != (fenster.canvas_w,
                                                             fenster.canvas_h):
                    fenster.canvas_w, fenster.canvas_h = canvas_w, canvas_h
                    geaendert = True
                if float(layout.rotate or 0.0) != float(fenster.rotate or 0.0):
                    fenster.rotate = float(layout.rotate or 0.0)
                    geaendert = True
                for auftrag in layout.panels:
                    teil = fenster.teile.get(auftrag.panel)
                    if not teil:
                        continue
                    if auftrag.rect and auftrag.rect[2] > 0 and auftrag.rect[3] > 0:
                        neu = (int(auftrag.rect[0]), int(auftrag.rect[1]),
                               int(auftrag.rect[2]), int(auftrag.rect[3]))
                    else:
                        hoehe = int(auftrag.height or (fenster.canvas_h //
                                                       max(1, len(fenster.teile))))
                        neu = (int(auftrag.offset_x), int(auftrag.offset_y),
                               int(auftrag.width or fenster.canvas_w), hoehe)
                    if tuple(teil.get("rect") or ()) != neu:
                        teil["rect"] = neu
                        geaendert = True
                    if teil.get("scale") != auftrag.scale:
                        teil["scale"] = auftrag.scale
                        geaendert = True
                    if float(teil.get("zoom") or 1.0) != float(auftrag.zoom or 1.0):
                        teil["zoom"] = float(auftrag.zoom or 1.0)
                        geaendert = True
                    if bool(teil.get("diag")) != bool(auftrag.diag):
                        teil["diag"] = bool(auftrag.diag)
                        geaendert = True
                    if float(teil.get("rotate") or 0.0) != float(auftrag.rotate or 0.0):
                        teil["rotate"] = float(auftrag.rotate or 0.0)
                        geaendert = True
                if auftraege and fenster.hilfen != any(a.hilfen for a in layout.panels):
                    fenster.hilfen = any(a.hilfen for a in layout.panels)
                    geaendert = True
                fenster.update()
        except (RuntimeError, AttributeError, TypeError, ValueError):
            continue
    return geaendert


def live_takt() -> QTimer:
    """Kurzer Takt (20 ms) fuer die Live-Datei — ein stat() je Runde."""
    uhr = QTimer()
    uhr.timeout.connect(live_anwenden)
    uhr.start(20)
    return uhr


def eigene_ip() -> str:
    """Eigene Adresse ohne Netzzugriff ermitteln (für den Einrichtungs-Splash)."""
    sock = None
    try:
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        sock.connect(("10.255.255.255", 1))          # verbindet nicht wirklich
        return str(sock.getsockname()[0])
    except OSError:
        return ""
    finally:
        if sock is not None:
            sock.close()


def fenster_hinweis(pfad: str = "") -> tuple:
    """Was im Einrichtungs-Fenster Vorrang hat: ``(setup, netz)``.

    Beide leer heisst: normales „bitte im FDC einrichten".  Laeuft der
    Einrichtungs-AP, ist dessen Anleitung wichtiger als der Splash; ist das Netz
    weg, die Meldung mit Grund.  (Am 21.12. blieb der Schirm beim Kabel-raus
    unveraendert: dieses Fenster sah den Netzzustand nie an.)
    """
    if pfad:
        hinweis = setup_hinweis(pfad)
        netz = {} if hinweis else netz_hinweis(pfad)
    else:
        hinweis = setup_hinweis()
        netz = {} if hinweis else netz_hinweis()
    return hinweis, netz


class SetupFenster(QWidget):
    """Vollbild-Hinweis, solange das Panel im FDC nicht eingerichtet ist.

    Der Viewer muss auch ohne Konfiguration laufen: der Agent meldet sich über
    ihn (Status, OTA, Bild fürs FDC-Panel-Fenster). Ohne Hinweis sieht ein
    frisch installierter Client wie ein kaputtes Gerät aus — deshalb „Bitte
    Panel im FDC einrichten" in der Sprache des FDC (Default Englisch).
    """

    def __init__(self, adresse: str = "", meldung: str = "") -> None:
        super().__init__()
        self.setWindowFlags(Qt.FramelessWindowHint)
        self.setStyleSheet("background:#000;")
        self.setCursor(Qt.BlankCursor)
        self.adresse = adresse
        #: Grund, warum nichts angezeigt wird (z. B. fehlender Schirm) — dann
        #: NICHT „bitte einrichten" behaupten, sondern den echten Grund nennen.
        self.meldung = meldung
        self._letzte_sprache = ""
        # Ohne Neuzeichnen bliebe ein Wechsel der Sprache unsichtbar
        self._timer = QTimer(self)
        self._timer.timeout.connect(self.update)
        self._timer.start(1000)

    def paintEvent(self, _ereignis) -> None:            # noqa: N802 (Qt)
        maler = QPainter(self)
        try:
            maler.fillRect(self.rect(), Qt.black)
            code = _sprache_client()
            self._letzte_sprache = code
            hinweis, netz = fenster_hinweis()
            if hinweis:
                setup_zeichnen(maler, QRectF(self.rect()),
                               str(hinweis.get("ssid") or ""),
                               str(hinweis.get("url") or ""),
                               str(hinweis.get("fehler") or ""))
            elif netz:
                netz_zeichnen(maler, QRectF(self.rect()),
                              str(netz.get("meldung") or ""),
                              str(netz.get("profil") or ""))
            else:
                splash_zeichnen(maler, QRectF(self.rect()), code, self.adresse)
            ota = ota_stand()
            os_zustand = os_stand()
            text = status_popup(ota, os_zustand)
            if text:
                from PySide6.QtGui import QColor
                punkt = (QColor(255, 90, 90) if "fehlgeschlagen" in text
                         else QColor(255, 193, 7) if "Neustart" in text
                         else QColor(61, 220, 132) if "fertig" in text
                         or "installiert" in text else QColor(255, 193, 7))
                ota_popup(maler, QRectF(self.rect()), text, punkt)
            # Steht ein Grund an, warum nichts angezeigt wird (fehlender
            # Schirm), gehört der auf den Schirm — „bitte einrichten" wäre
            # schlicht falsch.  Keine Selbstauskunft, kein Dimmen: dieser
            # Hinweis hat keine Panels, er *ist* die Anzeige.
            grund = getattr(self, "meldung", "") or schirm_warnung(
                len(QApplication.screens()))
            if grund:
                warnband_zeichnen(maler, QRectF(self.rect()), grund)
        finally:
            maler.end()


def fenster_bauen(layout: "Layout", schirme, monitor=None, steuerung=None):
    """Panels ohne Leinwand als Fenster anlegen — Rückgabe [(auftrag, fenster, rect)].

    Ein Panel, dessen Schirm das Gerät nicht meldet, wird **nicht** gebaut: die
    Konfiguration bleibt gültig (das Gerät speichert sie), aber ein nicht
    angeschlossener Monitor zeigt keine Panels, statt sie auf Schirm 1
    übereinanderzulegen.  Gemerkt wird es trotzdem (`FEHLENDE_SCHIRME`), damit
    der Betreiber am Bildschirm sieht, warum etwas fehlt.
    """
    fenster_teile = [a for a in layout.panels if not a.auf_leinwand]
    schirm_merker_leeren(fenster_teile)  # nur die eigenen Panels
    gebaut: list = []
    for auftrag in fenster_teile:
        if schirme and not (0 <= auftrag.screen < len(schirme)):
            fehlenden_schirm_merken(auftrag.panel, auftrag.screen)
            print(f"[viewer] Schirm {auftrag.screen + 1} gibt es nicht "
                  f"({len(schirme)} vorhanden) - {auftrag.panel} bleibt aus",
                  flush=True)
            continue
        idx = auftrag.screen if 0 <= auftrag.screen < len(schirme) else 0
        geo = schirme[idx].geometry() if schirme else None
        schirm = ((geo.x(), geo.y(), geo.width(), geo.height()) if geo
                  else (0, 0, 1920, 1080))
        rect = rect_berechnen(auftrag, schirm)
        win = PanelFenster(auftrag.panel, rect, auftrag.screen,
                           vollbild=layout.vollbild, strecken=auftrag.strecken,
                           debug=layout.debug, scale=auftrag.scale,
                           zoom=auftrag.zoom, diag=auftrag.diag, monitor=monitor,
                           rotate=auftrag.rotate, hilfen=auftrag.hilfen)
        gebaut.append((auftrag, win, rect))
    return gebaut


def blanking_abschalten() -> None:
    """X-Server davon abhalten, den Schirm abzuschalten.

    Ohne das schaltet Xorg nach seiner Voreinstellung (typisch 10 Minuten) die
    Anzeige ab — egal, was der Viewer zeichnet.  Im Flug sieht das wie ein
    Bildschirmschoner aus, ist aber die X-DPMS-Einstellung.  Idempotent, und
    wenn ``xset`` fehlt, ist es kein Fehler.
    """
    for befehl in (["xset", "s", "off"], ["xset", "s", "noblank"], ["xset", "-dpms"]):
        try:
            subprocess.run(befehl, timeout=5, capture_output=True)
        except (OSError, subprocess.SubprocessError):
            return


# Der Info-Overlay-Block steht VOR main(): panel_viewer.py wird als
# Skript gestartet, und main() laeuft am Dateiende — Definitionen
# dahinter sind beim Aufruf noch nicht da (NameError, schwarzer Schirm).
# ------------------------------------------------------------------ Info-Overlay
# Support-Overlay (STRG+I am Geraet oder Auftrag vom FDC ueber POST /info).
# Es wird UEBER das laufende Bild gemalt — die Instrumente rendern weiter.
INFO_AUFTRAG_DATEI = Path("/tmp/fdc-info.json")
#: der Agent probiert beide — hier werden auch beide gelesen
INFO_AUFTRAG_PFADE = (Path("/tmp/fdc-info.json"), Path("/run/fdc/info.json"))
INFO_DAUER_DATEI = Path("/etc/fdc/info_overlay.json")
INFO_DAUER_STANDARD = 120.0
_INFO_STAND = {"bis": 0.0, "gesehen": 0.0}


def info_dauer() -> float:
    """Wie lange das Overlay stehen bleibt (lokal am Geraet gemerkt)."""
    try:
        daten = json.loads(Path(INFO_DAUER_DATEI).read_text(encoding="utf-8"))
        return max(5.0, min(3600.0, float(daten.get("dauer") or INFO_DAUER_STANDARD)))
    except (OSError, ValueError, TypeError):
        return INFO_DAUER_STANDARD


def info_dauer_setzen(sekunden: float) -> None:
    """Dauer lokal ablegen — auch ohne FDC gilt sie fuer STRG+I."""
    try:
        ziel = Path(INFO_DAUER_DATEI)
        ziel.parent.mkdir(parents=True, exist_ok=True)
        ziel.write_text(json.dumps({"dauer": float(sekunden)}), encoding="utf-8")
    except OSError:
        pass


def info_overlay_an(sekunden: Optional[float] = None) -> None:
    _INFO_STAND["bis"] = time.time() + (info_dauer() if sekunden is None
                                        else float(sekunden))


def info_overlay_aus() -> None:
    _INFO_STAND["bis"] = 0.0


def info_overlay_toggle(sekunden: Optional[float] = None) -> bool:
    """STRG+I schaltet um: an -> aus -> an (Vorgabe 24.12.)."""
    if info_overlay_aktiv():
        info_overlay_aus()
        return False
    info_overlay_an(sekunden)
    return True


def info_overlay_aktiv() -> bool:
    return time.time() < _INFO_STAND["bis"]


def info_auftrag_pruefen() -> bool:
    """Auftrag vom Agenten lesen — True, wenn ein NEUER kam."""
    daten = None
    for pfad in (INFO_AUFTRAG_DATEI, *INFO_AUFTRAG_PFADE):
        try:
            kandidat = json.loads(Path(pfad).read_text(encoding="utf-8"))
        except (OSError, ValueError):
            continue
        if isinstance(kandidat, dict) and (daten is None
                                           or float(kandidat.get("zeit") or 0)
                                           > float(daten.get("zeit") or 0)):
            daten = kandidat
    if not isinstance(daten, dict):
        return False
    try:
        zeit = float(daten.get("zeit") or 0.0)
        dauer = float(daten.get("dauer") or info_dauer())
    except (TypeError, ValueError):
        return False
    if zeit <= _INFO_STAND["gesehen"]:
        return False
    _INFO_STAND["gesehen"] = zeit
    info_overlay_an(dauer)
    return True


_NETZ_STAND = {"zeit": 0.0, "rx": 0, "tx": 0, "rx_rate": 0.0, "tx_rate": 0.0}


def netz_rate() -> tuple[float, float]:
    """RX/TX in kB/s seit dem letzten Aufruf (aus ``/proc/net/dev``).

    Fuer das Support-Overlay: ohne die Rate sieht man nicht, ob die Kiste
    ueberhaupt Bilder bekommt (Vorgabe 24.12.).
    """
    try:
        with open("/proc/net/dev", encoding="utf-8") as datei:
            zeilen = datei.readlines()[2:]
    except OSError:
        return 0.0, 0.0
    rx = tx = 0
    for zeile in zeilen:
        if ":" not in zeile:
            continue
        name, _, rest = zeile.partition(":")
        if name.strip() in ("lo", "lo0"):
            continue
        felder = rest.split()
        try:
            rx += int(felder[0])
            tx += int(felder[8])
        except (IndexError, ValueError):
            continue
    jetzt = time.time()
    alt = _NETZ_STAND
    if not alt["zeit"]:
        _NETZ_STAND.update(zeit=jetzt, rx=rx, tx=tx)
        return 0.0, 0.0
    dt = jetzt - alt["zeit"]
    # Mehrere Fenster zeichnen im selben Takt -> der zweite Aufruf hatte dt~0
    # und lieferte (0, 0); die Anzeige stand deshalb auf „RX 0 / TX 0"
    # (Befund 24.12.).  Erst ab einem halben Takt neu rechnen, sonst den
    # zuletzt gemessenen Wert zeigen.
    if dt >= 0.5:
        _NETZ_STAND["rx_rate"] = max(0, rx - alt["rx"]) / dt / 1024.0
        _NETZ_STAND["tx_rate"] = max(0, tx - alt["tx"]) / dt / 1024.0
        _NETZ_STAND.update(zeit=jetzt, rx=rx, tx=tx)
    return _NETZ_STAND["rx_rate"], _NETZ_STAND["tx_rate"]


def _sprache_client() -> str:
    """Sprache wie sie der Agent meldet: Geraeteeintrag (Beacon) vor Cache.

    Der Viewer las bisher nur den Cache (``panel_lang.sprache()`` ohne Geraet)
    — der stand auf „de", waehrend der FDC „en" sendete.  Deshalb blieb das
    Overlay (und der DIAG-Text) deutsch, obwohl /status „en" meldete.
    """
    try:
        daten = json.loads(Path("/etc/fdc/geraet.json").read_text(encoding="utf-8"))
        if isinstance(daten, dict) and daten:
            return panel_lang.sprache(daten)
    except Exception:                                   # noqa: BLE001
        pass
    return panel_lang.sprache()


def _ol(schluessel: str, ersatz: str) -> str:
    """Overlay-Beschriftung in der Sprache des Clients (folgt dem FDC)."""
    try:
        return panel_lang.text(schluessel, _sprache_client()) or ersatz
    except Exception:                                   # noqa: BLE001
        return ersatz


#: Farben der Overlay-Werte: gut / Warnung / Fehler / neutral.
_OL_FARBEN = {
    "ok": (110, 225, 145),
    "warn": (245, 205, 90),
    "fehler": (245, 110, 110),
    "neutral": (225, 235, 245),
}


_CPU_STAND = {"zeit": 0.0, "idle": 0, "total": 0, "last": 0.0}


def cpu_last() -> float:
    """CPU-Last in Prozent seit dem letzten Aufruf (aus ``/proc/stat``)."""
    try:
        with open("/proc/stat", encoding="utf-8") as datei:
            felder = datei.readline().split()[1:]
        werte = [int(x) for x in felder]
    except (OSError, ValueError, IndexError):
        return 0.0
    total = sum(werte)
    idle = werte[3] + (werte[4] if len(werte) > 4 else 0)
    alt = dict(_CPU_STAND)
    _CPU_STAND.update(zeit=time.time(), idle=idle, total=total)
    if not alt["total"]:
        return 0.0
    d_total = total - alt["total"]
    d_idle = idle - alt["idle"]
    if d_total <= 0 or d_idle < 0:
        return _CPU_STAND["last"]
    last = max(0.0, min(100.0, 100.0 * (d_total - d_idle) / d_total))
    _CPU_STAND["last"] = last
    return last


def _ol_stufe(wert: float, warn: float, fehler: float) -> str:
    """Prozentwerte einordnen (je hoeher, desto schlimmer)."""
    if wert >= fehler:
        return "fehler"
    if wert >= warn:
        return "warn"
    return "ok"


def info_eintraege(fenster) -> list[tuple[str, str, str, str]]:
    """Overlay-Inhalt als ``(Gruppe, Beschriftung, Wert, Zustand)``.

    Gruppen: System / Sim/FDC / Network / Performance.  ``Zustand`` faerbt den
    Wert: ``ok`` gruen, ``warn`` gelb, ``fehler`` rot, ``neutral`` hell.
    """
    eintraege: list[tuple[str, str, str, str]] = []
    staende: list[tuple[str, str, str]] = []

    def rein(gruppe: str, schluessel: str, ersatz: str,
             wert: object, zustand: str = "neutral") -> None:
        eintraege.append((gruppe, _ol(schluessel, ersatz), str(wert), zustand))
        staende.append((gruppe, schluessel, zustand))

    # ---------------------------------------------------------------- System
    try:
        rein("System", "ol_hostname", "Hostname", socket.gethostname())
    except Exception:                                   # noqa: BLE001
        pass
    try:
        daten = json.loads(Path("/etc/fdc/geraet.json").read_text(encoding="utf-8"))
    except Exception:                                   # noqa: BLE001
        daten = {}
    rein("System", "ol_name", "Name", str((daten or {}).get("name") or "—"))
    try:
        rein("System", "ol_version", "Version", panel_selfcheck.paket_version() or "—")
    except Exception:                                   # noqa: BLE001
        pass
    try:
        code = _sprache_client()
        rein("System", "ol_lang", "Sprache", code or "—",
             "warn" if code in ("", "de") and code == "" else "neutral")
    except Exception:                                   # noqa: BLE001
        pass
    try:
        with open("/proc/meminfo", encoding="utf-8") as datei:
            werte = {}
            for zeile in datei:
                schluessel, _, rest = zeile.partition(":")
                felder = rest.split()
                if felder:
                    werte[schluessel.strip()] = int(felder[0])
        gesamt = werte.get("MemTotal", 0) / 1024.0
        frei = werte.get("MemAvailable", werte.get("MemFree", 0)) / 1024.0
        if gesamt:
            belegt = gesamt - frei
            rein("System", "ol_ram", "Speicher",
                 f"{belegt:.0f} / {gesamt:.0f} MB",
                 _ol_stufe(100.0 * belegt / gesamt, 85.0, 95.0))
    except Exception:                                   # noqa: BLE001
        pass
    try:
        import shutil
        belegung = shutil.disk_usage("/")
        anteil = 100.0 * belegung.used / max(1, belegung.total)
        rein("System", "ol_disk", "SSD belegt",
             f"{belegung.used / 2 ** 30:.1f} / {belegung.total / 2 ** 30:.1f} GB ({anteil:.0f} %)",
             _ol_stufe(anteil, 80.0, 92.0))
    except Exception:                                   # noqa: BLE001
        pass

    # ---------------------------------------------------------------- Updates
    # Spiegel der FDC-Automatik: ON gruen, OFF gelb (Vorgabe 24.12.).
    try:
        try:
            from tools import os_update as _osu
        except ImportError:
            import os_update as _osu                          # type: ignore
        auto = {}
        stand = {}
        try:
            auto = _osu.auto_config_lesen() or {}
            stand = _osu.zustand_lesen() or {}
        except Exception:                                     # noqa: BLE001
            pass
        for schluessel, feld, ersatz in (
                ("ol_upd_os", "os_auto", "OS-Auto-Update"),
                ("ol_upd_fw", "firmware_auto", "FW-Auto-Update")):
            an = bool(auto.get(feld))
            text = (_ol("ol_on", "an").upper() if an
                    else _ol("ol_off", "aus").upper())
            rein("Updates", schluessel, ersatz, text, "ok" if an else "warn")
        try:
            pakete = int(stand.get("anzahl") or 0)
            rein("Updates", "ol_upd_pakete", "OS-Pakete offen", str(pakete),
                 "ok" if pakete == 0 else "warn")
        except (TypeError, ValueError):
            pass
    except Exception:                                         # noqa: BLE001
        pass

    # ---------------------------------------------------------- Power-Off-Timer
    # „Triggered", sobald kein Bild und kein FDC-Kontakt mehr da ist; sonst der
    # laufende Countdown (HH:MM ab einer Stunde, sonst MM:SS).
    try:
        try:
            from tools import power_idle as _pp
        except ImportError:
            import power_idle as _pp                        # type: ignore
        cfg = {}
        zustand = {}
        try:
            cfg = _pp.config_lesen() or {}
            zustand = _pp.zustand_lesen() or {}
        except Exception:                                   # noqa: BLE001
            pass
        auto_an = bool(cfg.get("an", True))
        zusatz = ""
        if not auto_an:
            # Auto-Off ist aus: kein Countdown, nur ein rotes OFF.
            rein("System", "ol_poweroff", "Auto Power-Off",
                 _ol("ol_off", "aus").upper(), "fehler")
        if auto_an:
            try:
                frist = float(cfg.get("auto_off_min", 60)) * 60.0
            except (TypeError, ValueError):
                frist = 3600.0
            stempel = []
            for schluessel in ("letztes_bild", "letzter_beacon"):
                try:
                    if zustand.get(schluessel):
                        stempel.append(float(zustand[schluessel]))
                except (TypeError, ValueError):
                    pass
            try:
                felder = Path("/tmp/fdc-heartbeat").read_text(encoding="utf-8").split()
                stempel.append(float(felder[0]))            # Quasi-Beacon
            except (OSError, ValueError, IndexError):
                pass
            letzte = max(stempel) if stempel else None
            rest = frist - (time.time() - letzte) if letzte else frist
            if rest <= 0:
                rein("System", "ol_poweroff", "Auto Power-Off",
                     _ol("ol_triggered", "Triggered"), "fehler")
            else:
                sekunden = int(rest)
                if sekunden >= 3600:
                    text = f"{sekunden // 3600:h}:{sekunden % 3600 // 60:02d} h"
                else:
                    text = f"{sekunden // 60:02d}:{sekunden % 60:02d}"
                # Farbe des laufenden Timers: ueber 30 min gruen, bis 10 min
                # gelb, darunter rot (Vorgabe 24.12.).
                farbe = "ok" if rest > 1800 else ("warn" if rest > 600 else "fehler")
                rein("System", "ol_poweroff", "Auto Power-Off", text, farbe)
    except Exception:                                       # noqa: BLE001
        pass

    # --------------------------------------------------------------- Sim/FDC
    try:
        teile = getattr(fenster, "teile", None)
        namen = list(teile.keys()) if isinstance(teile, dict) else [
            str(getattr(fenster, "panel_id", "") or "")]
        namen = [n for n in namen if n]
        mit_bild = [n for n in namen
                    if isinstance(teile, dict) and teile.get(n, {}).get("pixmap") is not None]
        rein("Sim/FDC", "ol_panels", "Panels gebunden",
             ", ".join(namen) if namen else "—")
        zustand = "neutral"
        if namen:
            zustand = ("ok" if len(mit_bild) == len(namen)
                       else ("warn" if mit_bild else "fehler"))
        rein("Sim/FDC", "ol_panels_image", "Panels mit Bild",
             f"{len(mit_bild)}/{len(namen)}", zustand)
    except Exception:                                   # noqa: BLE001
        pass
    try:
        aktiv = bool(fenster._stream_aktiv()) if hasattr(fenster, "_stream_aktiv") else None
        if aktiv:
            text, zustand = _ol("ol_active", "laeuft"), "ok"
        elif aktiv is False:
            text, zustand = _ol("ol_broken", "gestoert"), "fehler"
        else:
            text, zustand = _ol("ol_unknown", "unbekannt"), "warn"
        rein("Sim/FDC", "ol_stream", "Bilddatenstrom", text, zustand)
        rein("Sim/FDC", "ol_engine", "Engine", getattr(fenster, "engine", "") or "—",
             "ok" if getattr(fenster, "engine", "") else "warn")
    except Exception:                                   # noqa: BLE001
        pass
    # Sim/FDC-Adresse (zuletzt bekannt) + Beacon-Alter
    try:
        try:
            from tools import power_idle as _pi2
        except ImportError:
            import power_idle as _pi2                    # type: ignore
        adresse = ""
        for leser in ("fdc_adresse_lesen", "fdc_adressen_lesen"):
            fn = getattr(_pi2, leser, None)
            if fn is None:
                continue
            try:
                wert = fn()
            except Exception:                           # noqa: BLE001
                continue
            if isinstance(wert, (list, tuple)):
                wert = wert[0] if wert else ""
            adresse = str(wert or "").strip()
            if adresse:
                break
        if adresse:
            rein("Sim/FDC", "ol_fdc_ip", "Sim/FDC-Adresse (zuletzt)", adresse, "ok")
    except Exception:                                   # noqa: BLE001
        pass
    # Reiner UDP-Beacon (nicht der Quasi-Beacon aus panel_selfcheck — den zeigt
    # die Zeile „FDC-Kontakt (Agent)" direkt darunter).
    alter = None
    try:
        daten = json.loads(Path("/run/fdc-power.json").read_text(encoding="utf-8"))
        letzter = daten.get("letzter_beacon")
        if letzter:
            alter = max(0.0, time.time() - float(letzter))
    except Exception:                                   # noqa: BLE001
        alter = None
    if alter is None:
        rein("Sim/FDC", "ol_beacon", "FDC-Beacon (UDP)", "—", "warn")
    else:
        rein("Sim/FDC", "ol_beacon", "FDC-Beacon (UDP)",
             f"{int(alter)} {_ol('ol_seconds', 's')}",
             "ok" if alter <= 45 else ("warn" if alter <= 300 else "fehler"))
    # Der UDP-Beacon wird gesendet (Broadcast) — zwischen VLANs kommt er nicht
    # an, obwohl der FDC offen ist (Befund 24.12.: „Beacon 7450 s last seen
    # obwohl FDC offen").  Der Agent schreibt bei jeder Anfrage des FDC einen
    # Herzschlag — der ist die verlaessliche Quelle.
    kontakt = None
    kontakt_von = ""
    try:
        felder = Path("/tmp/fdc-heartbeat").read_text(encoding="utf-8").split()
        kontakt = max(0.0, time.time() - float(felder[0]))
        kontakt_von = felder[1] if len(felder) > 1 else ""
    except (OSError, ValueError, IndexError):
        kontakt = None
    if kontakt is None:
        rein("Sim/FDC", "ol_contact", "FDC-Kontakt (Agent)", "—", "warn")
    else:
        wert = f"{int(kontakt)} {_ol('ol_seconds', 's')}"
        if kontakt_von:
            wert += f"   von {kontakt_von}"
        rein("Sim/FDC", "ol_contact", "FDC-Kontakt (Agent)", wert,
             "ok" if kontakt <= 60 else ("warn" if kontakt <= 600 else "fehler"))
    try:
        try:
            from tools import power_idle as _pi
        except ImportError:
            import power_idle as _pi                    # type: ignore
        grund = (getattr(_pi, "zustand_lesen", lambda: {})() or {}).get("gesperrt")
        rein("Sim/FDC", "ol_gesperrt", "Abschalten gesperrt",
             grund or "—", "warn" if grund else "ok")
    except Exception:                                   # noqa: BLE001
        pass

    # ------------------------------------------------------------- Network
    try:
        ip = panel_selfcheck.eigene_ip() or "—"
        art = panel_selfcheck.netz_live() or "—"
        rein("Network", "ol_ip", "IP", f"{ip}", "neutral")
        rein("Network", "ol_network", "Netz", art,
             "ok" if art not in ("—", "") else "fehler")
        # Subnetz-Vergleich: FDC und Client im selben /24?  Der UDP-Beacon ist
        # ein Broadcast und kommt nur im eigenen Netz an (Vorgabe 24.12.).
        try:
            try:
                from tools import power_idle as _pi3
            except ImportError:
                import power_idle as _pi3                # type: ignore
            fdc_ip = str(getattr(_pi3, "fdc_adresse_lesen", lambda: "")() or "").strip()
        except Exception:                               # noqa: BLE001
            fdc_ip = ""
        if fdc_ip and ip and ip != "—":
            eigen = ".".join(str(ip).split(".")[:3])
            fremd = ".".join(fdc_ip.split(".")[:3])
            if eigen == fremd:
                rein("Network", "ol_subnet", "Subnet", _ol("ol_same", "Gleich"), "ok")
            else:
                rein("Network", "ol_subnet", "Subnet",
                     f"{_ol('ol_diff', 'Anders (VLAN!)')}  {fremd}.x ≠ {eigen}.x", "warn")
        else:
            rein("Network", "ol_subnet", "Subnet", "—", "warn")
    except Exception:                                   # noqa: BLE001
        pass
    try:
        rx, tx = netz_rate()
        rein("Network", "ol_traffic", "Netzverkehr (RX/TX)",
             f"RX {rx:.0f} kB/s   TX {tx:.0f} kB/s",
             "ok" if (rx + tx) > 0 else "warn")
    except Exception:                                   # noqa: BLE001
        pass

    # --------------------------------------------------------- Performance
    try:
        fps = None
        if hasattr(fenster, "bildrate"):
            teile = getattr(fenster, "teile", None) or {}
            if teile:
                fps = sum(float(fenster.bildrate(k)) for k in teile)
        if fps is None:
            fenster_fps = getattr(fenster, "_fps_fenster", None)
            if fenster_fps is not None:
                fps = len(fenster_fps) / 2.0
        if fps is not None:
            rein("Performance", "ol_rate", "Bildrate", f"{fps:.1f} fps",
                 "ok" if fps >= 5 else ("warn" if fps > 0 else "fehler"))
    except Exception:                                   # noqa: BLE001
        pass
    try:
        bisher = int(getattr(fenster, "_bisher", 0) or 0)
        summe = float(getattr(fenster, "_kb_summe", 0.0) or 0.0)
        if bisher and summe:
            kb_bild = summe / bisher
            fps_wert = len(getattr(fenster, "_fps_fenster", []) or []) / 2.0
            text = f"{kb_bild:.0f} {_ol('ol_per_image', 'kB/Bild')}"
            if fps_wert:
                text += f"  ->  {kb_bild * fps_wert:.0f} kB/s"
            rein("Performance", "ol_image_data", "Bilddaten", text)
    except Exception:                                   # noqa: BLE001
        pass
    try:
        last = cpu_last()
        rein("Performance", "ol_cpu", "CPU-Last", f"{last:.0f} %",
             _ol_stufe(last, 80.0, 95.0))
    except Exception:                                   # noqa: BLE001
        pass
    try:
        luecken = int(_BILD_LUECKE.get("anzahl", 0))
        rein("Performance", "ol_gaps", "Bildluecken", str(luecken),
             "ok" if luecken == 0 else ("warn" if luecken < 5 else "fehler"))
    except Exception:                                   # noqa: BLE001
        pass
    rest = max(0.0, _INFO_STAND["bis"] - time.time())
    rein("Performance", "ol_until", "Overlay-Timeout",
         f"{int(rest) // 60:02d}:{int(rest) % 60:02d}",
         "warn" if rest <= 10 else "ok")

    # ---------------------------------------------------------- Status (Summe)
    # Netzverkehr und Bildrate sind absichtlich NICHT in der Wertung: bei
    # wenig Aenderung sind beide legitim niedrig.  Bildluecken, CPU-Last,
    # Speicher, SSD, Panels und Beacons zaehlen.
    aussen = {"ol_traffic", "ol_rate", "ol_until"}
    zuordnung = (("ol_net", "Network", "Netzwerk"), ("ol_client", "System", "Client"),
                 ("ol_fdcsim", "Sim/FDC", "FDC/Sim"), ("ol_perf", "Performance", "Performance"))
    for schluessel, gruppe, ersatz in zuordnung:
        zustaende = [z for g, k, z in staende if g == gruppe and k not in aussen]
        if "fehler" in zustaende:
            text, zustand = "FAIL", "fehler"
        elif "warn" in zustaende:
            text, zustand = "WARN", "warn"
        else:
            text, zustand = "OK", "ok"
        rein("Status", schluessel, ersatz, text, zustand)
    return eintraege


def info_zeilen(fenster) -> list[str]:
    """Nur der Text (eine Zeile je Eintrag) — fuer Logs und Tests."""
    return [f"{beschriftung}: {wert}"
            for _gruppe, beschriftung, wert, _zustand in info_eintraege(fenster)]

def info_zeichnen(maler, fenster) -> None:
    """Overlay ueber das Bild malen — Gruppen, Spalten, Farben.

    Gruen = gut, gelb = Warnung, rot = Fehler (Vorgabe 24.12.: „Faulted Werte
    rot, Warnings gelb, Gutes gruen").  Gegliedert in System / Sim/FDC /
    Network / Performance.
    """
    if not info_overlay_aktiv():
        return
    from PySide6.QtGui import QColor, QFont

    eintraege = info_eintraege(fenster)
    if not eintraege:
        return
    gruppen: list[str] = []
    for gruppe, _, _, _ in eintraege:
        if gruppe not in gruppen:
            gruppen.append(gruppe)
    zeilen_anzahl = len(eintraege) + len(gruppen)      # + je eine Gruppenzeile
    breite = max(430, int(fenster.width() * 0.52))
    hoehe = 20 + 21 * zeilen_anzahl + len(gruppen) * 5 + 10
    x0 = int(fenster.width() * 0.03)
    y0 = int(fenster.height() * 0.04)

    # Schrift zuerst setzen und die Breite VOR dem Zeichnen bestimmen — der
    # Rahmen muss zum Inhalt passen (lange Werte wie der Subnetz-Vergleich
    # liefen sonst hinaus, Befund 24.12.).
    schrift = QFont()
    schrift.setPointSize(10)
    maler.save()
    maler.setFont(schrift)
    breit_beschriftung = 200
    breit_wert = 320
    try:
        masse = maler.fontMetrics()
        breit_beschriftung = max((masse.horizontalAdvance(b) for _g, b, _w, _z in eintraege),
                                 default=0)
        breit_wert = max((masse.horizontalAdvance(w) for _g, _b, w, _z in eintraege),
                         default=0)
        noetig = 16 + breit_beschriftung + 26 + breit_wert + 16
        breite = min(max(breite, int(noetig)), max(300, fenster.width() - 2 * x0))
    except Exception:                                   # noqa: BLE001
        pass
    werte_breite = min(max(int(breit_beschriftung + 26), 190), max(200, breite - 150))

    maler.setOpacity(0.84)
    maler.setBrush(QColor(8, 12, 18))
    maler.setPen(Qt.NoPen)
    maler.drawRect(x0, y0, breite, hoehe)
    maler.setOpacity(1.0)
    maler.setPen(QColor(90, 190, 120))
    maler.setBrush(Qt.NoBrush)
    maler.drawRect(x0, y0, breite, hoehe)


    y = y0 + 22
    letzte_gruppe = None
    for gruppe, beschriftung, wert, zustand in eintraege:
        if gruppe != letzte_gruppe:
            if letzte_gruppe is not None:
                y += 5
            schrift_g = QFont()
            schrift_g.setPointSize(9)
            schrift_g.setBold(True)
            maler.setFont(schrift_g)
            maler.setPen(QColor(120, 170, 230))
            maler.drawText(x0 + 12, y, gruppe.upper())
            y += 21
            maler.setFont(schrift)
            letzte_gruppe = gruppe
        maler.setPen(QColor(170, 182, 195))
        maler.drawText(x0 + 16, y, beschriftung[:30])
        maler.setPen(QColor(*_OL_FARBEN.get(zustand, _OL_FARBEN["neutral"])))
        maler.drawText(x0 + 16 + werte_breite, y, wert[:70])
        y += 21
    maler.restore()

def info_takt(fenster) -> None:
    """1-s-Takt: Auftrag pruefen und Anzeige nachfuehren.

    Der DIAG-Splash stand bisher still (kein Bild = kein Neuzeichnen), dadurch
    fror auch der Sekundenzaehler des Beacons ein („2263 s alt" und zaehlt
    nicht).  Der Takt zeichnet neu, solange ein Overlay oder der DIAG-Bericht
    zu sehen ist.
    """
    from PySide6.QtCore import QTimer

    takt = QTimer(fenster)

    def tick() -> None:
        abschied_pruefen()
        meldung_pruefen()
        neu = info_auftrag_pruefen()
        if neu or info_overlay_aktiv() or getattr(fenster, "_diag_sichtbar", False):
            fenster.update()

    takt.timeout.connect(tick)
    takt.start(1000)
    fenster._info_takt_timer = takt


def main(argv: Optional[list[str]] = None) -> int:
    layout = layout_aus_argumenten(list(argv if argv is not None else sys.argv[1:]))
    app = QApplication(sys.argv[:1])
    app.setOverrideCursor(Qt.BlankCursor)
    blanking_abschalten()
    # Nachschlag: manche Sitzungen schalten DPMS beim Bildschirm-Event wieder ein.
    nachschlag = QTimer()
    nachschlag.timeout.connect(blanking_abschalten)
    nachschlag.start(300_000)
    steuerung = _Steuerung()
    schirme = QApplication.screens()
    monitor: Optional[DiagMonitor] = None
    if any(a.diag for a in layout.panels):
        # Ein Monitor für alle Fenster: fragt die Engine und misst die CPU
        monitor = DiagMonitor(layout.engine_host, layout.engine_port)
        monitor.starten()
    # Panels mit "canvas": true gehören auf die gedrehte Leinwand, alle anderen
    # in ein eigenes Fenster.  Beides gleichzeitig ist der Normalfall: PFD/ND als
    # Fenster auf Schirm 0, die ECAM-Leinwand auf Schirm 1.
    gebaut = fenster_bauen(layout, schirme, monitor, steuerung)
    fenster = [win for _, win, _ in gebaut]
    for auftrag, win, rect in gebaut:
        cfg = StreamConfig(slug=auftrag.panel, panel_id=auftrag.panel,
                           width=rect[2] or 1024, height=rect[3] or 1024,
                           fps=float(auftrag.fps), source="glassout",
                           engine_host=layout.engine_host,
                           engine_port=layout.engine_port,
                           engine_fps=auftrag.engine_fps, crop=auftrag.crop,
                           crop_remote=True)
        if auftrag.test:
            win._testbetrieb = True
            timer = steuerung.testbild_anbauen(win, auftrag.fps)
            steuerung.timer.append(timer)
        else:
            steuerung.anbauen(cfg, win)
        win.show()
        print(f"[viewer] {auftrag.panel} -> Schirm {auftrag.screen} "
              f"{rect[0]},{rect[1]} {rect[2]}x{rect[3]} pos={auftrag.position} "
              f"scale={auftrag.scale} @ {auftrag.fps} fps "
              f"von {layout.engine_host}:{layout.engine_port}", flush=True)
    leinwaende_gebaut = _leinwand_bauen(layout, steuerung, schirme, monitor)
    if not fenster and not leinwaende_gebaut:
        # Nichts zu zeigen.  Zwei sehr verschiedene Fälle:
        #  * wirklich nichts eingerichtet -> Einrichtungs-Hinweis
        #  * Panels sind eingerichtet, aber ihr Schirm fehlt -> NICHT „bitte
        #    einrichten" behaupten, sondern sagen, welcher Schirm fehlt.
        eingerichtet = bool(layout.panels)
        meldung = schirm_warnung(len(schirme)) if eingerichtet else ""
        splash = SetupFenster(adresse=eigene_ip(), meldung=meldung)
        if schirme:
            splash.setGeometry(schirme[0].geometry())
        splash.showFullScreen()
        print("[viewer] " + ("Panel-Schirm fehlt — Hinweis aktiv"
                             if eingerichtet else
                             "kein Panel eingerichtet — Einrichtungs-Hinweis aktiv"),
              flush=True)
    # Bildrate fuer den Agenten (/status -> FDC): einmal je Sekunde.
    fps_uhr = QTimer()
    fps_uhr.timeout.connect(lambda: fps_takt(steuerung))
    fps_uhr.start(1000)
    app._fps_uhr = fps_uhr
    # Live-Geometrie (Insta-Edit): 30-ms-Takt, ein stat() je Runde — der Agent
    # schreibt /tmp/fdc-live.json auf PUT /live, ohne den Dienst neu zu starten.
    live_uhr = live_takt()
    app._live_uhr = live_uhr
    # Sauber beenden, damit die Netz-Threads nicht hängen bleiben
    app.aboutToQuit.connect(steuerung.stop)
    return app.exec()


# ------------------------------------------------------- Abschiedsbildschirm
# „Windows wird heruntergefahren"-Bildschirm: Vollbild, schwarz, Titel +
# Grund.  Der Agent legt vor dem Abschalten /tmp/fdc-shutdown.json ab; der
# Viewer zeigt das Bild sofort und der Agent wartet ABSCHIED_SEK, bevor er
# wirklich abschaltet.
ABSCHIED_DATEI = Path("/tmp/fdc-shutdown.json")
ABSCHIED_SEK = 5.0
_ABSCHIED = {"gesehen": 0.0, "fenster": [], "text": "", "grund": "", "stand": 0}


class AbschiedFenster(QWidget):
    """Vollbild-Hinweis beim Herunterfahren / Neustart."""

    def __init__(self, schirm) -> None:
        super().__init__(None)
        self.setWindowFlags(Qt.FramelessWindowHint | Qt.WindowStaysOnTopHint)
        try:
            self.setGeometry(schirm.geometry())
        except Exception:                                   # noqa: BLE001
            pass
        self._punkte = 0
        self._takt = QTimer(self)
        self._takt.timeout.connect(self._weiterdrehen)
        self._takt.start(400)

    def _weiterdrehen(self) -> None:
        self._punkte = (self._punkte + 1) % 4
        self.update()

    def zeichnen(self, maler) -> None:
        from PySide6.QtGui import QColor, QFont

        maler.fillRect(self.rect(), QColor(0, 0, 0))
        breit, hoch = self.width(), self.height()
        titel_schrift = QFont()
        titel_schrift.setPointSize(max(28, int(hoch / 16)))
        maler.setFont(titel_schrift)
        maler.setPen(QColor(240, 244, 250))
        titel = _ABSCHIED["text"]
        maler.drawText(self.rect(), Qt.AlignCenter,
                       titel + "." * self._punkte)
        klein = QFont()
        klein.setPointSize(max(12, int(hoch / 46)))
        maler.setFont(klein)
        maler.setPen(QColor(150, 165, 180))
        grund = _ABSCHIED["grund"]
        unten = QRectF(0, hoch * 0.62, breit, hoch * 0.12)
        maler.drawText(unten, Qt.AlignCenter,
                       f"{_ol('sd_reason', 'Grund')}: {grund}   •   "
                       f"{_ol('sd_dont', 'Bitte nicht ausschalten')}")

    def paintEvent(self, _ereignis) -> None:                # noqa: N802
        from PySide6.QtGui import QPainter

        maler = QPainter(self)
        self.zeichnen(maler)
        maler.end()


#: „Gesperrt"-Meldung (z. B. Power-Knopf waehrend Einrichtung/Update).
MELDUNG_DATEI = Path("/tmp/fdc-meldung.json")
_MELDUNG = {"gesehen": 0.0, "fenster": [], "grund": "", "bis": 0.0}


class MeldungFenster(AbschiedFenster):
    """Vollbild-Hinweis „Gesperrt" mit Begruendung."""

    def _weiterdrehen(self) -> None:
        if _MELDUNG["bis"] and time.time() > _MELDUNG["bis"]:
            try:
                self._takt.stop()
                self.close()
            except Exception:                           # noqa: BLE001
                pass
            return
        self.update()

    def zeichnen(self, maler) -> None:                  # type: ignore[override]
        from PySide6.QtGui import QColor, QFont

        maler.fillRect(self.rect(), QColor(18, 6, 6))
        hoch = self.height()
        titel_schrift = QFont()
        titel_schrift.setPointSize(max(28, int(hoch / 16)))
        maler.setFont(titel_schrift)
        maler.setPen(QColor(245, 110, 110))
        maler.drawText(self.rect(), Qt.AlignCenter, _ol("sd_blocked", "Gesperrt"))
        klein = QFont()
        klein.setPointSize(max(12, int(hoch / 46)))
        maler.setFont(klein)
        maler.setPen(QColor(230, 235, 240))
        unten = QRectF(0, hoch * 0.62, self.width(), hoch * 0.12)
        maler.drawText(unten, Qt.AlignCenter, _MELDUNG["grund"] or
                       _ol("pw_gesperrt", "Abschalten gerade nicht moeglich — bitte warten"))


def meldung_pruefen() -> bool:
    """Gesperrt-Meldung vom Netzschalter/Agenten lesen (True = neu)."""
    try:
        daten = json.loads(MELDUNG_DATEI.read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return False
    if not isinstance(daten, dict) or not daten.get("schluessel"):
        return False
    try:
        bis = float(daten.get("bis") or 0.0)
    except (TypeError, ValueError):
        bis = 0.0
    if bis <= _MELDUNG["gesehen"] or bis <= time.time():
        return False
    _MELDUNG["gesehen"] = bis
    _MELDUNG["bis"] = bis
    schluessel = str(daten.get("schluessel"))
    try:
        _MELDUNG["grund"] = panel_lang.text(schluessel, _sprache_client()) or schluessel
    except Exception:                                   # noqa: BLE001
        _MELDUNG["grund"] = schluessel
    from PySide6.QtGui import QGuiApplication
    for schirm in QGuiApplication.screens():
        fenster = MeldungFenster(schirm)
        fenster.showFullScreen()
        fenster.raise_()
        _MELDUNG["fenster"].append(fenster)
    return True


def abschied_text(aktion: str) -> str:
    if str(aktion).lower() in ("reboot", "neustart"):
        return _ol("sd_reboot", "Wird neu gestartet")
    return _ol("sd_shutdown", "Wird heruntergefahren")


def abschied_grund(grund: str) -> str:
    tabelle = {
        "fdc": _ol("sd_by_fdc", "Auftrag vom FDC"),
        "knopf": _ol("sd_by_button", "Power-Knopf"),
        "auto": _ol("sd_by_auto", "Auto-Abschaltung"),
        "os": _ol("sd_by_os", "OS-Update"),
    }
    return tabelle.get(str(grund).lower(), _ol("sd_by_unknown", "Unbekannt"))


def abschied_pruefen() -> bool:
    """Auftrag vom Agenten lesen und das Vollbild zeigen (True = neu)."""
    try:
        daten = json.loads(ABSCHIED_DATEI.read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return False
    if not isinstance(daten, dict):
        return False
    try:
        zeit = float(daten.get("zeit") or 0.0)
    except (TypeError, ValueError):
        return False
    if zeit <= _ABSCHIED["gesehen"]:
        return False
    _ABSCHIED["gesehen"] = zeit
    _ABSCHIED["text"] = abschied_text(str(daten.get("aktion") or "poweroff"))
    _ABSCHIED["grund"] = abschied_grund(str(daten.get("grund") or ""))
    from PySide6.QtGui import QGuiApplication
    for schirm in QGuiApplication.screens():
        fenster = AbschiedFenster(schirm)
        fenster.showFullScreen()
        fenster.raise_()
        _ABSCHIED["fenster"].append(fenster)
    return True


# Der Start-Block gehoert ans DATEIENDE: als Skript laeuft Python die Datei der
# Reihe nach ab.  Stand er oberhalb der Definitionen von `abschied_pruefen`,
# `meldung_pruefen`, `AbschiedFenster` …, startete `main()` die Ereignisschleife,
# bevor diese Namen existierten — der 1-s-Takt warf dann jede Sekunde
# `NameError: name 'abschied_pruefen' is not defined` und der Abschieds- wie der
# Gesperrt-Bildschirm erschien nie.  (So ausgeliefert in 0.12.75 … 0.12.82.)
if __name__ == "__main__":
    raise SystemExit(main())
