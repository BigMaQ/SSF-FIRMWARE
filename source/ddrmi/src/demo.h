#pragma once
//
// demo.h — Werkstatt-Kommandos fuer das DDRMI-Panel.
//
// Alle drei laufen ueber UDP (Panel-Monitor im FDC) und ueber die
// USB-Konsole:
//
//   BLANK  — alle angezeigten Werte auf Startwerte zuruecksetzen
//   RESET  — Panel neu booten
//   SHOW   — 60 s Show-Lauf: DME-1 Anflug (Entfernung sinkt), DME-2 Abflug
//            (steigt), Rose dreht einmal herum, beide Peiler wandern.
//
#include "Arduino.h"

// Alle Werte auf Startwerte (Airspeed 0, Altitude 0, Lage waagerecht,
// QNH 1013, LS aus). Beendet einen laufenden SHOW-Durchlauf.
void demoBlank();

// Panel neu starten. Kehrt nicht zurueck.
void demoReboot();

// Show-Lauf starten (60 s). Laeuft einmal ab und endet danach von selbst.
void demoStartShow(uint32_t nowMs);

// Laeuft gerade ein Demo-Flug?
bool demoShowActive(uint32_t nowMs);

// Pro Frame aufrufen: ueberschreibt waehrend des Demo-Flugs die Werte, die
// vom FDC kommen. Vor ddrmi.update() aufrufen.
void demoTick(uint32_t nowMs);
