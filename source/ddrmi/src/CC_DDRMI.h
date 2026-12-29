#pragma once
//
// CC_DDRMI.h — A320 DDRMI (Digital Distance Radio Magnetic Indicator).
//
// Aufbau des Instruments (nach dem Original):
//   - oben zwei DME-Anzeigen (DME-L links, DME-R rechts), 7-Segment
//   - darunter die drehbare Kompassrose mit 5-Grad-Teilung,
//     Beschriftung alle 30 Grad in Zehnergrad-Schreibweise (3, 6, 9, 12, ...)
//   - zwei Peilzeiger: links gestrichelt (VOR1/ADF1), rechts doppelt (VOR2/ADF2)
//   - feste Lubberline oben
//
// Gezeichnet wird in das 480x480-Kompositions-Canvas (`lcd`); die Ausgabe
// skaliert displaycfgComposite(). Text NIE direkt auf lcd zeichnen - lcd ist
// ein 8-Bit-Palette-Sprite, drawString() fuehrt dort zum Absturz. Deshalb
// laufen alle Ziffern und Zahlen ueber Sprites mit loadFont().
//
#include <Arduino.h>
#include <LovyanGFX.hpp>

#include "proto.h"

class CC_DDRMI {
public:
    // Lesezugriff auf die angezeigten Werte. State/st liegen im private-Teil,
    // main.cpp braucht die Werte aber fuer die Aenderungserkennung: ohne sie
    // prueft changed() nur die ISIS-Felder (pitch/bank/speed/alt), die hier
    // immer 0 bleiben - und komponiert dann nur bei forceRedraw.
    float kurs()  const { return st.hdg; }
    float peil1() const { return st.brg1; }
    float peil2() const { return st.brg2; }
    float dist1() const { return st.dme1; }
    float dist2() const { return st.dme2; }
    void begin();

    // Werte aus dem DSP-Frame uebernehmen (Rohwerte, ungeglaettet).
    void setDsp(int index, float value, int32_t ivalue);

    // Glaettung + Neuzeichnen. Pro Frame aufrufen.
    void update();
    void drawBild();

    // Vollstaendiges Neuzeichnen erzwingen (nach Konfigurationswechsel).
    void forceRedraw() { needRedraw = true; }

    // Werkstatt-Kommandos: BLANK setzt alle Werte auf Startwerte.
    void blank();

    // Diagnose-Kennzeichnung (Panel-Monitor), wie beim DDRMI.
    void drawDiagBadge(bool on);

    // Kurzinfo fuer IDENT/VER.
    const char *identString();

private:
    void drawRose();
    void drawNeedles();
    void drawDme();
    void drawLubber();
    void drawFlags();
    // Eine Flagge: farbiges Feld mit Text (Sprite, weil drawString auf dem
    // Palette-Canvas abstuerzt - gleiche Mechanik wie drawDiagBadge).
    void flagge(int x, int y, const char *text, uint16_t farbe);

    // 7-Segment-Ziffer im Rechteck (x,y,b,h) mit Segmentdicke t.
    void pushZiffer(int x, int y, int w, int h, int ziffer, bool ceo);
    void segDigit(int x, int y, int b, int h, int digit, uint16_t color,
                  uint16_t offColor = 0);

    // Zustand: Roh (vom FDC) und geglaettet (gezeichnet).
    struct State {
        float rawHdg = 0, hdg = 0;
        float rawBrg1 = 0, brg1 = 0;
        float rawBrg2 = 0, brg2 = 0;
        float rawDme1 = 0, dme1 = 0;
        float rawDme2 = 0, dme2 = 0;
        int32_t sel1 = 0, sel2 = 0;
        int32_t valid1 = 1, valid2 = 1;
        int32_t dmeV1 = 1, dmeV2 = 1;
        int32_t hdgV = 1;
        // Ziffernstand je Stelle fuer den Roll-Effekt. -1 = noch nicht
        // gesetzt, dann wird ohne Animation direkt aufgesetzt.
        int8_t  ziffer[2][4] = {{-1,-1,-1,-1},{-1,-1,-1,-1}};
        uint32_t rollMs = 0;
    } st;

    // FCOM A320 (NAVIGATION - DDRMI): solange die VOR/ADF-Flagge steht, bleibt
    // der zugehoerige Zeiger "at the last valid position, or into the
    // horizontal line" - welches von beidem, haengt an der Flugzeugausstattung.
    // true  = Waagerechte (9 Uhr), false = letzte gueltige Peilung halten.
    bool zeigerWaagerechtBeiFlag = true;

    bool needRedraw = true;
    bool roseDirty  = true;   // Rose muss neu gezeichnet werden (Heading geaendert)
    float lastDrawnHdg = -9999.0f;
    // Stand der zuletzt gezeichneten Peilungen: verhindert, dass die teuren
    // Zeiger-Rotationen (2x 240x240 mit Alpha) in jedem Tick laufen.
    float lastDrawnBrg1 = -9999.0f;
    float lastDrawnBrg2 = -9999.0f;
};

extern CC_DDRMI ddrmi;
