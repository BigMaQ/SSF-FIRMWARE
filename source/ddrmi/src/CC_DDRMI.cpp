//
// CC_DDRMI.cpp — A320 DDRMI.
//
// Aufbau in Anlehnung an das Original:
//   - oben zwei DME-Anzeigen als 7-Segment (DME-L links, DME-R rechts)
//   - darunter die Kompassrose, Teilung 5 Grad, beschriftet alle 30 Grad
//   - zwei Peilzeiger (links gestrichelt, rechts doppelt)
//   - feste Lubberline oben
//
// WICHTIG (Lehre aus dem DDRMI-Projekt): `lcd` ist ein 8-Bit-Palette-Canvas.
// Grafik (Linien, Polygone) darf direkt darauf, Text NIEMALS mit drawString -
// das laesst das Panel abstuerzen. Zahlen daher immer ueber ein eigenes Sprite
// mit loadFont(), Text-Sprites brauchen ausserdem einen Parent (`&lcd`).
//
#include "CC_DDRMI.h"

#include <math.h>

#include "DDRMICommon.h"
#include "displaycanvas.h"
#include "Images/ddrmiFont.h"
#include "Sprites/z1_rle.h"
#include "Sprites/z2_rle.h"

// --- Geometrie des Instruments (480x480-Koordinaten) ------------------------
namespace {

constexpr int   CX = 240;          // Rosenmitte
constexpr int   CY = 240;          // = Rosenmitte, Rose/Zeiger/Lubber teilen sie sich
constexpr int   R_OUT = 150;       // Aussenkante = Rosenrand (Original-Pixel)
// --- Testmodus: komplettes Instrumentenbild aus dem Sim-Screenshot --------
// Als Binaerdatei eingebettet (board_build.embed_files), RGB565 + RLE.
#define DDRMI_BILD_W       480
#define DDRMI_BILD_H       480
#define DDRMI_BILD_X       0
#define DDRMI_BILD_Y       0

// Zwei getrennte Bilder: die Rose dreht, das Overlay liegt statisch darueber.
// Magenta (RGB565 0xF81F) ist der Colorkey fuer "durchsichtig" - kommt im
// Instrument nirgends vor.
#define DDRMI_COLORKEY  0xF81Fu
// 294 = Rosen-Sprite in ORIGINAL-Rasterung (Skalenring R125, 126 Farben).
// Nicht skalieren: jedes Resampling macht aus den drei Strichklassen Matsch
// (126 -> 17.102 Farben) und franst die Zahlen aus.
#define ROSE_KANTE      294          // Rosen-Sprite, Original-Pixel
#define ROSE_CX         240.0f       // Rosenmitte im Display (= CX)
#define ROSE_CY         240.0f       // (= CY)

extern const uint8_t overlay_bin_start[] asm("_binary_src_overlay_480_bin_start");
extern const uint8_t overlay_bin_end[]   asm("_binary_src_overlay_480_bin_end");
extern const uint8_t rose_bin_start[]    asm("_binary_src_rose_336_bin_start");
extern const uint8_t rose_bin_end[]      asm("_binary_src_rose_336_bin_end");
extern const uint8_t ziffern_bin_start[]  asm("_binary_src_ziffern_bin_start");
extern const uint8_t ziffern_bin_end[]    asm("_binary_src_ziffern_bin_end");

// Drehrate der Rose und der Zeiger: Grad pro 50-ms-Tick.
constexpr float DDRMI_GRAD_PRO_TICK = 6.0f;   // = 120 Grad/s
constexpr int   R_TICK_LONG = 31;  // 30-Grad-Strich (auf der Zahl)
constexpr int   R_TICK_MID = 22;   // 10-Grad-Strich (mittel)
constexpr int   R_TICK_SHORT = 15; // 5-Grad-Strich (kurz)
// R_NUM 88 statt 127: bei R_OUT=127 lagen die Zahlen exakt auf dem Skalenrand
// und wurden von den langen 30-Grad-Strichen (127 -> 101) ueberdeckt.
constexpr int   R_NUM = 104;        // Radius der Zahlen (26 px, innen unter den Strichen)
constexpr int   R_NEEDLE = 172;    // Nadelspitze (bleibt innerhalb der Skala)

// DME-Fenster: Positionen aus dem Bild gemessen (dort ist der alte Inhalt
// geschwaerzt), damit unsere Anzeigen genau in die Aussparungen fallen.
// DME-Fenster: aus DDRMI_Frame.png gemessen, auf 480x480 umgerechnet.
constexpr int   DME_Y   = 15;   // +3 px (Vorgabe Markus)
constexpr int   DME_H   = 55;
constexpr int   DME_W   = 151;
constexpr int   DME_X_L = 69;
constexpr int   DME_X_R = 271;

// Farben wie im Original: weisse Symbologie auf schwarz, Amber fuer Flags.
constexpr uint16_t WEISS  = 0xFFFF;
// Feste Marken und Lubber nicht in hartem Weiss - im Original sind sie
// gedaempft, reines 0xFFFF wirkt auf dem Panel wie ein Leuchtfleck.
constexpr uint16_t WEISS_WEICH = 0xE71C;   // ~ (232,232,232)
constexpr uint16_t GRAU   = 0x8410;
constexpr uint16_t AMBER  = 0xFDA0;  // LED-Amber
constexpr uint16_t AMBER_DIM = 0x51C0;  // Glow-Rand der LED-Segmente

// DME-Ziffern im CEO-Stil. Am Fenix-CEO-DDRMI gemessen: #FC5A30, ein
// Rot-Orange (Vermilion) - deutlich roetlicher als das Amber der Flags.
constexpr uint16_t DME_CEO     = 0xF2C5;   // rgb(246, 89, 41)
// Unbeleuchtete Segmente: im Original schwach rosa statt schwarz. Ohne diese
// Vorzeichnung wirken die Ziffern wie gezeichnete Striche, mit ihr wie ein
// echtes Plasma-Display.
constexpr uint16_t DME_CEO_OFF = 0x3842;   // rgb(57, 8, 16)   ~22 %
constexpr uint16_t DME_NEO_OFF = 0x0861;   // rgb(8, 12, 8)    kaum sichtbar
constexpr uint16_t SCHWARZ = 0x0000;

// --- Failure Flags ---------------------------------------------------------
// FCOM A320, NAVIGATION - DDRMI: "The DDRMI has also VOR/ADF flags and HDG
// flags when the associated information is not available." Angezeigt, wenn der
// VOR-/ADF-Empfaenger ausgefallen ist (dann nur die zugehoerige VOR/ADF-Flagge),
// das DDRMI selbst gestoert ist, das Heading von den ADIRS ungueltig ist oder
// die Versorgung fehlt.
//
// OFFEN (Bildreferenz fehlt noch): die exakte Lage der Flaggenfelder im
// Original. Die drei Positionen unten sind aus der Geraeteordnung abgeleitet
// (HDG im oberen Rosenfeld, VOR/ADF an der jeweiligen Zeigerseite) und
// aendern sich hier an genau einer Stelle, sobald eine Originalaufnahme
// vorliegt. Nichts davon ist geraten worden im Sinne von "sieht huebsch aus".
constexpr uint16_t FLAG_ROT = 0xE124;             // Flaggenfeld, ~ rgb(232,36,36)
constexpr int FLAG_BREITE = 96;
constexpr int FLAG_HOEHE  = 30;
constexpr int FLAG_HDG_X  = CX - FLAG_BREITE / 2;
constexpr int FLAG_HDG_Y  = CY - 110;             // oberes Rosenfeld
constexpr int FLAG_PTR1_X = CX - 150;             // links, an Zeiger 1
constexpr int FLAG_PTR1_Y = CY - FLAG_HOEHE / 2;
constexpr int FLAG_PTR2_X = CX + 54;              // rechts, an Zeiger 2
constexpr int FLAG_PTR2_Y = CY - FLAG_HOEHE / 2;

// Kurswinkel -> Bildschirmpunkt. 0 Grad ist oben, positiv im Uhrzeigersinn.
inline void pol(float cx, float cy, float radius, float grad, int16_t &x, int16_t &y)
{
    const float rad = (grad - 90.0f) * (float)M_PI / 180.0f;
    x = (int16_t)lroundf(cx + radius * cosf(rad));
    y = (int16_t)lroundf(cy + radius * sinf(rad));
}

// 7-Segment-Muster: Bit0=a(Balken oben) ... Bit6=g(Mitte)
const uint8_t SEVEN[10] = {
    0b0111111, // 0  abcdef
    0b0000110, // 1  bc
    0b1011011, // 2  abdeg
    0b1001111, // 3  abcdg
    0b1100110, // 4  bcfg
    0b1101101, // 5  acdfg
    0b1111101, // 6  acdefg
    0b0000111, // 7  abc
    0b1111111, // 8
    0b1101111  // 9  abcdfg
};

CC_DDRMI instanz;
} // namespace

CC_DDRMI ddrmi;

// ---------------------------------------------------------------------------
// 7-Segment-Ziffer aus Polygonen. Dicke t skaliert mit der Ziffernbreite, so
// bleibt der Look bei jeder Groesse gleich.
// ---------------------------------------------------------------------------

// ---------------------------------------------------------------------------
// Vorgerenderte Ziffern (src/ziffern.bin, 4-fach ueberabgetastet)
//
// Warum Sprites: Bei 31x40 px ist die Segmentdicke nur 4 px, eine 2-px-Fase
// hat darin keinen Platz - die Ziffern wirkten grob und ausgefranst. Die
// Ziffern werden deshalb 4x gross gerendert und beim Zeichnen mit Faktor
// 0.25 herunterskaliert; LovyanGFX interpoliert dabei bilinear, das glaettet
// die Kanten. Kostet im Frame nur einen Push pro Ziffer.
// ---------------------------------------------------------------------------
namespace {
constexpr int ZIFF_S       = 4;      // Ueberabtastung
constexpr int NEO_W = 31, NEO_H = 40;
constexpr int CEO_W = 45, CEO_H = 55;
constexpr uint32_t NEO_STRIDE = NEO_W * ZIFF_S * NEO_H * ZIFF_S * 2;   // 39680
constexpr uint32_t CEO_OFFSET = NEO_STRIDE * 10;

LGFX_Sprite *ziffSprite(int stil, int ziffer)
{
    static LGFX_Sprite *cache[2][10] = {{nullptr}};
    static bool versucht = false;
    if (stil < 0 || stil > 1 || ziffer < 0 || ziffer > 9) return nullptr;
    if (cache[stil][ziffer]) return cache[stil][ziffer];

    const int qw = (stil == 0 ? NEO_W : CEO_W) * ZIFF_S;
    const int qh = (stil == 0 ? NEO_H : CEO_H) * ZIFF_S;
    const uint32_t basis = (stil == 0 ? 0u : CEO_OFFSET) + (uint32_t)ziffer * NEO_STRIDE * (stil == 0 ? 1 : 2);

    auto *sp = new LGFX_Sprite(&lcd);
    sp->setPsram(true);
    sp->setColorDepth(16);
    if (!sp->createSprite(qw, qh)) { delete sp; return nullptr; }
    sp->setSwapBytes(false);

    const uint8_t *src = ziffern_bin_start + basis;
    uint16_t *dst = (uint16_t *)sp->getBuffer();
    for (int i = 0; i < qw * qh; ++i) {
        const uint16_t v = (uint16_t)src[i * 2] | ((uint16_t)src[i * 2 + 1] << 8);
        dst[i] = (uint16_t)((v >> 8) | (v << 8));   // Canvas erwartet byteswapped
    }
    cache[stil][ziffer] = sp;
    (void)versucht;
    return sp;
}
} // namespace

// Ziffer als Sprite auf den Canvas: Quelle 4x gross, Ziel in Zielgroesse.
void CC_DDRMI::pushZiffer(int x, int y, int w, int h, int ziffer, bool ceo)
{
    LGFX_Sprite *sp = ziffSprite(ceo ? 1 : 0, ziffer);
    if (!sp) { segDigit(x, y, w, h, ziffer, ceo ? DME_CEO : WEISS,
                        ceo ? DME_CEO_OFF : DME_NEO_OFF); return; }
    // auf die Zielgroesse herunterskalieren -> bilineare Glaettung
    const float zx = (float)w / (float)sp->width();
    const float zy = (float)h / (float)sp->height();
    sp->pushRotateZoom(&lcd, (float)(x + w / 2), (float)(y + h / 2),
                       0.0f, zx, zy, 0x0000u);
}

void CC_DDRMI::segDigit(int x, int y, int b, int h, int digit, uint16_t color,
                        uint16_t offColor)
{
    if (digit < 0 || digit > 9) return;
    const uint8_t m = SEVEN[digit];
    const int t  = (b * 2) / 13;         // Segmentdicke
    const int hh = h / 2;
    const int g  = t / 2;                // halbe Fase
    const int f  = t / 2;                // Fasenlaenge an den Enden
    // Waagerechte reichen von Innenkante zu Innenkante der Senkrechten
    // (b-2t). Mit b-t liefen sie UNTER das rechte Senkrechte und die Ziffer
    // wirkte rechts "durchgehend"; ausserdem waren die Segmente dann nicht
    // gleich lang.
    const int gap = t / 3;               // Luft zwischen den Segmenten
    const int L  = b - 2 * t;            // Breite der Waagerechten
    const int V  = (h - 3 * t) / 2 - gap; // Hoehe je Senkrechte

    // Ein Segment ist ein Sechseck: Rechteck plus zwei Eckdreiecke an den
    // Enden. So entstehen die 45-Grad-Schraegen des Originals - mit
    // fillRoundRect sehen die Ziffern dagegen wie aufgeblasene Balken aus.
    auto hseg = [&](int sx, int sy, int len, uint16_t c, bool lf, bool rf, bool von,
                    bool bis) {
        if (!von && !bis) return;
        const int l = lf ? f : 0;
        const int r = rf ? f : 0;
        const int mitte = sy + t / 2;
        lcd.fillRect(sx + l, sy, len - l - r, t, c);
        if (lf) lcd.fillTriangle(sx, mitte, sx + f, sy, sx + f, sy + t, c);
        if (rf) lcd.fillTriangle(sx + len, mitte, sx + len - f, sy, sx + len - f, sy + t, c);
    };
    auto vseg = [&](int sx, int sy, int len, uint16_t c, bool of, bool uf, bool von,
                    bool bis) {
        if (!von && !bis) return;
        const int o = of ? f : 0;
        const int u = uf ? f : 0;
        const int mitte = sx + t / 2;
        lcd.fillRect(sx, sy + o, t, len - o - u, c);
        if (of) lcd.fillTriangle(mitte, sy, sx, sy + f, sx + t, sy + f, c);
        if (uf) lcd.fillTriangle(mitte, sy + len, sx, sy + len - f, sx + t, sy + len - f, c);
    };

    // --- die sieben Segmente, jeweils AN und AUS ---------------------------------
    // AUS zuerst, damit die eingeschalteten darueber liegen. g ist in dieser
    // Form kuerzer (2*f), damit die vier Seitensegmente es aufnehmen koennen.
    const uint8_t aus = (uint8_t)~m & 0x7F;
    for (int pass = 0; pass < 2; ++pass) {
        const bool an = (pass == 1);
        const uint8_t mm = an ? m : aus;
        const uint16_t c = an ? color : offColor;
        if (c == 0) continue;      // kein Wert -> Segment nicht zeichnen
        (void)an;

        // g Mitte: beidseitig spitz, deshalb um f je Seite gekuerzt
        if (mm & 0b1000000) hseg(x + t, y + hh - t / 2, L, c, true, true, true, true);
        // a oben / d unten: aussen gefast
        if (mm & 0b0000001) hseg(x + t, y, L, c, true, true, true, true);
        if (mm & 0b0001000) hseg(x + t, y + h - t, L, c, true, true, true, true);
        // f/b links, e/c rechts: aussen gefast, innen (zur Mitte) spitz
        if (mm & 0b0100000) vseg(x, y + t + gap, V, c, true, false, true, true);
        if (mm & 0b0010000) vseg(x, y + hh + t / 2 + gap, V, c, false, true, true, true);
        if (mm & 0b0000010) vseg(x + b - t, y + t + gap, V, c, true, false, true, true);
        if (mm & 0b0000100) vseg(x + b - t, y + hh + t / 2 + gap, V, c, false, true, true, true);
    }
}

// ---------------------------------------------------------------------------
// Kompassrose.
//
// Aufbau: Striche und Beschriftung werden EINMALIG in das Sprite `roseVec`
// gezeichnet (ungedreht, Norden oben). Pro Frame wird nur noch dieses eine
// Sprite gedreht und gepusht.
//
// Vorher wurde bei jedem Redraw alles neu gezeichnet: 72 drawLine() plus 12
// Zahlen-Sprites mit je einem pushRotateZoom(). Das waren 12 teure Rotationen
// pro Bild - bei 20 Hz Tick brach die Darstellung zusammen und Rose samt
// Zeiger wirkten hakelig.
// ---------------------------------------------------------------------------
static LGFX_Sprite roseVec(&lcd);
static bool        roseVecOk = false;

// Kante des Rosen-Sprites: R_OUT (150) plus Luft fuer die Zahlenrotation.
// 1 = Rotationsdiagnose: Rose ohne Drehung pushen (nur zum Testen)
#define DDRMI_ROSE_TEST_OHNE_DREHUNG 0
constexpr int ROSE_VEC_KANTE = 340;
constexpr int ROSE_VEC_MITTE = ROSE_VEC_KANTE / 2;

static void zeichneVecRose()
{
    if (roseVecOk) return;
    roseVec.setPsram(true);
    roseVec.setColorDepth(16);
    if (!roseVec.createSprite(ROSE_VEC_KANTE, ROSE_VEC_KANTE)) {
        Serial.println("[ddrmi] roseVec Sprite fehlgeschlagen");
        return;
    }
    roseVec.fillSprite(SCHWARZ);

    // Grundkreis
    roseVec.drawCircle(ROSE_VEC_MITTE, ROSE_VEC_MITTE, R_OUT, WEISS);
    roseVec.drawCircle(ROSE_VEC_MITTE, ROSE_VEC_MITTE, R_OUT - 2, GRAU);

    // Teilung: alle 5 Grad ein Strich. Auf jeder Zahl (alle 30 Grad) lang,
    // auf den 10-Grad-Positionen mittel, auf 5 Grad dazwischen kurz.
    for (int d = 0; d < 360; d += 5) {
        const int rest = d % 30;
        const int typ  = (rest == 0) ? 0 : (((rest % 10) == 0) ? 1 : 2);
        const int r1 = R_OUT - (typ == 0 ? R_TICK_LONG
                            : (typ == 1 ? R_TICK_MID : R_TICK_SHORT));
        const int breite = (typ == 0) ? 3 : ((typ == 1) ? 2 : 1);
        for (int k = 0; k < breite; ++k) {
            const float versatz = (breite == 1) ? 0.0f : (k - 1) * 0.45f;
            int16_t x0, y0, x1, y1;
            pol(ROSE_VEC_MITTE, ROSE_VEC_MITTE, R_OUT, (float)d + versatz, x0, y0);
            pol(ROSE_VEC_MITTE, ROSE_VEC_MITTE, r1,    (float)d + versatz, x1, y1);
            roseVec.drawLine(x0, y0, x1, y1, (typ == 2) ? GRAU : WEISS);
        }
    }

    // Beschriftung alle 30 Grad: 0, 3, 6 ... 33 (Zehner-Grad-Schreibweise).
    // Norden traegt die "0" und wird nicht uebersprungen.
    static LGFX_Sprite zahl(&roseVec);
    zahl.setPsram(true);
    zahl.setColorDepth(8);
    zahl.createSprite(46, 30);
    zahl.loadFont(A320DDRMI24);
    constexpr float ZAHL_ZOOM = 26.0f / 24.0f;
    for (int d = 0; d < 360; d += 30) {
        char buf[4];
        snprintf(buf, sizeof(buf), "%d", d / 10);
        int16_t px, py;
        pol(ROSE_VEC_MITTE, ROSE_VEC_MITTE, R_NUM, (float)d, px, py);
        zahl.fillSprite(SCHWARZ);
        zahl.setTextColor(WEISS);
        zahl.setTextDatum(middle_center);
        zahl.drawString(buf, 23, 15);
        // Kopf nach aussen wie auf der Rose gedruckt
        // Transparenzfarbe angeben: sonst pusht das 46x30-Rechteck der Zahl
        // seinen schwarzen Hintergrund ueber die Striche darunter.
        zahl.pushRotateZoom(&roseVec, px, py, (float)d, ZAHL_ZOOM, ZAHL_ZOOM, SCHWARZ);
    }
    zahl.deleteSprite();

    roseVecOk = true;
    Serial.printf("[ddrmi] Vektor-Rose gerendert (%d px)\n", ROSE_VEC_KANTE);
}

void CC_DDRMI::drawRose()
{
    if (!roseVecOk) zeichneVecRose();
    if (!roseVecOk) return;

    // Flaeche unter den DME-Fenstern leeren, dann die Rose in EINEM Zug drehen.
    lcd.fillRect(0, DME_Y + DME_H + 6, 480, 480 - (DME_Y + DME_H + 6), SCHWARZ);
    // DIAGNOSE: ohne Rotation pushen. Bleibt das Bild dann sauber, liegt der
    // Fehler in der Rotation; bleibt es wild, ist der Sprite selbst kaputt.
    if (DDRMI_ROSE_TEST_OHNE_DREHUNG)
        roseVec.pushSprite(&lcd, CX - ROSE_VEC_MITTE, CY - ROSE_VEC_MITTE);
    else
        roseVec.pushRotateZoom(&lcd, (float)CX, (float)CY, -st.hdg, 1.0f, 1.0f, SCHWARZ);
}

// ---------------------------------------------------------------------------
// Peilzeiger: links gestrichelt (Zeiger 1), rechts doppelt (Zeiger 2).
// ---------------------------------------------------------------------------
// RLE-Dekoder: die Zeiger liegen als Lauflaengen-kodierte Graustufen im
// Flash (3 % der Rohdaten) und werden EINMAL in ein PSRAM-Sprite gepackt.
static void ddrmiRleLaden(LGFX_Sprite &spr, const uint8_t *rle, size_t rlen, int kante)
{
    int idx = 0, pos = 0;
    const int total = kante * kante;
    while (idx + 1 < (int)rlen && pos < total) {
        const int n = rle[idx];
        const uint8_t v = rle[idx + 1];
        for (int k = 0; k < n && pos < total; ++k, ++pos) {
            spr.writePixel(pos % kante, pos / kante, spr.color565(v, v, v));
        }
        idx += 2;
    }
}

// RLE (Laenge, High, Low) in ein Sprite dekodieren.
static void ddrmiRleInsSprite(LGFX_Sprite &s, const uint8_t *p, const uint8_t *e, int w, int h)
{
    if (!s.createSprite(w, h)) {
        Serial.printf("[ddrmi] Sprite %dx%d fehlgeschlagen\n", w, h);
        return;
    }
    const size_t len = (size_t)(e - p);
    const int total = w * h;
    uint16_t *buf = (uint16_t *)s.getBuffer();
    if (!buf) return;
    size_t i = 0;
    int pos = 0;
    // Direkt in den 16-Bit-Puffer schreiben (zeilenweise, keine Luecken) -
    // writePixel() schickt jeden Wert durch die Farbkonvertierung des
    // Ziel-Canvas und kam mit den RLE-Werten nicht klar.
    while (i + 2 < len && pos < total) {
        const int n = p[i];
        const uint16_t roh = ((uint16_t)p[i + 1] << 8) | p[i + 2];
        // Der Sprite-Puffer ist rgb565_2Byte, also byteswapped - die RLE-Datei
        // haelt RGB565 in Leserichtung. Ohne das Drehen liegen die Bytes kopf
        // im Puffer und alle Farben kippen (Grauschleier, Artefakte).
        const uint16_t wert = (uint16_t)((roh >> 8) | (roh << 8));
        int ende = pos + n;
        if (ende > total) ende = total;
        for (; pos < ende; ++pos) buf[pos] = wert;
        i += 3;
    }
}

// Rose (dreht) + Overlay (statisch darueber) - die LED-Anzeigen kommen in drawDme().
#define DDRMI_FARBTEST 0
#ifndef DDRMI_OVL_AN
#define DDRMI_OVL_AN  0   // 0 = ohne Rahmen-Foto (Rahmen wird gelasert)
// 0 = Vektor-Rose (Eigenvariante), 1 = Bitmap-Rose aus dem Sim-Screenshot
#define DDRMI_BITMAP_ROSE 0
#endif

void CC_DDRMI::drawBild()
{
    static LGFX_Sprite rose(&lcd);
    static LGFX_Sprite ovl(&lcd);
    static bool fertig = false;

    if (!fertig) {
        // rgb565_nonswapped statt 16: setColorDepth(16) waere rgb565_2Byte
        // (byteswapped), dann liegen die Werte kopf im Puffer und die
        // Farben kippen. Mit nonswapped passt der Puffer 1:1 zur RLE-Datei.
        // rgb565_2Byte (== setColorDepth(16)) ist der Modus des Ziel-Canvas
        // lcd und war im Farbtest v0.2.10 nachweislich farbtreu.
        rose.setPsram(true); rose.setColorDepth(16);
        ovl.setPsram(true);  ovl.setColorDepth(16);
        ddrmiRleInsSprite(rose, rose_bin_start,    rose_bin_end,    ROSE_KANTE, ROSE_KANTE);
        ddrmiRleInsSprite(ovl,  overlay_bin_start, overlay_bin_end, 480, 480);
        Serial.printf("[ddrmi] Rose %u B, Overlay %u B RLE geladen\n",
                      (unsigned)(rose_bin_end - rose_bin_start),
                      (unsigned)(overlay_bin_end - overlay_bin_start));
        fertig = true;
    }

    lcd.fillScreen(0);

#if DDRMI_FARBTEST
    // ---- FARBTEST ---------------------------------------------------------
    // Jede Reihe zeigt eine andere Stufe der Zeichenkette. Aus dem Foto laesst
    // sich ablesen, an welcher Stelle die Farben kippen.
    //  1) fillRect direkt auf den 8-Bit-Canvas
    //  2) 16-Bit-Sprite -> pushSprite auf den Canvas
    //  3) 16-Bit-Sprite -> pushRotateZoom auf den Canvas (wie die Rose)
    //  4) direkt auf das Panel (in displaycfgComposite)
    {
        static const uint16_t farbe[8] = {
            0x0000, 0xF800, 0x07E0, 0x001F, 0x07FF, 0xF81F, 0xFFE0, 0xFFFF };
        for (int i = 0; i < 8; ++i)
            lcd.fillRect(i * 60, 20, 60, 70, farbe[i]);

        static LGFX_Sprite test(&lcd);
        if (!test.getBuffer()) {
            test.setPsram(true); test.setColorDepth(16);
            test.createSprite(480, 70);
        }
        if (test.getBuffer()) {
            for (int i = 0; i < 8; ++i) test.fillRect(i * 60, 0, 60, 70, farbe[i]);
            test.pushSprite(&lcd, 0, 110);
            test.pushRotateZoom(&lcd, 240, 280, 0.0f, 1.0f, 1.0f);
        }
    }
#endif

    // Reihenfolge: Overlay zuerst, Rose DANACH darueber.
    // Der Colorkey hat nicht gegriffen (Quelle und Ziel unterschiedlich kodiert),
    // dadurch wurde das Loch als Magenta-Flaeche gemalt und verdeckte die Rose
    // vollstaendig - sichtbar als pinker Fleck ohne Rose. Statt auf den Key zu
    // bauen ist das Loch im Bildmaterial jetzt schwarz, und die Rose deckt es zu.
    if (DDRMI_OVL_AN && !DDRMI_FARBTEST && ovl.getBuffer()) {
        ovl.pushSprite(&lcd, 0, 0);
    }
    // Rose: dreht gegen den Heading (Steuerkurs 90 -> "9" steht oben)
    if (!DDRMI_FARBTEST && rose.getBuffer()) {
        // Die Ecken sind schwarz und treffen das geschwaerzte Loch.
        rose.pushRotateZoom(&lcd, ROSE_CX, ROSE_CY, -st.hdg, 1.0f, 1.0f);
    }
}

void CC_DDRMI::drawNeedles()
{
    // Zeiger sind vorgerenderte Sprites mit Antialiasing - wie im ISIS.
    // Vorher wurden sie mit drawLine/fillTriangle gezeichnet, das ergab
    // Treppchen ("ASCII-Art"). Drehung ueber pushRotateZoom mit
    // Transparenz-Parameter: Schwarz (0x0000) wird nicht geschrieben,
    // die Rose bleibt also sichtbar.
    static LGFX_Sprite z1(&lcd), z2(&lcd);
    static bool init = false;
    if (!init) {
        const int k1 = DDRMI_Z_Z1_SIZE, k2 = DDRMI_Z_Z2_SIZE;
        z1.setPsram(true); z1.setColorDepth(16); z1.createSprite(k1, k1);
        z2.setPsram(true); z2.setColorDepth(16); z2.createSprite(k2, k2);
        if (z1.getBuffer() && z2.getBuffer()) {
            z1.fillScreen(0); z2.fillScreen(0);
            ddrmiRleLaden(z1, DDRMI_Z_Z1_RLE, DDRMI_Z_Z1_RLEN, k1);
            ddrmiRleLaden(z2, DDRMI_Z_Z2_RLE, DDRMI_Z_Z2_RLEN, k2);
        }
        init = true;
    }
    if (!z1.getBuffer() || !z2.getBuffer()) return;

    const uint16_t TRANSP = 0x0000;
    // WICHTIG: Die Rose ist bereits um -hdg gedreht, oben steht also das
    // aktuelle Heading. Der Zeiger muss deshalb RELATIV zur Rose gedreht
    // werden: Display-Winkel = Peilung - Heading. Mit dem absoluten Wert
    // landet er auf der falschen Rosenmarke (gemessen: QDM 264.8 bei hdg 84.8
    // ergab Marke "35" statt "27").
    // FCOM: "As long as the VOR/ADF flag is shown ... the associated bearing
    // pointer remains at the last valid position, or into the horizontal
    // line." 270 Grad = 9 Uhr = Waagerechte nach links.
    const float ziel1 = (!st.valid1 && zeigerWaagerechtBeiFlag) ? 270.0f : st.brg1;
    const float ziel2 = (!st.valid2 && zeigerWaagerechtBeiFlag) ? 270.0f : st.brg2;
    const float rel1 = ziel1 - st.hdg;
    const float rel2 = ziel2 - st.hdg;
    z1.pushRotateZoom(&lcd, (float)CX, (float)CY, rel1, 1.0f, 1.0f, TRANSP);
    z2.pushRotateZoom(&lcd, (float)CX, (float)CY, rel2, 1.0f, 1.0f, TRANSP);
}

// Feste Lubberline oben ueber der Rose.
void CC_DDRMI::drawLubber()
{
    // Statische Indexmarken alle 45 Grad am Rosenrand. Sie gehoeren zum Rahmen,
    // nicht zur Rose und drehen deshalb NICHT mit (deshalb ausserhalb drawBild).
    // 0/45/90/135/180/225/270/315 Grad = die 8 Originalpositionen.
    const int16_t rSpitze = R_OUT + 3;   // Spitze zeigt nach innen
    const int16_t rBasis  = R_OUT + 15;
    for (int i = 0; i < 8; ++i) {
        const float w = (float)i * 45.0f;
        int16_t sx, sy, lx, ly, rx, ry;
        pol(CX, CY, rSpitze,      w,         sx, sy);
        pol(CX, CY, rBasis,       w - 3.6f,  lx, ly);
        pol(CX, CY, rBasis,       w + 3.6f,  rx, ry);
        lcd.fillTriangle(sx, sy, lx, ly, rx, ry, WEISS_WEICH);
    }
}

// ---------------------------------------------------------------------------
// Zwei DME-Anzeigen als 7-Segment. Format: 4 Ziffern + Dezimalpunkt, wobei der
// Punkt eine Ziffernstelle mitnutzt (wie im Original).
// ---------------------------------------------------------------------------
void CC_DDRMI::drawDme()
{
    // Zwei Stile, umschaltbar per CFG:dme_style (persistiert im NVS):
    //   0 = NEO: 4 Stellen, weiss,   "000.0"  - Punkt immer sichtbar
    //   1 = CEO: 3 Stellen, amber,   "12.3"   unter 100
    //                                "123"    ab 100, Punkt ausgeblendet
    const bool ceo   = (displaycfgDmeStyle() == 1);
    const int  nStell = ceo ? 3 : 4;
    // CEO hat nur drei Stellen, deshalb ist Platz fuer groessere Ziffern:
    // 3x44 + 2x9 = 150 passt in die 151 px breiten DME-Fenster.
    const int  ziel_w = ceo ? 44 : 31;
    const int  ziel_h = ceo ? 54 : 40;

    struct { int x; float wert; int32_t gueltig; } felder[2] = {
        { DME_X_L, st.dme1, st.dmeV1 },
        { DME_X_R, st.dme2, st.dmeV2 },
    };

    const int digit_w = ziel_w, digit_h = ziel_h;
    const int gap     = 9;
    // Farbe fuer die Striche im Inop-Fall und den Dezimalpunkt. Die Ziffern
    // selbst bringen ihre Farbe im Sprite mit.
    const uint16_t farbe = ceo ? DME_CEO : WEISS;
    const int y0      = DME_Y + (DME_H - digit_h) / 2;

    const bool rollen = displaycfgTurnAnim();
    const uint32_t jetzt = millis();
    const bool rollTick = rollen && (jetzt - st.rollMs >= 45);
    if (rollTick) st.rollMs = jetzt;

    for (int k = 0; k < 2; ++k) {
        auto &f = felder[k];
        const int x0 = f.x + (DME_W - (nStell * digit_w + (nStell - 1) * gap)) / 2;

        // Fenster leeren: segDigit() zeichnet nur AN-Segmente und loescht nie.
        lcd.fillRect(f.x, DME_Y, DME_W, DME_H, SCHWARZ);

        if (!f.gueltig) {
            for (int i = 0; i < 3; ++i) {
                lcd.fillRect(x0 + i * (digit_w + gap), y0 + digit_h / 2 - 2,
                             digit_w, 4, farbe);
            }
            st.ziffer[k][0] = st.ziffer[k][1] = st.ziffer[k][2] = st.ziffer[k][3] = -1;
            continue;
        }

        float v = f.wert;
        if (v < 0) v = 0;
        if (v > 999.9f) v = 999.9f;
        // FCOM: "When the station is at less than 1 NM, 0 is shown."
        if (v < 1.0f) v = 0.0f;

        // Stellen bauen. FCOM A320: "The counters indicate distances in NM when
        // the station is at more than 20 NM, 1/10th of NM when the station is
        // at less than 20 NM."  Also zwei Zahlenformate, nicht ein Format mit
        // wanderndem Punkt: >= 20 NM ganze NM ("45", "123"), < 20 NM Zehntel
        // ("12.3", "5.4").  Fuehrende Nullen bleiben dunkel - eine 45 NM wird
        // nicht als "045" angezeigt.
        int ziel[5];
        bool leer[5] = {false, false, false, false, false};
        int punktNach = -1;                 // Index der Stelle, hinter der der Punkt sitzt
        if (ceo) {
            if (v >= 20.0f) {
                const int nm = (int)(v + 0.5f);
                ziel[0] = (nm / 100) % 10;
                ziel[1] = (nm / 10)  % 10;
                ziel[2] =  nm        % 10;
                leer[0] = (nm < 100);
                leer[1] = (nm < 10);
            } else {
                const int zehntel = (int)(v * 10.0f + 0.5f);
                ziel[0] = (zehntel / 100) % 10;
                ziel[1] = (zehntel / 10)  % 10;
                ziel[2] =  zehntel        % 10;
                leer[0] = (zehntel < 100);   // unter 10 NM: fuehrende Null aus
                punktNach = 1;
            }
        } else {
            const int zehntel = (int)(v * 10.0f + 0.5f);
            ziel[0] = (zehntel / 1000) % 10;
            ziel[1] = (zehntel / 100)  % 10;
            ziel[2] = (zehntel / 10)   % 10;
            ziel[3] =  zehntel         % 10;
            punktNach = 2;                   // Punkt vor der letzten Stelle
        }

        for (int i = 0; i < nStell; ++i) {
            // Roll-Effekt: Zaehlwerk. Die angezeigte Ziffer laeuft in
            // Einerschritten auf den Zielwert zu, statt zu springen.
            int8_t &akt = st.ziffer[k][i];
            if (leer[i]) {                   // Stelle bleibt dunkel
                akt = -1;
                if (i == punktNach) {
                    const int dx = x0 + i * (digit_w + gap);
                    lcd.fillRect(dx + digit_w + 2, y0 + digit_h - 7, 5, 5, farbe);
                }
                continue;
            }
            if (akt < 0 || !rollen) {
                akt = (int8_t)ziel[i];
            } else if (rollTick && akt != ziel[i]) {
                // kuerzester Weg im Ziffernring 0..9
                int d = (ziel[i] - akt + 10) % 10;
                akt = (int8_t)((akt + (d <= 5 ? 1 : 9)) % 10);
            }
            const int dx = x0 + i * (digit_w + gap);
            pushZiffer(dx, y0, digit_w, digit_h, akt, ceo);
            if (i == punktNach) {
                lcd.fillRect(dx + digit_w + 2, y0 + digit_h - 7, 5, 5, farbe);
            }
        }
    }
    // Beschriftung NICHT selbst zeichnen - DME-1/DME-2 steht im Bild.
}

// ---------------------------------------------------------------------------
// ---------------------------------------------------------------------------
// Failure Flags
// ---------------------------------------------------------------------------
void CC_DDRMI::flagge(int x, int y, const char *text, uint16_t farbe)
{
    static LGFX_Sprite feld(&lcd);
    static bool init = false;
    if (!init) {
        feld.setPsram(true);
        feld.setColorDepth(8);
        feld.createSprite(FLAG_BREITE, FLAG_HOEHE);
        feld.loadFont(A320DDRMI24);
        init = true;
    }
    if (!feld.getBuffer()) return;
    feld.fillSprite(farbe);
    feld.setTextColor(SCHWARZ);
    feld.setTextDatum(top_left);
    feld.drawString(text, 6, 1);
    feld.pushSprite(&lcd, x, y);
}

void CC_DDRMI::drawFlags()
{
    // HDG-Flagge: Heading von den ADIRS ungueltig
    if (!st.hdgV) flagge(FLAG_HDG_X, FLAG_HDG_Y, "HDG", FLAG_ROT);
    // VOR/ADF-Flagge je Zeiger; die Beschriftung folgt dem Wahlschalter
    // (0 = VOR, 1 = ADF) - so wie der Zeiger selbst.
    if (!st.valid1) flagge(FLAG_PTR1_X, FLAG_PTR1_Y, st.sel1 ? "ADF" : "VOR", FLAG_ROT);
    if (!st.valid2) flagge(FLAG_PTR2_X, FLAG_PTR2_Y, st.sel2 ? "ADF" : "VOR", FLAG_ROT);
}

void CC_DDRMI::begin()
{
    needRedraw = true;
    roseDirty  = true;
}

void CC_DDRMI::blank()
{
    st.rawHdg = st.hdg = 0;
    st.rawBrg1 = st.brg1 = 0;
    st.rawBrg2 = st.brg2 = 0;
    st.rawDme1 = st.dme1 = 0;
    st.rawDme2 = st.dme2 = 0;
    st.sel1 = st.sel2 = 0;
    st.valid1 = st.valid2 = 1;
    st.dmeV1 = st.dmeV2 = 1;
    st.hdgV = 1;
    needRedraw = true;
    roseDirty  = true;
}

void CC_DDRMI::setDsp(int index, float value, int32_t ivalue)
{
    switch (index) {
        case DDRMI_DSP_HDG:    st.rawHdg  = value; break;
        // A:NAV RADIAL liefert das Radial, auf dem wir stehen - also die
        // Peilung VOM Sender ZU uns (QDR). Der Zeiger soll aber zum Sender
        // zeigen (QDM), darum +180. A:NAV MAGNETIC BEARING waere direkter,
        // liefert im Sim aber 0 und haengt am TOFROM-Flag.
        case DDRMI_DSP_BRG1:   st.rawBrg1 = fmodf(value + 180.0f, 360.0f); break;
        case DDRMI_DSP_BRG2:   st.rawBrg2 = fmodf(value + 180.0f, 360.0f); break;
        case DDRMI_DSP_DME1:   st.rawDme1 = value; break;
        case DDRMI_DSP_DME2:   st.rawDme2 = value; break;
        case DDRMI_DSP_SEL1:   st.sel1    = ivalue; break;
        case DDRMI_DSP_SEL2:   st.sel2    = ivalue; break;
        case DDRMI_DSP_VALID1: st.valid1  = ivalue; break;
        case DDRMI_DSP_VALID2: st.valid2  = ivalue; break;
        case DDRMI_DSP_DMEV1:  st.dmeV1   = ivalue; break;
        case DDRMI_DSP_DMEV2:  st.dmeV2   = ivalue; break;
        case DDRMI_DSP_HDGV:   st.hdgV    = ivalue; break;
        default: break;
    }
}

// ---------------------------------------------------------------------------
// Glaettung: Zeiger und Rose drehen stetig, nicht sprungweise - gleiche
// Mechanik wie die Speed-/Alt-Tapes im DDRMI (smoothAngle/smoothInput).
// ---------------------------------------------------------------------------
void CC_DDRMI::update()
{
    // Glaettung MUSS vor dem Testmodus laufen: setDsp() schreibt nur die
    // raw-Werte, drawDme() liest dme1/dme2. Stand das return davor, blieben
    // die Anzeigen ewig auf dem Startwert (000.0) stehen.
    // alpha 0.12 statt 0.25: bei 20 Hz Tick war ein 15-Grad-Sprung nach 4
    // Ticks (200 ms) durch - das sieht wie ein Sprung aus, nicht wie Drehen.
    // 0.12 ergibt ~10 Ticks (500 ms) Nachlauf.
    // Begrenzte Drehrate statt Exponentialkurve: 20-Hz-Tick x 6 Grad =
    // 120 Grad/s. Ein 30-Grad-Sprung (3 -> 6) laeuft damit in 250 ms durch,
    // ein Kurswechsel 300 -> 0 (kuerzester Weg 60 Grad) in 500 ms.
    // Nicht megalahm, aber auch nicht sprunghaft - wie ein angetriebenes RMI.
    st.hdg  = ddrmiSchrittZu(st.rawHdg,  st.hdg,  DDRMI_GRAD_PRO_TICK);
    st.brg1 = ddrmiSchrittZu(st.rawBrg1, st.brg1, DDRMI_GRAD_PRO_TICK);
    st.brg2 = ddrmiSchrittZu(st.rawBrg2, st.brg2, DDRMI_GRAD_PRO_TICK);
    st.dme1 = smoothInput(st.rawDme1, st.dme1, 0.25f, 0.05f);
    st.dme2 = smoothInput(st.rawDme2, st.dme2, 0.25f, 0.05f);

    // Bitmap-Rose (aus dem Sim-Screenshot) ist deaktiviert: sie hat die alten
    // Zeiger und das "VOR" eingebacken, die mitdrehen und fuer Verwirrung sorgen.
    // Stattdessen die selbst gezeichnete Vektor-Rose - nicht perfekt, aber
    // sauber getrennt: Rose dreht, Zeiger drehen unabhaengig, Marken stehen fest.
    if (DDRMI_BITMAP_ROSE) {
        drawBild();
        drawDme();
        drawLubber();
        drawNeedles();
        drawFlags();
        return;
    }

    // Nur zeichnen, was sich wirklich bewegt hat. Vorher rief BEIDE Zweige
    // drawRose() auf - die Optimierung war wirkungslos und jeder 50-ms-Tick
    // kostete eine Rosen- plus zwei Zeigerrotationen.
    const bool roseNeu = (fabsf(st.hdg - lastDrawnHdg) > 0.10f) || roseDirty
                      || needRedraw;
    // Wird die Rose neu gepusht, deckt sie die Zeiger zu -> die muessen mit.
    const bool zeigerNeu = roseNeu
                        || (fabsf(st.brg1 - lastDrawnBrg1) > 0.10f)
                        || (fabsf(st.brg2 - lastDrawnBrg2) > 0.10f);

    // JEDEN Tick alles zeichnen. main.cpp komponiert nur bei changed(), aber
    // der Canvas wird an mehreren Stellen geleert - ein Element auszulassen
    // heisst also: entweder ein alter Zeiger bleibt stehen (zieht nach) oder
    // das Element fehlt komplett (Rose weg). Die Einsparung muss im Baustein
    // stecken, nicht im Weglassen.
    (void)roseNeu;
    (void)zeigerNeu;
    drawRose();
    drawLubber();
    lastDrawnHdg  = st.hdg;
    lastDrawnBrg1 = st.brg1;
    lastDrawnBrg2 = st.brg2;
    roseDirty = false;
    drawNeedles();
    drawFlags();
    drawDme();
    needRedraw = false;
}

void CC_DDRMI::drawDiagBadge(bool on)
{
    static LGFX_Sprite badge(&lcd);
    static bool init = false;
    if (!init) {
        badge.setPsram(true);
        badge.setColorDepth(8);
        badge.createSprite(76, 27);
        badge.loadFont(A320DDRMI24);
        init = true;
    }
    badge.fillSprite(SCHWARZ);
    if (on) {
        badge.setTextColor(AMBER);
        badge.setTextDatum(top_left);
        badge.drawString("DIAG", 0, 0);
    }
    // DIAG weiter nach rechts: Rosenrand liegt bei 240+150 = 390, das Badge
    // sass bei 264 und damit mitten im Skalenring. 344 haelt es aussen vorbei.
    badge.pushSprite(&lcd, 344, 422);
}

const char *CC_DDRMI::identString()
{
    static char buf[48];
    snprintf(buf, sizeof(buf), "DD-DDRMI v%s", DDRMI_FW_VERSION);
    return buf;
}
