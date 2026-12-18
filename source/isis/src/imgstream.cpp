//
// imgstream.cpp — Bildstrom-Empfaenger fuer das ISIS-Panel.
//
// Datenweg:  GlassOut (Sim)  ->  FDC infra/panel_stream.py  ->  UDP 5007  ->  hier
//
// Warum eigener Puffer in PSRAM und kein Canvas: `lcd` ist ein
// LGFX_Sprite mit 8-Bit-Palette (displaycanvas.h). Ein JPEG da hinein
// gezeichnet wird auf 256 Farben eingedampft und sieht als Foto wie Matsch
// aus. Deshalb decode -> RGB565-Framebuffer (PSRAM) -> lcdPanel.pushImage().
//
// Takt: JPEGDEC mit MCU-Callback, Zeile fuer Zeile in den Framebuffer.
// 480x480 braucht ~35-60 ms je Bild; das reicht fuer 10-15 fps, mehr gibt
// WLAN + Dekoder auf dem S3 nicht her.
//
#include "imgstream.h"

#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

#include <Arduino.h>
#include <JPEGDEC.h>
#include <WiFi.h>
#include <WiFiUdp.h>
#include <esp_heap_caps.h>
#include <string.h>

#include "displaycanvas.h"  // lcdPanel
#include "net.h"            // netOtaInProgress()

namespace {

constexpr uint16_t STREAM_PORT      = 5007;
constexpr size_t   HDR_LEN          = 21;     // siehe Spec Abschnitt 4
constexpr size_t   MAX_CHUNKS       = 128;    // 128 * 1200 = 153600 Byte
constexpr uint32_t FRAME_TIMEOUT_MS = 200;    // unvollstaendig -> verwerfen
// 2 s statt 500 ms: bei 6-8 fps mit Funkaussetzern fiel das Panel sonst im
// Sekundentakt aufs lokale Zeichnen zurueck und flackerte zwischen Stream und
// ISIS-Grafik hin und her ("zwei Anzeigen kaempfen").
constexpr uint32_t WATCHDOG_MS      = 2000;   // kein Bild/Chunk -> lokal zeichnen

WiFiUDP g_udp;
bool    g_started   = false;
bool    g_mode      = false;
uint32_t g_lastShow = 0;      // millis() des letzten gezeichneten Bildes
uint32_t g_frames   = 0;
uint32_t g_dropped  = 0;
uint32_t g_badCrc   = 0;
uint32_t g_decodeMs = 0;
uint32_t g_fps      = 0;
uint32_t g_fpsMark  = 0;
uint32_t g_fpsCount = 0;
uint16_t g_lastW    = 0;
uint16_t g_lastH    = 0;

uint16_t *g_fb    = nullptr;   // RGB565, IMGSTREAM_PANEL_W * IMGSTREAM_PANEL_H
uint8_t  *g_jpeg  = nullptr;   // Reassembly-Puffer (JPEG)

// --- Reassembly-Zustand ---------------------------------------------------
bool     g_have      = false;
uint32_t g_frameId   = 0;
uint16_t g_cnt       = 0;
uint16_t g_w         = 0;
uint16_t g_h         = 0;
uint32_t g_crc       = 0;
uint32_t g_len       = 0;      // bereits angekommene Nutzlast-Bytes
uint64_t g_seen[2]   = {0, 0}; // Bitmap der Chunks (bis 128)
volatile uint32_t g_lastChunk = 0;   // Task schreibt, Hauptloop liest (Watchdog)
// Sekunden-Zaehler fuer die Diagnosezeile: ohne die sieht man nur "Modus an" und
// raetselt, ob Chunks ankommen, die CRC kippt oder JPEGDEC scheitert.
uint32_t g_dbgChunks   = 0;
uint32_t g_dbgComplete = 0;
uint32_t g_dbgDecFail  = 0;
uint32_t g_dbgDropped  = 0;
uint32_t g_dbgBadCrc   = 0;
uint32_t g_dbgStaged   = 0;

// Doppelpuffer + Empfangs-Task -----------------------------------------------
// Das Dekodieren samt LCD-Push kostet ~100 ms (460 KB ueber SPI). Laeuft der
// Empfang im selben Loop, ist der UDP-Puffer in dieser Zeit voll und rund 90 %
// der Chunks verfallen. Also: Core 0 pumpt nur Chunks und reassembliert, der
// Hauptloop dekodiert das fertige Bild aus dem zweiten Puffer.
// Drei Zeiger, kein Kopieren: der Empfangs-Task reassembliert in `g_rx`, gibt den
// fertigen Puffer per Zeigertausch an den Hauptloop (`g_draw`) und bekommt den
// freigegebenen zurueck (`g_frei`). Ein memcpy von 20-40 kB im kritischen
// Abschnitt sperrt auf Core 0 die Interrupts fuer Millisekunden - genau so wurde
// das WLAN taub und 90 % der Chunks gingen verloren.
uint8_t *g_rx     = nullptr;   // Reassembly-Ziel (nur Task)
uint8_t *g_draw   = nullptr;   // fertig, wartet auf den Hauptloop
uint8_t *g_frei   = nullptr;   // frei fuer die naechste Reassembly
size_t   g_drawLen = 0;
portMUX_TYPE g_jobMux = portMUX_INITIALIZER_UNLOCKED;
TaskHandle_t g_rxTask = nullptr;

JPEGDEC g_jpg;

// --- CRC32 (identisch zu zlib.crc32 im FDC) -------------------------------
uint32_t g_crcTab[256];

void crcInit()
{
    for (uint32_t i = 0; i < 256; ++i) {
        uint32_t c = i;
        for (int k = 0; k < 8; ++k) c = (c & 1) ? (0xEDB88320u ^ (c >> 1)) : (c >> 1);
        g_crcTab[i] = c;
    }
}

uint32_t crc32Of(const uint8_t *d, size_t n)
{
    uint32_t c = 0xFFFFFFFFu;
    for (size_t i = 0; i < n; ++i) c = g_crcTab[(c ^ d[i]) & 0xFF] ^ (c >> 8);
    return c ^ 0xFFFFFFFFu;
}

uint16_t rd16(const uint8_t *p) { return (uint16_t)(p[0] | (p[1] << 8)); }
uint32_t rd32(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

// --- Zeichnen -------------------------------------------------------------
int drawMcu(JPEGDRAW *pDraw)
{
    const int x0 = pDraw->x;
    int y0 = pDraw->y;
    const int w = pDraw->iWidth;
    const int h = pDraw->iHeight;
    const uint16_t *src = pDraw->pPixels;

    for (int y = 0; y < h; ++y) {
        const int dy = y0 + y;
        if (dy < 0 || dy >= IMGSTREAM_PANEL_H) continue;
        int dx = x0;
        if (dx < 0) {
            src -= dx;
            dx = 0;
        }
        const int maxW = IMGSTREAM_PANEL_W - dx;
        if (maxW <= 0) continue;
        const int n = (w < maxW) ? w : maxW;
        memcpy(&g_fb[dy * IMGSTREAM_PANEL_W + dx], src, (size_t)n * 2);
        src += w;
    }
    return 1;
}

void clearAround(int w, int h, int offX, int offY)
{
    if (offY > 0) memset(g_fb, 0, (size_t)offY * IMGSTREAM_PANEL_W * 2);
    for (int y = 0; y < h; ++y) {
        uint16_t *row = &g_fb[(offY + y) * IMGSTREAM_PANEL_W];
        if (offX > 0) memset(row, 0, (size_t)offX * 2);
        const int rechts = IMGSTREAM_PANEL_W - offX - w;
        if (rechts > 0) memset(&row[offX + w], 0, (size_t)rechts * 2);
    }
    const int unten = IMGSTREAM_PANEL_H - offY - h;
    if (unten > 0)
        memset(&g_fb[(offY + h) * IMGSTREAM_PANEL_W], 0, (size_t)unten * IMGSTREAM_PANEL_W * 2);
}

bool decodeAndShow(const uint8_t *jpeg, size_t len)
{
    if (!g_fb) return false;

    const uint32_t t0 = millis();
    if (!g_jpg.openRAM((uint8_t *)jpeg, (int)len, drawMcu)) return false;
    g_jpg.setPixelType(RGB565_LITTLE_ENDIAN);

    int nw = g_jpg.getWidth();
    int nh = g_jpg.getHeight();
    if (nw <= 0 || nh <= 0) {
        g_jpg.close();
        return false;
    }

    // Der FDC liefert bereits die Panelgroesse. Ist das Quellbild groesser,
    // dekodieren wir eine Stufe kleiner - ein 768er JPEG auf 480 zu quetschen
    // kostet sonst Rechenzeit ohne Gewinn.
    uint8_t opts = 0;
    if ((nw > IMGSTREAM_PANEL_W || nh > IMGSTREAM_PANEL_H) &&
        (nw >= IMGSTREAM_PANEL_W * 2 || nh >= IMGSTREAM_PANEL_H * 2)) {
        opts = JPEG_SCALE_HALF;
    }

    const int offX = 0;
    const int offY = 0;
    if (g_lastW != (uint16_t)nw || g_lastH != (uint16_t)nh) {
        clearAround(nw >> (opts == JPEG_SCALE_HALF ? 1 : 0),
                    nh >> (opts == JPEG_SCALE_HALF ? 1 : 0), offX, offY);
        g_lastW = (uint16_t)nw;
        g_lastH = (uint16_t)nh;
    }

    const int ok = g_jpg.decode(offX, offY, opts);
    g_jpg.close();
    if (ok != 1) return false;

    lcdPanel.pushImage(0, 0, IMGSTREAM_PANEL_W, IMGSTREAM_PANEL_H, g_fb);

    g_decodeMs = millis() - t0;
    g_lastShow = millis();
    g_frames++;
    g_fpsCount++;
    return true;
}

void resetFrame()
{
    g_have = false;
    g_len  = 0;
    g_seen[0] = g_seen[1] = 0;
}

bool frameComplete()
{
    const uint16_t need = g_cnt;
    for (uint16_t i = 0; i < need; ++i) {
        const uint64_t bit = 1ULL << (i & 63);
        if (!(g_seen[i >> 6] & bit)) return false;
    }
    return true;
}

void handleChunk(const uint8_t *d, int n, uint32_t nowMs)
{
    if (n < (int)HDR_LEN || memcmp(d, "IMG1", 4) != 0) return;

    const uint32_t frame = rd32(d + 4);
    const uint16_t idx   = rd16(d + 8);
    const uint16_t cnt   = rd16(d + 10);
    const uint16_t w     = rd16(d + 12);
    const uint16_t h     = rd16(d + 14);
    const uint8_t  flags = d[16];
    const uint32_t crc   = rd32(d + 17);
    const size_t   plen  = (size_t)(n - (int)HDR_LEN);

    if (cnt == 0 || cnt > MAX_CHUNKS || idx >= cnt) return;
    g_dbgChunks++;
    if (!(flags & 0x01)) return;  // nur JPEG

    const size_t off = (size_t)idx * IMGSTREAM_CHUNK_PAYLOAD;
    if (off + plen > IMGSTREAM_MAX_JPEG || g_rx == nullptr) return;

    // Neuer Frame oder Luecke erkannt -> alten Rest verwerfen.
    if (!g_have || frame != g_frameId) {
        if (g_have) { g_dropped++; g_dbgDropped++; }
        resetFrame();
        g_have    = true;
        g_frameId = frame;
        g_cnt     = cnt;
        g_w       = w;
        g_h       = h;
        g_crc     = crc;
    }

    memcpy(&g_rx[off], d + HDR_LEN, plen);
    const uint64_t bit = 1ULL << (idx & 63);
    if (!(g_seen[idx >> 6] & bit)) {
        g_seen[idx >> 6] |= bit;
        g_len += (uint32_t)plen;
    }
    g_lastChunk = nowMs;

    if (!frameComplete()) return;
    g_dbgComplete++;

    // Gesamtlaenge ist die Summe der angekommenen Nutzlasten (die letzte
    // Chunk-Laenge ist kuerzer als IMGSTREAM_CHUNK_PAYLOAD, deshalb nicht
    // idx*1200+plen).
    const size_t total = g_len;

    const uint32_t crcIst = crc32Of(g_rx, total);
    if (crcIst != g_crc) {
        g_badCrc++;
        g_dbgBadCrc++;
        g_dropped++;
        g_dbgDropped++;
        resetFrame();
        return;
    }

    // Bild ist komplett und CRC-geprueft -> Puffer per Zeigertausch abgeben.
    // Der kritische Abschnitt enthaelt nur drei Zuweisungen; kopiert wird nichts.
    bool abgegeben = false;
    portENTER_CRITICAL(&g_jobMux);
    if (g_frei != nullptr) {
        g_draw    = g_rx;          // fertiges Bild
        g_drawLen = total;
        g_rx      = g_frei;        // weiter mit dem freien Puffer
        g_frei    = nullptr;       // der Hauptloop gibt ihn nach dem Zeichnen zurueck
        abgegeben = true;
    }
    portEXIT_CRITICAL(&g_jobMux);

    if (abgegeben) {
        g_dbgStaged++;
    } else if (g_jpeg != nullptr) {
        // Kein freier Puffer (Hauptloop zeichnet noch): Bild verwerfen - das
        // naechste kommt in 120 ms. Kein Warten, kein Kopieren.
        g_dropped++;
        g_dbgDropped++;
    }
    resetFrame();
}

// Empfangs-Task (Core 0): nur Chunks holen und zusammensetzen.
void imgRxTask(void *arg)
{
    (void)arg;
    uint32_t letzterChunk = 0;
    for (;;) {
        if (netOtaInProgress()) {
            vTaskDelay(pdMS_TO_TICKS(20));
            continue;
        }
        const uint32_t now = millis();
        int size = g_udp.parsePacket();
        if (size > 0) {
            while (size > 0) {
                uint8_t buf[HDR_LEN + IMGSTREAM_CHUNK_PAYLOAD];
                const int n = g_udp.read(buf, sizeof(buf));
                if (n > 0) handleChunk(buf, n, now);
                size = g_udp.parsePacket();
            }
            letzterChunk = now;
            continue;              // sofort weiter nachsehen, kein Delay
        }
        // Unvollstaendige Frames verfallen (das naechste Bild kommt in ~120 ms).
        if (g_have && (uint32_t)(now - g_lastChunk) > FRAME_TIMEOUT_MS) {
            g_dropped++;
            g_dbgDropped++;
            resetFrame();
        }
        vTaskDelay(1);             // 1 ms schlafen, statt busy zu warten
    }
}

}  // namespace

// ---------------------------------------------------------------------------
// Public API
// ---------------------------------------------------------------------------
bool imgstreamBegin()
{
    if (g_started) return true;

    crcInit();

    g_fb = (uint16_t *)heap_caps_malloc((size_t)IMGSTREAM_PANEL_W * IMGSTREAM_PANEL_H * 2,
                                        MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    g_jpeg = (uint8_t *)heap_caps_malloc(IMGSTREAM_MAX_JPEG, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!g_fb || !g_jpeg) {
        Serial.println("[IMG] PSRAM-Puffer fehlen - Bildstrom aus");
        return false;
    }
    memset(g_fb, 0, (size_t)IMGSTREAM_PANEL_W * IMGSTREAM_PANEL_H * 2);

    // Zwei JPEG-Puffer: einer wird reassembliert, einer gezeichnet. Getauscht wird
    // nur der Zeiger (siehe handleChunk) - Kopieren im kritischen Abschnitt macht
    // den WLAN-Empfang taub.
    uint8_t *pufferA = (uint8_t *)heap_caps_malloc(IMGSTREAM_MAX_JPEG,
                                                   MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    uint8_t *pufferB = (uint8_t *)heap_caps_malloc(IMGSTREAM_MAX_JPEG,
                                                   MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (pufferA && pufferB) {
        g_rx   = pufferA;
        g_frei = pufferB;
        g_draw = nullptr;
    } else {
        // Nur ein Puffer: dann reassembliert und zeichnet derselbe Loop (langsamer,
        // aber nie ein schwarzer Schirm).
        if (pufferA) heap_caps_free(pufferA);
        if (pufferB) heap_caps_free(pufferB);
        g_rx   = g_jpeg;
        g_frei = nullptr;
        g_draw = nullptr;
        Serial.println("[IMG] nur ein Puffer - Empfang und Zeichnen im selben Takt");
    }

    if (!g_udp.begin(STREAM_PORT)) {
        Serial.printf("[IMG] UDP %u belegt - Bildstrom aus\n", (unsigned)STREAM_PORT);
        return false;
    }
    g_started = true;
    Serial.printf("[IMG] Bildstrom bereit: UDP %u, %.0f KB Framebuffer in PSRAM\n",
                  (unsigned)STREAM_PORT,
                  (double)((size_t)IMGSTREAM_PANEL_W * IMGSTREAM_PANEL_H * 2) / 1024.0);

    // Empfang auf Core 0, Zeichnen bleibt im Hauptloop (Core 1, LCD/SPI).
    if (g_rxTask == nullptr) {
        xTaskCreatePinnedToCore(imgRxTask, "imgrx", 6144, nullptr, 4, &g_rxTask, 0);
        Serial.println("[IMG] Empfangs-Task auf Core 0 gestartet");
    }
    return true;
}

void imgstreamService(uint32_t nowMs)
{
    if (!g_started) return;

    // Waehrend eines OTA-Uploads nicht dekodieren und nicht pushen: der
    // Flash-Schreibpfad vertraegt keine zusaetzliche Arbeit im Hauptloop
    // (siehe a320-firmware, ISIS/OTA-Regeln). Der Bildstrom pausiert einfach
    // und laeuft nach dem Update weiter.
    if (netOtaInProgress()) return;

    // Fertiges Bild aus dem Doppelpuffer holen. Der Empfang selbst laeuft im
    // Task auf Core 0 - dieser Aufruf kostet ~100 ms (JPEG + 460 KB SPI-Push)
    // und darf deshalb nicht auch noch die Chunks abholen.
    uint8_t *bild   = nullptr;
    size_t   laenge = 0;
    portENTER_CRITICAL(&g_jobMux);
    if (g_draw != nullptr) {
        bild      = g_draw;
        laenge    = g_drawLen;
        g_draw    = nullptr;
    }
    portEXIT_CRITICAL(&g_jobMux);

    if (bild != nullptr && laenge) {
        if (!decodeAndShow(bild, laenge)) {
            g_dropped++;
            g_dbgDropped++;
            g_dbgDecFail++;
        }
        // Puffer zurueckgeben, damit der Task weiter reassemblieren kann.
        portENTER_CRITICAL(&g_jobMux);
        g_frei = bild;
        portEXIT_CRITICAL(&g_jobMux);
    }

    // fps einmal pro Sekunde ausrechnen
    if ((uint32_t)(nowMs - g_fpsMark) >= 1000) {
        g_fps     = g_fpsCount;
        g_fpsCount = 0;
        g_fpsMark = nowMs;
        // Immer berichten, wenn der Bildstrom-Modus an ist: "0 fps | chunks 0" heisst
        // "es kommt nichts an", "chunks 200, crc 0, komplett 0" heisst "Chunks reissen
        // ab" und "crc > 0" heisst "Schrittweite/Format passt nicht".
        if (g_mode) {
            Serial.printf("[IMG] %u fps | chunks %u, komplett %u, uebergeben %u, crc-fehler %u, "
                          "decode-fehler %u, verworfen %u | decode %u ms, %ux%u\n",
                          (unsigned)g_fps, (unsigned)g_dbgChunks, (unsigned)g_dbgComplete,
                          (unsigned)g_dbgStaged, (unsigned)g_dbgBadCrc, (unsigned)g_dbgDecFail,
                          (unsigned)g_dbgDropped, (unsigned)g_decodeMs, (unsigned)g_w, (unsigned)g_h);
            g_dbgChunks = g_dbgComplete = g_dbgStaged = g_dbgBadCrc = g_dbgDecFail = g_dbgDropped = 0;
        }
    }
}

bool imgstreamActive(uint32_t nowMs)
{
    if (!g_mode || !g_started) return false;
    // Solange wenigstens Chunks ankommen, bleibt das Panel im Bildstrom-Modus: das
    // zuletzt gezeichnete Bild stehen lassen ist besser als zwischen Stream und
    // ISIS-Grafik zu flackern. Erst wenn 2 s gar nichts mehr kommt, uebernimmt
    // wieder das lokale Zeichnen.
    if ((uint32_t)(nowMs - g_lastShow) <= WATCHDOG_MS) return true;
    return (uint32_t)(nowMs - g_lastChunk) <= WATCHDOG_MS;
}

void imgstreamSetMode(bool on)
{
    if (on == g_mode) return;
    g_mode = on;
    resetFrame();
    g_lastShow = 0;  // beim Einschalten erst wieder auf ein echtes Bild warten
    Serial.printf("[IMG] Modus %s\n", on ? "Bildstrom" : "lokales Zeichnen");
}

bool imgstreamMode() { return g_mode; }

ImgStreamStats imgstreamStats()
{
    ImgStreamStats s;
    s.frames   = g_frames;
    s.dropped  = g_dropped;
    s.badCrc   = g_badCrc;
    s.fps      = g_fps;
    s.decodeMs = g_decodeMs;
    s.lastW    = g_lastW;
    s.lastH    = g_lastH;
    return s;
}
