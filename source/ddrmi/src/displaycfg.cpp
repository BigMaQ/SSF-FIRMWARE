//
// displaycfg.cpp — runtime display configuration: scaling/offset + backlight.
//
// The pure part below has no ESP32 dependency and is host-unit-tested.
// The hardware part (NVS persistence, PWM, scaled compositing) is compiled only
// into the ESP32 build.
//
// Sources: DDRMI_FIRMWARE_SPEC.md section 6 (brightness) and 7 (scaling/offset).
//
#include "displaycfg.h"

#include <stdlib.h>
#include <string.h>

#if defined(DDRMI_ESP32)
#include <Arduino.h>
#include <Preferences.h>
#include "displaycanvas.h"
#include "DDRMICommon.h"
#endif

// ---------------------------------------------------------------------------
// Clamping / derived values
// ---------------------------------------------------------------------------
int32_t displaycfgClampScale(int32_t value)
{
    if (value < DDRMI_SCALE_MIN) return DDRMI_SCALE_MIN;
    if (value > DDRMI_SCALE_MAX) return DDRMI_SCALE_MAX;
    return value;
}

int32_t displaycfgClampOffset(int32_t value)
{
    if (value < DDRMI_OFF_MIN) return DDRMI_OFF_MIN;
    if (value > DDRMI_OFF_MAX) return DDRMI_OFF_MAX;
    return value;
}

int32_t displaycfgClampBl(int32_t value)
{
    if (value < 0) return 0;
    if (value > 255) return 255;
    return value;
}

float displaycfgZoomX(const DdrmiCfg &cfg)
{
    return (float)cfg.scaleW / 480.0f;
}

float displaycfgZoomY(const DdrmiCfg &cfg)
{
    return (float)cfg.scaleH / 480.0f;
}

// ---------------------------------------------------------------------------
// CFG key handling.  Unknown keys are ignored (never an error) - spec section 3.
// ---------------------------------------------------------------------------
static int32_t cfgToInt(const char *value, int32_t fallback)
{
    if (!value || !*value) return fallback;
    return (int32_t)strtol(value, nullptr, 10);
}

// Accepts both the INI spelling (offset_x) and the short one used in the
// example frame (off_x).  DDRMI_FIRMWARE_SPEC.md sections 7 and 12.
uint32_t displaycfgApplyKey(DdrmiCfg &cfg, const char *key, const char *value)
{
    if (!key || !*key) return 0;

    if (strcmp(key, "scale_w") == 0) {
        cfg.scaleW = displaycfgClampScale(cfgToInt(value, cfg.scaleW));
        return CFG_SCALE_W;
    }
    if (strcmp(key, "scale_h") == 0) {
        cfg.scaleH = displaycfgClampScale(cfgToInt(value, cfg.scaleH));
        return CFG_SCALE_H;
    }
    if (strcmp(key, "dme_style") == 0 || strcmp(key, "dme") == 0) {
        // Klartext oder Zahl: ceo/neo/0/1 - der FDC schickt die INI-Schreibweise.
        cfg.dmeStyle = (value && (*value == 'c' || *value == 'C' || *value == '1')) ? 1 : 0;
        return CFG_DME_STYLE;
    }
    if (strcmp(key, "turn_anim") == 0 || strcmp(key, "turn") == 0) {
        cfg.turnAnim = cfgToInt(value, cfg.turnAnim) ? 1 : 0;
        return CFG_TURN_ANIM;
    }
    if (strcmp(key, "off_x") == 0 || strcmp(key, "offset_x") == 0) {
        cfg.offX = displaycfgClampOffset(cfgToInt(value, cfg.offX));
        return CFG_OFF_X;
    }
    if (strcmp(key, "off_y") == 0 || strcmp(key, "offset_y") == 0) {
        cfg.offY = displaycfgClampOffset(cfgToInt(value, cfg.offY));
        return CFG_OFF_Y;
    }
    if (strcmp(key, "disp_bl") == 0 || strcmp(key, "bl_base") == 0) {
        cfg.blBase = displaycfgClampBl(cfgToInt(value, cfg.blBase));
        return CFG_BL_BASE;
    }
    if (strcmp(key, "assign_label") == 0) {
        // Klartext fuer das Display. Nur lesbare Zeichen uebernehmen, Kleinbuchstaben
        // hochziehen, zu lang = abschneiden. Nie ein Fehler (wie alle CFG-Keys).
        if (!value) return 0;
        size_t n = 0;
        for (const char *p = value; *p && n + 1 < DDRMI_ASSIGN_LABEL_LEN; ++p) {
            char c = *p;
            if ((c >= 'A' && c <= 'Z') || (c >= '0' && c <= '9')
                || c == '-' || c == '_' || c == '.' || c == '+' || c == ' ') {
                cfg.assignLabel[n++] = c;
            } else if (c >= 'a' && c <= 'z') {
                cfg.assignLabel[n++] = (char)(c - 'a' + 'A');
            }
        }
        cfg.assignLabel[n] = '\0';
        return CFG_ASSIGN_LABEL;
    }
    if (strcmp(key, "assign") == 0) {
        if (!value || !*value) return 0;
        // "off"/"none" beenden den Modus, unbekannte Namen werden ignoriert
        // (wie alle CFG-Keys: nie ein Fehler, nur keine Wirkung).
        DdrmiAssignZone zone = ddrmiAssignZoneFromName(value);
        if (zone == DDRMI_ASSIGN_NONE
            && strcmp(value, "none") != 0 && strcmp(value, "off") != 0
            && strcmp(value, "0") != 0) {
            return 0;
        }
        cfg.assignZone = zone;
        return CFG_ASSIGN;
    }
    if (strcmp(key, "ota") == 0) {
        cfg.ota = cfgToInt(value, 0) != 0;
        return CFG_OTA;
    }
    if (strcmp(key, "net") == 0) {
        if (!value) return 0;
        if (strcmp(value, "static") == 0) {
            cfg.netMode = DDRMI_NET_STATIC;
        } else if (strcmp(value, "static_nogw") == 0) {
            // Spec section 14: static IP with gateway 0.0.0.0 -> no route
            // out of the local subnet.  Recommended default for pit operation.
            cfg.netMode = DDRMI_NET_STATIC_NOGW;
        } else if (strcmp(value, "dhcp") == 0) {
            cfg.netMode = DDRMI_NET_DHCP;
        } else {
            return 0;
        }
        return CFG_NET;
    }
    return 0; // unknown key -> ignored
}

// ---------------------------------------------------------------------------
// Assign mode: name <-> zone (pure logic, host-tested)
// ---------------------------------------------------------------------------
namespace {
struct AssignName { const char *name; DdrmiAssignZone zone; };
const AssignName kAssignNames[] = {
    { "none", DDRMI_ASSIGN_NONE },
    { "off",  DDRMI_ASSIGN_NONE },
    { "baro", DDRMI_ASSIGN_BARO },
    { "alt",  DDRMI_ASSIGN_ALT  },
    { "spd",  DDRMI_ASSIGN_SPD  },
    { "mach", DDRMI_ASSIGN_MACH },
    { "att",  DDRMI_ASSIGN_ATT  },
    { "bank", DDRMI_ASSIGN_BANK },
    { "slip", DDRMI_ASSIGN_SLIP },
    { "all",  DDRMI_ASSIGN_ALL  },
};
} // namespace

DdrmiAssignZone ddrmiAssignZoneFromName(const char *name)
{
    if (!name || !*name) return DDRMI_ASSIGN_NONE;
    for (const AssignName &e : kAssignNames) {
        if (strcmp(name, e.name) == 0) return e.zone;
    }
    return DDRMI_ASSIGN_NONE;
}

const char *ddrmiAssignZoneName(DdrmiAssignZone zone)
{
    switch (zone) {
        case DDRMI_ASSIGN_BARO: return "baro";
        case DDRMI_ASSIGN_ALT:  return "alt";
        case DDRMI_ASSIGN_SPD:  return "spd";
        case DDRMI_ASSIGN_MACH: return "mach";
        case DDRMI_ASSIGN_ATT:  return "att";
        case DDRMI_ASSIGN_BANK: return "bank";
        case DDRMI_ASSIGN_SLIP: return "slip";
        case DDRMI_ASSIGN_ALL:  return "all";
        case DDRMI_ASSIGN_NONE:
        default:               return "none";
    }
}

// Payload of a CFG token: "key=value"
uint32_t displaycfgApplyKv(DdrmiCfg &cfg, const char *kv)
{
    if (!kv || !*kv) return 0;

    const char *eq = strchr(kv, '=');
    if (!eq) return 0; // no '=' -> not a key/value pair, ignore

    char key[24];
    size_t keyLen = (size_t)(eq - kv);
    if (keyLen >= sizeof(key)) keyLen = sizeof(key) - 1;
    memcpy(key, kv, keyLen);
    key[keyLen] = '\0';

    return displaycfgApplyKey(cfg, key, eq + 1);
}

// ---------------------------------------------------------------------------
// Priority: FDC (CFG:) > NVS (boarding page) > firmware default.
// ---------------------------------------------------------------------------
// Spiegel der aufgeloesten Anzeige-Optionen. drawDme() laeuft bei jedem Tick
// und soll dafuer nicht die komplette Layer-Kette durchlaufen.
static int32_t g_anzeigeStyle = 0;
static bool    g_anzeigeRoll  = false;

int32_t displaycfgDmeStyle() { return g_anzeigeStyle; }
bool    displaycfgTurnAnim() { return g_anzeigeRoll; }

// Nach jeder Config-Aenderung die Anzeige-Optionen uebernehmen.
void displaycfgSyncAnzeige(const DdrmiCfg &cfg)
{
    g_anzeigeStyle = cfg.dmeStyle ? 1 : 0;
    g_anzeigeRoll  = cfg.turnAnim != 0;
}

static void applyLayers(DdrmiCfg &out, const DdrmiCfg &src, uint32_t mask)
{
    if (mask & CFG_SCALE_W) out.scaleW = src.scaleW;
    if (mask & CFG_SCALE_H) out.scaleH = src.scaleH;
    if (mask & CFG_OFF_X)   out.offX   = src.offX;
    if (mask & CFG_OFF_Y)   out.offY   = src.offY;
    if (mask & CFG_BL_BASE) out.blBase = src.blBase;
    if (mask & CFG_OTA)     out.ota    = src.ota;
    if (mask & CFG_NET)     out.netMode = src.netMode;
    if (mask & CFG_DME_STYLE) out.dmeStyle = src.dmeStyle;
    if (mask & CFG_TURN_ANIM) out.turnAnim = src.turnAnim;
    if (mask & CFG_ASSIGN)  out.assignZone = src.assignZone;
    if (mask & CFG_ASSIGN_LABEL) {
        strncpy(out.assignLabel, src.assignLabel, DDRMI_ASSIGN_LABEL_LEN - 1);
        out.assignLabel[DDRMI_ASSIGN_LABEL_LEN - 1] = '\0';
    }
}

uint32_t displaycfgResolve(DdrmiCfg &out, const DdrmiCfgLayers &layers)
{
    out = layers.defaults;
    applyLayers(out, layers.nvs, layers.nvsMask); // second priority
    applyLayers(out, layers.fdc, layers.fdcMask); // highest priority
    return (layers.nvsMask | layers.fdcMask) & CFG_ALL;
}

// Local BRT +/- changes the base value in steps (spec section 6).
// The value is reported to nobody - the FDC overwrites it on the next update,
// deliberately, otherwise this would be a second control loop.
int32_t displaycfgBlStep(int32_t base, int direction)
{
    if (direction == 0) return displaycfgClampBl(base);
    return displaycfgClampBl(base + (direction > 0 ? DDRMI_BL_LOCAL_STEP : -DDRMI_BL_LOCAL_STEP));
}

// ===========================================================================
// Hardware layer (ESP32 only)
// ===========================================================================
#if defined(DDRMI_ESP32)

namespace {
Preferences   g_prefs;
bool          g_panelReady = false;
// 16 statt 8: mit der 8-Bit-Palette hat das Panel nur 256 Farbpaetze. Das ISIS
// kommt damit aus (Gruen/Weiss/Schwarz), das DDRMI nicht - Rose (126 Farben)
// plus foto-basiertes Overlay (136) sprengen die Palette, danach quantisiert
// LovyanGFX das ganze Bild und die Graustufen kollabieren zu Baendern.
const uint32_t kDefaultPaletteDepth = 16;
} // namespace

// The single effective configuration (FDC > NVS > default) used everywhere.
DdrmiCfg &displaycfgCurrent()
{
    static DdrmiCfg current;
    return current;
}

// The panel hardware init happens here once.  DDRMI::begin() calls
// setColorDepth()/init()/setRotation() on the canvas object, so the panel must
// be prepared before that - see main.cpp setup order.
void displaycfgBegin()
{
    if (g_panelReady) return;

    // 8 bit palette like the original firmware (the sprites use palette indices
    // and 8184/TFT_PINK as transparency).
    lcdPanel.setColorDepth(kDefaultPaletteDepth);

    // Backlight: GPIO 38 is driven by the LovyanGFX Light_PWM instance that
    // 4inchLCDConfig_Guition.h declared.  ledcWrite under the hood - we only
    // lower the PWM frequency to ~5 kHz and keep 8 bit resolution
    // (spec section 6).
    {
        auto lightCfg   = lcdPanel._light_instance.config();
        lightCfg.pin_bl = GPIO_NUM_38;
        lightCfg.freq   = 5000;
        lcdPanel._light_instance.config(lightCfg);
    }

    lcdPanel.init();
    lcdPanel.setRotation(3); // USB jack at the bottom (same as the original)
    lcdPanel.fillScreen(TFT_BLACK);

    g_panelReady = true;
}

void displaycfgApplyBrightness(const DdrmiCfg &cfg)
{
    // brightnessGamma() maps 1..100 % to the 8 bit PWM range including a
    // minimum floor so the panel never goes completely dark.
    uint8_t percent = (uint8_t)((displaycfgClampBl(cfg.blBase) * 100) / 255);
    if (percent < 1) percent = 1;
    uint8_t pwm = brightnessGamma(percent);
    ddrmiSetBacklightPwm(pwm);
    Serial.printf("[ddrmi] BL: blBase=%d -> %d %% -> PWM %d/255\n",
                  (int)cfg.blBase, (int)percent, (int)pwm);
}

// Compose the 480x480 canvas onto the panel.
// Identity (scale 480/480, offset 0/0) -> byte exact 1:1 copy.
// Otherwise -> scaled into the target rectangle via pushRotateZoom, i.e.
// LovyanGFX's pushImageRotateZoom path (spec section 7).
void displaycfgComposite(const DdrmiCfg &cfg)
{
    displaycfgSyncAnzeige(cfg);
    if (!g_panelReady) return;

    if (displaycfgIdentity(cfg)) {
        lcd.pushSprite(&lcdPanel, 0, 0);
#if DDRMI_FARBTEST
        {   // Reihe 4: direkt auf das Panel, ohne Canvas und ohne Palette
            static const uint16_t f[8] = { 0x0000, 0xF800, 0x07E0, 0x001F,
                                           0x07FF, 0xF81F, 0xFFE0, 0xFFFF };
            for (int i = 0; i < 8; ++i)
                lcdPanel.fillRect(i * 60, 390, 60, 70, f[i]);
        }
#endif
        return;
    }

    const float zoomX = displaycfgZoomX(cfg);
    const float zoomY = displaycfgZoomY(cfg);

    // Destination rectangle centre.  pushRotateZoom() places the sprite's
    // pivot/centre at the given point, so the target rectangle has to be
    // converted into its centre.
    const float dstX = (float)cfg.offX + (float)cfg.scaleW / 2.0f;
    const float dstY = (float)cfg.offY + (float)cfg.scaleH / 2.0f;

    // pushRotateZoom() beschreibt NUR das Zielrechteck - der Rest des Panels
    // behaelt das vorherige Bild. Ohne dieses Leeren wird das neue, kleinere
    // Bild ueber das alte, grosse gemalt und beide sind gleichzeitig zu sehen.
    // Nur die vier Randstreifen fuellen, nicht das ganze Display: ein
    // fillScreen() wuerde als schwarzes Aufblitzen sichtbar.
    const int x0 = cfg.offX;
    const int y0 = cfg.offY;
    const int x1 = x0 + cfg.scaleW;
    const int y1 = y0 + cfg.scaleH;
    if (y0 > 0)             lcdPanel.fillRect(0, 0, 480, y0, TFT_BLACK);
    if (y1 < 480)           lcdPanel.fillRect(0, y1, 480, 480 - y1, TFT_BLACK);
    if (x0 > 0)             lcdPanel.fillRect(0, y0, x0, cfg.scaleH, TFT_BLACK);
    if (x1 < 480)           lcdPanel.fillRect(x1, y0, 480 - x1, cfg.scaleH, TFT_BLACK);

    lcd.pushRotateZoom(&lcdPanel, dstX, dstY, 0.0f, zoomX, zoomY);
}

void displaycfgSaveNvs(const DdrmiCfg &cfg, uint32_t mask)
{
    if (!g_prefs.begin("ddrmi", false)) return;
    if (mask & CFG_SCALE_W) g_prefs.putInt("scale_w", cfg.scaleW);
    if (mask & CFG_SCALE_H) g_prefs.putInt("scale_h", cfg.scaleH);
    if (mask & CFG_OFF_X)   g_prefs.putInt("off_x", cfg.offX);
    if (mask & CFG_OFF_Y)   g_prefs.putInt("off_y", cfg.offY);
    if (mask & CFG_BL_BASE) g_prefs.putInt("bl_base", cfg.blBase);
    if (mask & CFG_NET)     g_prefs.putInt("net_mode", (int)cfg.netMode);
    if (mask & CFG_DME_STYLE) g_prefs.putInt("dme_style", cfg.dmeStyle);
    if (mask & CFG_TURN_ANIM) g_prefs.putInt("turn_anim", cfg.turnAnim);
    g_prefs.end();
}

uint32_t displaycfgLoadNvs(DdrmiCfg &out)
{
    uint32_t mask = 0;
    if (!g_prefs.begin("ddrmi", true)) return 0;

    if (g_prefs.isKey("scale_w")) {
        out.scaleW = displaycfgClampScale(g_prefs.getInt("scale_w", out.scaleW));
        mask |= CFG_SCALE_W;
    }
    if (g_prefs.isKey("scale_h")) {
        out.scaleH = displaycfgClampScale(g_prefs.getInt("scale_h", out.scaleH));
        mask |= CFG_SCALE_H;
    }
    if (g_prefs.isKey("off_x")) {
        out.offX = displaycfgClampOffset(g_prefs.getInt("off_x", out.offX));
        mask |= CFG_OFF_X;
    }
    if (g_prefs.isKey("off_y")) {
        out.offY = displaycfgClampOffset(g_prefs.getInt("off_y", out.offY));
        mask |= CFG_OFF_Y;
    }
    if (g_prefs.isKey("bl_base")) {
        out.blBase = displaycfgClampBl(g_prefs.getInt("bl_base", out.blBase));
        mask |= CFG_BL_BASE;
    }
    if (g_prefs.isKey("dme_style")) {
        out.dmeStyle = g_prefs.getInt("dme_style", 0) ? 1 : 0;
        mask |= CFG_DME_STYLE;
    }
    if (g_prefs.isKey("turn_anim")) {
        out.turnAnim = g_prefs.getInt("turn_anim", 0) ? 1 : 0;
        mask |= CFG_TURN_ANIM;
    }
    if (g_prefs.isKey("net_mode")) {
        int m = g_prefs.getInt("net_mode", (int)DDRMI_NET_DHCP);
        if (m < 0 || m > 2) m = DDRMI_NET_DHCP;
        out.netMode = (DdrmiNetMode)m;
        mask |= CFG_NET;
    }
    g_prefs.end();
    return mask;
}

void displaycfgEraseNvs()
{
    if (!g_prefs.begin("ddrmi", false)) return;
    g_prefs.clear();
    g_prefs.end();
}

#endif // DDRMI_ESP32
