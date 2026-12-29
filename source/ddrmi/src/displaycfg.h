#pragma once
//
// displaycfg.h — runtime display configuration (scaling/offset) + backlight.
//
// Pure logic part (DdrmiCfg, CFG apply, priority resolution, clamping) compiles
// without the ESP32 SDK and is host-tested. The hardware layer at the bottom is
// only compiled into the ESP32 build (DDRMI_ESP32).
//
// Sources: DDRMI_FIRMWARE_SPEC.md sections 6 and 7, IP_TRANSPORT_SPEC.md section 12.
//
#include <stdint.h>
#include <stddef.h>

// ---------------------------------------------------------------------------
// CFG field bit masks (one bit per configurable field)
// ---------------------------------------------------------------------------
enum DdrmiCfgField : uint32_t {
    CFG_SCALE_W = 1u << 0,
    CFG_SCALE_H = 1u << 1,
    CFG_OFF_X   = 1u << 2,
    CFG_OFF_Y   = 1u << 3,
    CFG_BL_BASE = 1u << 4,
    CFG_OTA     = 1u << 5,
    CFG_NET     = 1u << 6,
    CFG_ASSIGN  = 1u << 7,   // fluechtig: Zuordnungs-Modus (nie in den NVS)
    CFG_ASSIGN_LABEL = 1u << 8, // fluechtig: Name des zugeordneten Bedienelements
    CFG_DME_STYLE    = 1u << 9,  // 0 = NEO (4-stellig), 1 = CEO (3-stellig, amber)
    CFG_TURN_ANIM    = 1u << 10, // 1 = Ziffern rollen beim Wechsel (Zaehlwerk)
    CFG_ALL     = 0x7FFu
};

// Laenge der Zuordnungs-Beschriftung inkl. Nullbyte (15 sichtbare Zeichen reichen
// fuer "BARO-DEC", "IP1-B5", "DSP12" — laengere Namen werden abgeschnitten).
#define DDRMI_ASSIGN_LABEL_LEN 16

// Zuordnungs-Modus (CFG:assign=<zone>): der FDC sagt dem Panel, welches Bedienelement
// gerade zugeordnet wird. Das Panel laesst diesen Wert blinken und zeigt einen Hinweis
// ("Assignment in progress") an. Bewusst kein neuer Textbefehl — der Modus reist als
// Flag in der bestehenden CFG-Schicht mit und darf NIE persistiert werden.
enum DdrmiAssignZone : uint8_t {
    DDRMI_ASSIGN_NONE = 0,
    DDRMI_ASSIGN_BARO,   // Druck-/QNH-Fenster
    DDRMI_ASSIGN_ALT,    // Hoehenband
    DDRMI_ASSIGN_SPD,    // Geschwindigkeitsband
    DDRMI_ASSIGN_MACH,   // Mach-Anzeige
    DDRMI_ASSIGN_ATT,    // kuenstlicher Horizont / Nick
    DDRMI_ASSIGN_BANK,   // Rollwinkel
    DDRMI_ASSIGN_SLIP,   // Kugel / Schieben
    DDRMI_ASSIGN_ALL     // Panel-Identifikation (alles blinkt)
};

// "none"/"off"/"" -> DDRMI_ASSIGN_NONE; unbekannter Name -> DDRMI_ASSIGN_NONE.
DdrmiAssignZone ddrmiAssignZoneFromName(const char *name);

// Umgekehrter Weg (Log/Tests): stabiler Kleinbuchstaben-Name.
const char *ddrmiAssignZoneName(DdrmiAssignZone zone);

// Scaling limits (spec section 7: "scale 240…480 px").
#define DDRMI_SCALE_MIN 240
#define DDRMI_SCALE_MAX 480
#define DDRMI_OFF_MIN   (-240)
#define DDRMI_OFF_MAX   480

// Default backlight base value (0..255, spec section 6).
#define DDRMI_BL_DEFAULT 200

// Local BRT +/- step: 5 % of the full range (spec section 6).
#define DDRMI_BL_LOCAL_STEP 13 // ~5 % of 255

// Network mode requested via CFG:net=... (spec section 14 "No-Gateway-Option").
enum DdrmiNetMode : uint8_t {
    DDRMI_NET_DHCP      = 0, // default: DHCP from the local network
    DDRMI_NET_STATIC    = 1, // static IP, gateway given by the boarding page
    DDRMI_NET_STATIC_NOGW= 2  // static IP, gateway 0.0.0.0 -> no route off-subnet
};

struct DdrmiCfg {
    int32_t    scaleW  = 480;             // target render width  (px)
    int32_t    scaleH  = 480;             // target render height (px)
    int32_t    offX    = 0;               // target offset x
    int32_t    offY    = 0;               // target offset y
    int32_t    blBase  = DDRMI_BL_DEFAULT; // DISP_BL base value 0..255
    bool       ota     = false;           // CFG:ota=1 -> open ArduinoOTA for 10 min
    DdrmiNetMode netMode = DDRMI_NET_DHCP;
    DdrmiAssignZone assignZone = DDRMI_ASSIGN_NONE; // CFG:assign=<zone>, fluechtig
    // CFG:assign_label=<text>: Klartext fuer das Display (Taster haben keine
    // Anzeigeposition — dort bleibt nur dieser Hinweis).
    char           assignLabel[DDRMI_ASSIGN_LABEL_LEN] = {0};
    // Anzeige-Stil der DME-Felder: 0 = NEO (4-stellig, weiss, Punkt immer),
    // 1 = CEO (3-stellig, amber, kein Punkt ab 100).
    int32_t    dmeStyle = 0;
    // Ziffern rollen beim Wechsel durch die Zwischenwerte. Nicht original,
    // aber auf Wunsch ganz nett anzuschauen.
    int32_t    turnAnim = 0;
};

// Felder, die in den NVS duerfen. Assign ist ein Modus und wird hier bewusst
// herausgefiltert: sonst startet das Panel nach einem Neustart im Zuordnungs-Blinken.
inline uint32_t displaycfgPersistMask(uint32_t mask) {
    return mask & CFG_ALL & ~CFG_OTA & ~CFG_ASSIGN & ~CFG_ASSIGN_LABEL;
}

// True when nothing has to be scaled/offset (identity mapping, byte-exact output).
inline bool displaycfgIdentity(const DdrmiCfg &cfg) {
    return cfg.scaleW == 480 && cfg.scaleH == 480 && cfg.offX == 0 && cfg.offY == 0;
}

int32_t displaycfgClampScale(int32_t value);
int32_t displaycfgClampOffset(int32_t value);
int32_t displaycfgClampBl(int32_t value);

// Anzeige-Optionen, aufgeloest nach der Prioritaetskette FDC > NVS > Default.
// drawDme() braucht sie ohne den kompletten Config-Durchlauf.
int32_t displaycfgDmeStyle();
void    displaycfgSyncAnzeige(const DdrmiCfg &cfg);
bool    displaycfgTurnAnim();

// Horizontal/vertical zoom factors, derived from scale_w/scale_h.
float displaycfgZoomX(const DdrmiCfg &cfg);
float displaycfgZoomY(const DdrmiCfg &cfg);

// Apply a single "CFG:<key>=<value>" pair. `key` is the part before '='.
// Returns the field mask that was recognised (0 when the key is unknown —
// unknown keys are ignored, never an error).
uint32_t displaycfgApplyKey(DdrmiCfg &cfg, const char *key, const char *value);

// Apply the "name=value" payload of a CFG token (the part after "CFG:").
uint32_t displaycfgApplyKv(DdrmiCfg &cfg, const char *kv);

// ---------------------------------------------------------------------------
// Parameter priority: FDC (CFG:) > NVS (boarding page) > firmware default.
// Each layer carries a mask of the fields it actually provides.
// ---------------------------------------------------------------------------
struct DdrmiCfgLayers {
    DdrmiCfg  defaults;
    DdrmiCfg  nvs;
    uint32_t nvsMask = 0;
    DdrmiCfg  fdc;
    uint32_t fdcMask = 0;
};

// Resolve the effective configuration and return the mask of fields that came
// from NVS or FDC (i.e. everything that is worth persisting).
uint32_t displaycfgResolve(DdrmiCfg &out, const DdrmiCfgLayers &layers);

// Backlight: local BRT +/- changes the base value in steps, clamped 0..255.
int32_t displaycfgBlStep(int32_t base, int direction);

// ---------------------------------------------------------------------------
// Hardware layer (ESP32 only)
// ---------------------------------------------------------------------------
#if defined(DDRMI_ESP32)
// Configure the backlight PWM (GPIO 38 via the LovyanGFX Light_PWM instance,
// ledcWrite under the hood) and load the persisted config from NVS.
void displaycfgBegin();

// Apply the current backlight base value (with gamma) to the panel.
void displaycfgApplyBrightness(const DdrmiCfg &cfg);

// Push the composed 480x480 scene sprite to the panel, honouring scale/offset.
// `identity == true` performs a byte-exact 1:1 copy.
void displaycfgComposite(const DdrmiCfg &cfg);

// Persist the given field mask into NVS (namespace "ddrmi").
void displaycfgSaveNvs(const DdrmiCfg &cfg, uint32_t mask);

// Read the NVS layer (namespace "ddrmi").
uint32_t displaycfgLoadNvs(DdrmiCfg &out);

// Factory reset of the display config part of NVS.
void displaycfgEraseNvs();

// The effective (resolved) configuration used by the whole application.
// Priority FDC > NVS > default is applied by the caller through
// displaycfgResolve(); layers are held in net.cpp / main.cpp.
DdrmiCfg &displaycfgCurrent();
#endif
