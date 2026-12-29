//
// proto.cpp — DDRMI wire protocol implementation (pure logic, host testable).
//
// Message-ID mapping and value conversion are identical to the original
// DDRMI::set() (MIT License, Copyright (c) 2024 Chris Crawford / elral,
// https://github.com/ccrawford/DDRMI) so the display behaves like the
// upstream firmware.  See DDRMI_FIRMWARE_SPEC.md section 3.
//
#include "proto.h"
#include "net.h"

// aus net.cpp (Hardware-Revision, siehe net.h)
uint8_t ddrmiHwRev();

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

// ---------------------------------------------------------------------------
// DSP channel table
// ---------------------------------------------------------------------------
namespace {

struct DspSpec {
    const char *key;   // wire key
    int         msgId; // DDRMI message ID (identical to the original firmware)
    bool        isInt; // atoi() instead of atof()
};

const DspSpec kDsp[DDRMI_DSP_COUNT] = {
    { "DSP1",  60, false }, // Heading (Rose)      Grad
    { "DSP2",  61, false }, // Peilung Zeiger 1    Grad
    { "DSP3",  62, false }, // Peilung Zeiger 2    Grad
    { "DSP4",  63, false }, // DME links           NM
    { "DSP5",  64, false }, // DME rechts          NM
    { "DSP6",  65, true  }, // Quelle Zeiger 1     0=VOR 1=ADF
    { "DSP7",  66, true  }, // Quelle Zeiger 2     0=VOR 1=ADF
    { "DSP8",  67, true  }, // Peilung 1 gueltig   0/1
    { "DSP9",  68, true  }, // Peilung 2 gueltig   0/1
    { "DSP10", 69, true  }, // DME links gueltig   0/1
    { "DSP11", 70, true  }, // DME rechts gueltig  0/1
    { "DSP12", 71, true  }  // Heading gueltig     0/1
};

} // namespace

int protoDspIndex(const char *key)
{
    if (!key) return -1;

    // Gross-/Kleinschreibung egal: der FDC sendet "DSP1", im Panel-Monitor
    // tippt man aber eher "dsp1". Vorher kam so ein Testbefehl stumm nicht an
    // und die Suche ging beim Panel los statt beim Tippfehler.
    auto up = [](char c) -> char { return (c >= 'a' && c <= 'z') ? (char)(c - 32) : c; };

    // Exactly "DSP" + one digit 1..8.  "DSP10" must NOT be read as "DSP1"
    // (channels 9..19 are phase 2, spec section 9).
    if (up(key[0]) != 'D' || up(key[1]) != 'S' || up(key[2]) != 'P') return -1;
    // "DSP1".."DSP9" (eine Ziffer) oder "DSP10".."DSP13" (zwei Ziffern).
    if (key[3] < '1' || key[3] > '9') return -1;
    const int einer = key[3] - '0';
    if (key[4] == '\0') return einer - 1;
    if (key[4] < '0' || key[4] > '9' || key[5] != '\0') return -1;
    const int zwei = einer * 10 + (key[4] - '0');
    if (zwei < 10 || zwei > DDRMI_DSP_COUNT) return -1;
    return zwei - 1;
}

int protoDspMessageId(int index)
{
    if (index < 0 || index >= DDRMI_DSP_COUNT) return -1;
    return kDsp[index].msgId;
}

bool protoDspIsInt(int index)
{
    if (index < 0 || index >= DDRMI_DSP_COUNT) return false;
    return kDsp[index].isInt;
}

bool protoApplyDsp(int index, const char *value, DdrmiDisplayValues &values)
{
    if (index < 0 || index >= DDRMI_DSP_COUNT) return false;
    if (!value) return false;

    if (kDsp[index].isInt) {
        // atoi()-Semantik wie im Original: fuehrende Ganzzahl lesen.
        const int32_t v = (int32_t)strtol(value, nullptr, 10);
        switch (index) {
        case DDRMI_DSP_SEL1:   values.sel1   = v ? 1 : 0; break;
        case DDRMI_DSP_SEL2:   values.sel2   = v ? 1 : 0; break;
        case DDRMI_DSP_VALID1: values.valid1 = v ? 1 : 0; break;
        case DDRMI_DSP_VALID2: values.valid2 = v ? 1 : 0; break;
        case DDRMI_DSP_DMEV1:  values.dmeV1  = v ? 1 : 0; break;
        case DDRMI_DSP_DMEV2:  values.dmeV2  = v ? 1 : 0; break;
        case DDRMI_DSP_HDGV:   values.hdgV   = v ? 1 : 0; break;
        default: break;
        }
        return true;
    }

    const float v = strtof(value, nullptr);
    switch (index) {
    case DDRMI_DSP_HDG:  values.hdg  = v; break;
    case DDRMI_DSP_BRG1: values.brg1 = v; break;
    case DDRMI_DSP_BRG2: values.brg2 = v; break;
    case DDRMI_DSP_DME1: values.dme1 = v; break;
    case DDRMI_DSP_DME2: values.dme2 = v; break;
    default: break;
    }
    return true;
}

// ---------------------------------------------------------------------------
// Frame parsing
// ---------------------------------------------------------------------------
static void parseHeaderSeq(const char *header, size_t len, ProtoResult &res)
{
    // Look for "SEQ<digits>" inside the header (before the first '|').
    for (size_t i = 0; i + 3 < len; ++i) {
        if (header[i] == 'S' && header[i + 1] == 'E' && header[i + 2] == 'Q') {
            size_t j = i + 3;
            if (j >= len || header[j] < '0' || header[j] > '9') continue;
            uint32_t seq = 0;
            bool     any = false;
            while (j < len && header[j] >= '0' && header[j] <= '9') {
                seq = seq * 10u + (uint32_t)(header[j] - '0');
                ++j;
                any = true;
            }
            if (any) {
                res.hasSeq = true;
                res.seq    = seq;
            }
            return;
        }
    }
}

ProtoResult protoParseFrame(const char *frame, DdrmiDisplayValues &values, DdrmiCfg &cfg,
                            ProtoContext &context)
{
    ProtoResult res;
    // Merkt sich, dass zuletzt ein CFG:-Token kam: nachfolgende key=value
    // Tokens werden dann ebenfalls als CFG uebernommen (Toleranz-Regel).
    bool cfgKontext = false;

    if (!frame) return res;

    size_t rawLen = strlen(frame);
    if (rawLen == 0) return res;

    const bool oversize = rawLen > DDRMI_MAX_FRAME;
    // Process at most DDRMI_MAX_FRAME bytes (spec section 3).
    size_t len = oversize ? (size_t)DDRMI_MAX_FRAME : rawLen;

    char work[DDRMI_MAX_FRAME + 1];
    memcpy(work, frame, len);
    work[len] = '\0';

    // --- header (up to the first '|') ---
    const char *bar = strchr(work, '|');
    const char *body;
    if (bar) {
        parseHeaderSeq(work, (size_t)(bar - work), res);
        body = bar + 1;
    } else {
        // Tolerant: a frame without a header is treated as pure payload.
        body = work;
    }

    // --- duplicate sequence numbers (UDP duplicates) are dropped entirely ---
    if (res.hasSeq) {
        if (context.haveSeq && context.lastSeq == res.seq) {
            res.status = ProtoStatus::DUPLICATE;
            return res;
        }
        context.lastSeq = res.seq;
        context.haveSeq = true;
    }

    // --- body: "KEY:VALUE;" pairs.  A value without a terminating ';' is
    //     discarded (spec section 3). ---
    const char *p = body;
    while (*p) {
        const char *semi = strchr(p, ';');
        if (!semi) break; // trailing partial token -> discard

        // token = [p, semi)
        const char *colon = (const char *)memchr(p, ':', (size_t)(semi - p));
        if (colon) {
            char key[12];
            size_t keyLen = (size_t)(colon - p);
            if (keyLen > 0 && keyLen < sizeof(key)) {
                memcpy(key, p, keyLen);
                key[keyLen] = '\0';

                char val[64];
                size_t valLen = (size_t)(semi - colon - 1);
                if (valLen >= sizeof(val)) valLen = sizeof(val) - 1;
                memcpy(val, colon + 1, valLen);
                val[valLen] = '\0';

                int idx = protoDspIndex(key);
                if (idx >= 0) {
                    protoApplyDsp(idx, val, values);
                    res.dspMask |= (uint16_t)(1u << idx);
                } else if (strcmp(key, "LANG") == 0) {
                    // Sprache der FDC-Oberflaeche: die Statusmeldungen auf dem
                    // Panel sollen derselben Sprache folgen.
                    strncpy(res.lang, val, sizeof(res.lang) - 1);
                    res.lang[sizeof(res.lang) - 1] = '\0';
                    res.langPresent = true;
                } else if (strcmp(key, "SIM") == 0) {
                    // Lebenszeichen des FDC mit Simulator-Status (IP_TRANSPORT_SPEC).
                    res.sim        = (strtol(val, nullptr, 10) != 0);
                    res.simPresent = true;
                } else if (strcmp(key, "DISP_BL") == 0 || strcmp(key, "DSP_BL") == 0) {
                    // DSP_BL accepted for tolerance with the other panels'
                    // firmware (IP_TRANSPORT_SPEC.md section 6).
                    int32_t bl = (int32_t)strtol(val, nullptr, 10);
                    if (bl < 0) bl = 0;
                    if (bl > 255) bl = 255;
                    values.dispBl = bl;
                    res.dispBl   = true;
                } else if (cfgKontext && strchr(val, '=') != nullptr) {
                    // Toleranz: "CFG:scale_w=384;scale_h=384;off_x=72;"
                    // Ohne diese Regel werden alle Tokens nach dem ersten als
                    // unbekannte Keys still verworfen - der Frame sieht dann
                    // aus, als haette nur der erste Wert gewirkt (verzerrtes
                    // Bild, Offset bleibt 0).
                    uint32_t m = displaycfgApplyKv(cfg, val);
                    if (m) {
                        res.cfg        = true;
                        res.cfgChanged = true;
                        res.cfgMask   |= m;
                        if (m & CFG_OTA) res.otaRequest = cfg.ota;
                    }
                } else if (strcmp(key, "CFG") == 0) {
                    cfgKontext = true;
                    // CFG:fm=1 kuendigt einen USB-/COM-Flash an: das Overlay
                    // bleibt stehen, weil ein SoC-Reset das TFT nicht loescht -
                    // der Bildschirm zeigt FLASH MODE also auch waehrend
                    // esptool den Chip im Bootloader bearbeitet.
                    const char *fm = strstr(val, "fm=");
                    if (fm) netSetOtaDemo(atoi(fm + 3) ? 0 : -1);
                    uint32_t m = displaycfgApplyKv(cfg, val);
                    if (m) {
                        res.cfg        = true;
                        res.cfgChanged = true;
                        res.cfgMask |= m;
                        // ota=1 oeffnet, ota=0 schliesst das Zeitfenster.
                        if (m & CFG_OTA) res.otaRequest = cfg.ota;
                    }
                }
                // anything else: unknown key -> ignored, never abort
            }
        }
        p = semi + 1;
    }

    // SIM (und kuenftig LANG) sind vollwertige Felder: ein reiner
    // Lebenszeichen-Frame "SEQ42|SIM:0;" MUSS als OK gelten, sonst bricht
    // handleFrame ab, der Watchdog hungert und das Panel bleibt auf
    // "FDC NOT CONNECTED" stehen, obwohl der FDC sendet.
    if (res.dspMask || res.dispBl || res.cfg || res.simPresent || res.langPresent) {
        res.status = ProtoStatus::OK;
    } else {
        res.status = oversize ? ProtoStatus::OVERSIZE : ProtoStatus::EMPTY;
    }
    return res;
}

// ---------------------------------------------------------------------------
// Uplink frame builders
// ---------------------------------------------------------------------------
// All builders funnel through this: on overflow the buffer is cleared and -1
// is returned, so a caller can never send a truncated frame.
static int finish(char *buf, size_t len, int written)
{
    if (!buf || len == 0 || written < 0 || (size_t)written >= len) {
        if (buf && len > 0) buf[0] = '\0';
        return -1;
    }
    return written;
}

int protoBuildBeacon(char *buf, size_t len, const char *mac, const char *ip, const char *fw)
{
    if (!buf || len == 0) return -1;
    return finish(buf, len,
                  snprintf(buf, len, "IDENT:DDRMI;MAC:%s;IP:%s;FW:%s;HW:ESP32S3-R%u;ED:MAQ;",
                           mac ? mac : "00:00:00:00:00:00",
                           ip ? ip : "0.0.0.0",
                           fw ? fw : "0.0.0",
                           (unsigned)ddrmiHwRev()));
}

int protoBuildQnhSet(char *buf, size_t len, int32_t mb)
{
    if (!buf || len == 0) return -1;
    // QNHSET is always sent in mb (hPa) - the display unit is presentation only
    // (spec section 5).
    if (mb < 0) mb = 0;
    if (mb > 9999) mb = 9999;
    return finish(buf, len, snprintf(buf, len, "QNHSET:%ld;", (long)mb));
}

int protoBuildBtn(char *buf, size_t len, const char *name, int state)
{
    if (!buf || len == 0 || !name) {
        if (buf && len > 0) buf[0] = '\0';
        return -1;
    }
    return finish(buf, len, snprintf(buf, len, "BTN:%s:%d;", name, state ? 1 : 0));
}

int protoBuildEncoder(char *buf, size_t len, const char *name, int direction)
{
    if (!buf || len == 0 || !name) {
        if (buf && len > 0) buf[0] = '\0';
        return -1;
    }
    // Direction follows the original MobiFlight encoding:
    // 0 = increase, 2 = decrease.
    return finish(buf, len, snprintf(buf, len, "ENC:%s:%d;", name, direction));
}

int protoBuildOtaProgress(char *buf, size_t len, int percent)
{
    if (!buf || len == 0) return -1;
    if (percent < 0) percent = 0;
    if (percent > 100) percent = 100;
    return finish(buf, len, snprintf(buf, len, "OTA:progress=%d;", percent));
}

int protoBuildOtaDone(char *buf, size_t len)
{
    if (!buf || len == 0) return -1;
    return finish(buf, len, snprintf(buf, len, "OTA:done;"));
}
