//
// demo.cpp — BLANK / RESET / SHOW fuer das DDRMI-Panel.
//
// SHOW ist eine reine Werte-Choreografie: waehrend der 30 s ueberschreibt
// demoTick() die von aussen kommenden Werte. Der FDC darf also weiter
// senden — die Demo hat Vorrang, bis sie ausgelaufen ist.
//
#include "demo.h"

#include <math.h>

#include "DDRMICommon.h"
#include "CC_DDRMI.h"
#include "proto.h"

namespace {

// Gesamtdauer eines Durchlaufs: 1 Minute.
const uint32_t SHOW_DURATION_MS = 60000;

// Werte am Anfang und Ende der Choreografie. DME-1 ist der Anflug (Entfernung
// sinkt), DME-2 der Abflug (Entfernung steigt). Beide Peilungen wandern
// gegenlaeufig, die Rose dreht einmal komplett herum.
const float HDG_VON   = 0.0f,   HDG_BIS   = 360.0f;
const float BRG1_VON  = 20.0f,  BRG1_BIS  = 200.0f;
const float BRG2_VON  = 300.0f, BRG2_BIS  = 100.0f;
const float DME1_VON  = 40.0f,  DME1_BIS  = 0.4f;    // Anflug
const float DME2_VON  = 0.6f,   DME2_BIS  = 45.0f;   // Abflug

bool     g_active  = false;
uint32_t g_startMs = 0;

float lerp(float a, float b, float t) { return a + (b - a) * t; }

// Fortschritt 0..1 innerhalb eines Abschnitts.
float frac(uint32_t t, uint32_t von, uint32_t bis)
{
    if (t <= von) return 0.0f;
    if (t >= bis) return 1.0f;
    return (float)(t - von) / (float)(bis - von);
}

// Weicher Ein-/Auslauf, damit die Uebergaenge nicht rucken.
float ease(float t)
{
    if (t <= 0.0f) return 0.0f;
    if (t >= 1.0f) return 1.0f;
    return t * t * (3.0f - 2.0f * t);
}

}  // namespace

void demoBlank()
{
    g_active = false;

    ddrmiState.rawAirspeed      = 0.0f;
    ddrmiState.airspeed         = 0.0f;
    ddrmiState.trueAirspeed     = 0.0f;
    ddrmiState.machSpeed        = 0.0f;
    ddrmiState.rawAltitude      = 0.0f;
    ddrmiState.altitude         = 0.0f;
    ddrmiState.rawVerticalSpeed = 0;
    ddrmiState.verticalSpeed    = 0;
    ddrmiState.rawPitchAngle    = 0.0f;
    ddrmiState.pitchAngle       = 0.0f;
    ddrmiState.rawBankAngle     = 0.0f;
    ddrmiState.bankAngle        = 0.0f;
    ddrmiState.rawBallPos       = 0.0f;
    ddrmiState.ballPos          = 0.0f;
    ddrmiState.mbPressure       = 1013;
    ddrmiState.isStdPressure    = 0;
    ddrmiState.lsActive         = 0;
    ddrmiState.lsLocDev         = 0.0f;
    ddrmiState.lsLocValid       = 0;
    ddrmiState.lsGsDev          = 0.0f;
    ddrmiState.lsGsValid        = 0;
    ddrmiState.forceRedraw      = true;

    Serial.println("[demo] BLANK - Werte auf Startwerte");
}

void demoReboot()
{
    Serial.println("[demo] RESET - Panel bootet neu");
    Serial.flush();
    delay(150);          // Antwort/Logzeile noch rausschreiben
    ESP.restart();
}

void demoStartShow(uint32_t nowMs)
{
    g_active  = true;
    g_startMs = nowMs;
    ddrmiState.forceRedraw = true;
    Serial.println("[demo] SHOW - 30 s Demo-Flug gestartet");
}

bool demoShowActive(uint32_t nowMs)
{
    if (!g_active) return false;
    if ((uint32_t)(nowMs - g_startMs) >= SHOW_DURATION_MS) {
        g_active = false;
        Serial.println("[demo] SHOW beendet");
        return false;
    }
    return true;
}

void demoTick(uint32_t nowMs)
{
    if (!demoShowActive(nowMs)) return;

    const uint32_t t = (uint32_t)(nowMs - g_startMs);
    const float k    = ease(frac(t, 0, SHOW_DURATION_MS));   // 0..1 weich

    // DME-1: Anflug - die Entfernung nimmt ab. sqrt macht den Endanflug
    // langsamer (die letzten Meilen kriechen), so wie es sich anfuehlt.
    const float dme1 = lerp(DME1_VON, DME1_BIS, sqrtf(k));
    // DME-2: Abflug - linear weg vom Sender.
    const float dme2 = lerp(DME2_VON, DME2_BIS, k);

    const float hdg  = lerp(HDG_VON,  HDG_BIS,  k);
    const float brg1 = lerp(BRG1_VON, BRG1_BIS, k);
    const float brg2 = lerp(BRG2_VON, BRG2_BIS, k);

    // Alles ueber setDsp(): die Glättung in update() macht daraus die weiche
    // Bewegung, drawDme()/die Rose lesen die geglaetteten Werte.
    ddrmi.setDsp(DDRMI_DSP_HDG,  hdg,  0);
    ddrmi.setDsp(DDRMI_DSP_BRG1, brg1, 0);
    ddrmi.setDsp(DDRMI_DSP_BRG2, brg2, 0);
    ddrmi.setDsp(DDRMI_DSP_DME1, dme1, 0);
    ddrmi.setDsp(DDRMI_DSP_DME2, dme2, 0);
    ddrmi.setDsp(DDRMI_DSP_SEL1, 0, 0);
    ddrmi.setDsp(DDRMI_DSP_SEL2, 0, 0);
    ddrmi.setDsp(DDRMI_DSP_VALID1, 0, 1);
    ddrmi.setDsp(DDRMI_DSP_VALID2, 0, 1);
    ddrmi.setDsp(DDRMI_DSP_DMEV1,  0, 1);
    ddrmi.setDsp(DDRMI_DSP_DMEV2,  0, 1);
    ddrmi.setDsp(DDRMI_DSP_HDGV,   0, 1);

    ddrmiState.forceRedraw = true;
}
