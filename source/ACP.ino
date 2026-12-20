// ACP Control Script, (w) 2025 M. Quatember
// Sauberer, human-readable Sketch mit HC165 Off-by-One Fix und Poti-Optimierung
// v2.5 Refactor: kein String mehr (fester Zeilenpuffer), EMA-Glaettung statt
//                Ringpuffer (256 B -> 32 B), DIAG sichert/restauriert den
//                Host-Zustand, toter Code raus, Watchdog an.

#include <EEPROM.h>
#include <avr/wdt.h>

// --- Reset-Grund (Befund 20.12.: ACP startet sporadisch neu, auch bei IDENT/VER) ---
// MCUSR muss VOR dem Quittieren gelesen werden; der Grund geht in die IDENT-Zeile
// ("RST:WDT;" = Watchdog, "BOR" = Spannungsabfall, "EXT" = Reset-Pin/Anlauf).
// Der FDC-Parser teilt an ';' — ein zusaetzliches Token stoert ihn nicht.
uint8_t resetGrund = 0;

static const char* resetGrundText() {
  if (resetGrund & _BV(WDRF)) return "WDT";
  if (resetGrund & _BV(BORF)) return "BOR";
  if (resetGrund & _BV(EXTRF)) return "EXT";
  if (resetGrund & _BV(PORF)) return "POR";
  return "?";
}

// WDT fuettern — ausser im 1200-Baud-Touch mit DTR=low, da will der Arduino-Core
// selbst neu starten (Bootloader).  Als Funktion, weil der Aufruf jetzt an zwei
// Stellen steht (loop + im Serien-Leselauf, der sonst sekundenlang laufen kann).
static inline void wdtFuettern() {
  if (!(Serial.baud() == 1200 && !Serial.dtr())) wdt_reset();
}
#include <string.h>

// --- Pins ---
const int muxSelectPins[] = {A0, A1, A2, A3}; // S0..S3
const int muxOutputPin = A6;

const int inputDataPin  = 16;
const int inputClockPin = 14;
const int inputLatchPin = 15;

const int ledLatchPin = 2;
const int ledClockPin = 5;
const int ledDataPin  = 7;
const int backlightPWM = 3;
const int annunPWM     = 6;

// --- Panel identification ---
const char* PANEL_IDENT = "ACP 1 CPT, v2.6 MAQ";
const char  FW_VERSION[] = "2.6";   // wird von fwbuild fuer den Hex-Namen gelesen
const char  PANEL_SN_PREFIX[] = "ACP-";
unsigned long pauseUntil = 0;

// Serial Number
char CFG_SERIAL_NUMBER[10] = "";

// --- Config variables ---
char CFG_AIRCRAFT_REG[9] = "D-A320";
char CFG_PCB_VERSION[9] = "PCB 1.0";
bool settingsEnabled = false;
const char SETTINGS_PIN[] = "0815";

// --- Hardware revision (EEPROM persistent) ---
// Rev 1: 2 LED shift-registers (16 LEDs)
// Rev 2: 3 LED shift-registers (24 LEDs)
const uint8_t HWREV_MIN = 1;
const uint8_t HWREV_MAX = 2;
const int EEPROM_ADDR_HWREV = 0;
const char* HWREV_PASSWORD = "ACP-HW-SET";
uint8_t hwRevision = 1;

// --- LED state (desired) ---
// Rev 1: LED1 bits 0-6 = backlight (7 LEDs), bit 7 = PA_SEL annunciator
// Rev 2+: LED1 bits 0-5 = backlight (6 LEDs), bits 6-7 = free
const uint8_t BACKLIGHT_MASK1_REV1 = 0b01111111;  // Rev1: bits 0-6 -> backlight, bit 7 = PA_SEL
const uint8_t BACKLIGHT_MASK1_REV2 = 0b00111111;  // Rev2+: bits 0-5 -> backlight

uint8_t desiredLedBacklight = 0x00;  // LED1 free bits only (non-backlight)
uint8_t desiredLedAnnun     = 0x00;
uint8_t desiredLed3         = 0x00;
uint8_t desiredBlLevel      = 0;
uint8_t desiredAnLevel      = 0;

bool diagActive = false;  // Set true during DIAG to bypass backlight mask

// DIAG laeuft 15 s und schluckt waehrenddessen alle LED-/BL-Befehle des Hosts.
// Damit das Panel danach nicht dunkel dasteht, wird der Host-Zustand gesichert.
uint8_t diagSaveBacklight = 0, diagSaveAnnun = 0, diagSave3 = 0;
uint8_t diagSaveBl = 0, diagSaveAn = 0;

// --- Boot state ---
enum BootState { BOOT_INIT, BOOT_SHOW, BOOT_FADE, BOOT_RUNNING };
BootState bootState = BOOT_INIT;
unsigned long bootFadeStart = 0;
const unsigned long BOOT_FADE_DURATION_MS = 1500;
unsigned long bootShowStart = 0;
const unsigned long BOOT_SHOW_STEP_MS = 50;

// ============================================================================
// Serial-Zeilenpuffer (kein String-Objekt -> kein Heap-Fragmentieren)
// ============================================================================
// 200 Byte: der Host darf mehrere Befehle in einer Zeile schicken
// (LED1:00000000;LED2:00000000;LED3:00000000;BL:150;AN:200; = 60 Zeichen),
// und kuenftige Kommandos sollen nicht sofort gegen die Grenze laufen.
// Ueberlauf wird bis zum naechsten ';' verworfen und dem Host gemeldet.
const uint16_t RX_LINE_MAX = 200;
char rxLine[RX_LINE_MAX + 1];
uint16_t rxLen = 0;
bool rxOverflow = false;

// ============================================================================
// UNIVERSAL PARAMETERS (same across all firmware versions)
// ============================================================================
// These parameters should be synchronized via Python at connect time
// Commands: BL:xxx (backlight), AN:xxx (annunciator)
// Smoothing: SMO_THR (threshold), SMO_SAM (samples), SMO_DLY (delay)

// --- Smoothing Parameters (configurable via serial) ---
// SMO_THR: Minimum change threshold for analog inputs (MUX/poti)
// SMO_SAM: Smoothing factor for the EMA (1 = none, 8 = strongest)
// SMO_DLY: Delay in microseconds after analog select (50-1000)
int SMO_THRESHOLD = 10;           // Minimum change to trigger send (default: 10)
int SMO_SAMPLES = 4;              // EMA factor (default: 4)
int SMO_DELAY_US = 300;           // Delay after MUX/analog select (microseconds, default: 300)

// --- Brightness Parameters (configurable via serial) ---
// BL:xxx    Backlight brightness (0-255, PWM)
// AN:xxx    Annunciator brightness (0-255, PWM) - optional per panel
int BL_LEVEL = 0;                 // Backlight current level
int AN_LEVEL = 0;                 // Annunciator current level

// --- Timing / throttles / debounce ---
unsigned long lastLoopTs      = 0;
const unsigned long LOOP_INTERVAL_MS      = 10;
unsigned long lastSendTs      = 0;
const unsigned long SEND_MIN_INTERVAL_MS = 10;
unsigned long lastDebounceTs  = 0;
const unsigned long DEBOUNCE_MS = 12;
int muxVals[16];
int lastMuxVals[16];
// EMA-Glaettung: ein Zustandswert pro Kanal (32 B) statt Ringpuffer (256 B).
// -1 = Kanal hat noch keinen gueltigen Startwert.
int muxAvg[16];
uint8_t inputState1 = 0xFF;
uint8_t inputState2 = 0xFF;
uint8_t lastInputState1 = 0xFF;
uint8_t lastInputState2 = 0xFF;

// --- Combo / DIAG ---
unsigned long comboStartTime = 0;
int comboStage = 0; // 0 idle, 1 running
bool forceSendNext = false;

// ============================================================================
// Helpers: Textformatierung in feste Puffer (kein String, kein sprintf)
// ============================================================================
char* decPad4(int v, char *out) {
  if (v < 0) v = 0; else if (v > 9999) v = 9999;
  out[0] = '0' + (char)(v / 1000);
  out[1] = '0' + (char)((v / 100) % 10);
  out[2] = '0' + (char)((v / 10) % 10);
  out[3] = '0' + (char)(v % 10);
  out[4] = 0;
  return out;
}

char* bin8Str(uint8_t b, char *out) {
  for (int i = 0; i < 8; i++) out[i] = ((b >> (7 - i)) & 1) ? '1' : '0';
  out[8] = 0;
  return out;
}

uint8_t parseBin8(const char *s) {
  uint8_t v = 0;
  for (; *s; s++) {
    if (*s == '0' || *s == '1') v = (uint8_t)((v << 1) | (*s == '1' ? 1 : 0));
  }
  return v;
}

// --- LED HW write ---
void shiftOutLEDs(uint8_t backlightBits, uint8_t annunBits, uint8_t led3Bits) {
  digitalWrite(ledLatchPin, LOW);
  // Bei 3 Registern zuerst das hinterste Register schieben.
  if (hwRevision >= 2) {
    shiftOut(ledDataPin, ledClockPin, MSBFIRST, led3Bits);
  }
  shiftOut(ledDataPin, ledClockPin, MSBFIRST, annunBits);
  shiftOut(ledDataPin, ledClockPin, MSBFIRST, backlightBits);
  digitalWrite(ledLatchPin, HIGH);
}

void applyLEDOutputs() {
  // HW-Rev-abhaengige Backlight-Maske waehlen
  uint8_t blMask = (hwRevision == 1) ? BACKLIGHT_MASK1_REV1 : BACKLIGHT_MASK1_REV2;

  // Combine free bits (from LED1) + backlight bits (from BL)
  // In DIAG mode, bypass mask - direct full 8-bit control
  uint8_t backlightBits = (diagActive || desiredBlLevel > 0) ? blMask : 0x00;
  uint8_t freeBits = diagActive ? desiredLedBacklight : (desiredLedBacklight & ~blMask);
  uint8_t backlightOut = freeBits | backlightBits;

  uint8_t led3Effective = (hwRevision >= 2) ? desiredLed3 : 0x00;
  shiftOutLEDs(backlightOut, desiredLedAnnun, led3Effective);
  // Inverted PWM: BL:0 = off, BL:255 = full brightness
  analogWrite(backlightPWM, 255 - desiredBlLevel);
  analogWrite(annunPWM, desiredAnLevel);

  // Universal brightness cache
  BL_LEVEL = desiredBlLevel;
  AN_LEVEL = desiredAnLevel;
}

void setLEDState(uint8_t backBits, uint8_t annBits, uint8_t led3Bits, uint8_t bl, uint8_t an, bool allowDuringCombo = false) {
  if (comboStage != 0 && !allowDuringCombo) return;
  desiredLedBacklight = backBits;
  desiredLedAnnun     = annBits;
  desiredLed3         = led3Bits;
  desiredBlLevel      = bl;
  desiredAnLevel      = an;
  applyLEDOutputs();
}

// --- HW revision helpers ---
bool isValidHwRevision(int rev) {
  return rev >= HWREV_MIN && rev <= HWREV_MAX;
}

void loadHwRevisionFromEEPROM() {
  uint8_t rev = EEPROM.read(EEPROM_ADDR_HWREV);
  if (isValidHwRevision(rev)) {
    hwRevision = rev;
  } else {
    hwRevision = 1;
    EEPROM.update(EEPROM_ADDR_HWREV, hwRevision);
  }
}

bool saveHwRevisionToEEPROM(uint8_t rev) {
  if (!isValidHwRevision(rev)) return false;
  hwRevision = rev;
  EEPROM.update(EEPROM_ADDR_HWREV, hwRevision);
  return true;
}

// --- EEPROM config v3 infrastructure ---
const int EEPROM_BASE_ADDR = 10; // Start after HWREV byte
const uint16_t EEPROM_MAGIC = 0xA55A;
const uint8_t EEPROM_FORMAT_VERSION = 3;

void generateSerialNumber(char* out) {
  // A0/A1 sind MUX-Select-Ausgaenge - analogRead liefert dort keinen Zufall.
  // A7 ist unbelegt und schwimmt, das bringt echte Entropie.
  randomSeed((uint32_t)micros() + ((uint32_t)analogRead(A7) << 16));
  const char hexChars[] = "0123456789ABCDEF";
  for (int i = 0; i < 8; i++) { out[i] = hexChars[random(0, 16)]; }
  out[8] = 0;
}

uint8_t calcCfgChecksum(uint8_t version, const char *reg8, const char *pcb8, const char *sn9) {
  uint16_t sum = version;
  for (int i = 0; i < 8; i++) sum += (uint8_t)reg8[i];
  for (int i = 0; i < 8; i++) sum += (uint8_t)pcb8[i];
  for (int i = 0; i < 9; i++) sum += (uint8_t)sn9[i];
  return (uint8_t)(sum & 0xFF);
}

void saveHWInfo();

// Text aus einem EEPROM-Feld uebernehmen: nur druckbare Zeichen, Leerzeichen am
// Ende abschneiden, Leerzeichen INNEN erhalten ("PCB 1.2" bleibt "PCB 1.2").
static void copyTrim(char *dst, const char *src, int n) {
  int len = 0;
  for (int i = 0; i < n && src[i]; i++) {
    if (src[i] >= 0x20 && src[i] <= 0x7E) dst[len++] = src[i];
  }
  while (len > 0 && dst[len - 1] == ' ') len--;
  dst[len] = 0;
}

static bool plausibleText(const char *s, int n) {
  bool any = false;
  for (int i = 0; i < n && s[i]; i++) {
    if (s[i] < 0x20 || s[i] > 0x7E) return false;
    if (s[i] != ' ') any = true;
  }
  return any;
}

void loadHWInfo() {
  uint16_t magic = (uint16_t)EEPROM.read(EEPROM_BASE_ADDR) | ((uint16_t)EEPROM.read(EEPROM_BASE_ADDR+1) << 8);
  if (magic != EEPROM_MAGIC) { generateSerialNumber(CFG_SERIAL_NUMBER); saveHWInfo(); return; }

  uint8_t ver = EEPROM.read(EEPROM_BASE_ADDR+2);
  char regbuf[9]; char pcbbuf[9]; char snbuf[10];
  for (int i=0;i<8;i++){regbuf[i]=(char)EEPROM.read(EEPROM_BASE_ADDR+3+i);pcbbuf[i]=(char)EEPROM.read(EEPROM_BASE_ADDR+11+i);}
  regbuf[8]=0; pcbbuf[8]=0;
  for (int i=0;i<9;i++) snbuf[i]=(char)EEPROM.read(EEPROM_BASE_ADDR+19+i);
  snbuf[9]=0;

  // Altformat v1/v2: Reg und PCB sind formatunabhaengig und werden uebernommen,
  // nur die Seriennummer wird neu gewuerfelt (altes Format hatte eine andere Laenge).
  if (ver == 1 || ver == 2) {
    if (plausibleText(regbuf, 8)) copyTrim(CFG_AIRCRAFT_REG, regbuf, 8);
    if (plausibleText(pcbbuf, 8)) copyTrim(CFG_PCB_VERSION, pcbbuf, 8);
    generateSerialNumber(CFG_SERIAL_NUMBER);
    saveHWInfo();
    return;
  }

  // Magic stimmt, aber Format/Checksumme nicht -> Inhalt ist unbrauchbar.
  bool csumOk = (ver == EEPROM_FORMAT_VERSION) &&
                (EEPROM.read(EEPROM_BASE_ADDR+28) == calcCfgChecksum(ver, regbuf, pcbbuf, snbuf));
  if (!csumOk) {
    generateSerialNumber(CFG_SERIAL_NUMBER);
    saveHWInfo();
    return;
  }

  copyTrim(CFG_AIRCRAFT_REG, regbuf, 8);
  copyTrim(CFG_PCB_VERSION, pcbbuf, 8);
  copyTrim(CFG_SERIAL_NUMBER, snbuf, 9);
  if (CFG_SERIAL_NUMBER[0] == 0) { generateSerialNumber(CFG_SERIAL_NUMBER); saveHWInfo(); }
}

void saveHWInfo() {
  char regbuf[8];int rl=strlen(CFG_AIRCRAFT_REG);for(int i=0;i<8;i++)regbuf[i]=(i<rl)?CFG_AIRCRAFT_REG[i]:' ';
  char pcbbuf[8];int pl=strlen(CFG_PCB_VERSION);for(int i=0;i<8;i++)pcbbuf[i]=(i<pl)?CFG_PCB_VERSION[i]:' ';
  char snbuf[9];int sl=strlen(CFG_SERIAL_NUMBER);for(int i=0;i<8;i++)snbuf[i]=(i<sl)?CFG_SERIAL_NUMBER[i]:' ';snbuf[8]=0;
  EEPROM.update(EEPROM_BASE_ADDR+0,(uint8_t)(EEPROM_MAGIC&0xFF));
  EEPROM.update(EEPROM_BASE_ADDR+1,(uint8_t)((EEPROM_MAGIC>>8)&0xFF));
  EEPROM.update(EEPROM_BASE_ADDR+2,EEPROM_FORMAT_VERSION);
  for(int i=0;i<8;i++)EEPROM.update(EEPROM_BASE_ADDR+3+i,(uint8_t)regbuf[i]);
  for(int i=0;i<8;i++)EEPROM.update(EEPROM_BASE_ADDR+11+i,(uint8_t)pcbbuf[i]);
  for(int i=0;i<9;i++)EEPROM.update(EEPROM_BASE_ADDR+19+i,(uint8_t)snbuf[i]);
  EEPROM.update(EEPROM_BASE_ADDR+28,calcCfgChecksum(EEPROM_FORMAT_VERSION,regbuf,pcbbuf,snbuf));
}

void triggerSoftwareReset() {
  Serial.flush(); delay(50);
  wdt_enable(WDTO_15MS);
  while(true){}
}

// --- MUX read helpers ---
int readMuxChannelRaw(int idx) {
  for (int b = 0; b < 4; ++b) digitalWrite(muxSelectPins[b], (idx >> b) & 1);
  delayMicroseconds(SMO_DELAY_US);
  return constrain(analogRead(muxOutputPin), 0, 1023);
}

// --- MUX Smoothing (EMA) ---
// avg = (avg*(N-1) + raw + N/2) / N - mit Rundung, damit der Wert bei kleinen
// Differenzen nicht stehen bleibt (Integer-Division wuerde sonst abschneiden).
int getMuxSmoothed(int channel, int rawValue) {
  int n = SMO_SAMPLES; if (n < 1) n = 1;
  if (muxAvg[channel] < 0 || n == 1) {
    muxAvg[channel] = rawValue;
    return rawValue;
  }
  long acc = (long)muxAvg[channel] * (n - 1) + rawValue + (n >> 1);
  muxAvg[channel] = (int)(acc / n);
  return muxAvg[channel];
}

// --- Shift Register read (HC165) with Off-by-One Fix ---
void readShiftRegisters(uint8_t &in1, uint8_t &in2) {
    // Latch
    digitalWrite(inputLatchPin, LOW);
    delayMicroseconds(20);
    digitalWrite(inputLatchPin, HIGH);
    delayMicroseconds(20);

    // Read shift registers
    byte raw1 = shiftIn(inputDataPin, inputClockPin, MSBFIRST);
    byte raw2 = shiftIn(inputDataPin, inputClockPin, MSBFIRST);
    in1 = ~raw1;
    in2 = ~raw2;

    // Clock pulses to stabilize HC165 (Timing-Fix)
    digitalWrite(inputLatchPin, LOW);
    delayMicroseconds(20);
    digitalWrite(inputLatchPin, HIGH);
    delayMicroseconds(20);
    for (int i = 0; i < 16; i++) {
        digitalWrite(inputClockPin, LOW);
        delayMicroseconds(5);
        digitalWrite(inputClockPin, HIGH);
        delayMicroseconds(5);
    }
}

// --- Serial IDENT / state ---
void sendIdentAndState() {
  // Format: IDENT:<Name>, v<FW> MAQ, HWREV:<n>, SN:<SN>;STATE:RUNNING;
  // HWREV steht bewusst direkt hinter der FW — der FDC liest es per Regex aus der
  // ganzen Zeile und blendet es aus dem Kopf aus (serialmgmt.parse_ident_details).
  Serial.print("IDENT:"); Serial.print(PANEL_IDENT);
  Serial.print(", HWREV:"); Serial.print(hwRevision);
  if (CFG_SERIAL_NUMBER[0] != 0) {
    Serial.print(", SN:"); Serial.print(PANEL_SN_PREFIX); Serial.print(CFG_SERIAL_NUMBER);
  }
  Serial.print(";STATE:RUNNING;RST:");
  Serial.print(resetGrundText());
  Serial.print(";");
  Serial.println();
}

// ============================================================================
// Serial command parsing
// ============================================================================
static char* trimInPlace(char *s) {
  while (*s == ' ' || *s == '\t') s++;
  char *end = s + strlen(s);
  while (end > s && (end[-1] == ' ' || end[-1] == '\t')) *--end = 0;
  return s;
}

static void upperInPlace(char *s) {
  for (; *s; s++) if (*s >= 'a' && *s <= 'z') *s = (char)(*s - 32);
}

static bool ieq(const char *a, const char *b) { return strcasecmp(a, b) == 0; }

// "SET ..." - eigene Behandlung, weil die Nutzlast selbst noch einen Doppelpunkt
// enthaelt ("SET SN:D27B18BB" -> key waere sonst "SET SN").
// Der Host schickt sowohl "SET ENA:0815" als auch "SET SN:D27B18BB".
static void handleSetCommand(char *tok) {
  char *p = tok + 3;                       // hinter "SET"
  if (*p == ' ' || *p == ':') p++;
  char *cmd = p;
  char *arg = p + strlen(p);
  char *colon = strchr(p, ':');
  if (colon) { *colon = 0; arg = trimInPlace(colon + 1); }
  cmd = trimInPlace(cmd);
  upperInPlace(cmd);

  if (ieq(cmd, "ENA")) {
    if (strcmp(arg, SETTINGS_PIN) == 0) { settingsEnabled = true; Serial.println("SET ENA> ;"); }
    else { Serial.println("SET ENA:FAIL ;"); }
  }
  else if (ieq(cmd, "FW") && settingsEnabled) {
    char *dot = strchr(arg, '.');
    if (dot > arg && dot[1] != 0) {
      int major = atoi(arg);
      int minor = atoi(dot + 1);
      if (major >= 1 && major <= 9 && minor >= 0 && minor <= 9) {
        char buf[9];
        buf[0]='P'; buf[1]='C'; buf[2]='b'; buf[3]=' ';
        buf[4]='0'+(char)major; buf[5]='.'; buf[6]='0'+(char)minor; buf[7]=0;
        strncpy(CFG_PCB_VERSION, buf, 9);
        CFG_PCB_VERSION[8] = 0;
        Serial.println("SET FW:OK ;");
      } else Serial.println("SET FW:RANGE ;");
    } else Serial.println("SET FW:FORMAT ;");
  }
  else if (ieq(cmd, "ACID") && settingsEnabled) {
    int len = (int)strlen(arg);
    bool valid = (len >= 3 && len <= 8) && arg[1] == '-' && isAlpha(arg[0]);
    for (int i = 2; i < len && valid; i++) if (!isAlpha(arg[i])) valid = false;
    if (valid) {
      strncpy(CFG_AIRCRAFT_REG, arg, 8);
      CFG_AIRCRAFT_REG[8] = 0;
      Serial.println("SET ACID:OK ;");
    } else Serial.println("SET ACID:FORMAT ;");
  }
  else if (ieq(cmd, "SN") && settingsEnabled) {
    bool valid = (strlen(arg) == 8);
    for (int i = 0; i < 8 && valid; i++) {
      char c = arg[i];
      if (!((c >= '0' && c <= '9') || (c >= 'A' && c <= 'F') || (c >= 'a' && c <= 'f'))) valid = false;
    }
    if (valid) {
      upperInPlace(arg);
      for (int i = 0; i < 8; i++) CFG_SERIAL_NUMBER[i] = arg[i];
      CFG_SERIAL_NUMBER[8] = 0;
      Serial.print("SET SN:OK:"); Serial.print(PANEL_SN_PREFIX); Serial.println(CFG_SERIAL_NUMBER);
    } else Serial.println("SET SN:FORMAT ;");
  }
  else if (ieq(cmd, "EXIT")) {
    settingsEnabled = false; Serial.println("SET EXIT:OK ;");
  }
  else if (ieq(cmd, "WRI") && settingsEnabled) {
    if (strcasecmp(arg, "YES") == 0) {
      saveHWInfo(); settingsEnabled = false; Serial.println("SET WRI:OK ;"); triggerSoftwareReset();
    } else Serial.println("SET WRI:FORMAT ;");
  }
  else if (ieq(cmd, "WRITE")) {
    if (settingsEnabled) { saveHWInfo(); settingsEnabled = false; Serial.println("WRITE:OK ;"); }
    else Serial.println("WRITE:LOCKED ;");
  }
}

static void handleToken(char *tok) {
  tok = trimInPlace(tok);
  if (*tok == 0) return;

  // "SET ..." zuerst abfangen (die Nutzlast enthaelt selbst einen Doppelpunkt)
  if (strncasecmp(tok, "SET", 3) == 0 && (tok[3] == 0 || tok[3] == ' ' || tok[3] == ':')) {
    handleSetCommand(tok);
    return;
  }

  char *colon = strchr(tok, ':');
  if (!colon) {
    // Einzelbefehle ohne Nutzlast
    if (ieq(tok, "VER") || ieq(tok, "VERSION")) {
      sendIdentAndState();
      // Boot-Fade bei Host-Connect starten
      if (bootState == BOOT_RUNNING) { bootState = BOOT_FADE; bootFadeStart = millis(); }
      pauseUntil = millis() + 200;
      return;
    }
    if (ieq(tok, "HWREV")) {
      Serial.print("HWREV:"); Serial.print(hwRevision); Serial.println(";");
      return;
    }
    if (ieq(tok, "PCB")) {
      // Der FDC fragt die PCB-Version mit "PCB\n" ab und erwartet "PCB:vX.Y ;"
      Serial.print("PCB:");
      char* sp = strchr(CFG_PCB_VERSION, ' ');
      if (sp && *(sp + 1)) { Serial.print("v"); Serial.print(sp + 1); }
      else { Serial.print(CFG_PCB_VERSION); }
      Serial.println(" ;");
      return;
    }
    if (ieq(tok, "REQ")) { forceSendNext = true; return; }
    return;
  }

  *colon = 0;
  char *key = trimInPlace(tok);
  char *val = trimInPlace(colon + 1);

  if (ieq(key, "LED1")) {
    uint8_t blMask = (hwRevision == 1) ? BACKLIGHT_MASK1_REV1 : BACKLIGHT_MASK1_REV2;
    setLEDState(parseBin8(val) & ~blMask, desiredLedAnnun, desiredLed3, desiredBlLevel, desiredAnLevel);
  }
  else if (ieq(key, "LED2")) setLEDState(desiredLedBacklight, parseBin8(val), desiredLed3, desiredBlLevel, desiredAnLevel);
  else if (ieq(key, "LED3")) setLEDState(desiredLedBacklight, desiredLedAnnun, parseBin8(val), desiredBlLevel, desiredAnLevel);
  else if (ieq(key, "BL")) { BL_LEVEL = constrain(atoi(val), 0, 255); setLEDState(desiredLedBacklight, desiredLedAnnun, desiredLed3, (uint8_t)BL_LEVEL, desiredAnLevel); }
  else if (ieq(key, "AN")) { AN_LEVEL = constrain(atoi(val), 0, 255); setLEDState(desiredLedBacklight, desiredLedAnnun, desiredLed3, desiredBlLevel, (uint8_t)AN_LEVEL); }
  else if (ieq(key, "SMO_THR")) SMO_THRESHOLD = constrain(atoi(val), 1, 100);
  else if (ieq(key, "SMO_SAM")) SMO_SAMPLES = constrain(atoi(val), 1, 8);
  else if (ieq(key, "SMO_DLY")) SMO_DELAY_US = constrain(atoi(val), 50, 1000);
  else if (ieq(key, "HWREVSET")) {
    char *comma = strchr(val, ',');
    if (comma) {
      *comma = 0;
      char *revStr = trimInPlace(val);
      char *pwdStr = trimInPlace(comma + 1);
      int newRev = atoi(revStr);
      if (strcmp(pwdStr, HWREV_PASSWORD) == 0 && isValidHwRevision(newRev)) {
        saveHwRevisionToEEPROM((uint8_t)newRev);
        Serial.print("HWREVSET:OK;HWREV:"); Serial.print(hwRevision); Serial.println(";");
        applyLEDOutputs();
      } else Serial.println("HWREVSET:ERR;");
    } else Serial.println("HWREVSET:ERR;");
  }
}

void processSerialTokensFromHost() {
  while (Serial.available()) {
    // Streamt der Host dauerhaft (Testmodus), bleibt diese Schleife laufen —
    // ohne Fuettern hier laeuft der WDT (2 s) ab und das Panel startet neu.
    wdtFuettern();
    char c = (char)Serial.read();
    if (c == '\r') continue;
    if (c == '\n') c = ';';
    if (rxOverflow) {
      // Rest der zu langen Zeile bis zum Trenner verwerfen
      if (c == ';') { rxOverflow = false; rxLen = 0; }
      continue;
    }
    if (c == ';') {
      rxLine[rxLen] = 0;
      rxLen = 0;
      handleToken(rxLine);
      continue;
    }
    if (rxLen >= RX_LINE_MAX) {
      rxOverflow = true;
      rxLen = 0;
      Serial.println("ERR:RXOVF;");
      continue;
    }
    rxLine[rxLen++] = c;
  }
}

// --- Status ---
// Full status frame: all 16 MUX + IN1 + IN2.
// Used on startup (forceSendNext) and REQ - keeps the SIM fully in sync with the panel.
// After sending, the change-detection state is synced so no duplicate change frames follow.
void sendFullStatus() {
  unsigned long now = millis();
  if (!forceSendNext && (now - lastSendTs) < SEND_MIN_INTERVAL_MS) return;
  char buf[6];
  for (int i=0;i<16;i++){
    Serial.print("MUX");Serial.print(i);Serial.print(":");Serial.print(decPad4(muxVals[i], buf));Serial.print(";");
    lastMuxVals[i] = muxVals[i];
  }
  char b1[9]; char b2[9];
  Serial.print("IN1:"); Serial.print(bin8Str(inputState1, b1));
  Serial.print(";IN2:"); Serial.println(bin8Str(inputState2, b2));
  lastInputState1 = inputState1; lastInputState2 = inputState2;
  lastSendTs = now; forceSendNext = false;
}

// Change-only frame: sends only the MUX channel(s) that moved >= SMO_THRESHOLD.
// Potentiometer rotation now pushes only the changed channel - no full-frame chatter.
// lastMuxVals is updated only when the frame is actually sent (throttle-safe: no lost changes).
void sendMuxChanges() {
  unsigned long now = millis();
  if ((now - lastSendTs) < SEND_MIN_INTERVAL_MS) return;
  bool any = false;
  char buf[6];
  for (int i=0;i<16;i++){
    if(abs(muxVals[i]-lastMuxVals[i])>=SMO_THRESHOLD){
      Serial.print("MUX");Serial.print(i);Serial.print(":");Serial.print(decPad4(muxVals[i], buf));Serial.print(";");
      lastMuxVals[i] = muxVals[i];
      any = true;
    }
  }
  if(any){ Serial.println(); lastSendTs = now; }
}

// Change-only frame for buttons: IN1+IN2 are ALWAYS sent together
// (the Python parser only emits inputs_update when both registers arrive in the same frame).
// Returns true when actually sent - caller updates its "last" state only then,
// so a throttled button press is re-sent on the next loop instead of being lost.
bool sendInputChanges() {
  unsigned long now = millis();
  if ((now - lastSendTs) < SEND_MIN_INTERVAL_MS) return false;
  char b1[9]; char b2[9];
  Serial.print("IN1:"); Serial.print(bin8Str(inputState1, b1));
  Serial.print(";IN2:"); Serial.println(bin8Str(inputState2, b2));
  lastSendTs = now;
  return true;
}

// --- Boot lightshow (non-blocking) ---
// Runs as a state machine inside loop(): a single LED chases through the free
// registers (LED2 + LED3) while the backlight group breathes with BL.
// Serial stays fully live during the show - the SIM can connect right away.
void bootShowUpdate() {
  unsigned long elapsed = millis() - bootShowStart;
  const int chaserBits = (hwRevision >= 2) ? 16 : 8;      // LED2 (+LED3 on Rev2)
  const unsigned long phaseLen = (unsigned long)chaserBits * BOOT_SHOW_STEP_MS;
  const unsigned long blinkOn  = 2 * phaseLen;            // all on (short)
  const unsigned long blinkOff = blinkOn + 120;           // all off (short)
  const unsigned long totalMs  = blinkOff + 120;

  uint8_t led2 = 0;
  uint8_t led3 = 0;
  uint8_t bl   = 0;

  if (elapsed < phaseLen) {
    // Chaser forward: bit wanders 0..n-1
    int pos = elapsed / BOOT_SHOW_STEP_MS;
    if (pos < 8) led2 = (uint8_t)(1 << (7 - pos));         // MSB-first like bin8()
    else         led3 = (uint8_t)(1 << (15 - pos));
    bl = (uint8_t)(40 + (elapsed % BOOT_SHOW_STEP_MS) * 200 / BOOT_SHOW_STEP_MS);  // breathe up 40..240
  } else if (elapsed < 2 * phaseLen) {
    // Chaser backward
    unsigned long t = elapsed - phaseLen;
    int pos = chaserBits - 1 - (int)(t / BOOT_SHOW_STEP_MS);
    if (pos < 8) led2 = (uint8_t)(1 << (7 - pos));
    else         led3 = (uint8_t)(1 << (15 - pos));
    bl = (uint8_t)(240 - (t % BOOT_SHOW_STEP_MS) * 200 / BOOT_SHOW_STEP_MS);        // breathe down 240..40
  } else if (elapsed < blinkOff) {
    // All on (short blink)
    led2 = 0xFF; led3 = 0xFF; bl = 200;
  } else if (elapsed < totalMs) {
    // All off
    led2 = 0x00; led3 = 0x00; bl = 0;
  } else {
    // Show finished -> normal operation
    bootState = BOOT_RUNNING;
  }

  desiredLedBacklight = 0x00;   // LED1 free bits (PA_SEL) stay off during show
  desiredLedAnnun = led2;
  desiredLed3 = led3;
  desiredBlLevel = bl;
  desiredAnLevel = 0;
  applyLEDOutputs();
}

// --- Setup ---
void setup() {
  resetGrund = MCUSR;  // VOR dem Quittieren lesen — landet in der IDENT-Zeile
  MCUSR = 0;           // Reset-Grund quittieren, sonst bleibt der WDT aktiv
  wdt_disable();
  Serial.begin(115200);
  loadHwRevisionFromEEPROM();
  loadHWInfo();
  for(int i=0;i<4;i++) pinMode(muxSelectPins[i], OUTPUT);
  pinMode(muxOutputPin, INPUT);
  pinMode(inputDataPin, INPUT); pinMode(inputClockPin, OUTPUT); pinMode(inputLatchPin, OUTPUT);
  pinMode(ledLatchPin, OUTPUT); pinMode(ledClockPin, OUTPUT); pinMode(ledDataPin, OUTPUT);
  pinMode(backlightPWM, OUTPUT); pinMode(annunPWM, OUTPUT);
  analogWrite(backlightPWM,255); analogWrite(annunPWM,0);  // Invertierte PWM: 255=AUS (kein Backlight beim Boot)
  for(int i=0;i<16;i++){muxVals[i]=0; lastMuxVals[i]=-9999; muxAvg[i]=-1;}
  lastInputState1=0xFF; lastInputState2=0xFF;
  // Boot-Lightshow beim Power-On (non-blocking, laeuft im loop())
  bootState = BOOT_SHOW;
  bootShowStart = millis();
  desiredBlLevel = 0;
  applyLEDOutputs();
  sendIdentAndState();
  forceSendNext = true;
  wdt_enable(WDTO_2S);   // Selbstheilung, falls der Sketch haengt
}

// --- Main Loop ---
void loop() {
  // Der Arduino-Core loest den Bootloader-Reset ueber den Watchdog aus: bei einem
  // 1200-Baud-Touch mit DTR=low armt er selbst WDTO_120MS.  Fuettern wir den WDT
  // in diesem Zustand weiter, kommt der Reset nie und avrdude findet keinen
  // Bootloader (Symptom: butterfly_recv failed / "Kein Upload-Port gefunden").
  // Deshalb genau dann nicht nachfuettern (siehe wdtFuettern()).
  wdtFuettern();
  unsigned long now = millis();
  if (now < pauseUntil) return;

  // -- Boot lightshow (non-blocking; serial & status stay LIVE) --
  if (bootState == BOOT_SHOW) {
    bootShowUpdate();
  }

  // -- Boot backlight welcome pulse (fade-IN + fade-OUT, non-blocking) --
  if (bootState == BOOT_FADE) {
    unsigned long elapsed = now - bootFadeStart;
    unsigned long totalMs = BOOT_FADE_DURATION_MS * 2;  // in + out
    if (elapsed >= totalMs) {
      desiredBlLevel = 0;
      applyLEDOutputs();
      bootState = BOOT_RUNNING;
    } else if (elapsed < BOOT_FADE_DURATION_MS) {
      // Phase 1: fade IN  0 -> 255
      desiredBlLevel = (uint8_t)((unsigned long)255 * elapsed / BOOT_FADE_DURATION_MS);
      applyLEDOutputs();
    } else {
      // Phase 2: fade OUT  255 -> 0
      unsigned long outElapsed = elapsed - BOOT_FADE_DURATION_MS;
      desiredBlLevel = 255 - (uint8_t)((unsigned long)255 * outElapsed / BOOT_FADE_DURATION_MS);
      applyLEDOutputs();
    }
    return;  // Skip main loop during fade
  }

  processSerialTokensFromHost();
  if(now - lastLoopTs < LOOP_INTERVAL_MS) return; lastLoopTs=now;

  // --- Read MUX ---
  for(int i=0;i<16;i++){
    int rawVal = readMuxChannelRaw(i);
    muxVals[i] = getMuxSmoothed(i, rawVal);
  }

  // --- Read ShiftRegisters (HC165) ---
  readShiftRegisters(inputState1,inputState2);

  // --- Full status on request (REQ / startup sync) ---
  // Sends ALL 16 MUX + IN1 + IN2 so the SIM is fully in sync with the panel.
  if(forceSendNext){
    sendFullStatus();
  }

  // --- Button Changes (change-only frame: IN1+IN2 together) ---
  if(inputState1 != lastInputState1 || inputState2 != lastInputState2){
    if(now - lastDebounceTs >= DEBOUNCE_MS){
      lastDebounceTs = now;
      // Only accept the change as "sent" when the frame actually went out -
      // otherwise a throttled press is retried on the next loop, not lost.
      if(sendInputChanges()){
        lastInputState1 = inputState1;
        lastInputState2 = inputState2;
      }
    }
  }

  // --- MUX changes (change-only frame, using SMO_THRESHOLD parameter) ---
  sendMuxChanges();

  // --- DIAG Combo ---
  // Tastenmuster: IN1 Bit 0 + Bit 6 (0b01000001) und IN2 Bit 3 (0b00001000)
  // gleichzeitig -> 15 s Volltest. Welche drei Tasten das physikalisch sind,
  // steht im FDC-INI (ACP 1 CPT); waehrend DIAG sind Host-Befehle gesperrt.
  bool comboNow = (inputState1==0b01000001)&&(inputState2==0b00001000);
  if(comboNow && comboStage==0){
    diagSaveBacklight = desiredLedBacklight; diagSaveAnnun = desiredLedAnnun;
    diagSave3 = desiredLed3; diagSaveBl = desiredBlLevel; diagSaveAn = desiredAnLevel;
    comboStage=1; comboStartTime=now; diagActive=true;
    Serial.println("DIAG START");
    setLEDState(0xFF,0xFF,0xFF,200,200,true);
  }
  if(comboStage==1 && (now-comboStartTime)>=15000){
    comboStage=0; diagActive=false;
    Serial.println("DIAG END");
    // Host-Zustand wiederherstellen, damit das Panel nicht dunkel stehen bleibt
    setLEDState(diagSaveBacklight, diagSaveAnnun, diagSave3, diagSaveBl, diagSaveAn, true);
  }
}
