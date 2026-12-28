// ATC Control Script, (w) 2025 M. Quatember
// Based on RMP architecture with MAX7219 display, shift register inputs, and LED sink drivers

#include <LedControl.h>
#include <EEPROM.h>
#include <avr/wdt.h>

// WDT fuettern — ausser im 1200-Baud-Touch mit DTR=low (Bootloader-Reset).
static inline void wdtFuettern() {
  if (!(Serial.baud() == 1200 && !Serial.dtr())) wdt_reset();
}

// ============================================================================
// PIN DEFINITIONS
// ============================================================================

// MAX7219 7-segment display (1x, 4 digits)
const int max7219DataPin  = 1;   // DIN
const int max7219CSPin    = 0;   // CS
const int max7219ClkPin   = 2;   // CLK

// Backlight Driver (74HC595, 1x)
const int blLatchPin = 4;
const int blClockPin = 5;
const int blDataPin  = 6;

// PWM brightness control
const int pwmBrightness = 3;

// Input Shift Registers (HC165, 1x)
const int inputDataPin  = A1;  // Serial data in
const int inputClockPin = A2;  // Clock
const int inputLatchPin = A3;  // Latch (parallel load)

// Direct-wired LEDs
const int ledAtcFail = 7;   // ATC FAIL indicator

// Direct-wired Inputs (mapped as IN3)
// IN3 bit mapping (active-low with INPUT_PULLUP):
//   bit 0 = ON     (Pin 8)
//   bit 1 = SYS2   (Pin 9)
//   bit 2 = SYS1   (Pin 10)
//   bit 3 = IDENT  (Pin 14)
//   bit 4 = AUTO   (Pin 15)
//   bit 5 = CLR    (Pin 16)
//   bit 6 = STBY   (Pin A0)
const int pinOn        = 8;   // ON     → IN3 bit 0
const int pinSys2      = 9;   // SYS2   → IN3 bit 1
const int pinSys1      = 10;  // SYS1   → IN3 bit 2
const int pinIdent     = 14;  // IDENT  → IN3 bit 3
const int pinAuto      = 15;  // AUTO   → IN3 bit 4
const int pinClr       = 16;  // CLR    → IN3 bit 5
const int pinStby      = A0;  // STBY   → IN3 bit 6

// ============================================================================
// PANEL IDENTIFICATION
// ============================================================================
const char* PANEL_IDENT = "ATC, v1.6 MAQ";
const char  FW_VERSION[] = "1.6";
const char  PANEL_SN_PREFIX[] = "ATC-";
bool identSentOnStart = false;
unsigned long pauseUntil = 0;

// Serial Number – eindeutige Panel-ID
char CFG_SERIAL_NUMBER[10] = "";  // 8 hex chars + null

// ============================================================================
// MAX7219 DISPLAY SETUP
// ============================================================================
// LedControl(dataPin, clkPin, csPin, numDevices) — only 1 device, 4 digits
LedControl lc = LedControl(max7219DataPin, max7219ClkPin, max7219CSPin, 1);

const int DISP_DEVICE = 0;

// ============================================================================
// LED STATE (desired + hardware cache)
// ============================================================================
// Backlight: ALLE 8 Ausgaenge des 74HC595 sind Backlight-LEDs (siehe
// manual/ATC_Manual.md); die einzige Annunciator-LED (ATC FAIL) haengt direkt
// am Arduino (Pin 7). LED1 ist damit das vollstaendige 8-Bit-Backlight-Muster,
// BL/BLT steuert ausschliesslich die Helligkeit (PWM).
const uint8_t BACKLIGHT_MASK = 0b11111111;  // alle 8 Bits = Backlight

uint8_t desiredBacklight = 0x00;   // LED1-Muster: alle 8 Bits = Backlight

bool desiredAtcFailLed = true;   // true = ATC FAIL active (LED ON until host clears it via STATE:01 or LED2:00000000)
bool ledTestActive     = false; // true during boot/DIAG LED tests (disables offline-force for ATC FAIL)

uint8_t desiredBrightness = 0;

bool diagActive = false;  // DIAG-Testmodus (Muster werden direkt ausgegeben)

// DIAG sichert/restauriert den Host-Zustand (LEDs, Helligkeit, Anzeige)
// diagSaveDisplayCfg: Bits 0-3 = Display-Helligkeit, Bit 4 = ATC FAIL LED
uint8_t diagSaveBacklight = 0;
uint8_t diagSaveBrightness = 0;
uint8_t diagSaveDisplayCfg = 15;
char diagSaveText[5] = "    ";

// ============================================================================
// DISPLAY STATE
// ============================================================================
char displayText4[9] = "    ";  // 4 chars window for the single 4-digit display
uint8_t displayBrightness = 15;  // MAX7219 brightness (0-15), default full

// XPDR multi-source display routing
//   dsp1 = complete squawk   (L:N_FREQ_XPDR_SELECTED)
//   dsp2 = char count 0..4   (L:N_PED_XPDR_CHAR_DISPLAYED)
//   dsp3 = partial/standby   (L:N_FREQ_STANDBY_XPDR_SELECTED)
char dsp1Value[8] = "";   // complete squawk code
int    dsp2Value = -1;      // character count (-1 = never received, 0..4)
char dsp3Value[8] = "";   // standby / partial entry
bool   dsp2Active = false;  // true once first dsp2 received (enables routing)

// Scrolling support for the 4-digit display
char currentFull[9] = "";
int scrollOffset = 0;
unsigned long lastScrollTs = 0;
const unsigned long SCROLL_INTERVAL_MS = 300;
bool scrollEnabled = false;

// ============================================================================
// INPUT STATE (2x daisy-chained HC165 + direct pins)
// ============================================================================
uint8_t  inputState1 = 0x00;     // 8 bits from 1st HC165 (IN1)
uint8_t  inputState2 = 0x00;     // 8 bits from 2nd HC165 (IN2)
uint8_t  inputState3 = 0x00;     // 7 bits from direct pins (IN3, bit 7 = 0)
uint8_t  lastInputState1 = 0x00;
uint8_t  lastInputState2 = 0x00;
uint8_t  lastInputState3 = 0x00;
uint8_t  prevInputState1 = 0x00;
uint8_t  prevInputState2 = 0x00;
uint8_t  prevInputState3 = 0x00;

// ============================================================================
// TIMING / THROTTLES / DEBOUNCE
// ============================================================================
unsigned long lastLoopTs = 0;
const unsigned long LOOP_INTERVAL_MS = 10;

unsigned long lastSendTs = 0;
const unsigned long SEND_MIN_INTERVAL_MS = 10;

unsigned long lastDebounceTs = 0;

// ============================================================================
// CONFIGURATION PARAMETERS (before first use in functions)
// ============================================================================
uint8_t  CFG_BUTTON_DEBOUNCE = 25;     // Button debounce time in ms (00-99), default 25ms
uint16_t CFG_LED_REFRESH = 1200;      // LED refresh interval in ms, default 1200ms
uint16_t CFG_DISPLAY_REFRESH = 1200;  // Display refresh interval in ms, default 1200ms
char     CFG_AIRCRAFT_REG[9] = "D-A320"; // Aircraft registration, default D-A320, max 8 chars
bool settingsEnabled = false;
const char SETTINGS_PIN[] = "0815";
char CFG_PCB_VERSION[9] = "PCB 1.0";

// ============================================================================
// BUTTON & LED DEFINITIONS FOR BUTTON TEST
// ============================================================================

// Button definitions for IN1 (register/chip 1) — 8 bits from 1x HC165
// Button definitions for IN1 (register/chip 1) - 8 bits from 1x HC165
const char* buttons_IN1[8] = {
  "ALL ",  // Bit 0: ALL
  "AbU ",  // Bit 1: ABV
  "bLuU",  // Bit 2: BLW
  "On  ",  // Bit 3: ON
  "tArA",  // Bit 4: TARA
  "tA  ",  // Bit 5: TA
  "Stby",  // Bit 6: STBY
  "tHrt",  // Bit 7: THRT
};

// Button definitions for IN2 (2nd Shifter, 8 total) - Numeric keypad
const char* buttons_IN2[8] = {
  "0   ",  // Bit 0: 0
  "1   ",  // Bit 1: 1
  "2   ",  // Bit 2: 2
  "3   ",  // Bit 3: 3
  "4   ",  // Bit 4: 4
  "5   ",  // Bit 5: 5
  "6   ",  // Bit 6: 6
  "7   ",  // Bit 7: 7
};

// Button definitions for IN3 (direct pins)
const char* buttons_IN3[8] = {
  "On  ",  // Bit 0: ON
  "SyS2",  // Bit 1: SYS2
  "SyS1",  // Bit 2: SYS1
  "IdEnt", // Bit 3: IDENT
  "AUtO",  // Bit 4: AUTO
  "CLr ",  // Bit 5: CLR
  "Stby",  // Bit 6: STBY
  "UnUSEd",// Bit 7: free
};

const char* getButtonDef(uint8_t bitIndex, uint8_t registerNum) {
  switch (registerNum) {
    case 1:  return buttons_IN1[bitIndex];
    case 2:  return buttons_IN2[bitIndex];
    default: return buttons_IN3[bitIndex];
  }
}

// ============================================================================
// BOOT / CONNECTION STATE
// ============================================================================
enum BootState { BOOT_INIT, BOOT_SHOW, BOOT_RUNNING, BOOT_DIAG_MENU };
BootState bootState = BOOT_INIT;
unsigned long bootShowStart = 0;

// External state control (from host via STATE:00/01)
bool hostOnline = false;  // false = offline, true = online
const char offlineMessage[] = "noFS";  // 4 chars for offline indicator
unsigned long offlineDisplayStart = 0;
const unsigned long OFFLINE_DISPLAY_DURATION_MS = 10000;
bool offlineMessageShown = false;

// DIAG mode state (menu & test)
unsigned long diagStartTime = 0;
bool diagComboWasActive = false;

// bootShowStart dient nach der Bootsequenz als Zeitstempel fuer den DIAG-Timeout
const unsigned long DIAG_AVAILABLE_MS = 30000;  // 30 seconds

// Menu related state
bool menuInitialized = false;
int menuIndex = 0;        // 0..2 main menu (no encoder, navigate via buttons)
int menuMode = 0;         // 0 = main menu, 1 = LED test, 2 = button test, 3 = show info, 4 = segment test
unsigned long lastMenuActivityTs = 0;
const unsigned long MENU_INACTIVITY_TIMEOUT_MS = 15000;

// DIAG navigation: use CLR button as "Enter", IN2 bit 2 ("2") as Next/Up, IN2 bit 0 ("0") as Prev/Down
bool lastClrPressed = false;
bool lastUpPressed = false;
bool lastDownPressed = false;

// ============================================================================
// RUNTIME BUFFERS / FLAGS
// ============================================================================
// Serial-Zeilenpuffer (kein dynamisches Textobjekt -> kein Heap-Fragmentieren)
const uint16_t RX_LINE_MAX = 200;
char rxLine[RX_LINE_MAX + 1];
uint16_t rxLen = 0;
bool rxOverflow = false;
bool forceSendNext = false;

// ============================================================================
// HELPER FUNCTIONS - TEXT FORMATTING (feste Puffer, kein dynamischer Text)
// ============================================================================
static void copyText(char *dst, const char *src, size_t maxLen) {
  if (maxLen == 0) return;
  strncpy(dst, src, maxLen - 1);
  dst[maxLen - 1] = 0;
}

char* bin8(byte b, char *out) {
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

// Perform a fast software reset using the watchdog
void triggerSoftwareReset(bool showMessage = true) {
  if (showMessage) {
    displayTextFull("rESEt");
    delay(1000);
  }
  Serial.flush();
  delay(50);
  wdt_enable(WDTO_15MS);
  while (true) {
    // Wait for watchdog to trigger
  }
}

// ============================================================================
// MAX7219 DISPLAY FUNCTIONS (4-digit, 1 device)
// ============================================================================
void initDisplays() {
  lc.shutdown(DISP_DEVICE, false);       // Wake up
  lc.setIntensity(DISP_DEVICE, displayBrightness);
  lc.clearDisplay(DISP_DEVICE);
}

void setDisplayBrightness(uint8_t brightness) {
  displayBrightness = constrain(brightness, 0, 15);
  lc.setIntensity(DISP_DEVICE, displayBrightness);
}

// Map characters to 7-segment patterns (identical to RMP)
//     a
//    ---
//  f| g |b
//    ---
//  e|   |c
//    ---
//     d   (dp)
// Bit pattern: 0bDPgfedcba
static const uint8_t SEG_TABLE[64] PROGMEM = {
  0x00,0x00,0x00,0x00,0x04,0x00,0x00,0x00, // 32 ' ' .. 39
  0x00,0x00,0x00,0x00,0x00,0x01,0x00,0x00, // 40 '(' .. 47 '/'
  0x7E,0x30,0x6D,0x79,0x33,0x5B,0x5F,0x70, // 48 '0' .. 55 '7'
  0x7F,0x7B,0x00,0x00,0x00,0x09,0x00,0x00, // 56 '8' .. 63 '?'
  0x00,0x77,0x1F,0x4E,0x3D,0x4F,0x47,0x5E, // 64 '@' .. 71 'G'
  0x37,0x30,0x3C,0x00,0x0E,0x15,0x15,0x7E, // 72 'H' .. 79 'O'
  0x67,0x00,0x05,0x5B,0x0F,0x3E,0x00,0x00, // 80 'P' .. 87 'W'
  0x37,0x3B,0x00,0x00,0x00,0x00,0x00,0x08  // 88 'X' .. 95 '_'
};

byte charTo7Seg(char c) {
  // Special characters for better display
  if (c == '$') return 0b00000100;  // Custom "m": segments c,e

  // Lowercase special forms
  if (c == 'o') return 0b00011101;
  if (c == 'i') return 0b00010000;
  if (c == 'm') return 0b00010101;
  if (c == 'y') return 0b00111011;

  c = toupper(c);
  uint8_t idx = (uint8_t)c - 0x20;
  if (idx < 64) return pgm_read_byte(&SEG_TABLE[idx]);
  return 0b00000000;
}

void updateDisplay4(const char *text) {
  // text is up to 4 characters; device 0
  // MAX7219: digit 0 is rightmost, digit 3 is leftmost (for 4-digit display)
  int textPos = 0;
  int textLen = strlen(text);
  for (int digitPos = 0; digitPos < 4; digitPos++) {
    if (textPos >= textLen) {
      lc.setRow(DISP_DEVICE, 3 - digitPos, 0b00000000);  // Blank remaining digits
      continue;
    }
    
    char c = text[textPos];
    
    // Skip decimal points — they're modifiers, not characters
    if (c == '.') {
      textPos++;
      if (textPos >= textLen) {
        lc.setRow(DISP_DEVICE, 3 - digitPos, 0b00000000);
        continue;
      }
      c = text[textPos];
    }
    
    byte pattern = charTo7Seg(c);
    
    // Check if next char is a decimal point (applies to current digit)
    if (textPos + 1 < textLen && text[textPos + 1] == '.') {
      pattern |= 0b10000000;  // Set DP bit
    }
    
    lc.setRow(DISP_DEVICE, 3 - digitPos, pattern);
    textPos++;
  }
}

// Left-to-right variant used only for XPDR squawk display
// MAX7219: row 0 = rightmost, row 3 = leftmost → 3-digitPos maps first char to left
void updateDisplay4Left(const char *text) {
  int textPos = 0;
  int textLen = strlen(text);
  for (int digitPos = 0; digitPos < 4; digitPos++) {
    if (textPos >= textLen) {
      lc.setRow(DISP_DEVICE, 3 - digitPos, 0b00000000);
      continue;
    }
    char c = text[textPos];
    if (c == '.') {
      textPos++;
      if (textPos >= textLen) {
        lc.setRow(DISP_DEVICE, 3 - digitPos, 0b00000000);
        continue;
      }
      c = text[textPos];
    }
    byte pattern = charTo7Seg(c);
    lc.setRow(DISP_DEVICE, 3 - digitPos, pattern);
    textPos++;
  }
}

static int displayEffectiveLength(const char *s) {
  int cnt = 0;
  for (; *s; s++) if (*s != '.') cnt++;
  return cnt;
}

static void buildDisplayWindow(const char *full, int offsetChars, char *out) {
  int placed = 0;
  int skipped = 0;
  int j = 0;
  for (int i = 0; full[i] && placed < 4; i++) {
    char c = full[i];
    if (c != '.') {
      if (skipped < offsetChars) { skipped++; continue; }
      placed++;
    }
    out[j++] = c;
  }
  while (placed < 4) { out[j++] = ' '; placed++; }
  out[j] = 0;
}

void displayTextFull(const char *text) {
  copyText(currentFull, text, sizeof(currentFull));
  // Determine if scrolling is needed (count effective chars excluding '.')
  scrollEnabled = (displayEffectiveLength(currentFull) > 4);
  scrollOffset = 0;
  lastScrollTs = millis();

  // Build window of up to 4 chars
  char window[16];
  buildDisplayWindow(currentFull, 0, window);
  updateDisplay4(window);
  copyText(displayText4, window, sizeof(displayText4));
}

// Advance scroll offset if needed and refresh display
void scrollTick(unsigned long now) {
  if (!scrollEnabled) return;
  if ((now - lastScrollTs) < SCROLL_INTERVAL_MS) return;
  lastScrollTs = now;

  int elen = displayEffectiveLength(currentFull);
  int maxOffset = max(0, elen - 4);
  scrollOffset++;
  if (scrollOffset > maxOffset) scrollOffset = 0;
  char window[16];
  buildDisplayWindow(currentFull, scrollOffset, window);
  updateDisplay4(window);
  copyText(displayText4, window, sizeof(displayText4));
}

// ============================================================================
// BACKLIGHT DRIVER FUNCTIONS (74HC595)
// ============================================================================
void shiftOutBacklight(uint8_t blBits) {
  digitalWrite(blLatchPin, LOW);
  shiftOut(blDataPin, blClockPin, MSBFIRST, blBits);
  digitalWrite(blLatchPin, HIGH);
}

void applyLEDOutputs() {
  // Combine free bits (from LED1) + backlight bits (from BL)
  // BL/BLT schaltet das Backlight ein/aus (PWM = Helligkeit, falls Pin 3
  // verdrahtet); LED1 setzt das Muster innerhalb dieses Zustands.
  uint8_t output = (diagActive || desiredBrightness > 0) ? desiredBacklight : 0x00;

  shiftOutBacklight(output);
  // ATC FAIL LED is active-low: LOW (0) = LED ON, HIGH (1) = LED OFF
  // When host is offline and no LED cmd received yet → LED forced ON (simulates ATC FAIL)
  // Once host sends any LED/DSP/BL cmd or STATE:01 → LED controlled by LED2
  bool atcFailOn;
  if (ledTestActive) {
    atcFailOn = desiredAtcFailLed;
  } else {
    atcFailOn = desiredAtcFailLed || !hostOnline;
  }
  digitalWrite(ledAtcFail, atcFailOn ? LOW : HIGH);
  // Inverted PWM: BL:0 = off, BL:255 = full brightness
  analogWrite(pwmBrightness, 255 - desiredBrightness);
  
}

void setLEDState(uint8_t backlight, bool atcFail, uint8_t brightness) {
  desiredBacklight = backlight;
  desiredAtcFailLed = atcFail;
  desiredBrightness = brightness;
  applyLEDOutputs();
}

void diagSaveHostState() {
  diagSaveBacklight = desiredBacklight;
  diagSaveBrightness = desiredBrightness;
  diagSaveDisplayCfg = (displayBrightness & 0x0F) | (desiredAtcFailLed ? 0x10 : 0x00);
  for (int i = 0; i < 4; i++) diagSaveText[i] = displayText4[i] ? displayText4[i] : ' ';
  diagSaveText[4] = 0;
}

void diagRestoreHostState() {
  ledTestActive = false;
  diagActive = false;
  setDisplayBrightness(diagSaveDisplayCfg & 0x0F);
  lc.shutdown(DISP_DEVICE, false);
  displayTextFull(diagSaveText);
  setLEDState(diagSaveBacklight, (diagSaveDisplayCfg & 0x10) != 0, diagSaveBrightness);
}

// ============================================================================
// SHIFT REGISTER INPUT (HC165, 1x)
// ============================================================================
void readShiftRegisters(uint8_t &in1, uint8_t &in2, uint8_t &in3) {
  // Latch
  digitalWrite(inputLatchPin, LOW);
  delayMicroseconds(20);
  digitalWrite(inputLatchPin, HIGH);
  delayMicroseconds(20);
  
  // Read 2 daisy-chained shift registers (16 bits)
  byte raw1 = shiftIn(inputDataPin, inputClockPin, MSBFIRST);  // 1st shifter
  byte raw2 = shiftIn(inputDataPin, inputClockPin, MSBFIRST);  // 2nd shifter
  in1 = ~raw1;  // Invert if buttons are active-low
  in2 = ~raw2;
  
  // Takt-Stabilisierung (wie RMP)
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
  
  // Read direct input pins into IN3 (buttons active-low with INPUT_PULLUP → invert)
  in3 = 0x00;
  if (!digitalRead(pinOn))    in3 |= (1 << 0);
  if (!digitalRead(pinSys2))  in3 |= (1 << 1);
  if (!digitalRead(pinSys1))  in3 |= (1 << 2);
  if (!digitalRead(pinIdent)) in3 |= (1 << 3);
  if (!digitalRead(pinAuto))  in3 |= (1 << 4);
  if (!digitalRead(pinClr))   in3 |= (1 << 5);
  if (!digitalRead(pinStby))  in3 |= (1 << 6);
  // Bit 7 remains 0
}

// ============================================================================
// SERIAL IDENT / STATE
// ============================================================================
void sendIdentAndState() {
  Serial.print("IDENT:"); Serial.print(PANEL_IDENT);
  if (CFG_SERIAL_NUMBER[0] != 0) {
    Serial.print(", SN:"); Serial.print(PANEL_SN_PREFIX); Serial.print(CFG_SERIAL_NUMBER);
  }
  Serial.print(";STATE:RUNNING;");
  Serial.print("REG:"); Serial.print(CFG_AIRCRAFT_REG); Serial.print(";");
  Serial.println();
}

void maybeSendIdentStartup() {
  if (!identSentOnStart) {
    sendIdentAndState();
    identSentOnStart = true;
  }
}

// ============================================================================
// XPDR DISPLAY ROUTING — selects dsp1 (complete) or dsp3 (partial) via dsp2
// ============================================================================
void routeXpdrDisplay() {
  // dsp2 tells how many characters are entered (0..4)
  //   0..3 → show first N chars of dsp3 (STBY) on leftmost digits
  //   4    → show dsp1 (active XPDR) on all 4 digits
  //   never received → fall back to dsp1 (backward compatible)
  
  const char *source;
  int showDigits;
  
  if (dsp2Active && dsp2Value >= 0 && dsp2Value <= 3) {
    source = dsp3Value;        // partial entry
    showDigits = dsp2Value;    // show exactly this many digits from the left
  } else {
    source = dsp1Value;        // complete squawk (or fallback)
    showDigits = 4;            // all 4 digits
  }
  
  // Negative values → display OFF (XPDR inactive)
  if (source[0] == '-') {
    lc.shutdown(DISP_DEVICE, true);
    copyText(displayText4, "    ", sizeof(displayText4));
    return;
  }
  
  lc.shutdown(DISP_DEVICE, false);
  
  // Build exactly showDigits characters, left-aligned, rest blank
  // (decimal points are stripped — XPDR frequency is always integer)
  char out[5] = "    ";
  int si = 0, oi = 0;
  while (source[si] && oi < showDigits && oi < 4) {
    char c = source[si++];
    if (c == '.') continue;
    out[oi++] = c;
  }
  
  copyText(displayText4, out, sizeof(displayText4));
  updateDisplay4Left(out);
}

// ============================================================================
// SERIAL COMMAND PARSING (RMP-compatible protocol)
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

static bool startsWith(const char *s, const char *prefix) {
  return strncmp(s, prefix, strlen(prefix)) == 0;
}

// "SET ..." - eigene Behandlung, weil die Nutzlast selbst noch einen Doppelpunkt
// enthaelt ("SET SN:D27B18BB" -> key waere sonst "SET SN").
static void handleSetCommand(char *tok) {
  char *p = tok + 3;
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
        CFG_PCB_VERSION[0]='P'; CFG_PCB_VERSION[1]='C'; CFG_PCB_VERSION[2]='b';
        CFG_PCB_VERSION[3]=' '; CFG_PCB_VERSION[4]='0'+(char)major; CFG_PCB_VERSION[5]='.';
        CFG_PCB_VERSION[6]='0'+(char)minor; CFG_PCB_VERSION[7]=0; CFG_PCB_VERSION[8]=0;
        Serial.println("SET FW:OK ;");
      } else Serial.println("SET FW:RANGE ;");
    } else Serial.println("SET FW:FORMAT ;");
  }
  else if (ieq(cmd, "ACID") && settingsEnabled) {
    int len = (int)strlen(arg);
    bool valid = (len >= 3 && len <= 8 && arg[1] == '-' && isAlpha(arg[0]));
    for (int i = 2; i < len && valid; i++) if (!isAlpha(arg[i])) valid = false;
    if (valid) {
      copyText(CFG_AIRCRAFT_REG, arg, sizeof(CFG_AIRCRAFT_REG));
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
    if (ieq(arg, "YES")) {
      saveHWInfo(); settingsEnabled = false;
      Serial.println("SET WRI:OK ;"); triggerSoftwareReset();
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

  char *colon = strchr(tok, ':');
  if (!colon) {
    // Einzelbefehle ohne Nutzlast
    if (ieq(tok, "VER") || ieq(tok, "VERSION")) {
      displayTextFull(" UEr");
      sendIdentAndState();
      identSentOnStart = true;
      pauseUntil = millis() + 200;
      return;
    }
    if (ieq(tok, "REQ")) {
      sendStatusImmediate();
      return;
    }
    if (ieq(tok, "DIAG")) {
      if (bootState == BOOT_RUNNING && (millis() - bootShowStart) < DIAG_AVAILABLE_MS) {
        diagSaveHostState();
        bootState = BOOT_DIAG_MENU;
        diagStartTime = millis();
        menuInitialized = false;
        Serial.println("DIAG:MENU_START;");
      } else if (bootState == BOOT_RUNNING) {
        Serial.println("DIAG:LOCKED;");  // DIAG timeout expired
      }
      return;
    }
    if (ieq(tok, "RESET")) {
      Serial.println("RESET:OK ;");
      triggerSoftwareReset();
      return;
    }
    return;
  }

  // "SET ..." vor dem Aufteilen am Doppelpunkt abfangen (Nutzlast enthaelt ':')
  char *keyEnd = colon;
  while (keyEnd > tok && (keyEnd[-1] == ' ' || keyEnd[-1] == '\t')) keyEnd--;
  int keyLen = (int)(keyEnd - tok);
  if ((keyLen == 3 && strncasecmp(tok, "SET", 3) == 0) ||
      (keyLen >= 4 && strncmp(tok, "SET ", 4) == 0)) {
    handleSetCommand(tok);
    return;
  }

  *colon = 0;
  char *key = trimInPlace(tok);
  char *val = trimInPlace(colon + 1);

  if (ieq(key, "LED1")) {
    if (!hostOnline) { hostOnline = true; }  // implicit online
    // Alle 8 Bits sind Backlight-LEDs (siehe Manual)
    desiredBacklight = parseBin8(val);
    applyLEDOutputs();
  }
  else if (ieq(key, "LED2")) {
    // LED2 bit 0 = ATC FAIL
    if (!hostOnline) { hostOnline = true; }  // implicit online
    uint8_t bits = parseBin8(val);
    desiredAtcFailLed = bits & 0b00000001;
    applyLEDOutputs();
  }
  else if (ieq(key, "BL")) {
    if (!hostOnline) { hostOnline = true; }  // implicit online
    desiredBrightness = constrain(atoi(val), 0, 255);
    if (desiredBrightness > 0 && desiredBacklight == 0x00) {
      desiredBacklight = BACKLIGHT_MASK;  // BL > 0 schaltet das Backlight ein
    }
    applyLEDOutputs();
  }
  else if (ieq(key, "DISP_BL") || ieq(key, "DSP_BL")) {
    if (!hostOnline) { hostOnline = true; }  // implicit online
    setDisplayBrightness(atoi(val));
  }
  else if (ieq(key, "DSP1")) {
    if (!hostOnline) { hostOnline = true; }  // implicit online
    copyText(dsp1Value, val, sizeof(dsp1Value));
    routeXpdrDisplay();
  }
  else if (ieq(key, "DSP2")) {
    // Character count 0..4 from XPDR (internal routing only, no physical display)
    if (!hostOnline) { hostOnline = true; }
    dsp2Value = atoi(val);
    dsp2Active = true;
    routeXpdrDisplay();
  }
  else if (ieq(key, "DSP3")) {
    // Standby / partial squawk entry (shown while dsp2 = 0..3)
    if (!hostOnline) { hostOnline = true; }
    copyText(dsp3Value, val, sizeof(dsp3Value));
    routeXpdrDisplay();
  }
  else if (ieq(key, "STATE")) {
    // STATE:00 = offline, STATE:01 = online
    hostOnline = (strcmp(val, "01") == 0 || strcmp(val, "1") == 0);
    // applyLEDOutputs auto-forces ATC FAIL LED when offline
    if (hostOnline && strcmp(displayText4, offlineMessage) == 0) {
      displayTextFull("    ");
    }
  }
  else if (ieq(key, "REQ")) {
    forceSendNext = true;
  }
  else if (ieq(key, "VER")) {
    sendIdentAndState();
  }
  else if (ieq(key, "CFG")) {
    // Parse configuration: CFG:DEB15;LED1000;DSP800;REG:D-A320
    char *p = val;
    while (*p) {
      char *nextSep = strchr(p, ';');
      if (nextSep) *nextSep = 0;
      char *param = trimInPlace(p);

      if (startsWith(param, "DEB")) {
        CFG_BUTTON_DEBOUNCE = constrain(atoi(param + 3), 0, 99);
      }
      else if (startsWith(param, "LED")) {
        CFG_LED_REFRESH = constrain(atoi(param + 3), 100, 10000);
      }
      else if (startsWith(param, "DSP")) {
        CFG_DISPLAY_REFRESH = constrain(atoi(param + 3), 100, 10000);
      }
      else if (startsWith(param, "REG:")) {
        copyText(CFG_AIRCRAFT_REG, param + 4, sizeof(CFG_AIRCRAFT_REG));
      }
      else if (startsWith(param, "SN:")) {
        char *snVal = param + 3;
        if (strlen(snVal) == 8) {
          upperInPlace(snVal);
          for (int i = 0; i < 8; i++) CFG_SERIAL_NUMBER[i] = snVal[i];
          CFG_SERIAL_NUMBER[8] = 0;
        }
      }

      if (!nextSep) break;
      p = nextSep + 1;
    }
  }
}

// ============================================================================
// EEPROM STORAGE LAYOUT
// ============================================================================
const int EEPROM_BASE_ADDR = 0;
const uint16_t EEPROM_MAGIC = 0xA55A;
const uint8_t EEPROM_FORMAT_VERSION = 3; // v3: +serial_number (9 bytes)
// Layout:
// 0-1: magic (uint16)
// 2: version (uint8)
// 3-10: aircraft_reg[8]
// 11-18: pcb_version[8]
// 19-27: serial_number[9] (8 hex chars + null)
// 28: checksum (uint8)

// ============================================================================
// SERIAL TOKEN PROCESSING
// ============================================================================
void processSerialTokensFromHost() {
  while (Serial.available()) {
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

// ============================================================================
// STATUS SENDING
// ============================================================================
void sendStatusImmediate() {
  // Force send immediately, bypassing throttle
  char b[9];
  Serial.print("IN1:"); Serial.print(bin8(inputState1, b)); Serial.print(";");
  Serial.print("IN2:"); Serial.print(bin8(inputState2, b)); Serial.print(";");
  Serial.print("IN3:"); Serial.print(bin8(inputState3, b)); Serial.print(";");
  Serial.println();
  
  lastSendTs = millis();
}

// ============================================================================
// OFFLINE DISPLAY (non-blocking)
// ============================================================================
void updateOfflineDisplay() {
  unsigned long now = millis();
  
  if (!hostOnline) {
    if (!offlineMessageShown && strcmp(displayText4, "    ") == 0) {
      displayTextFull(offlineMessage);
      offlineDisplayStart = now;
      offlineMessageShown = true;
    }
    else if (offlineMessageShown && (now - offlineDisplayStart) >= OFFLINE_DISPLAY_DURATION_MS) {
      if (strcmp(displayText4, offlineMessage) == 0) {
        displayTextFull("    ");
      }
    }
  } else {
    offlineMessageShown = false;
  }
}

void reactivateOfflineMessage() {
  if (!hostOnline && !offlineMessageShown) {
    if (strcmp(displayText4, "    ") == 0) {
      displayTextFull(offlineMessage);
      offlineDisplayStart = millis();
      offlineMessageShown = true;
      Serial.println("OFFLINE:MESSAGE_REACTIVATED;");
    }
  }
}

// ============================================================================
// BUTTON TEST — Tight loop for instant response
// ============================================================================
void runButtonTest() {
  static bool headerShown = false;
  static unsigned long diagBlinkStart = 0;
  static bool diagBlinkActive = false;
  static const char *diagAlt1 = "";
  static const char *diagAlt2 = "";
  static unsigned long diagBlinkDuration = 0;
  
  if (!headerShown) {
    displayTextFull("PrSS");
    headerShown = true;
    readShiftRegisters(lastInputState1, lastInputState2, lastInputState3);
  }
  
  unsigned long now = millis();
  unsigned long lastButtonActivityTs = now;
  
  // Tight loop — no throttle, runs as fast as possible
  while (true) {
    now = millis();
    
    // --- Handle DIAG blink animation (non-blocking) ---
    if (diagBlinkActive) {
      if (now - diagBlinkStart >= diagBlinkDuration) {
        diagBlinkActive = false;
        displayTextFull("PrSS");
      } else {
        unsigned long phase = now - diagBlinkStart;
        // Toggle every 400ms
        if ((phase / 400) % 2 == 0) {
          displayTextFull(diagAlt1);
        } else {
          displayTextFull(diagAlt2);
        }
      }
    }
    
    // Read inputs directly — no debounce
    uint8_t currentIn1;
    uint8_t currentIn2;
    uint8_t currentIn3;
    readShiftRegisters(currentIn1, currentIn2, currentIn3);
    
    // Check for button state changes in IN1 (8 bits)
    if (currentIn1 != lastInputState1) {
      uint8_t changed = currentIn1 ^ lastInputState1;
      
      for (int i = 0; i < 8; i++) {
        if (changed & (1 << i)) {
          bool isPressed = (currentIn1 >> i) & 1;
          
          if (isPressed) {
            diagAlt1 = getButtonDef(i, 1); diagAlt2 = "PrSS";
            diagBlinkStart = now; diagBlinkDuration = 1200; diagBlinkActive = true;
          } else {
            diagAlt1 = getButtonDef(i, 1); diagAlt2 = "rlSt";
            diagBlinkStart = now; diagBlinkDuration = 1200; diagBlinkActive = true;
          }
          lastButtonActivityTs = now;
        }
      }
      
      lastInputState1 = currentIn1;
    }
    
    // Check for button state changes in IN2 (8 bits, 2nd shifter)
    if (currentIn2 != lastInputState2) {
      uint8_t changed = currentIn2 ^ lastInputState2;
      
      for (int i = 0; i < 8; i++) {
        if (changed & (1 << i)) {
          bool isPressed = (currentIn2 >> i) & 1;
          
          if (isPressed) {
            diagAlt1 = getButtonDef(i, 2); diagAlt2 = "PrSS";
            diagBlinkStart = now; diagBlinkDuration = 1200; diagBlinkActive = true;
          } else {
            diagAlt1 = getButtonDef(i, 2); diagAlt2 = "rlSt";
            diagBlinkStart = now; diagBlinkDuration = 1200; diagBlinkActive = true;
          }
          lastButtonActivityTs = now;
        }
      }
      
      lastInputState2 = currentIn2;
    }
    
    // Check for button state changes in IN3 (8 bits, direct pins)
    if (currentIn3 != lastInputState3) {
      uint8_t changed = currentIn3 ^ lastInputState3;
      
      for (int i = 0; i < 8; i++) {
        if (changed & (1 << i)) {
          bool isPressed = (currentIn3 >> i) & 1;
          
          if (isPressed) {
            diagAlt1 = getButtonDef(i, 3); diagAlt2 = "PrSS";
            diagBlinkStart = now; diagBlinkDuration = 1200; diagBlinkActive = true;
          } else {
            diagAlt1 = getButtonDef(i, 3); diagAlt2 = "rlSt";
            diagBlinkStart = now; diagBlinkDuration = 1200; diagBlinkActive = true;
          }
          lastButtonActivityTs = now;
        }
      }
      
      lastInputState3 = currentIn3;
    }
    
    // If all buttons released and 1 second passed, show "PrSS"
    if ((currentIn1 == 0) && (currentIn2 == 0) && (currentIn3 == 0) && (now - lastButtonActivityTs >= 1000)) {
      displayTextFull("PrSS");
      lastButtonActivityTs = now + 10000;
    }
    
    // CLR button double-click to exit (CLR = IN3 bit 5)
    static unsigned long lastClrPressTs = 0;
    static bool clrWasPressed = false;
    bool clrPressed = (currentIn3 & (1 << 5));
    
    if (clrPressed && !clrWasPressed) {
      if (now - lastClrPressTs < 500) {
        delay(200);
        ledTestActive = false;
        setLEDState(0x00, false, 0);
        displayTextFull("    ");
        diagBlinkActive = false;
        menuMode = 0;
        menuInitialized = false;
        headerShown = false;
        return;
      }
      lastClrPressTs = now;
    }
    clrWasPressed = clrPressed;
    wdtFuettern();
    delayMicroseconds(500);
  }
}

// ============================================================================
// DIAG MODE — SIMPLIFIED MENU (button-navigated, no rotary encoder)
// ============================================================================
void runDiagMenu() {
  unsigned long now = millis();
  
  // Poll inputs every iteration
  readShiftRegisters(inputState1, inputState2, inputState3);
  
  // Debounce inputs
  if (inputState1 != lastInputState1 || inputState2 != lastInputState2 || inputState3 != lastInputState3) {
    if (now - lastDebounceTs >= CFG_BUTTON_DEBOUNCE) {
      lastDebounceTs = now;
      lastInputState1 = inputState1;
      lastInputState2 = inputState2;
      lastInputState3 = inputState3;
      reactivateOfflineMessage();
    }
  }
  
  // Initialize menu on first entry
  if (!menuInitialized) {
    menuInitialized = true;
    menuIndex = 0;
    menuMode = 0;
    lastClrPressed = false;
    lastUpPressed = false;
    lastDownPressed = false;
    displayTextFull("dIAG");
    lastMenuActivityTs = now;
    return;
  }
  
  // Keep header visible for 2 seconds
  if ((now - diagStartTime) < 2000) return;
  
  // Auto-exit after inactivity
  if ((now - lastMenuActivityTs) >= MENU_INACTIVITY_TIMEOUT_MS) {
    diagRestoreHostState();
    bootState = BOOT_RUNNING;
    menuInitialized = false;
    return;
  }
  
  // Read navigation buttons (using debounced values)
  // CLR = IN3 bit 5 (Enter), "2" = IN2 bit 2 (Up/Next), "0" = IN2 bit 0 (Down/Prev)
  bool clrPressed = (lastInputState3 & (1 << 5)) != 0;     // CLR = Enter
  bool upPressed  = (lastInputState2 & (1 << 2)) != 0;     // "2" = Next/Up
  bool downPressed = (lastInputState2 & (1 << 0)) != 0;    // "0" = Prev/Down
  
  // ===== MAIN MENU (menuMode == 0) =====
  if (menuMode == 0) {
    // Navigate via "2" (next) and "0" (prev)
    if (upPressed && !lastUpPressed) {
      menuIndex++;
      if (menuIndex > 4) menuIndex = 0;
      lastUpPressed = true;
      lastMenuActivityTs = now;
    }
    if (!upPressed) lastUpPressed = false;
    
    if (downPressed && !lastDownPressed) {
      menuIndex--;
      if (menuIndex < 0) menuIndex = 4;
      lastDownPressed = true;
      lastMenuActivityTs = now;
    }
    if (!downPressed) lastDownPressed = false;
    
    // Display current menu item
    switch (menuIndex) {
      case 0: displayTextFull("LEd "); break;   // LED Test
      case 1: displayTextFull("bUtn"); break;   // Button Test
      case 2: displayTextFull("SEG "); break;   // Segment Test
      case 3: displayTextFull("InFo"); break;   // Info
      case 4: displayTextFull("Exit"); break;    // Exit
    }
    
    // CLR (Enter) handling
    if (clrPressed && !lastClrPressed) {
      lastClrPressed = true;
      lastMenuActivityTs = now;
      
      switch (menuIndex) {
        case 0:
          // LED Test submenu — run LED walk
          ledTestActive = true;
          diagActive = true;
          menuMode = 1;
          diagStartTime = now;
          break;
        case 1:
          // Button Test
          diagActive = true;
          menuMode = 2;
          break;
        case 2:
          // Segment Test
          ledTestActive = true;
          diagActive = true;
          menuMode = 4;
          diagStartTime = now;
          break;
        case 3:
          // Show Info
          menuMode = 3;
          break;
        case 4:
          // Exit
          diagRestoreHostState();
          bootState = BOOT_RUNNING;
          menuInitialized = false;
          return;
      }
      return;
    }
    if (!clrPressed) lastClrPressed = false;
    return;
  }
  
  // ===== LED TEST (menuMode == 1) =====
  if (menuMode == 1) {
    unsigned long testElapsed = now - diagStartTime;
    
    if (testElapsed < 8000) {
      do_led_walk_step(testElapsed);
      // Alternate "LEd " / "run " every 500ms
      if (((now / 500) % 2) == 0) {
        displayTextFull("LEd ");
      } else {
        displayTextFull("run ");
      }
    } else {
      ledTestActive = false;
      setLEDState(0x00, false, 0);
      menuMode = 0;
      menuInitialized = false;
    }
    return;
  }
  
  // ===== BUTTON TEST (menuMode == 2) =====
  if (menuMode == 2) {
    runButtonTest();
    return;
  }
  
  // ===== INFO DISPLAY (menuMode == 3) =====
  if (menuMode == 3) {
    static bool infoTextSet = false;
    if (!infoTextSet) {
      displayTextFull(CFG_AIRCRAFT_REG);
      infoTextSet = true;
    }
    scrollTick(now);  // advance scroll for long registrations
    
    // Exit on CLR
    if (clrPressed && !lastClrPressed) {
      lastClrPressed = true;
      infoTextSet = false;
      menuMode = 0;
      menuInitialized = false;
      return;
    }
    if (!clrPressed) lastClrPressed = false;
    return;
  }
  
  // ===== SEGMENT TEST (menuMode == 4) =====
  if (menuMode == 4) {
    unsigned long testElapsed = now - diagStartTime;
    
    if (testElapsed < 6000) {
      // Run segment sweep
      do_segment_sweep_step_4dig(testElapsed);
    } else {
      // Clear and return
      ledTestActive = false;
      lc.clearDisplay(DISP_DEVICE);
      menuMode = 0;
      menuInitialized = false;
    }
    return;
  }
  
  scrollTick(now);
}

// LED walk step (shared between menu and full diag)
void do_led_walk_step(unsigned long elapsed) {
  int ledIndex = (elapsed / 200) % 9;
  if (ledIndex < 8) {
    setLEDState(1 << ledIndex, false, 128);
  } else {
    setLEDState(0x00, true, 128);
  }
}

// Segment sweep for 4-digit display
void do_segment_sweep_step_4dig(unsigned long elapsed) {
  if (elapsed < 500) return;  // brief pause
  
  int segIndex = ((elapsed - 500) / 250) % 8;
  byte segPattern = 1 << segIndex;
  for (int digit = 0; digit < 4; digit++) {
    lc.setRow(DISP_DEVICE, digit, segPattern);
  }
}

// Check for DIAG combo: CLR (IN3 bit 5) + "7" (IN2 bit 7) pressed simultaneously
// Only available within DIAG_AVAILABLE_MS (30s) after boot
void checkDiagCombo() {
  bool clrActive = (inputState3 & (1 << 5)) != 0;
  bool key7Active = (inputState2 & (1 << 7)) != 0;
  bool comboActive = clrActive && key7Active;
  
  if (bootState == BOOT_RUNNING && comboActive && !diagComboWasActive) {
    if ((millis() - bootShowStart) < DIAG_AVAILABLE_MS) {
      diagSaveHostState();
      bootState = BOOT_DIAG_MENU;
      diagStartTime = millis();
      Serial.println("DIAG:START;");
      diagComboWasActive = true;
    }
    // If timeout expired, combo is ignored — 7 and CLR still output via normal sendStatusImmediate
  }
  else if (!comboActive) {
    diagComboWasActive = false;
  }
}

// ============================================================================
// BOOT SEQUENCE (non-blocking, 1.2 s: 4 Stellen L->R, LED blinkt zweimal)
// ============================================================================
void updateBootShow(unsigned long elapsed) {
  if (elapsed < 800) {
    int step = elapsed / 200;
    for (int d = 0; d < 4; d++) {
      lc.setRow(DISP_DEVICE, 3 - d, (d == step) ? 0x7F : 0x00);
    }
    digitalWrite(ledAtcFail, HIGH);  // aktiv-low: LED waehrend Chase aus
  } else if (elapsed < 1200) {
    unsigned long t = elapsed - 800;
    bool on = (t < 100) || (t >= 200 && t < 300);
    digitalWrite(ledAtcFail, on ? LOW : HIGH);
    lc.clearDisplay(DISP_DEVICE);
  } else {
    lc.shutdown(DISP_DEVICE, false);
    setDisplayBrightness(displayBrightness);
    displayTextFull("    ");
    if (dsp2Active || dsp1Value[0] || dsp3Value[0]) routeXpdrDisplay();
    applyLEDOutputs();
    bootState = BOOT_RUNNING;
    bootShowStart = millis();
    forceSendNext = true;
    maybeSendIdentStartup();
  }
}

// ============================================================================
// SETUP
// ============================================================================

// EEPROM helpers
void generateSerialNumber(char* out) {
  randomSeed(analogRead(A0) + analogRead(A1) + analogRead(A2) + analogRead(A3) + micros());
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
  char regbuf[9]; char pcbbuf[9];
  for (int i = 0; i < 8; i++) { regbuf[i] = (char)EEPROM.read(EEPROM_BASE_ADDR+3+i); pcbbuf[i] = (char)EEPROM.read(EEPROM_BASE_ADDR+11+i); }
  regbuf[8] = 0; pcbbuf[8] = 0;

  // Altformat v1/v2: Reg und PCB uebernehmen, nur die Seriennummer wird neu
  // gewuerfelt (altes Format hatte eine andere Laenge).
  if (ver <= 2) {
    if (ver == 1) {
      uint8_t storedCs = EEPROM.read(EEPROM_BASE_ADDR+11);
      if (storedCs == calcCfgChecksum(ver, regbuf, "        ", "         ") && plausibleText(regbuf, 8)) {
        copyTrim(CFG_AIRCRAFT_REG, regbuf, 8);
      }
    } else {
      if (plausibleText(regbuf, 8)) copyTrim(CFG_AIRCRAFT_REG, regbuf, 8);
      if (plausibleText(pcbbuf, 8)) copyTrim(CFG_PCB_VERSION, pcbbuf, 8);
    }
    generateSerialNumber(CFG_SERIAL_NUMBER); saveHWInfo(); return;
  }
  if (ver != EEPROM_FORMAT_VERSION) { generateSerialNumber(CFG_SERIAL_NUMBER); saveHWInfo(); return; }

  char snbuf[10]; for (int i=0;i<9;i++) snbuf[i]=(char)EEPROM.read(EEPROM_BASE_ADDR+19+i); snbuf[9]=0;
  if (EEPROM.read(EEPROM_BASE_ADDR+28) != calcCfgChecksum(ver,regbuf,pcbbuf,snbuf)) { generateSerialNumber(CFG_SERIAL_NUMBER); saveHWInfo(); return; }

  char tmp[9];
  copyTrim(tmp, regbuf, 8);
  if (tmp[0]) copyText(CFG_AIRCRAFT_REG, tmp, sizeof(CFG_AIRCRAFT_REG));
  copyTrim(tmp, pcbbuf, 8);
  if (tmp[0]) copyText(CFG_PCB_VERSION, tmp, sizeof(CFG_PCB_VERSION));

  copyTrim(CFG_SERIAL_NUMBER, snbuf, 9);
  if (CFG_SERIAL_NUMBER[0] == 0) { generateSerialNumber(CFG_SERIAL_NUMBER); saveHWInfo(); }
}

void saveHWInfo() {
  char regbuf[8]; int rlen = strlen(CFG_AIRCRAFT_REG);
  for (int i=0;i<8;i++) regbuf[i]=(i<rlen)?CFG_AIRCRAFT_REG[i]:' ';
  char pcbbuf[8]; int plen=strlen(CFG_PCB_VERSION);
  for (int i=0;i<8;i++) pcbbuf[i]=(i<plen)?CFG_PCB_VERSION[i]:' ';
  char snbuf[9]; int slen=strlen(CFG_SERIAL_NUMBER);
  for (int i=0;i<8;i++) snbuf[i]=(i<slen)?CFG_SERIAL_NUMBER[i]:' '; snbuf[8]=0;
  
  uint16_t magic = EEPROM_MAGIC;
  EEPROM.update(EEPROM_BASE_ADDR+0,(uint8_t)(magic&0xFF));
  EEPROM.update(EEPROM_BASE_ADDR+1,(uint8_t)((magic>>8)&0xFF));
  EEPROM.update(EEPROM_BASE_ADDR+2,EEPROM_FORMAT_VERSION);
  for (int i=0;i<8;i++) EEPROM.update(EEPROM_BASE_ADDR+3+i,(uint8_t)regbuf[i]);
  for (int i=0;i<8;i++) EEPROM.update(EEPROM_BASE_ADDR+11+i,(uint8_t)pcbbuf[i]);
  for (int i=0;i<9;i++) EEPROM.update(EEPROM_BASE_ADDR+19+i,(uint8_t)snbuf[i]);
  uint8_t cs=calcCfgChecksum(EEPROM_FORMAT_VERSION,regbuf,pcbbuf,snbuf);
  EEPROM.update(EEPROM_BASE_ADDR+28,cs);
}

void setup() {
  MCUSR = 0;        // WDRF/BORF/EXTRF/PORF quittieren (v. a. nach WDT-Reset)
  wdt_disable();
  Serial.begin(115200);
  
  // Pin modes — Backlight driver
  pinMode(blLatchPin, OUTPUT);
  pinMode(blClockPin, OUTPUT);
  pinMode(blDataPin, OUTPUT);
  pinMode(pwmBrightness, OUTPUT);
  
  // Pin modes — Direct LED
  pinMode(ledAtcFail, OUTPUT);
  
  // Pin modes — Input shift registers
  pinMode(inputDataPin, INPUT);
  pinMode(inputClockPin, OUTPUT);
  pinMode(inputLatchPin, OUTPUT);
  
  // Pin modes — Direct inputs (INPUT_PULLUP for active-low buttons)
  pinMode(pinOn,    INPUT_PULLUP);
  pinMode(pinSys2,  INPUT_PULLUP);
  pinMode(pinSys1,  INPUT_PULLUP);
  pinMode(pinIdent, INPUT_PULLUP);
  pinMode(pinAuto,  INPUT_PULLUP);
  pinMode(pinClr,   INPUT_PULLUP);
  pinMode(pinStby,  INPUT_PULLUP);
  
  // Initialize displays
  initDisplays();
  
  // Load persisted configuration from EEPROM
  loadHWInfo();
  
  // Initialize LEDs off
  setLEDState(0x00, false, 0);
  
  // Print configuration
  Serial.print("SETUP:Debounce="); Serial.print(CFG_BUTTON_DEBOUNCE);
  Serial.print("ms, LED="); Serial.print(CFG_LED_REFRESH);
  Serial.print("ms, DSP="); Serial.print(CFG_DISPLAY_REFRESH);
  Serial.print("ms, REG="); Serial.println(CFG_AIRCRAFT_REG);
  Serial.print("IDENT:"); Serial.println(PANEL_IDENT);
  
  // Bootsequenz (nicht blockierend, Serial bleibt bedienbar)
  bootState = BOOT_SHOW;
  bootShowStart = millis();
  maybeSendIdentStartup();
  wdt_enable(WDTO_2S);   // Selbstheilung, falls der Sketch haengt
}

// ============================================================================
// MAIN LOOP
// ============================================================================
void loop() {
  wdtFuettern();
  unsigned long now = millis();
  
  // ── Bootsequenz (nicht blockierend, Serial bleibt bedienbar) ──
  if (bootState == BOOT_SHOW) {
    processSerialTokensFromHost();
    updateBootShow(now - bootShowStart);
    return;
  }
  
  // Handle DIAG menu
  if (bootState == BOOT_DIAG_MENU) {
    runDiagMenu();
    return;
  }
  
  if (now < pauseUntil) return;
  if (strcmp(displayText4, " UEr") == 0) displayTextFull("    ");

  processSerialTokensFromHost();
  
  if (now - lastLoopTs < LOOP_INTERVAL_MS) return;
  lastLoopTs = now;
  
  // Read shift registers + direct inputs
  readShiftRegisters(inputState1, inputState2, inputState3);
  
  // Detect button changes (debounced)
  if (inputState1 != lastInputState1 || inputState2 != lastInputState2 || inputState3 != lastInputState3) {
    if (now - lastDebounceTs >= CFG_BUTTON_DEBOUNCE) {
      lastDebounceTs = now;
      lastInputState1 = inputState1;
      lastInputState2 = inputState2;
      lastInputState3 = inputState3;
      
      // Reactivate offline message on input change
      if (inputState1 != prevInputState1 || inputState2 != prevInputState2 || inputState3 != prevInputState3) {
        reactivateOfflineMessage();
        prevInputState1 = inputState1;
        prevInputState2 = inputState2;
        prevInputState3 = inputState3;
      }
      
      sendStatusImmediate();
    }
  }
  
  // Check for DIAG combo (CLR + 7)
  checkDiagCombo();
  
  // Update offline display if needed (non-blocking)
  updateOfflineDisplay();
  
  // Handle scroll tick for long text
  scrollTick(now);
}
