/*
 * TANK Transmitter -- handheld controller
 *
 * Reads two main joysticks, four "stick" toggle switches with indicator
 * LEDs, and the joystick push-buttons; broadcasts the chosen tank mode's
 * data over an nRF24L01 link to the receiver at ~50 Hz.
 *
 * Boot:
 *   1. MARTYX INDUSTRIES splash with boot count + total uptime. During
 *      the last second of the splash the joystick Y-centers are auto-
 *      calibrated -- don't touch the sticks then.
 *   2. NAVBAR (top-level menu).
 *
 * NAVBAR -- top-level menu with three tabs:
 *
 *      [MODES]  DBUG   INFO     <- row 0 (selected tab in [brackets])
 *      ...tab-specific body...
 *      ...tab-specific body...
 *      LX=TAB Y=PICK R3s=OK     <- row 3 (hint)
 *
 *   Controls in the navbar:
 *     LEFT  joystick X axis  ->  switch tab (edge-triggered)
 *     LEFT  joystick Y axis  ->  pick mode in MODES tab
 *     RIGHT joystick button  ->  hold CONFIRM_HOLD_MS (3 s) to enter tab
 *
 *   Tabs:
 *     MODES  -> run the highlighted tank mode (e.g. ENDEAVOUR).
 *     DBUG   -> live HW diagnostics (raw joystick / stick / button values).
 *     INFO   -> on-screen controls cheatsheet.
 *
 * Inside any tab:
 *     LEFT  joystick button  ->  hold BACK_HOLD_MS (5 s) to return to navbar.
 *     LCD backlight is kept on unconditionally (no idle timeout).
 *     "NO LINK" overlay if the tank stops ACKing.
 *
 * Persistent state (EEPROM): see EEPROM LAYOUT below.
 *
 * Adding a new mode: extend the Mode enum + modeNames + DEFAULT_PIPES,
 * and add a branch in loop()'s STATE_MODE_RUN dispatch. Each mode can
 * use its own pipe address so the controller can talk to a specific tank.
 */

#include <SPI.h>
#include <nRF24L01.h>
#include <RF24.h>
#include <LiquidCrystal_I2C.h>
#include <EEPROM.h>
#include <Wire.h>


// =============================================================================
// FIRMWARE VERSION  --  shown on the SYSTEM page of the INFO tab.
// Bump this whenever you flash a meaningful change so you can tell at a
// glance what the controller is running.
// =============================================================================
#define FW_VERSION  "PRMTS2026FW1A2"


// =============================================================================
// DEBUG  --  set DEBUG_BOOT to 1 to print boot diagnostics to Serial @ 9600
//            and blink the on-board LED (pin 13) at each boot step.
// =============================================================================
#define DEBUG_BOOT          1
#define DEBUG_BAUD       9600
#define LED_BUILTIN_PIN    13

// Set this to 1 to skip the entire normal boot and run ONLY a minimal LCD
// test. The test loops forever, alternately writing to both common LCD
// I2C addresses (0x27 and 0x3F), and pulsing the built-in LED so you can
// tell the MCU is alive. Useful when you can't get the LCD to display
// anything and want to rule out everything except the LCD link.
#define MINIMAL_LCD_TEST    0

void debugScanI2C() {
#if DEBUG_BOOT
  Serial.println(F("[DBG] I2C scan:"));
  Wire.begin();
  byte found = 0;
  for (byte addr = 1; addr < 127; addr++) {
    Wire.beginTransmission(addr);
    if (Wire.endTransmission() == 0) {
      Serial.print(F("[DBG]  device at 0x"));
      if (addr < 16) Serial.print('0');
      Serial.println(addr, HEX);
      found++;
    }
  }
  if (found == 0) Serial.println(F("[DBG]  NO I2C DEVICES FOUND"));
  else { Serial.print(F("[DBG]  total: ")); Serial.println(found); }
#endif
}

// Probe a single I2C address (just send a START + STOP and look at the ACK).
bool i2cDeviceAt(byte addr) {
  Wire.beginTransmission(addr);
  return (Wire.endTransmission() == 0);
}
// detectLcdAddress() is defined further down, after the LCD globals.
void detectLcdAddress();


// =============================================================================
// PIN ASSIGNMENTS
// =============================================================================

// Main joysticks -- 5-pin S5B JST connector. Real wiring on this PCB has
// the X and Y axes swapped relative to the standard pinout, so:
//
//   JOYSTICK1 (LEFT):  A9  = X,  A10 = Y,  A8  = button
//   JOYSTICK2 (RIGHT): A12 = X,  A13 = Y,  A11 = button
#define JOY_LEFT_X_PIN      A9
#define JOY_LEFT_Y_PIN      A10
#define JOY_LEFT_BTN_PIN    A8

#define JOY_RIGHT_X_PIN     A12
#define JOY_RIGHT_Y_PIN     A13
#define JOY_RIGHT_BTN_PIN   A11

// Aliases used by the main mode for tank-track speed (Y axes).
#define JOY_LEFT_PIN        JOY_LEFT_Y_PIN
#define JOY_RIGHT_PIN       JOY_RIGHT_Y_PIN

// Small stick switches: 4 sticks, 1 input pin each (PCB has 2-pin S2B
// connectors: signal + GND). Each stick also has its own LED indicator.
#define STICK_COUNT      4
const int stickPin[STICK_COUNT]  = { A1, A3, A5, A7 };
const int stickLed[STICK_COUNT]  = { 42, 43, 44, 45 };


// =============================================================================
// TUNING
// =============================================================================

#define SW_THRESHOLD              200    // analog cut-off for "switch closed"
#define SEND_INTERVAL_MS           20    // ~50 Hz radio TX rate
#define JOY_SAMPLES                12    // averaged per joystick read; sqrt(N)
                                         // noise reduction (was 4 -> noisy)
#define JOY_EDGE_SNAP               8    // raw <= this -> snap to 0;
                                         // raw >= 1023-this -> snap to 1023
#define LCD_UPDATE_MS             250    // main UI refresh interval
#define SPLASH_DURATION_MS       3000    // boot splash duration
#define CONFIRM_HOLD_MS         3000UL   // RIGHT btn hold to confirm a navbar
                                         // tab (or a sub-selection)
#define BACK_HOLD_MS            5000UL   // LEFT btn hold (inside any tab) to
                                         // return to the top-level navbar
#define UPTIME_SAVE_INTERVAL_MS 300000UL // 5 min between EEPROM uptime saves
#define LINK_TIMEOUT_MS         1000UL   // no successful TX in 1 s -> "NO LINK"

#define DIR_DEADBAND               5     // joystick byte deadband for LCD label
#define JOY_NAV_THRESHOLD        200     // raw ADC offset from center to count
                                         // as one "click" of joystick navigation
#define JOY_DEFAULT_CENTER       524     // default Y-center if EEPROM is fresh


// =============================================================================
// EEPROM LAYOUT
// =============================================================================
//
//   addr   size   purpose
//   -----  -----  -------------------------------------------------------------
//      0     1    last confirmed mode index
//      1     2    boot counter (uint16_t LE)
//      3     4    total uptime in seconds (uint32_t LE)
//      7     2    LEFT  joystick Y center (uint16_t LE, 0..1023)
//      9     2    RIGHT joystick Y center
//     16  8 x N   per-mode pipe addresses (8 bytes per mode)
//
#define EEPROM_ADDR_LAST_MODE     0
#define EEPROM_ADDR_BOOT_COUNT    1
#define EEPROM_ADDR_UPTIME        3
#define EEPROM_ADDR_LJOY_CENTER   7
#define EEPROM_ADDR_RJOY_CENTER   9
#define EEPROM_ADDR_PIPE_BASE    16


// =============================================================================
// RADIO  (these MUST match the receiver byte-for-byte)
// =============================================================================
#define RADIO_CHANNEL      108
#define RADIO_PA_LEVEL     RF24_PA_HIGH
#define RADIO_DATA_RATE    RF24_250KBPS

// Default pipe address per mode (used the first time a mode is run, then
// stored in EEPROM). New modes can be paired to other tanks later.
const uint64_t DEFAULT_PIPES[] = {
  0xE9E8F0F0E1ULL,    // ENDEAVOUR
};


// =============================================================================
// HARDWARE OBJECTS
// =============================================================================
RF24              radio(7, 8);              // CE, CSN

// Two LCD candidates -- the most common I2C addresses for 20x4 PCF8574-
// backed displays. detectLcdAddress() in setup() picks whichever one
// actually answers on the bus and points lcd_active at it. The `lcd`
// macro below makes the rest of the code transparent to the choice.
LiquidCrystal_I2C lcd_27(0x27, 20, 4);
LiquidCrystal_I2C lcd_3F(0x3F, 20, 4);
LiquidCrystal_I2C* lcd_active = &lcd_27;
#define lcd (*lcd_active)

// Pick whichever LCD address (0x27 or 0x3F) actually answers on the bus.
// Falls back to 0x27 if neither answers, so lcd.init() still has a target.
void detectLcdAddress() {
  Wire.begin();
  bool has27 = i2cDeviceAt(0x27);
  bool has3F = i2cDeviceAt(0x3F);
  lcd_active = has27 ? &lcd_27 : (has3F ? &lcd_3F : &lcd_27);
#if DEBUG_BOOT
  Serial.print(F("[DBG] LCD probe: 0x27=")); Serial.print(has27);
  Serial.print(F(" 0x3F="));                  Serial.print(has3F);
  Serial.print(F(" -> using 0x"));
  Serial.println((lcd_active == &lcd_27) ? F("27") : F("3F"));
#endif
}


// =============================================================================
// PACKET STRUCT  (must match the receiver byte-for-byte)
// =============================================================================
struct Signal {
  byte rightTracks;   // 0..255, 127 = center
  byte leftTracks;    // 0..255, 127 = center
  byte frontLights;   // 0/1
  byte rearLights;    // 0/1
};


// =============================================================================
// MODE SYSTEM
// =============================================================================
enum Mode {
  MODE_ENDEAVOUR = 0,
  MODE_COUNT
};

const char* modeNames[MODE_COUNT] = {
  "ENDEAVOUR",
};

int      currentMode     = -1;             // -1 until confirmed
int      highlightedMode = 0;
uint64_t modePipes[MODE_COUNT];            // loaded from EEPROM


// =============================================================================
// NAVBAR  --  three top-level tabs the user navigates between with the LEFT
//             joystick X axis. Confirm a tab by holding the RIGHT joystick
//             button for CONFIRM_HOLD_MS. Inside a tab, hold the LEFT
//             joystick button for BACK_HOLD_MS to come back here.
// =============================================================================
enum NavTab {
  TAB_MODES = 0,    // pick & run a tank mode (e.g. ENDEAVOUR)
  TAB_DEBUG,        // live HW debug screen
  TAB_INFO,         // controls cheatsheet
  TAB_COUNT
};

enum NavState {
  STATE_NAVBAR,
  STATE_MODE_RUN,
  STATE_DEBUG_RUN,
  STATE_INFO_VIEW
};

NavTab        navTab            = TAB_MODES;
NavState      navState          = STATE_NAVBAR;
bool          navbarNeedsDraw   = true;
int           lastDrawnTab      = -1;
unsigned long confirmHoldStart  = 0;       // RIGHT btn hold timer
unsigned long backHoldStart     = 0;       // LEFT  btn hold timer (back-to-navbar)

// Compile-time guard: forgetting to add a pipe when a new mode is added
// would otherwise cause an out-of-bounds read in loadModePipes().
static_assert(sizeof(DEFAULT_PIPES) / sizeof(DEFAULT_PIPES[0]) == MODE_COUNT,
              "DEFAULT_PIPES must have exactly MODE_COUNT entries");


// =============================================================================
// SHARED STATE
// =============================================================================
Signal        data;
unsigned long lastSendTime  = 0;
unsigned long lastLcdUpdate = 0;
bool          radioReady    = false;

bool stickOn[STICK_COUNT];

// Persistent state (loaded from EEPROM at boot).
uint16_t      bootCount        = 0;
uint32_t      totalUptimeSec   = 0;
int           leftJoyYCenter   = JOY_DEFAULT_CENTER;
int           rightJoyYCenter  = JOY_DEFAULT_CENTER;

// Uptime accounting.
unsigned long lastUptimeTickMs = 0;     // last time we rolled millis -> seconds
unsigned long lastUptimeSaveMs = 0;     // last EEPROM uptime write

// Backlight management. (No idle timeout -- the backlight is just kept
// on unconditionally; this flag exists so updateBacklight() doesn't spam
// I2C with a re-enable on every tick.)
bool          backlightOn    = true;

// (LEFT-button back-to-navbar timing now lives in `backHoldStart` above.)

// Radio link liveness (true = at least one ACK seen recently).
bool          linkOk                = false;
unsigned long lastSuccessfulSendMs  = 0;


// =============================================================================
// EEPROM HELPERS
// =============================================================================

uint16_t eepromReadU16(int addr) {
  return (uint16_t)EEPROM.read(addr) |
         ((uint16_t)EEPROM.read(addr + 1) << 8);
}
void eepromWriteU16(int addr, uint16_t v) {
  EEPROM.update(addr,     v & 0xFF);
  EEPROM.update(addr + 1, (v >> 8) & 0xFF);
}

uint32_t eepromReadU32(int addr) {
  return  (uint32_t)EEPROM.read(addr) |
         ((uint32_t)EEPROM.read(addr + 1) << 8)  |
         ((uint32_t)EEPROM.read(addr + 2) << 16) |
         ((uint32_t)EEPROM.read(addr + 3) << 24);
}
void eepromWriteU32(int addr, uint32_t v) {
  EEPROM.update(addr,     v & 0xFF);
  EEPROM.update(addr + 1, (v >> 8)  & 0xFF);
  EEPROM.update(addr + 2, (v >> 16) & 0xFF);
  EEPROM.update(addr + 3, (v >> 24) & 0xFF);
}


// =============================================================================
// HELPERS  (basic data, joystick math, switch reads, etc.)
// =============================================================================

void ResetData() {
  data.rightTracks = 127;
  data.leftTracks  = 127;
  data.frontLights = 0;
  data.rearLights  = 0;
}

// Map a raw analog joystick reading onto a 0..255 byte centered at 128.
int mapJoystickValues(int val, int lower, int middle, int upper, bool reverse) {
  val = constrain(val, lower, upper);
  if (val < middle) {
    val = map(val, lower, middle, 0, 128);
  } else {
    val = map(val, middle, upper, 128, 255);
  }
  return reverse ? 255 - val : val;
}

// Read an analog pin with a multi-sample average and edge-snap. Two
// independent noise reductions:
//
//   1. Average JOY_SAMPLES reads. ADC noise is roughly Gaussian so the
//      averaged value's stddev shrinks by sqrt(JOY_SAMPLES).
//   2. Snap near-rail readings to a clean 0 / 1023. Cheap pots fluctuate
//      0..5 (or 1018..1023) at the physical end stops -- snap kills it.
//
// The leading dummy read lets the ADC multiplexer settle so the first
// real sample isn't poisoned by the previous channel.
int readAnalogAvg(int pin) {
  analogRead(pin);
  long sum = 0;
  for (int i = 0; i < JOY_SAMPLES; i++) sum += analogRead(pin);
  int avg = (int)(sum / JOY_SAMPLES);

  if (avg <= JOY_EDGE_SNAP)         return 0;
  if (avg >= 1023 - JOY_EDGE_SNAP)  return 1023;
  return avg;
}

bool readSwitch(int pin) {
  analogRead(pin);
  return analogRead(pin) < SW_THRESHOLD;
}

bool leftJoyButtonPressed()  { return digitalRead(JOY_LEFT_BTN_PIN)  == LOW; }
bool rightJoyButtonPressed() { return digitalRead(JOY_RIGHT_BTN_PIN) == LOW; }

void readSticks() {
  for (int i = 0; i < STICK_COUNT; i++) {
    stickOn[i] = readSwitch(stickPin[i]);
    digitalWrite(stickLed[i], stickOn[i] ? HIGH : LOW);
  }
}

// Poll sticks at most every POLL_INTERVAL_MS ms and mirror them to their
// LEDs. Use this inside any blocking wait so stick LEDs stay alive even
// when the main loop isn't running yet (splash, mode select, etc.).
void pollSticksLightweight() {
  static unsigned long lastPoll = 0;
  const unsigned long POLL_INTERVAL_MS = 30;
  if (millis() - lastPoll < POLL_INTERVAL_MS) return;
  lastPoll = millis();
  readSticks();
}

char stickPosChar(int idx) { return stickOn[idx] ? '1' : '-'; }

const char* directionLabel(byte b) {
  if (b < (127 - DIR_DEADBAND)) return "REV";
  if (b > (127 + DIR_DEADBAND)) return "FWD";
  return "STOP";
}


// =============================================================================
// PERSISTENT-STATE HELPERS
// =============================================================================

// Increment the boot counter and write it back.
void incrementBootCount() {
  bootCount = eepromReadU16(EEPROM_ADDR_BOOT_COUNT);
  if (bootCount == 0xFFFF) bootCount = 0;        // fresh chip
  bootCount++;
  eepromWriteU16(EEPROM_ADDR_BOOT_COUNT, bootCount);
}

// Load total uptime from EEPROM, treating an unwritten cell (0xFFFFFFFF) as 0.
void loadUptime() {
  totalUptimeSec = eepromReadU32(EEPROM_ADDR_UPTIME);
  if (totalUptimeSec == 0xFFFFFFFFUL) totalUptimeSec = 0;
}
void saveUptime() {
  eepromWriteU32(EEPROM_ADDR_UPTIME, totalUptimeSec);
}

// Load joystick Y-center values from EEPROM. Out-of-range values fall back
// to the safe default 524.
void loadJoyCenters() {
  uint16_t l = eepromReadU16(EEPROM_ADDR_LJOY_CENTER);
  uint16_t r = eepromReadU16(EEPROM_ADDR_RJOY_CENTER);
  if (l >= 400 && l <= 600) leftJoyYCenter  = l;
  if (r >= 400 && r <= 600) rightJoyYCenter = r;
}

// Auto-calibrate: sample each joystick Y-axis for ~1 s and use the average
// as the new center. Only commit if the result is within a sane range,
// otherwise we keep whatever was loaded from EEPROM (or the defaults).
//
// Call this AFTER the splash text is on screen but BEFORE we trust any
// joystick readings -- and ask the user not to touch the sticks during boot.
void calibrateJoystickCenters() {
  long sumL = 0, sumR = 0;
  int count = 0;
  unsigned long start = millis();
  while (millis() - start < 1000UL) {
    sumL += analogRead(JOY_LEFT_Y_PIN);
    sumR += analogRead(JOY_RIGHT_Y_PIN);
    count++;
    delay(10);
  }
  int newL = (count > 0) ? (int)(sumL / count) : leftJoyYCenter;
  int newR = (count > 0) ? (int)(sumR / count) : rightJoyYCenter;

  if (newL >= 400 && newL <= 600) {
    leftJoyYCenter = newL;
    eepromWriteU16(EEPROM_ADDR_LJOY_CENTER, (uint16_t)newL);
  }
  if (newR >= 400 && newR <= 600) {
    rightJoyYCenter = newR;
    eepromWriteU16(EEPROM_ADDR_RJOY_CENTER, (uint16_t)newR);
  }
}

// Load all per-mode pipe addresses, falling back to DEFAULT_PIPES when the
// EEPROM cells look unwritten (all 0xFF or all 0x00).
void loadModePipes() {
  for (int m = 0; m < MODE_COUNT; m++) {
    uint64_t pipe = 0;
    bool allFF = true, allZero = true;
    for (int b = 0; b < 8; b++) {
      byte v = EEPROM.read(EEPROM_ADDR_PIPE_BASE + m * 8 + b);
      if (v != 0xFF) allFF = false;
      if (v != 0x00) allZero = false;
      pipe |= ((uint64_t)v) << (b * 8);
    }
    if (allFF || allZero) {
      pipe = DEFAULT_PIPES[m];
      // Persist the default so future boots are stable.
      for (int b = 0; b < 8; b++) {
        EEPROM.update(EEPROM_ADDR_PIPE_BASE + m * 8 + b,
                      (byte)((pipe >> (b * 8)) & 0xFF));
      }
    }
    modePipes[m] = pipe;
  }
}

// Increment uptime once per second. Periodically flush the running total
// to EEPROM so a power loss only loses a few minutes of accounting.
void updateUptime() {
  unsigned long now = millis();
  if (now - lastUptimeTickMs >= 1000UL) {
    uint32_t deltaSec = (now - lastUptimeTickMs) / 1000UL;
    totalUptimeSec     += deltaSec;
    lastUptimeTickMs   += deltaSec * 1000UL;
  }
  if (now - lastUptimeSaveMs >= UPTIME_SAVE_INTERVAL_MS) {
    saveUptime();
    lastUptimeSaveMs = now;
  }
}


// =============================================================================
// BACKLIGHT MANAGEMENT
// =============================================================================
//
// Per user request the LCD backlight is kept ON unconditionally -- there
// is no idle timeout. updateBacklight() just makes sure it's still on
// (in case something else cleared it) without spamming I2C every tick.
// =============================================================================
void updateBacklight() {
  if (!backlightOn) {
    lcd.backlight();
    backlightOn = true;
  }
}


// =============================================================================
// LCD  --  splash, navbar, info screen, banners, main UI, NO-LINK alert
// =============================================================================

// Write up to 20 characters into row `row`, padding with spaces so the
// whole row is overwritten.
void lcdRowText(int row, const char* text) {
  char buf[21];
  snprintf(buf, sizeof(buf), "%-20s", text);
  lcd.setCursor(0, row);
  lcd.print(buf);
}

// Boot splash: clean MARTYX INDUSTRIES title screen. Boot count and total
// uptime have moved to the SYSTEM page of the INFO tab. The last second of
// the splash is silently used to auto-calibrate the joystick Y centers.
void showSplash() {
  lcd.clear();
  lcdRowText(0, "====================");
  lcdRowText(1, "       MARTYX       ");
  lcdRowText(2, "     INDUSTRIES     ");
  lcdRowText(3, "====================");

  // First part of splash: just look pretty. Poll sticks meanwhile so
  // their LEDs stay alive even if the user wiggles them at boot.
  if (SPLASH_DURATION_MS > 1000) {
    unsigned long waitStart = millis();
    while (millis() - waitStart < (unsigned long)(SPLASH_DURATION_MS - 1000UL)) {
      pollSticksLightweight();
      delay(5);
    }
  }

  // Final 1 second: silently auto-calibrate joystick centers.
  calibrateJoystickCenters();

  lcd.clear();
}

// Render a 16-cell progress bar reflecting how long a button has been
// held. Total width = 20 chars (1 bracket + 16 cells + 1 bracket + 2 sp).
// `total` lets us reuse the same bar for confirm (CONFIRM_HOLD_MS) and
// back-to-navbar (BACK_HOLD_MS).
void drawProgressBarAt(int row, unsigned long held, unsigned long total) {
  char buf[21];
  unsigned long h = (held > total) ? total : held;
  int filled = (int)((h * 16UL) / total);
  if (filled < 0)  filled = 0;
  if (filled > 16) filled = 16;
  buf[0] = '[';
  for (int i = 0; i < 16; i++) buf[1 + i] = (i < filled) ? '#' : ' ';
  buf[17] = ']';
  buf[18] = ' ';
  buf[19] = ' ';
  buf[20] = '\0';
  lcd.setCursor(0, row); lcd.print(buf);
}

// Draw the navbar (row 0) with brackets around the currently selected tab.
// Uses the global `navTab` directly so no user-defined type appears in the
// signature (which would tangle with Arduino's auto-prototype generator).
void drawNavbarRow0() {
  switch (navTab) {
    case TAB_MODES: lcdRowText(0, "[MODES] DBUG  INFO  "); break;
    case TAB_DEBUG: lcdRowText(0, "MODES [DBUG] INFO   "); break;
    case TAB_INFO:  lcdRowText(0, "MODES  DBUG [INFO]  "); break;
    default:        break;
  }
}

// Draw the navbar plus the body of the currently selected tab.
void drawNavbar() {
  char buf[21];

  drawNavbarRow0();

  switch (navTab) {
    case TAB_MODES:
      snprintf(buf, sizeof(buf), "> %-18s", modeNames[highlightedMode]);
      lcd.setCursor(0, 1); lcd.print(buf);
      lcdRowText(2, "");                                       // progress slot
      lcdRowText(3, "LX=TAB Y=PICK R3s=OK");
      break;

    case TAB_DEBUG:
      lcdRowText(1, "Live HW values     ");
      lcdRowText(2, "(joys, sticks, btns)");
      lcdRowText(3, "LX=TAB  R3s=ENTER   ");
      break;

    case TAB_INFO:
      lcdRowText(1, "Controls cheatsheet ");
      lcdRowText(2, "& tab descriptions  ");
      lcdRowText(3, "LX=TAB  R3s=OPEN    ");
      break;

    default:
      break;
  }
}

// INFO tab pages. Switch between them with the LEFT joystick X axis.
#define INFO_PAGE_SYSTEM    0
#define INFO_PAGE_CONTROLS  1
#define INFO_PAGE_COUNT     2

int  infoPage      = 0;
bool infoNeedsDraw = true;

void drawInfoSystem() {
  char buf[21];

  lcdRowText(0, "==== SYSTEM ========");

  // Firmware version on its own row -- the version string can be long.
  snprintf(buf, sizeof(buf), "FW: %s", FW_VERSION);
  lcdRowText(1, buf);

  // Boot count + uptime compacted onto a single row.
  uint32_t hours = totalUptimeSec / 3600UL;
  uint32_t mins  = (totalUptimeSec % 3600UL) / 60UL;
  snprintf(buf, sizeof(buf), "Boot:%u Up:%luh%02lum",
           (unsigned)bootCount,
           (unsigned long)hours, (unsigned long)mins);
  lcdRowText(2, buf);

  lcdRowText(3, "LX=PAGE  L5s=BACK   ");
}

void drawInfoControls() {
  lcdRowText(0, "==== CONTROLS ======");
  lcdRowText(1, "LX = TAB / PAGE     ");
  lcdRowText(2, "R btn 3s = CONFIRM  ");
  lcdRowText(3, "L btn 5s = BACK     ");
}

void drawInfoPage() {
  switch (infoPage) {
    case INFO_PAGE_SYSTEM:    drawInfoSystem();   break;
    case INFO_PAGE_CONTROLS:  drawInfoControls(); break;
    default:                  drawInfoSystem();   break;
  }
}

// Called from runNavbarTick when the user enters the INFO tab.
void drawInfoScreen() {
  infoPage      = INFO_PAGE_SYSTEM;
  drawInfoPage();
  infoNeedsDraw = false;
}

// One tick of the navbar. Non-blocking: each call reads the joysticks /
// buttons, updates the navbar state, and returns. Called from loop().
void runNavbarTick() {
  // Throttle to ~50 Hz so we don't hammer I2C / ADC on a free-running loop.
  static unsigned long lastTick = 0;
  if (millis() - lastTick < 20) return;
  lastTick = millis();

  // Keep the stick LEDs alive while the user is in the navbar.
  pollSticksLightweight();

  // Redraw on first entry or whenever the tab changed.
  if (navbarNeedsDraw || lastDrawnTab != (int)navTab) {
    drawNavbar();
    navbarNeedsDraw = false;
    lastDrawnTab    = (int)navTab;
  }

  bool leftBtn  = leftJoyButtonPressed();
  bool rightBtn = rightJoyButtonPressed();

  // --- LEFT joystick X axis: edge-triggered tab switch ---
  // (one click per push, must return to center before another click)
  enum XDir { X_REST, X_LEFT, X_RIGHT };
  static XDir lastX = X_REST;
  int leftX = analogRead(JOY_LEFT_X_PIN);
  XDir curX = X_REST;
  if      (leftX < 300) curX = X_LEFT;
  else if (leftX > 700) curX = X_RIGHT;

  // The X axis on this PCB reads inverted relative to the physical push
  // direction (low ADC = pushed RIGHT, high ADC = pushed LEFT), so we
  // intentionally swap the actions so the user's physical motion matches
  // how the highlight moves on the navbar.
  if (curX != lastX && lastX == X_REST) {
    if (curX == X_LEFT) {        // ADC low  = pushed RIGHT physically
      navTab = (NavTab)((navTab + 1) % TAB_COUNT);
      navbarNeedsDraw = true;
      confirmHoldStart = 0;
    } else if (curX == X_RIGHT) { // ADC high = pushed LEFT physically
      navTab = (NavTab)((navTab + TAB_COUNT - 1) % TAB_COUNT);
      navbarNeedsDraw = true;
      confirmHoldStart = 0;
    }
  }
  lastX = curX;

  // --- LEFT joystick Y axis (TAB_MODES only): pick mode from list ---
  if (navTab == TAB_MODES) {
    enum YDir { Y_REST, Y_UP, Y_DOWN };
    static YDir lastY = Y_REST;
    int rawY = analogRead(JOY_LEFT_Y_PIN);
    YDir curY = Y_REST;
    if      (rawY > leftJoyYCenter + JOY_NAV_THRESHOLD) curY = Y_UP;
    else if (rawY < leftJoyYCenter - JOY_NAV_THRESHOLD) curY = Y_DOWN;

    if (curY != lastY && lastY == Y_REST) {
      if (curY == Y_UP) {
        highlightedMode = (highlightedMode - 1 + MODE_COUNT) % MODE_COUNT;
        navbarNeedsDraw = true;
      } else if (curY == Y_DOWN) {
        highlightedMode = (highlightedMode + 1) % MODE_COUNT;
        navbarNeedsDraw = true;
      }
    }
    lastY = curY;
  }

  // --- RIGHT button confirm hold (CONFIRM_HOLD_MS, LEFT must be released) ---
  if (rightBtn && !leftBtn) {
    if (confirmHoldStart == 0) confirmHoldStart = millis();
    unsigned long held = millis() - confirmHoldStart;
    drawProgressBarAt(2, held, CONFIRM_HOLD_MS);

    if (held >= CONFIRM_HOLD_MS) {
      confirmHoldStart = 0;
      switch (navTab) {
        case TAB_MODES:
          currentMode = highlightedMode;
          EEPROM.update(EEPROM_ADDR_LAST_MODE, (byte)currentMode);
          if (radioReady) radio.openWritingPipe(modePipes[currentMode]);
          showModeLocked();
          navState = STATE_MODE_RUN;
          break;

        case TAB_DEBUG:
          if (currentMode < 0) currentMode = highlightedMode;
          // Make sure the radio is bound to the highlighted mode's pipe so
          // the debug RF ping can monitor a real link.
          if (radioReady) radio.openWritingPipe(modePipes[currentMode]);
          showDebugEntered();
          navState = STATE_DEBUG_RUN;
          break;

        case TAB_INFO:
          drawInfoScreen();
          navState = STATE_INFO_VIEW;
          break;

        default: break;
      }
      // Force the next state to repaint cleanly.
      lastLcdUpdate   = 0;
      navbarNeedsDraw = true;
      lastDrawnTab    = -1;
    }
  } else if (confirmHoldStart != 0) {
    // RIGHT was released before the threshold: wipe the progress bar by
    // forcing a redraw of the navbar body on the next tick.
    confirmHoldStart = 0;
    navbarNeedsDraw  = true;
  }
}

// INFO tab tick: handles page switching with the LEFT joystick X axis
// (one push = one page flip, edge-triggered) and keeps stick LEDs alive.
void runInfoTick() {
  static unsigned long lastTick = 0;
  if (millis() - lastTick < 20) return;
  lastTick = millis();

  pollSticksLightweight();

  if (infoNeedsDraw) {
    drawInfoPage();
    infoNeedsDraw = false;
  }

  // LEFT joystick X axis: edge-triggered page switch.
  // Same physical-direction inversion as in the navbar.
  enum XDir { X_REST, X_LEFT, X_RIGHT };
  static XDir lastX = X_REST;
  int leftX = analogRead(JOY_LEFT_X_PIN);
  XDir curX = X_REST;
  if      (leftX < 300) curX = X_LEFT;     // ADC low  = pushed RIGHT
  else if (leftX > 700) curX = X_RIGHT;    // ADC high = pushed LEFT

  if (curX != lastX && lastX == X_REST) {
    if (curX == X_LEFT) {                  // physical RIGHT -> next page
      infoPage      = (infoPage + 1) % INFO_PAGE_COUNT;
      infoNeedsDraw = true;
    } else if (curX == X_RIGHT) {          // physical LEFT  -> prev page
      infoPage      = (infoPage + INFO_PAGE_COUNT - 1) % INFO_PAGE_COUNT;
      infoNeedsDraw = true;
    }
  }
  lastX = curX;
}

// Generic "back to navbar" detector used inside any sub-screen. Hold the
// LEFT joystick button (alone) for BACK_HOLD_MS.
bool checkBackToNavbar() {
  if (!leftJoyButtonPressed() || rightJoyButtonPressed()) {
    backHoldStart = 0;
    return false;
  }
  if (backHoldStart == 0) {
    backHoldStart = millis();
    return false;
  }
  if (millis() - backHoldStart < BACK_HOLD_MS) return false;

  // Threshold reached -- bail back to the navbar.
  backHoldStart   = 0;
  saveUptime();
  showReturningToMenu();
  navState        = STATE_NAVBAR;
  navbarNeedsDraw = true;
  lastDrawnTab    = -1;
  lastLcdUpdate   = 0;
  return true;
}

// Brief banner shown right after a mode is locked in.
void showModeLocked() {
  char buf[21];
  lcd.clear();
  lcdRowText(0, "====================");
  lcdRowText(1, "    MODE LOCKED     ");
  snprintf(buf, sizeof(buf), "    %-12s    ", modeNames[currentMode]);
  lcd.setCursor(0, 2); lcd.print(buf);
  lcdRowText(3, "====================");
  delay(800);
  lcd.clear();
}

// Brief banner shown when the user long-presses LEFT to leave the running
// mode and go back to the mode-select screen.
void showReturningToMenu() {
  lcd.backlight();
  backlightOn = true;
  lcd.clear();
  lcdRowText(0, "====================");
  lcdRowText(1, "  RETURNING TO ...  ");
  lcdRowText(2, "    MODE SELECT     ");
  lcdRowText(3, "====================");
  delay(800);
  lcd.clear();
}

// Big "NO LINK" alert that takes over the whole screen when no ACK has
// been received from the receiver in LINK_TIMEOUT_MS.
void showNoLinkAlert() {
  lcdRowText(0, "********************");
  lcdRowText(1, "    *NO LINK*       ");
  lcdRowText(2, "Tank not responding ");
  lcdRowText(3, "********************");
}

// (Legacy showModeSelect / drawModeSelect / drawProgressBar were replaced
// by the navbar functions further up the file: drawNavbar, runNavbarTick,
// drawProgressBarAt, drawInfoScreen, runInfoTick, checkBackToNavbar.)

// Live status UI for MODE_ENDEAVOUR.
//
//   row 0:  S1:1 S2:- S3:- S4:-
//   row 1:  RIGHT  127    STOP
//   row 2:  LEFT   127    STOP
//   row 3:  F:0 R:0   RF:OK
void updateLcd() {
  if (!linkOk) {
    showNoLinkAlert();
    return;
  }

  char buf[21];

  snprintf(buf, sizeof(buf), "S1:%c S2:%c S3:%c S4:%c ",
           stickPosChar(0), stickPosChar(1),
           stickPosChar(2), stickPosChar(3));
  lcd.setCursor(0, 0); lcd.print(buf);

  snprintf(buf, sizeof(buf), "RIGHT  %3u    %-4s  ",
           (unsigned)data.rightTracks, directionLabel(data.rightTracks));
  lcd.setCursor(0, 1); lcd.print(buf);

  snprintf(buf, sizeof(buf), "LEFT   %3u    %-4s  ",
           (unsigned)data.leftTracks, directionLabel(data.leftTracks));
  lcd.setCursor(0, 2); lcd.print(buf);

  snprintf(buf, sizeof(buf), "F:%u R:%u RF:OK L=BACK",
           (unsigned)data.frontLights, (unsigned)data.rearLights);
  lcd.setCursor(0, 3); lcd.print(buf);
}


// =============================================================================
// RADIO TX  +  link-OK tracking
// =============================================================================
// Throw away the telemetry the tank attaches to its ACKs. Three unread
// answers fill the RX FIFO of the radio and block the link.
void drainAckPayloads() {
  byte buf[32];
  while (radio.available()) {
    byte len = radio.getDynamicPayloadSize();
    if (len == 0) break;            // corrupt packet, already flushed
    radio.read(buf, len);
  }
}

void sendDataAndUpdateLink() {
  if (!radioReady) {
    linkOk = false;
    return;
  }
  bool acked = radio.write(&data, sizeof(Signal));
  drainAckPayloads();
  if (acked) lastSuccessfulSendMs = millis();
  linkOk = (millis() - lastSuccessfulSendMs < LINK_TIMEOUT_MS);
}


// =============================================================================
// DEBUG TAB  --  live HW values screen (entered from the navbar's DBUG tab).
// =============================================================================
//
// LCD layout:
//   row 0:  S1:0/1 S2:0/1 S3:0/1 S4:0/1   (sticks + their on/off state)
//   row 1:  LX:512  LY:518  B:0           (left  joystick raw X/Y + btn)
//   row 2:  RX:510  RY:520  B:1           (right joystick raw X/Y + btn)
//   row 3:  DEBUG    L 5s = BACK          (status / exit hint)
//
// Exit: hold LEFT joystick button alone for BACK_HOLD_MS (5 s) -- handled
// in checkBackToNavbar(), called from loop().
// =============================================================================

// Brief banner shown right after the user opens the DEBUG tab. Also
// resets the per-session ACK counter shown on row 3 of the debug LCD.
void showDebugEntered() {
  extern unsigned int debugAckCount;
  debugAckCount        = 0;
  lastSuccessfulSendMs = 0;     // force RF status to start as "NO"
  linkOk               = false;

  lcd.clear();
  lcdRowText(0, "====================");
  lcdRowText(1, "    DEBUG MODE      ");
  lcdRowText(2, "  L 5s = BACK       ");
  lcdRowText(3, "====================");
  delay(800);
  lcd.clear();
}

// Number of successful ACKs received in the current debug session. Reset
// every time the user (re)enters debug mode in showDebugEntered().
unsigned int debugAckCount = 0;

// LCD update for the debug screen.
void updateDebugLcd(int lx, int ly, bool lb, int rx, int ry, bool rb) {
  char buf[21];

  snprintf(buf, sizeof(buf), "S1:%c S2:%c S3:%c S4:%c ",
           stickPosChar(0), stickPosChar(1),
           stickPosChar(2), stickPosChar(3));
  lcd.setCursor(0, 0); lcd.print(buf);

  snprintf(buf, sizeof(buf), "LX:%-4d LY:%-4d B:%d ",
           lx, ly, lb ? 1 : 0);
  lcd.setCursor(0, 1); lcd.print(buf);

  snprintf(buf, sizeof(buf), "RX:%-4d RY:%-4d B:%d ",
           rx, ry, rb ? 1 : 0);
  lcd.setCursor(0, 2); lcd.print(buf);

  // Row 3:  RF:<state>  ACK:<count>  L5=BACK
  // <state> is 3 chars: "OK ", "NO ", or "OFF" (radio init failed).
  const char* rfState = !radioReady ? "OFF" : (linkOk ? "OK " : "NO ");
  snprintf(buf, sizeof(buf), "RF:%s A:%-4u L5=BACK",
           rfState, debugAckCount);
  lcd.setCursor(0, 3); lcd.print(buf);
}

// Send a neutral packet (joysticks centered, lights off) so we can keep
// linkOk fresh in debug mode without actually moving the tank.
void debugPingTank() {
  if (!radioReady) {
    linkOk = false;
    return;
  }
  Signal neutral;
  neutral.rightTracks = 127;
  neutral.leftTracks  = 127;
  neutral.frontLights = 0;
  neutral.rearLights  = 0;
  bool acked = radio.write(&neutral, sizeof(neutral));
  drainAckPayloads();
  if (acked) {
    lastSuccessfulSendMs = millis();
    debugAckCount++;
  }
  linkOk = (millis() - lastSuccessfulSendMs < LINK_TIMEOUT_MS);
}

// One tick of the debug screen. Reads HW, sends a neutral RF ping (so
// the link can be monitored), and refreshes the LCD periodically. Tank
// is not driven from this mode -- joysticks are read but only displayed.
// Exit is handled by checkBackToNavbar() in loop().
void runDebugMode() {
  unsigned long now = millis();

  if (now - lastSendTime < SEND_INTERVAL_MS) return;
  lastSendTime = now;

  int  lx = readAnalogAvg(JOY_LEFT_X_PIN);
  int  ly = readAnalogAvg(JOY_LEFT_Y_PIN);
  int  rx = readAnalogAvg(JOY_RIGHT_X_PIN);
  int  ry = readAnalogAvg(JOY_RIGHT_Y_PIN);
  bool lb = leftJoyButtonPressed();
  bool rb = rightJoyButtonPressed();

  readSticks();      // also mirrors stick switches onto stick LEDs
  debugPingTank();   // updates linkOk + debugAckCount

  if (now - lastLcdUpdate >= LCD_UPDATE_MS) {
    lastLcdUpdate = now;
    updateDebugLcd(lx, ly, lb, rx, ry, rb);
  }
}


// =============================================================================
// MODE: ENDEAVOUR  (current main behavior)
// =============================================================================
void runEndeavourMode() {
  unsigned long now = millis();

  if (now - lastSendTime < SEND_INTERVAL_MS) {
    return;
  }
  lastSendTime = now;

  // Joysticks (averaged + dummy-read protected) using calibrated centers.
  int joyR = readAnalogAvg(JOY_RIGHT_PIN);
  int joyL = readAnalogAvg(JOY_LEFT_PIN);
  data.rightTracks = mapJoystickValues(joyR, 12, rightJoyYCenter, 1020, true);
  data.leftTracks  = mapJoystickValues(joyL, 12, leftJoyYCenter,  1020, true);

  readSticks();

  // Provisional mapping: STICK1 -> front lights, STICK2 -> rear lights.
  data.frontLights = stickOn[0] ? 1 : 0;
  data.rearLights  = stickOn[1] ? 1 : 0;

  sendDataAndUpdateLink();

  if (now - lastLcdUpdate >= LCD_UPDATE_MS) {
    lastLcdUpdate = now;
    updateLcd();
  }
}


// =============================================================================
// SETUP
// =============================================================================
void setup() {
#if DEBUG_BOOT
  Serial.begin(DEBUG_BAUD);
  delay(50);
  Serial.println();
  Serial.println(F("[DBG] BOOT START"));
#endif

#if MINIMAL_LCD_TEST
  // -------------------------------------------------------------------------
  // MINIMAL LCD TEST  --  nothing else runs. The MCU loops forever:
  //   1. Scan I2C and print results to Serial.
  //   2. Try writing a static text pattern to address 0x27 LCD.
  //   3. Try writing a different pattern to address 0x3F LCD.
  //   4. Pulse the built-in LED (pin 13) so we know the MCU is alive.
  // -------------------------------------------------------------------------
  pinMode(LED_BUILTIN_PIN, OUTPUT);
  Wire.begin();

  Serial.println(F("[DBG] MINIMAL_LCD_TEST mode"));

  // Init both candidate LCDs once. Each lcd.init() is harmless even if
  // there is nothing on that address -- it just sends I2C commands that
  // nobody ACKs.
  lcd_27.init(); lcd_27.backlight();
  lcd_3F.init(); lcd_3F.backlight();

  unsigned long lastPrint = 0;
  unsigned long counter   = 0;

  while (true) {
    // Scan + print every 2 s.
    if (millis() - lastPrint >= 2000UL) {
      lastPrint = millis();
      bool has27 = i2cDeviceAt(0x27);
      bool has3F = i2cDeviceAt(0x3F);
      Serial.print(F("[DBG] tick="));        Serial.print(counter);
      Serial.print(F(" 0x27="));              Serial.print(has27);
      Serial.print(F(" 0x3F="));              Serial.println(has3F);

      // Try BOTH LCDs every tick. If either one is connected and at the
      // right address, you should see "HELLO 27" or "HELLO 3F" on it.
      char line[21];

      lcd_27.clear();
      lcd_27.setCursor(0, 0); lcd_27.print(F("LCD TEST 0x27"));
      lcd_27.setCursor(0, 1); lcd_27.print(F("If you see this:"));
      lcd_27.setCursor(0, 2); lcd_27.print(F("address is 0x27"));
      snprintf(line, sizeof(line), "tick=%lu", counter);
      lcd_27.setCursor(0, 3); lcd_27.print(line);

      lcd_3F.clear();
      lcd_3F.setCursor(0, 0); lcd_3F.print(F("LCD TEST 0x3F"));
      lcd_3F.setCursor(0, 1); lcd_3F.print(F("If you see this:"));
      lcd_3F.setCursor(0, 2); lcd_3F.print(F("address is 0x3F"));
      snprintf(line, sizeof(line), "tick=%lu", counter);
      lcd_3F.setCursor(0, 3); lcd_3F.print(line);

      counter++;
    }

    // LED13 pattern encodes the I2C scan result. Every ~3 seconds the
    // pattern repeats. Count the blinks and tell me which one matches:
    //
    //   1 short blink + long pause  =  NO I2C devices found  (wiring!)
    //   2 short blinks + long pause =  device at 0x27 only
    //   3 short blinks + long pause =  device at 0x3F only
    //   4 short blinks + long pause =  devices at BOTH addresses
    {
      bool has27 = i2cDeviceAt(0x27);
      bool has3F = i2cDeviceAt(0x3F);
      int n = 1;                       // default: nothing
      if (has27 && has3F) n = 4;
      else if (has3F)     n = 3;
      else if (has27)     n = 2;
      for (int i = 0; i < n; i++) {
        digitalWrite(LED_BUILTIN_PIN, HIGH); delay(150);
        digitalWrite(LED_BUILTIN_PIN, LOW);  delay(250);
      }
      digitalWrite(LED_BUILTIN_PIN, LOW);
      delay(1500);                     // long pause between repeats
    }
  }
#endif // MINIMAL_LCD_TEST

  // Pin initialization for sticks, their LEDs, and joystick buttons.
  pinMode(LED_BUILTIN_PIN, OUTPUT);
  digitalWrite(LED_BUILTIN_PIN, LOW);
  for (int i = 0; i < STICK_COUNT; i++) {
    pinMode(stickPin[i], INPUT_PULLUP);
    pinMode(stickLed[i], OUTPUT);
    digitalWrite(stickLed[i], LOW);
    stickOn[i] = false;
  }
  pinMode(JOY_LEFT_BTN_PIN,  INPUT_PULLUP);
  pinMode(JOY_RIGHT_BTN_PIN, INPUT_PULLUP);

  // I2C scan + auto-pick the LCD I2C address (0x27 or 0x3F).
  debugScanI2C();
  detectLcdAddress();

#if DEBUG_BOOT
  Serial.println(F("[DBG] lcd.init() ..."));
#endif
  lcd.init();
  lcd.backlight();
  backlightOn = true;
#if DEBUG_BOOT
  Serial.println(F("[DBG] lcd.init() returned"));
#endif

#if DEBUG_BOOT
  Serial.println(F("[DBG] EEPROM helpers ..."));
#endif

  // Persistent state needs to be ready before the splash so it can show
  // the boot count and uptime.
  incrementBootCount();
  loadUptime();
  loadJoyCenters();
  loadModePipes();

#if DEBUG_BOOT
  Serial.print(F("[DBG]  bootCount="));     Serial.println(bootCount);
  Serial.print(F("[DBG]  uptimeSec="));     Serial.println(totalUptimeSec);
  Serial.print(F("[DBG]  leftJoyYC="));     Serial.println(leftJoyYCenter);
  Serial.print(F("[DBG]  rightJoyYC="));    Serial.println(rightJoyYCenter);
#endif

  // Pre-load last-used mode so it is highlighted by default in the menu.
  byte storedMode = EEPROM.read(EEPROM_ADDR_LAST_MODE);
  if (storedMode < MODE_COUNT) highlightedMode = storedMode;

#if DEBUG_BOOT
  Serial.println(F("[DBG] radio.begin() ..."));
#endif

  // Bring up the radio. Failure (module missing, miswired, ...) is OK --
  // we just skip every transmission so the LCD and mode logic still run.
  radioReady = radio.begin();
#if DEBUG_BOOT
  Serial.print(F("[DBG]  radioReady="));    Serial.println(radioReady);
#endif
  if (radioReady) {
    radio.setPALevel (RADIO_PA_LEVEL);
    radio.setDataRate(RADIO_DATA_RATE);
    radio.setChannel (RADIO_CHANNEL);
    // The tank answers every packet with telemetry (ACK payload). That only
    // works when BOTH sides have dynamic payloads and ACK payloads enabled.
    radio.enableDynamicPayloads();
    radio.enableAckPayload();
    radio.openWritingPipe(modePipes[highlightedMode]);
    radio.stopListening();
  }

  ResetData();

#if DEBUG_BOOT
  Serial.println(F("[DBG] showSplash() ..."));
#endif
  // Splash (also performs joystick auto-calibration in its last second).
  showSplash();
#if DEBUG_BOOT
  Serial.println(F("[DBG] splash done"));
#endif

  // Initialize uptime accounting AFTER the splash so the splash delay
  // doesn't get counted as runtime.
  unsigned long now = millis();
  lastUptimeTickMs = now;
  lastUptimeSaveMs = now;
  lastSuccessfulSendMs = 0;
  linkOk = false;

  // Make sure we land on the navbar with a clean redraw.
  navState        = STATE_NAVBAR;
  navbarNeedsDraw = true;
  lastDrawnTab    = -1;

#if DEBUG_BOOT
  Serial.println(F("[DBG] entering navbar"));
#endif
}


// =============================================================================
// MAIN LOOP  --  state-machine dispatcher
// =============================================================================
//
//   STATE_NAVBAR     -> runNavbarTick()       (top-level tabs)
//   STATE_MODE_RUN   -> runEndeavourMode()    + back-to-navbar detector
//   STATE_DEBUG_RUN  -> runDebugMode()        + back-to-navbar detector
//   STATE_INFO_VIEW  -> runInfoTick()         + back-to-navbar detector
// =============================================================================
void loop() {
  switch (navState) {
    case STATE_NAVBAR:
      runNavbarTick();
      break;

    case STATE_MODE_RUN:
      if (!checkBackToNavbar()) {
        switch (currentMode) {
          case MODE_ENDEAVOUR: runEndeavourMode(); break;
          default:             delay(20);          break;
        }
      }
      break;

    case STATE_DEBUG_RUN:
      if (!checkBackToNavbar()) runDebugMode();
      break;

    case STATE_INFO_VIEW:
      if (!checkBackToNavbar()) runInfoTick();
      break;
  }

  // Cross-cutting bookkeeping.
  updateUptime();
  updateBacklight();
}
