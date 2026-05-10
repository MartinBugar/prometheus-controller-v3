# Prometheus Controller V3

Handheld RC controller firmware for a custom tank receiver, running on an
Arduino Mega 2560 with an nRF24L01 radio link, two analog joysticks, four
toggle "stick" switches with indicator LEDs and a 20×4 I²C LCD.

This repo contains only the **transmitter (controller)** firmware. The
matching tank receiver firmware lives in a separate project.

---

## Features

- 3-tab navbar UI on a 20×4 LCD: **MODES / DEBUG / INFO**
- Joystick navigation with edge-triggered tab switching
- Hold-to-confirm gestures (3 s confirm, 5 s back)
- Auto-detection of LCD I²C address (`0x27` / `0x3F`)
- Auto-calibration of joystick Y-centers at boot
- Persistent state in EEPROM (last mode, boot counter, total uptime,
  joystick centers, per-mode pipe address)
- Live HW debug screen with raw joystick values, stick states, RF link
  status and ACK counter
- Multi-page INFO tab (system stats, controls cheatsheet)
- Firmware version visible on-device
- LCD backlight always on (no idle timeout)
- Joystick noise reduction (12-sample average + edge snap to 0/1023)
- ~50 Hz radio TX rate with link-loss detection ("NO LINK" overlay)
- Hardware self-recovery: code keeps running even if the radio or LCD
  failed to initialize (LCD address auto-detected, radio init failure is
  reported but doesn't halt the firmware)

---

## Hardware

| Component             | Notes                                              |
|-----------------------|----------------------------------------------------|
| Arduino Mega 2560     | Mega 2560 + WiFi (ESP8266) combo board also works  |
| nRF24L01 radio        | PA/LNA variant recommended for range               |
| 20×4 I²C LCD          | PCF8574 backpack, addresses `0x27` or `0x3F`       |
| 2 × analog joystick   | 5-pin (X, Y, button + VCC + GND) — or 4-pin (X, Y, button) |
| 4 × stick switch      | 2-pin SPST, indicator LED on a separate pin        |
| Battery               | Whatever powers your Mega cleanly (USB / Li-ion)   |

For the schematic of the controller PCB used here, see
[`schema/ArduinoRcModule.kicad_sch`](schema/ArduinoRcModule.kicad_sch).

### Pin assignments (Arduino Mega 2560)

```
Joystick LEFT
  X axis  -> A9
  Y axis  -> A10
  Button  -> A8   (digital, INPUT_PULLUP)

Joystick RIGHT
  X axis  -> A12
  Y axis  -> A13
  Button  -> A11  (digital, INPUT_PULLUP)

Stick switches (analog read with INPUT_PULLUP, threshold 200)
  Stick 1 input -> A1     LED -> D42
  Stick 2 input -> A3     LED -> D43
  Stick 3 input -> A5     LED -> D44
  Stick 4 input -> A7     LED -> D45

LCD (I²C)
  SDA -> pin 20   (NOT A4 — Mega is different from Uno!)
  SCL -> pin 21   (NOT A5)

nRF24L01
  CE  -> D7
  CSN -> D8
  SCK -> D52  (Mega SPI SCK)
  MOSI-> D51  (Mega SPI MOSI)
  MISO-> D50  (Mega SPI MISO)
  VCC -> 3.3 V (NOT 5 V)
  GND -> GND
```

> **Important:** the X and Y joystick axes on this PCB are physically
> swapped relative to the standard pinout. The firmware accounts for it
> (see `JOY_LEFT_X_PIN` / `JOY_LEFT_Y_PIN`). The X axis also reads
> inverted (low ADC = pushed right), which is handled in `runNavbarTick`.

---

## Required libraries

Install these from the Arduino IDE Library Manager (or PlatformIO):

| Library             | Version tested | Purpose                              |
|---------------------|----------------|--------------------------------------|
| `RF24`              | 1.6.0          | nRF24L01 radio driver                |
| `LiquidCrystal_I2C` | 1.1.2          | 20×4 I²C LCD driver                  |
| `Wire`              | bundled        | I²C bus (used directly for scanning) |
| `SPI`               | bundled        | nRF24L01 SPI                         |
| `EEPROM`            | bundled        | Persistent state                     |

Compile target: `Arduino Mega or Mega 2560` (`arduino:avr:mega`),
processor `ATmega2560`.

---

## Build & flash

Using the bundled `arduino-cli`:

```bash
arduino-cli compile --fqbn arduino:avr:mega Ovladanie.ino
arduino-cli upload  --fqbn arduino:avr:mega -p COM5 Ovladanie.ino
```

Or just open `Ovladanie.ino` in the Arduino IDE, select board
**Mega 2560**, choose the right serial port, and upload.

### Mega 2560 + WiFi combo boards

If your board has DIP switches (Mega2560 + ESP8266 combo), set them so
USB is routed to the Mega2560 for upload:

| DIP | 1   | 2   | 3   | 4   | 5   | 6   | 7   | 8   | Mode                        |
|-----|-----|-----|-----|-----|-----|-----|-----|-----|-----------------------------|
| ✅  | OFF | OFF | ON  | ON  | OFF | OFF | OFF | OFF | Upload sketch to Mega2560   |
| 🔌  | OFF | OFF | OFF | OFF | ON  | ON  | OFF | OFF | Mega ↔ ESP runtime serial   |

(Exact mapping varies by clone — check the silkscreen on your board.)

---

## Boot sequence

```
[Splash 3 s]                    [INFO / SYSTEM page]
====================            ==== SYSTEM ========
       MARTYX                   FW: PRMTS2026FW1A1
     INDUSTRIES                 Boot:42 Up:3h05m
====================            LX=PAGE  L5s=BACK

  ↓ (last 1 s = silent joystick Y-center calibration)

[NAVBAR / MODES tab]
[MODES] DBUG  INFO
> ENDEAVOUR
                    ← progress bar appears while RIGHT button is held
LX=TAB Y=PICK R3s=OK
```

---

## Controls

The controller has three top-level tabs in the navbar. You navigate
between them with the **LEFT joystick X axis** and confirm by holding the
**RIGHT joystick button**.

### Universal gestures

| Gesture                                | Action                       |
|----------------------------------------|------------------------------|
| LEFT joystick X axis (push left/right) | Switch navbar tab            |
| RIGHT joystick button held 3 s         | Confirm / enter selected tab |
| LEFT joystick button held 5 s          | Back to navbar from any tab  |

### MODES tab

Shows the highlighted tank mode (only **ENDEAVOUR** for now). After
confirm, the controller starts driving the tank.

| Gesture                          | Action                                        |
|----------------------------------|-----------------------------------------------|
| LEFT joystick Y axis (up/down)   | Cycle highlighted mode                        |
| RIGHT joystick button held 3 s   | Lock in mode and start driving                |
| LEFT  joystick button held 5 s   | Back to navbar (auto-saves uptime to EEPROM)  |

While driving in **ENDEAVOUR**:

| Input                  | Effect                                     |
|------------------------|--------------------------------------------|
| LEFT  joystick Y axis  | Left tank track (forward / reverse)        |
| RIGHT joystick Y axis  | Right tank track                           |
| Stick 1                | Front lights on/off                        |
| Stick 2                | Rear lights on/off                         |
| Stick 3, 4             | (Reserved for future use)                  |

LCD layout while driving:

```
S1:1 S2:- S3:- S4:-
RIGHT  127    STOP
LEFT   127    STOP
F:0 R:0 RF:OK L=BACK
```

When the tank stops responding (no ACKs for 1 s) the screen is
overwritten by a `*NO LINK*` alert until the link recovers.

### DEBUG tab

Pure local diagnostics — joystick raw values, stick states, joystick
button states, RF link status. **Sends only neutral packets (127, 127,
0, 0)** so the tank stays still while you debug.

```
S1:1 S2:0 S3:1 S4:0
LX:512  LY:518  B:0
RX:510  RY:520  B:1
RF:OK  A:1234   L5=BACK
```

| Field   | Meaning                                                 |
|---------|---------------------------------------------------------|
| `S1-4`  | Stick switches: `1` = closed, `-` = open                |
| `LX/LY` | Left joystick raw ADC (0–1023, after 12-sample average) |
| `RX/RY` | Right joystick raw ADC                                  |
| `B`     | Joystick push-button (0 / 1)                            |
| `RF`    | `OK` = recent ACK from tank, `NO` = no link, `OFF` = radio init failed |
| `A:`    | Successful ACK count since entering DEBUG (resets on entry) |

### INFO tab

Two pages, switch with **LEFT joystick X axis**:

**Page 1 — SYSTEM:**

```
==== SYSTEM ========
FW: PRMTS2026FW1A1
Boot:42 Up:3h05m
LX=PAGE  L5s=BACK
```

**Page 2 — CONTROLS:**

```
==== CONTROLS ======
LX = TAB / PAGE
R btn 3s = CONFIRM
L btn 5s = BACK
```

---

## Persistent state (EEPROM)

```
addr   size   purpose
-----  -----  -------------------------------------------------------------
   0     1    last confirmed mode index
   1     2    boot counter (uint16_t LE)
   3     4    total uptime in seconds (uint32_t LE)
   7     2    LEFT  joystick Y center (uint16_t LE, 0..1023)
   9     2    RIGHT joystick Y center
  16  8 × N   per-mode pipe addresses (8 bytes per mode)
```

Uptime is flushed every 5 minutes to limit EEPROM wear. Joystick centers
are auto-calibrated on every boot during the splash but only persisted
if the average lands in a sane range (400–600).

A fresh chip (all `0xFF`) is detected and treated as zero / defaults.

---

## Radio link

| Parameter        | Value           |
|------------------|-----------------|
| Channel          | 108             |
| Power level      | `RF24_PA_HIGH`  |
| Data rate        | 250 kbps        |
| Default pipe     | `0xE9E8F0F0E1`  |
| Packet size      | 4 bytes         |
| TX rate          | ~50 Hz          |
| Link timeout     | 1 s no ACK      |

These constants **must match the receiver firmware byte-for-byte**.

---

## Debug / diagnostic build flags

At the top of `Ovladanie.ino`:

```c
#define DEBUG_BOOT          1   // print boot diagnostics to Serial @ 9600
#define MINIMAL_LCD_TEST    0   // 1 = boot into a tiny LCD-test loop and
                                //     do nothing else (useful when the
                                //     LCD goes dark — proves the I²C bus
                                //     and tries both 0x27 / 0x3F)
```

`MINIMAL_LCD_TEST` is your "panic mode" — if the controller boots dark
and you can't tell where the failure is, set this to `1`, reflash, and
the on-board LED + LCD test pattern will tell you exactly which layer
is broken.

---

## Tweakable parameters (top of `Ovladanie.ino`)

| `#define`                | Default | What it does                                      |
|--------------------------|---------|---------------------------------------------------|
| `FW_VERSION`             | string  | Shown on the SYSTEM page in INFO                  |
| `SEND_INTERVAL_MS`       | 20      | Radio TX period (50 Hz)                           |
| `JOY_SAMPLES`            | 12      | Per-read averaging — higher = smoother + slower   |
| `JOY_EDGE_SNAP`          | 8       | Snap raw values within this many counts of 0/1023 |
| `CONFIRM_HOLD_MS`        | 3000    | RIGHT-button hold to confirm a navbar tab         |
| `BACK_HOLD_MS`           | 5000    | LEFT-button hold to leave any tab                 |
| `SPLASH_DURATION_MS`     | 3000    | Boot splash duration                              |
| `LCD_UPDATE_MS`          | 250     | Main UI refresh period                            |
| `LINK_TIMEOUT_MS`        | 1000    | No-ACK threshold for "NO LINK" alert              |
| `UPTIME_SAVE_INTERVAL_MS`| 300000  | EEPROM uptime flush interval (5 min)              |

---

## File layout

```
.
├── Ovladanie.ino           # Firmware (single sketch file)
├── README.md               # This file
├── .gitignore
└── schema/
    └── ArduinoRcModule.kicad_sch   # Controller PCB schematic
```

---

## Adding a new mode

1. Add an entry to the `Mode` enum:
   ```c
   enum Mode {
     MODE_ENDEAVOUR = 0,
     MODE_NEW_TANK,
     MODE_COUNT
   };
   ```
2. Add its name to `modeNames[]`.
3. Add a default pipe address to `DEFAULT_PIPES[]` (the
   `static_assert` will fail to compile otherwise).
4. Add a dispatch branch in `loop()`'s `STATE_MODE_RUN` switch and write
   a new `runNewTankMode()` function modeled on `runEndeavourMode()`.

---

## Troubleshooting

| Symptom                                  | Likely cause / fix                                                        |
|------------------------------------------|---------------------------------------------------------------------------|
| LCD backlight on, screen blank           | Adjust contrast pot on the back of the I²C module                         |
| LCD totally dark                         | Wiring (SDA → pin 20, SCL → pin 21 on Mega — NOT A4/A5)                  |
| Boot sticks at splash forever            | Radio init / I²C wiring; enable `DEBUG_BOOT=1` and watch Serial @ 9600    |
| Tank moves opposite the stick direction  | Set `INVERT_LEFT` / `INVERT_RIGHT` on the **receiver** firmware            |
| Joystick navigation only goes one way    | X axis is inverted on this PCB — handled, but check wiring if it persists |
| "NO LINK" while tank is on               | Channel / pipe / data rate mismatch with receiver, or low battery         |
| Upload error `stk500v2_getsync()` failed | Mega+WiFi combo board: DIP switches are wrong, set 3+4 ON for Mega upload |

For the absolute worst case ("LCD blank, no idea what's wrong"), set
`MINIMAL_LCD_TEST` to `1` and reflash.

---

## License

MIT (or your choice — drop in a `LICENSE` file).
