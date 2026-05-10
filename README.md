# Prometheus Controller V3

Handheld RC transmitter firmware for the **MARTYX** tracked-vehicle
ecosystem. Currently controls the **ENDEAVOUR** tank receiver, but the
mode/vehicle architecture is forward-compatible with additional vehicles
(drones, boats, etc.) without erasing existing pairings.

Runs on an Arduino Mega 2560 with an nRF24L01 radio, two analog joysticks,
four toggle "stick" switches with indicator LEDs, and a 20×4 I²C LCD.

---

## Quick reference (cheat sheet)

| Gesture                                     | Effect                                |
|---------------------------------------------|---------------------------------------|
| LEFT joystick **X axis** (left/right)       | Switch navbar tab / scroll INFO pages |
| LEFT joystick **Y axis** (up/down)          | Pick mode in MODES tab                |
| **RIGHT** joystick button held **3 s**      | Confirm tab / sub-action              |
| **LEFT**  joystick button held **5 s**      | Back to navbar from any sub-screen    |
| LX (in DEBUG)                               | Switch DEBUG pages (HW ↔ Telemetry)   |
| RIGHT held 3 s on **PAIRING** info page     | Forget current vehicle's pairing      |
| Sticks **S1 / S2**                          | Front / rear lights on/off            |
| Sticks **S3 / S4**                          | Blink modifier for front / rear       |

---

## Features

- **3-tab navbar UI** on a 20×4 LCD (`MODES`, `DEBUG`, `INFO`) with
  brackets around the selected tab and edge-triggered joystick navigation
- **Per-mode vehicle architecture** — each mode (currently only
  `ENDEAVOUR`) has its own pipe address and pairing UUID in EEPROM, so
  adding a second vehicle later doesn't disturb the first
- **Auto-pairing with mismatch warning** — first vehicle a mode talks to
  becomes that mode's "paired" vehicle; later mismatches show as `!` in
  the corner of the screen instead of the heartbeat
- **Live HW debug screen** — raw joystick X/Y, stick switches, button
  states, RF status, ACK counter, plus a second page with telemetry
  pulled back from the connected vehicle
- **Auto-detection of LCD I²C address** (`0x27` / `0x3F`)
- **Auto-calibration of joystick Y centers** during the splash
- **Joystick noise reduction** — 12-sample averaging + edge snap to
  `0` / `1023` so debug values don't jitter at the rails
- **Heartbeat indicator** — rotating `/-\|` glyph proves the controller
  itself is alive (visible even when the vehicle is offline)
- **Smart light handling** — S1/S2 turn lights on solid, S3/S4 modify
  whichever light is on into a 1 Hz blink (per-side)
- **Backlight kept on unconditionally** (no idle timeout)
- **Persistent state in EEPROM** — last mode, boot count, total uptime,
  joystick centers, per-mode pipe addresses, per-mode paired UUIDs
- **Boot animation** with a fill bar, ~50 Hz radio TX rate, link-loss
  detection (`*NO LINK*` overlay), single-sketch firmware

---

## Hardware

| Component             | Notes                                              |
|-----------------------|----------------------------------------------------|
| Arduino Mega 2560     | Mega 2560 + WiFi (ESP8266) combo board also works  |
| nRF24L01 radio        | PA/LNA variant recommended for range               |
| 20×4 I²C LCD          | PCF8574 backpack, address `0x27` or `0x3F`         |
| 2 × analog joystick   | 5-pin (X, Y, button, VCC, GND)                     |
| 4 × stick switch      | 2-pin SPST, indicator LED on a separate pin        |
| Battery               | Whatever powers the Mega cleanly (USB / Li-ion)    |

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
  SCK -> D52      (Mega SPI SCK)
  MOSI-> D51      (Mega SPI MOSI)
  MISO-> D50      (Mega SPI MISO)
  VCC -> 3.3 V    (NOT 5 V)
  GND -> GND
```

> **Important:** the X and Y joystick axes on this PCB are physically
> swapped relative to the standard pinout. The firmware accounts for it
> (`JOY_LEFT_X_PIN` / `JOY_LEFT_Y_PIN`). The X axis also reads inverted
> (low ADC = pushed right physically), which is corrected in
> `runNavbarTick`.

---

## Required libraries

Install via Arduino IDE Library Manager (or PlatformIO):

| Library             | Version tested | Purpose                              |
|---------------------|----------------|--------------------------------------|
| `RF24`              | 1.6.0          | nRF24L01 driver, ACK payloads        |
| `LiquidCrystal_I2C` | 1.1.2          | 20×4 I²C LCD driver                  |
| `Wire`              | bundled        | I²C bus (used directly for scanning) |
| `SPI`               | bundled        | nRF24L01 SPI                         |
| `EEPROM`            | bundled        | Persistent state                     |

Compile target: `Arduino Mega or Mega 2560` (`arduino:avr:mega`),
processor `ATmega2560`.

---

## Build & flash

```bash
arduino-cli compile --fqbn arduino:avr:mega Ovladanie.ino
arduino-cli upload  --fqbn arduino:avr:mega -p COM5 Ovladanie.ino
```

Or open `Ovladanie.ino` in the Arduino IDE, select **Mega 2560**, choose
the right serial port, and upload.

### Mega 2560 + WiFi combo boards (DIP switches)

| DIP | 1   | 2   | 3   | 4   | 5   | 6   | 7   | 8   | Mode                        |
|-----|-----|-----|-----|-----|-----|-----|-----|-----|-----------------------------|
| ✅  | OFF | OFF | ON  | ON  | OFF | OFF | OFF | OFF | Upload sketch to Mega2560   |
| 🔌  | OFF | OFF | OFF | OFF | ON  | ON  | OFF | OFF | Mega ↔ ESP runtime serial   |

(Exact mapping varies by clone — check the silkscreen.)

---

## Boot sequence

```
Splash (3 s, last 1 s = silent joystick calibration)

  ====================
         MARTYX
       INDUSTRIES
  [############    ]    ← progress bar fills over the splash duration

           ↓

NAVBAR (top-level menu)

  [MODES] DBUG  INFO     ← LX axis selects, RIGHT held 3 s confirms
  > ENDEAVOUR
                          ← progress bar appears under RIGHT button hold
  LX=TAB Y=PICK R3s=OK
```

---

## Navbar — top-level menu

Three tabs. Use the **LEFT joystick X axis** to scroll between them
(physical direction matches: push right = next tab, push left = previous
tab; the firmware flips ADC polarity internally so you don't have to
think about it). Hold the **RIGHT joystick button for 3 seconds** to
enter the highlighted tab.

```
[MODES] DBUG  INFO    ← currently on MODES
MODES [DBUG] INFO     ← currently on DEBUG
MODES  DBUG [INFO]    ← currently on INFO
```

### MODES tab

Pick which vehicle to drive. With only `ENDEAVOUR` defined right now,
this tab effectively just confirms ENDEAVOUR. Y axis up/down cycles
between modes when more are added.

After confirming MODES → ENDEAVOUR you'll see a brief `MODE LOCKED`
banner and then the live driving screen:

```
S1:1 S2:- S3:- S4:- /    ← row 0 ends with rotating heartbeat (or ! on UUID mismatch)
RIGHT  127    STOP
LEFT   127    STOP
F:0 R:0 RF:OK L=BACK     ← or "F:* R:* BLINK L=BCK" when blinking is engaged
```

If the link to the vehicle drops for more than 1 s, this screen is
overwritten by:

```
********************
    *NO LINK*       /     ← heartbeat keeps rotating: controller alive
ENDEAVOUR offline
********************
```

That tells you the controller itself is fine — the **vehicle** is the
side that went away (powered off, out of range, dead battery, etc.).

### DEBUG tab

Live HW diagnostics. Sends only neutral packets (`127, 127, 0, 0`) so
the vehicle stays still while you debug. Two pages, switched with the
**LX axis** (same as navbar):

**Page 1 — HW values:**

```
S1:1 S2:0 S3:1 S4:0
LX:512  LY:518  B:0       ← left joystick: X, Y, push-button
RX:510  RY:520  B:1       ← right joystick: X, Y, push-button
RF:OK  A:1234   LX/L5     ← RF status, ACK counter, hint
```

| Field   | Meaning                                                 |
|---------|---------------------------------------------------------|
| `S1-4`  | Stick switches: `1` = closed, `-` = open                |
| `LX/LY` | Left joystick raw ADC (0–1023, after 12-sample average) |
| `RX/RY` | Right joystick raw ADC                                  |
| `B`     | Joystick push-button (0 / 1)                            |
| `RF`    | `OK` = recent ACK, `NO` = no link, `OFF` = radio dead   |
| `A:`    | Successful ACK count since entering DEBUG (resets)      |

**Page 2 — Vehicle telemetry** (pulled back from the vehicle via the
auto-ACK payload):

```
== ENDEAVOUR STATS =
Up:    3h 45m
Boot:5  Fails:12
LX=PAGE  L5s=BACK
```

| Field    | Meaning                                                      |
|----------|--------------------------------------------------------------|
| `Up:`    | Vehicle's uptime since power-on (vehicle-side EEPROM)        |
| `Boot:`  | Total boot count of the vehicle                              |
| `Fails:` | Number of times the link has dropped (vehicle-side counter)  |

If the vehicle hasn't responded yet, page 2 shows `(no telemetry yet)`.

### INFO tab

Three read-only pages, switched with the **LX axis**:

**Page 1 — SYSTEM**

```
==== SYSTEM ========
FW: PRMTS2026FW1A1
Boot:42 Up:3h05m
LX=PAGE  L5s=BACK
```

Firmware version, controller boot counter, controller total uptime.

**Page 2 — CONTROLS**

```
==== CONTROLS ======
LX = TAB / PAGE
R btn 3s = CONFIRM
L btn 5s = BACK
```

Built-in cheat sheet so you don't have to leave the controller to
remember the gestures.

**Page 3 — PAIRING**

```
== ENDEAVOUR PAIR ==
Pair: 0x1A2B3C4D       ← UUID this controller is paired with for the
                          currently highlighted mode
Live: 0x1A2B3C4D       ← UUID of whichever vehicle is currently on-air
R 3s=FORGET L5=BACK
```

Hold **RIGHT** for 3 s on this page to wipe the paired UUID for the
currently selected mode. The next telemetry packet from any matching
vehicle will auto-pair again. See the **Pairing** section below.

---

## Light handling (in ENDEAVOUR mode)

Each light side has two switches. The first arms it; the second turns
its blink modifier on:

| S1 | S2 | S3 | S4 | Front lights | Rear lights | LCD row 3                  |
|----|----|----|----|--------------|-------------|----------------------------|
| 0  | 0  | x  | x  | OFF          | OFF         | `F:0 R:0 RF:OK L=BACK`     |
| 1  | 0  | 0  | x  | ON solid     | OFF         | `F:1 R:0 RF:OK L=BACK`     |
| 1  | 0  | 1  | x  | **BLINK**    | OFF         | `F:* R:0 BLINK L=BCK`      |
| 0  | 1  | x  | 0  | OFF          | ON solid    | `F:0 R:1 RF:OK L=BACK`     |
| 0  | 1  | x  | 1  | OFF          | **BLINK**   | `F:0 R:* BLINK L=BCK`      |
| 1  | 1  | 0  | 0  | ON solid     | ON solid    | `F:1 R:1 RF:OK L=BACK`     |
| 1  | 1  | 1  | 0  | **BLINK**    | ON solid    | `F:* R:1 BLINK L=BCK`      |
| 1  | 1  | 0  | 1  | ON solid     | **BLINK**   | `F:1 R:* BLINK L=BCK`      |
| 1  | 1  | 1  | 1  | **BLINK**    | **BLINK**   | `F:* R:* BLINK L=BCK`      |

LCD legend: `0` = off, `1` = solid on, `*` = blinking. Blink rate is 1 Hz
synchronized between both sides.

S3 alone (without S1) does nothing — there is no front light to blink.
Same for S4 alone.

The blinking is performed on the controller side by toggling the light
bytes in the outgoing packet at 1 Hz. The vehicle just executes whatever
the packet says, so adding new blink patterns later only requires
firmware updates on the **controller**, not on the receiver.

---

## Pairing

Each vehicle generates a unique 32-bit UUID at its first boot (random
seed from a floating analog pin) and stores it in its EEPROM. That UUID
is sent back to the controller in every ACK telemetry packet.

The controller stores a **per-mode** paired UUID in its EEPROM. The
state of pairing for each mode is one of:

| State                                | UI hint              | What happens                              |
|--------------------------------------|----------------------|-------------------------------------------|
| Mode unpaired (`pairedUuid[m] == 0`) | normal heartbeat     | First incoming UUID auto-pairs            |
| Mode paired, vehicle UUID matches    | normal heartbeat `/` | Everything is normal                      |
| Mode paired, vehicle UUID **differs**| `!` instead of `/`   | Warning: you're talking to another vehicle|

You'll see the **`!`** in the top-right corner of the LCD whenever the
vehicle currently on-air doesn't match the UUID you originally paired
this mode with. The link still works (this is a soft warning, not
enforcement) but it's a useful cue that something has changed — for
example you reflashed the vehicle (which regenerates its UUID) or you
have multiple vehicles in range.

### Resetting (forgetting) a pairing

Each mode has its own paired UUID; the reset only affects the currently
selected one.

1. From wherever you are, hold **LEFT** button **5 s** to return to navbar.
2. Scroll to **INFO**, hold **RIGHT** **3 s** to enter.
3. Scroll to page 3 (**PAIRING**) using the **LX axis** (push left or
   right twice).
4. Hold **RIGHT** for **3 s**. A progress bar fills row 3, then a
   `UNPAIRED — ready for new vehicle` banner appears for 1 s.
5. The next telemetry from a matching vehicle will auto-pair into the
   freshly empty slot.

---

## Persistent state (EEPROM)

```
addr   size       purpose
-----  ---------- --------------------------------------------------------
   0     1        Last confirmed mode index
   1     2        Boot counter  (uint16_t LE)
   3     4        Total uptime in seconds  (uint32_t LE)
   7     2        LEFT  joystick Y center  (uint16_t LE, 0..1023)
   9     2        RIGHT joystick Y center
  11    5         (reserved -- legacy single paired UUID, no longer read)
  16    8 × N     Per-mode pipe addresses  (16..79, supports 8 modes)
  80    4 × N     Per-mode paired UUID     (80..111, supports 8 modes)
```

Boot count is bumped at every power-on. Uptime is flushed every 5
minutes to limit EEPROM wear. Joystick centers are auto-calibrated on
every boot during the splash and only persisted if the average lands in
a sane range (400–600).

---

## Radio link

| Parameter        | Value           |
|------------------|-----------------|
| Channel          | 108             |
| Power level      | `RF24_PA_HIGH`  |
| Data rate        | 250 kbps        |
| Default pipe     | `0xE9E8F0F0E1`  |
| Outbound packet  | `Signal` (4 bytes) |
| ACK payload      | `VehicleTelemetry` (12 bytes) |
| TX rate          | ~50 Hz          |
| Link timeout     | 1 s no ACK      |

These constants and structs **must match the receiver firmware
byte-for-byte**.

```c
// Outbound (controller -> vehicle)
struct Signal {
  byte rightTracks;   // 0..255, 127 = center
  byte leftTracks;    // 0..255, 127 = center
  byte frontLights;   // 0/1
  byte rearLights;    // 0/1
};

// ACK payload (vehicle -> controller)
struct VehicleTelemetry {
  uint32_t uptimeSec;
  uint16_t bootCount;
  uint16_t failsafeCount;
  uint32_t vehicleUuid;
};
```

---

## Tweakable parameters (top of `Ovladanie.ino`)

| `#define`                | Default | What it does                                      |
|--------------------------|---------|---------------------------------------------------|
| `FW_VERSION`             | string  | Shown on the SYSTEM page in INFO                  |
| `SEND_INTERVAL_MS`       | 20      | Radio TX period (50 Hz)                           |
| `JOY_SAMPLES`            | 12      | Per-read averaging — higher = smoother, slower    |
| `JOY_EDGE_SNAP`          | 8       | Snap raw values within this many counts of 0/1023 |
| `CONFIRM_HOLD_MS`        | 3000    | RIGHT-button hold to confirm a navbar tab         |
| `BACK_HOLD_MS`           | 5000    | LEFT-button hold to leave any tab                 |
| `SPLASH_DURATION_MS`     | 3000    | Boot splash duration                              |
| `LCD_UPDATE_MS`          | 250     | Main UI refresh period                            |
| `LINK_TIMEOUT_MS`        | 1000    | No-ACK threshold for the "NO LINK" alert          |
| `UPTIME_SAVE_INTERVAL_MS`| 300000  | EEPROM uptime flush interval (5 min)              |

---

## Adding a new mode / vehicle

The mode array is the seam for adding more vehicles. To add e.g. a
DRONE:

1. Extend the `Mode` enum:
   ```c
   enum Mode {
     MODE_ENDEAVOUR = 0,
     MODE_DRONE,
     MODE_COUNT
   };
   ```
2. Append its display name to `modeNames[]`.
3. Append its default pipe address to `DEFAULT_PIPES[]`.
4. Add a dispatch branch in `loop()`'s `STATE_MODE_RUN` switch and
   write a `runDroneMode()` modeled on `runEndeavourMode()`.

The `static_assert` near the Mode enum guards against forgetting the
matching `DEFAULT_PIPES[]` entry. Per-mode pairing UUIDs and pipe
addresses live in EEPROM at `EEPROM_ADDR_PIPE_BASE + mode * 8` and
`EEPROM_ADDR_PAIRED_BASE + mode * 4` respectively, so existing modes'
pairings are never touched when you add a new one.

---

## Debug / diagnostic flags

At the top of `Ovladanie.ino`:

```c
#define DEBUG_BOOT          1   // print boot diagnostics to Serial @ 9600
#define MINIMAL_LCD_TEST    0   // 1 = boot into a tiny LCD-test loop
                                //     and do nothing else (proves I²C
                                //     and tries both 0x27 / 0x3F)
```

`MINIMAL_LCD_TEST` is your "panic mode" — if the controller boots dark
and you can't tell where the failure is, set it to `1`, reflash, and
the on-board LED + LCD test pattern will tell you exactly which layer
is broken.

---

## File layout

```
.
├── Ovladanie.ino   # Firmware (single sketch)
├── README.md       # This file
└── .gitignore
```

---

## Troubleshooting

| Symptom                                  | Likely cause / fix                                                                            |
|------------------------------------------|-----------------------------------------------------------------------------------------------|
| LCD backlight on, screen blank           | Adjust contrast pot on the back of the I²C module                                             |
| LCD totally dark                         | Wiring (SDA → pin 20, SCL → pin 21 on Mega — NOT A4/A5)                                      |
| Boot sticks at splash forever            | Radio init / I²C wiring; enable `DEBUG_BOOT=1` and watch Serial @ 9600                        |
| Vehicle moves opposite the stick         | Set `INVERT_LEFT` / `INVERT_RIGHT` on the **receiver** firmware                                |
| Joystick navigation only goes one way    | X axis is inverted on this PCB — handled by firmware; check wiring if it persists             |
| `!` in the corner instead of heartbeat   | Vehicle UUID mismatch — different vehicle than the one this mode was paired with              |
| `*NO LINK*` while vehicle is on          | Channel / pipe / data rate mismatch with receiver, or low battery                             |
| Upload error `stk500v2_getsync()` failed | Mega+WiFi combo board: DIP switches are wrong, set 3+4 ON for Mega upload                     |
| ENDEAVOUR offline alert despite link OK  | Failsafe counter rising fast — cycle DEBUG → ENDEAVOUR STATS to see                           |

For the absolute worst case ("LCD blank, no idea what's wrong"), set
`MINIMAL_LCD_TEST` to `1` and reflash.
