# Zelio v5.0.1 — Zelio EV Speedometer Firmware

This is the production firmware for the **Zelio EV** speedometer cluster, targeting a **CMS79F133** microcontroller running at **16 MHz** on its internal oscillator. Unlike the saarthak / yatri / cityLife families that read speed through an ADC potentiometer, the Zelio cluster receives a **12-byte serial frame from the motor controller** on RB5 every ride tick. Speed, gear, parking state, motor / throttle / cruise / brake / reverse status and a fault checksum are all decoded from that frame. The firmware drives a multiplexed shift-register display with three VCC groups (six bit-planes), maintains a 5-digit total odometer plus a 2-digit trip in EEPROM, runs a 4-bar battery indicator with hysteresis, and exposes a 16-step gesture (R / NR / 4xB / R / NR / 2xB) that resets the trip + odometer.

Version 5.0.1 is the first cleanly-fixed cut: the dead globals are gone, ISR-shared registers carry the right `volatile` qualifier, the float EMA inside `ADC_Read_avg` and `batteryDisplay` is replaced by the mathematically identical `(a+b) >> 1`, the kilometre-rollover double-add in `distanceWriteCalculations` is removed, and the battery threshold tables move to flash.

---

## Hardware Overview

### MCU

The CMS79F133 is a CMS Semiconductor 8-bit microcontroller pin-compatible (at the firmware level) with the PIC16F-style architecture this project's vendor header `cms.h` exposes. The relevant differences from the saarthak family:

- **No analog speed input.** Speed is decoded from a Manchester-style biphase serial stream on RB5.
- **Port-B interrupt-on-change (RBIF) is the speed sensor.** Every edge on RB5 fires the ISR; main-loop code reads the captured `lastDelta` / `lastLevel` / `edgePending` fields and runs the bit/byte state machine.
- **Timer1 fires fast — every ~333 us.** The reload pair `tmrh = 0xEB`, `tmrl = 0x10` and `T1CON = 0x01` (no prescaler) is the intentional configuration; the RBIF edge timer counts these ticks, so changing the prescaler would corrupt every speed reading.

### Pin Assignments

| Pin | Direction | Function                                              |
|-----|-----------|-------------------------------------------------------|
| RA1 | Output    | Shift-register DATA                                   |
| RA2 | Output    | Shift-register CLOCK                                  |
| RA3 | Output    | Shift-register LATCH                                  |
| RA4 | Output    | Display power / boot sequencing                       |
| RA5 | Output    | VCC1 — display multiplex group 1 (active LOW)         |
| RA6 | Output    | VCC2 — display multiplex group 2 (active LOW)         |
| RB0 | Output    | VCC3 — display multiplex group 3 (active LOW)         |
| RB2 | Input     | Battery type select (LOW = 60 V, HIGH = 48/72 V auto) |
| RB3 | Input     | Speed cap override (HIGH caps speed at 25)            |
| RB4 | Input (pull-up) | Left indicator switch                           |
| RB5 | Input, IOC | Serial frame edges from motor controller             |
| RB6 | Input (pull-up) | Right indicator switch                          |
| AN9 | Analog in | Battery voltage (ADC channel 9)                       |

### Battery Type Detection

Zelio resolves battery chemistry differently from the saarthak family — it has **one** discrete pin (`RB2`) plus an at-boot ADC reading:

| RB2 | First-second EMA reading | Detected pack | Threshold row used  |
|-----|--------------------------|---------------|----------------------|
| 0   | (ignored)                | 60 V Lead     | `BATTERY_TABLE[0]`   |
| 1   | < 550                    | 48 V Lithium  | `BATTERY_TABLE[1]`   |
| 1   | >= 550                   | 72 V Lithium  | `BATTERY_TABLE[2]`   |

The detection logic re-runs every call to `batteryDisplay`, so a single misread does not lock the chassis to the wrong threshold row.

### Battery Threshold Table

Stored in flash as `static const unsigned int BATTERY_TABLE[3][4]`. Columns are L4 / L3 / L2 / L1 (ADC counts, scaled by `adc_multiplier * batteryMultiplier`).

| Row | Pack | L4   | L3   | L2   | L1   |
|-----|------|------|------|------|------|
| 0   | 60 V | 605  | 585  | 555  | 525  |
| 1   | 48 V | 485  | 465  | 445  | 425  |
| 2   | 72 V | 725  | 696  | 665  | 636  |

### EEPROM Layout

| Address                    | Bytes | Contents                                  | Notes                                |
|----------------------------|-------|-------------------------------------------|--------------------------------------|
| 1 (`eepromAddress`)        | 1     | Distance units group (00-99)              | Rightmost 2-digit decimal group      |
| 2                          | 1     | Distance hundreds group (00-99)           | Middle 2-digit decimal group         |
| 3                          | 1     | Distance ten-thousands group (00-99)      | Leftmost 2-digit decimal group       |
| 6 (`+ batteryMultiplierAddress`) | 1 | `batteryMultiplier - 300`             | Calibration offset; 0xFF = uncalibrated |

Five-digit odometer reconstructs as `byte3 * 10000 + byte2 * 100 + byte1`. If all three bytes are 0xFF the firmware treats the EEPROM as erased, zeros the bytes, and starts the count at 0.

---

## Architecture

### RBIF Edge Capture + Main-Loop Bit Decoder

There is **no Timer1 task scheduler dispatching display tasks** — that is the saarthak family. Zelio splits the work as follows.

**Timer1 ISR** (`isr` body under `TMR1IF`):
- Increments `tickCount` (this is the time-base used by the RBIF edge timer).
- Drives the battery-low blink (`batteryLowFlag` toggles every 1200 ticks while `batteryLevel == 0`).
- Drives the main-loop task scheduler by setting flags on specific `timer1Count` values:

  | `timer1Count` | Flag set                          | Approx period |
  |---------------|-----------------------------------|---------------|
  | 10            | `flag_batteryDisplay`             | ~3.3 ms       |
  | 800           | `flag_distanceWrite`              | ~267 ms       |
  | 2000          | `flag_distanceVoltageAlt`         | ~667 ms       |
  | 3500          | `flag_currentSpeedDistance`       | ~1.17 s       |
  | reset at 5000 | (cycle restarts)                  | ~1.67 s total |

- Drives the display multiplex via `bitsTimer` (cases 1..6); each case writes one bit-plane and toggles the active VCC line. See **Display Multiplex** below.

**RBIF body** (port-B interrupt-on-change, set up via `IOCB = 0b00100000`):
- On any RB5 edge, samples `(PORTB >> 5) & 1`.
- If `tickCount >= 1` and the level changed, captures the elapsed Timer1 ticks into `lastDelta`, the new level into `lastLevel`, sets `edgePending = 1`, then resets `tickCount`.
- Stores the new level in `lastRB5`.

**Main loop** drains `edgePending` immediately each iteration and runs the biphase state machine in `delta` / `lvl` terms:

1. **Sync hunt** — if `!syncDetected`, wait for a `delta > 100` ticks (a long idle); on detection, reset `bitPos`, `bitIndex`, `byte_position`, `charLength`, and skip the next edge.
2. **Bit decode** — pairs of edges form one bit. Even-indexed edges (`bitPos & 1 == 0`) latch `lastTick = delta`; odd-indexed edges decode `bit = (delta > lastTick)` (a wider second half-bit means 1, narrower means 0).
3. **Byte assembly** — bits accumulate MSB-first into `tempBytes`; every 8 bits it is committed to `frameBuffer[byte_position++]` (bounded so it never writes past index 11).
4. **Frame finish** — at `byte_position == 12`, the XOR check is run on the live buffer; if it passes, the buffer is copied to `frameCopy[]` with `GIE` disabled (so the ISR cannot touch a half-written byte the next iteration), and `flag_processFaultData` is raised. `syncDetected` is cleared either way.
5. **Watchdog** — if `bitIndex >= 96` without finishing, the parser bails and re-syncs.

Then the main loop services its task flags (`flag_processFaultData`, `flag_currentSpeedDistance`, then the three "low-priority" flags that are gated by `!syncDetected` so they do not steal CPU during an in-flight frame).

### Display Multiplex

Three VCC groups, each with two bit-planes (a "blank" plane with `writeBytes(0)+writeBytes(0)` and a "data" plane). Cycling all six bit-planes once is one full frame.

| `bitsTimer` | Action                                                                                         |
|-------------|------------------------------------------------------------------------------------------------|
| 1           | `writeBytes(0); writeBytes(0); LATCH; bitsCalculation4(); RA5=1; RA6=1; RB0=1`                 |
| 2           | `bitsCalculation1(); RA5=0; RA6=1; RB0=1; LATCH`  -- VCC1 lit                                  |
| 3           | `writeBytes(0); writeBytes(0); LATCH; bitsCalculation5(); RA5=1; RA6=1; RB0=1`                 |
| 4           | `bitsCalculation2(); RA5=1; RA6=0; RB0=1; LATCH`  -- VCC2 lit                                  |
| 5           | `writeBytes(0); writeBytes(0); LATCH; bitsCalculation6(); RA5=1; RA6=1; RB0=1`                 |
| 6           | `bitsCalculation3(); RA5=1; RA6=1; RB0=0; LATCH`  -- VCC3 lit                                  |

`bitsTimer` is reset to 0 in case 6, so cases run 1 -> 6 -> 1 -> 6 -> ... The blank-plane / latch ordering eliminates ghosting between adjacent VCC groups.

---

## Serial Frame -> Field Mapping

The 12-byte frame is decoded by `processFaultData()` after `flag_processFaultData` is raised. All accesses are on the snapshot `frameCopy[]`.

### Frame Layout (12 bytes, indices 0..11)

| Index | Field        | Role in decode                                                     |
|-------|--------------|---------------------------------------------------------------------|
| 0     | "X" seed     | First byte of XOR check. Validated against `frameCopy[11]`.         |
| 1     | data         | XOR-only.                                                           |
| 2     | flags        | Bit 1 (`& 0b10`) -> `isParking`. Other bits unused.                 |
| 3     | D3           | Used as delta base for status nibble and gear.                      |
| 4     | D4           | `D4 - D3`: low 2 bits = gear; high nibble == 0xF = controller fault; bit 4 = cruise. |
| 5     | D5           | `st = D5 - D3`: bit 7 = motor, bit 5 = throttle, bit 2 = reverse, bit 1 = brake. |
| 6     | sentinel     | Must be 0; non-zero = corrupted frame (early-out).                  |
| 7     | speed b7     | Speed delta low base.                                               |
| 8     | speed b8     | Speed delta high.                                                   |
| 9     | speed b9     | Speed delta low ref.                                                |
| 10    | data         | XOR-only.                                                           |
| 11    | XOR          | XOR of bytes 1..10 plus seed (= byte 0).                            |

### XOR Check

```c
xor_result ^= frameBuffer[1] ^ ... ^ frameBuffer[10];
// match against frameCopy[11]
```

The check is computed twice: once on the live `frameBuffer` before copying, and once on `frameCopy` inside `processFaultData` as a defence against a corrupted snapshot. A frame whose checksum is `0x00` or `0xFF` is also rejected (a stuck line would otherwise pass an all-zeros XOR).

### Speed Decode

```c
diff  = (b8 - b7) mod 256;
diff2 = b7 - b9;
speed = (diff2 << 8) + diff;
speed = speed / 14;
if (speed != 0) speed += 1;          // bias so 1 km/hr is reachable
if (speed > 50)               speed = 50;
if (gear == 1 && speed > 25)  speed = 25;
if (gear == 2 && speed > 35)  speed = 35;
if (gear == 3 && speed > 50)  speed = 50;
if (RB3 == 1 && speed > 25)   speed = 25;       // chassis-side cap override
currentSpeed = (unsigned char)speed;
```

`speed1stDigit` and `speed2ndDigit` are `currentSpeedDisplay % 10` and `(currentSpeedDisplay / 10) % 10` respectively. There is no separate "display smoothing" pass — the value goes straight from frame to digits.

### Status / Fault Decode

After computing `st = frameCopy[5] - frameCopy[3]`:

| Field      | Condition                                                  |
|------------|------------------------------------------------------------|
| `motor`    | `(st & 0x80) && !(st & 0x20)` (default), or `(st & 0x80) && (st & 0x20) && !(st & 0x40)` when `throttle` is true |
| `throttle` | `(st & 0x80) && (st & 0x20) && !(st & 0x10)`               |
| `reverse`  | `st & 0x04`                                                |
| `brake`    | `st & 0x02`                                                |
| `controller` | `((D4 - D3) & 0xF0) == 0xF0`                             |
| `cruise`   | `(D4 - D3) & 0b10000` (cleared when `controller` is true)  |
| `isParking`| `frameCopy[2] & 0b10`                                      |
| `gear`     | `(D4 - D3) & 0x03` (0 / 1 / 2 / 3)                         |

A 16-step **reset gesture** (`updateResetSequence`) is also driven from these fields — see "Trip + Odometer Reset Gesture" below.

---

## Gear, Parking, Reset Gesture

### Gear Display

`bitsCalculation6()` lights the corresponding gear bit in the bit-plane:

| `gear` | Bits set in plane 6                  |
|--------|--------------------------------------|
| 0      | (none)                               |
| 1      | G1 bit                               |
| 2      | G2 bit                               |
| 3      | G3 bit                               |

The gear bits sit between the "ready" / logo cluster and the left-indicator bit.

### Parking Mode

When `isParking == 1`:

- `bitsCalculation2()` and `bitsCalculation3()` replace the speed units 7-segment pattern with `0b1100111` (the "P" glyph).
- `bitsCalculation4()` and `bitsCalculation5()` blank the speed tens digit.
- `bitsCalculation1()` lights the `isParking` bit (the dedicated parking LED).
- `bitsCalculation6()` flips both "ready" cluster bits OFF (the cluster is illuminated only when the bike is *not* parked).

### Trip + Odometer Reset Gesture

Holding the bike in a specific R / NR / B / NR sequence resets `eeprom_distance`, `distance_kilometers`, and `trip_distance`. The state machine in `updateResetSequence` advances on each call to `processFaultData`:

| Step | Required edge                | Step | Required edge                |
|------|------------------------------|------|------------------------------|
| 0    | `reverse` (R)                | 8    | `brake` (B)                  |
| 1    | not `reverse` (NR)           | 9    | not `brake` (NB)             |
| 2    | `brake` (B)                  | 10   | `reverse` (R)                |
| 3    | not `brake` (NB)             | 11   | not `reverse` (NR)           |
| 4    | `brake` (B)                  | 12   | `brake` (B)                  |
| 5    | not `brake` (NB)             | 13   | not `brake` (NB)             |
| 6    | `brake` (B)                  | 14   | `brake` (B)                  |
| 7    | not `brake` (NB)             | 15   | not `brake` (NB) -> `resetDistance = 1` |

Any "out-of-turn" reverse, brake, or any "other" event (a speed change, gear change, motor / throttle / cruise edge) restarts the sequence at step 0. Once the sequence completes the main loop calls `resetDistanceEEPROM()` (zeros all three EEPROM bytes plus the in-RAM totals).

### Boot / Voltage Display Cycle

`distanceVoltageAlternatorFunction()` walks `isSecond` through three states, each held for one `flag_distanceVoltageAlt` tick (~667 ms):

| `isSecond` | What is shown                                                      | `numberLength` |
|------------|--------------------------------------------------------------------|----------------|
| 0          | Battery pack capacity (48 / 60 / 72) on digits 2-3                 | 2              |
| 1          | Total odometer (5 digits) from EEPROM                              | 1              |
| >=2        | Trip (digits 1-2) + battery voltage (digits 4-5)                   | 0              |

The pack capacity at boot is set by `initialize()` based on RB2 and the first averaged ADC reading (`emaBattery`).

---

## Battery Algorithm (upTimer / downTimer hysteresis)

Battery voltage on AN9 is read with `ADC_Read_avg(9)` and scaled with the float-domain product `adc_multiplier * batteryMultiplier * raw` to produce `currentBatteryInstant`. `emaBattery` is the same value passed through an `alpha = 0.5` EMA -- after this pass that EMA is the integer-shift form `(currentBatteryInstant + emaBattery) >> 1`.

Level transitions require sustained readings:

- **Increase**: `emaBattery >= threshold + HYSTERESIS_BUFFER (1)` for `batterySamplingUp (1)` consecutive call.
- **Decrease**: `emaBattery < threshold` for `batterySamplingDown (20)` consecutive calls.
- **Reversal counters**: `upResetCounter` (>= 20) zeros the up-timer if 20 consecutive readings fall below the increase target; `downResetCounter` (>= `batterySamplingUp`) zeros the down-timer if the trend reverses upward.
- **Warm-up**: with `WARM_UP_PERIOD = 0`, the very first reading directly sets `emaBattery` and selects an initial `batteryLevel` from the threshold row.

When `batteryLevel == 0` the ISR maintains a 1200-tick blink counter (`batteryLowCount`) and toggles `batteryLowFlag`; `bitsCalculation6` consumes both to render the flashing low-battery indicator.

---

## Distance Algorithm

Distance accumulates on every `flag_currentSpeedDistance` tick (~1.17 s):

```c
distance_meters += (unsigned long)distanceMultiplier * (unsigned long)currentSpeed;
```

`distanceMultiplier = 46` so a steady 50 km/hr yields 2300 internal units per call. When `distance_meters > 100000` (i.e. 1 km of internal-unit accumulator), `distanceWriteCalculations` adds one km to `eeprom_distance`, re-modulos `distance_meters`, and writes the three packed-decimal EEPROM bytes via `eeprom_distance_write`. The trip counter is `(trip_distance + km) % 100`, so it wraps at 99 km.

EEPROM write helper `eeprom_distance_write` only touches a byte if its packed-decimal group changed (re-tries up to 10 times per byte). All three bytes must succeed before the function returns success.

---

## Function Reference

| Function | Purpose | Called By |
|----------|---------|-----------|
| `main` | Calls `initialize`, then drains `edgePending` and runs the bit-decoder + flag dispatcher in a loop | startup |
| `initialize` | OSC / GPIO / IOCB setup, `batteryMultiplierCalculation`, `timer1_Initialize`, EEPROM read, initial `emaBattery`, sets `batteryLevelLimit` and boot digits | `main` |
| `timer1_Initialize` | Configures Timer1 reload + `T1CON = 0x01` + enables PEIE / GIE / TMR1ON | `initialize` |
| `isr` | Handles `TMR1IF` (display multiplex + flag scheduler + battery blink) and `RBIF` (RB5 edge capture) | hardware |
| `latchBytes` | Pulses RA3 to latch shift-register data | display + boot |
| `writeBytes` | Clocks 16 bits MSB-first into the shift-register chain | all `bitsCalculationN` |
| `bitsCalculation1` | VCC1 plane 1: km/hr label, RB6 right indicator, reverse, km / V, distance units, parking LED | ISR case 2 |
| `bitsCalculation2` | VCC2 plane 1: speed units (P-glyph if parking), distance 2nd, cruise fault | ISR case 4 |
| `bitsCalculation3` | VCC3 plane 1: speed units (P-glyph if parking), distance 3rd, brake fault | ISR case 6 |
| `bitsCalculation4` | VCC1 plane 2: speed tens (blank if parking), distance 4th, controller fault | ISR case 1 |
| `bitsCalculation5` | VCC2 plane 2: speed tens, logo, distance 5th, throttle fault | ISR case 3 |
| `bitsCalculation6` | VCC3 plane 2: ready / logo cluster, gear bits, RB4 left indicator, low-battery blink, 4 battery bars, motor fault | ISR case 5 |
| `calculate_xor` | XORs `frameBuffer[1..10]` with the seed; returns the expected checksum | `processFaultData`, frame finish in main |
| `processFaultData` | Validates frame, decodes speed / gear / motor / throttle / reverse / brake / cruise / controller / parking, calls `updateResetSequence` | main loop |
| `updateResetSequence` | 16-step R / NR / B-pattern FSM that sets `resetDistance` on completion | `processFaultData` |
| `ADC_Read` | Single 12-bit ADC conversion; returns 0 on timeout | `ADC_Read_avg`, `batteryMultiplierCalculation` |
| `ADC_Read_avg` | 3-sample integer EMA (`alpha = 0.5` via `(a+b)>>1`) | `batteryDisplay`, `batteryMultiplierCalculation`, `initialize` |
| `Memory_Read` | EEPROM read | EEPROM helpers, `batteryMultiplierCalculation` |
| `Memory_Write` | EEPROM write with `EECON1 |= 0x10`, unlock sequence, GIE-disable, WRERR check | EEPROM helpers, `batteryMultiplierCalculation`, `resetDistanceEEPROM` |
| `eeprom_distance_read` | Reads 3 packed-decimal bytes; if all 0xFF, zeros and returns 0 | `initialize`, main loop |
| `eeprom_distance_write` | Writes 3 packed-decimal bytes (only those that changed); retries up to 10 times | `distanceWriteCalculations` |
| `batteryDisplay` | Reads ADC, runs EMA, runs the upTimer / downTimer hysteresis FSM | main loop |
| `distanceVoltageAlternatorFunction` | Cycles the lower-display content (battery type / odometer / trip+voltage) | main loop |
| `distanceWriteCalculations` | km rollover -> trip update + EEPROM write | main loop |
| `batteryMultiplierCalculation` | Loads `batteryMultiplier` from EEPROM; if uninitialized, computes from a live ADC reading and writes back | `initialize` |
| `resetDistanceEEPROM` | Zeros odometer + trip + the three EEPROM bytes | main loop (when `resetDistance` is set) |

---

## Bugs Fixed

### Critical

| # | Bug | Fix |
|---|-----|-----|
| FIX-volatile | `speed1stDigit`, `speed2ndDigit`, `distance1stDigit..5thDigit` are read from inside the Timer1 ISR via `bitsCalculationN`, but were declared without `volatile`; the compiler was allowed to cache them in a register and miss writes from the main-loop tasks | Declared all seven digit registers `volatile`. |
| FIX-volatile-RB | `lastRB5` is written and read entirely inside the RBIF body but was a plain `unsigned char`; pushing it into a register would lose state on every interrupt re-entry | Declared `volatile`. |
| FIX-distance-double-add | `distanceWriteCalculations` re-added `distanceMultiplier * currentSpeed` to `distance_meters` *after* the modulo. On a km-rollover tick, this tick's contribution was therefore counted twice -- once by the main-loop accumulator, once by the rollover handler | Removed the trailing re-add line; the rollover path is now a single `%=`. |

### Major

| # | Bug | Fix |
|---|-----|-----|
| FIX-float-EMA | `ADC_Read_avg` used `(EMA_ALPHA * raw + (1 - EMA_ALPHA) * acc)`, with `EMA_ALPHA = 0.5`; this pulled the software float library in despite being algebraically `(raw + acc) / 2` | Replaced with `(ADC_Read(channel) + adc_value) >> 1`. Same numerical result, no float library. |
| FIX-float-EMA-battery | `batteryDisplay` had the same float EMA on `emaBattery` | Replaced with `(currentBatteryInstant + emaBattery) >> 1`. |
| FIX-bat-table-flash | `BATTERY_THRESHOLDS` was an `int[4]` rebuilt on the stack from if/else every call to `batteryDisplay` (~ every 3.3 ms) | Moved the three concrete threshold rows to a `static const unsigned int BATTERY_TABLE[3][4]` in flash; `BATTERY_THRESHOLDS` is now a pointer set once per call. |
| FIX-llong-write | `eeprom_distance_write` took two `long long int` parameters and a `volatile int distanceTravelled[3]` work array; the `long long` is wasteful on an 8-bit MCU and the `volatile` on a stack array prevented obvious optimizations | Parameters changed to `unsigned long`; the work array dropped its needless `volatile`. |
| FIX-distance-cast | `distance_meters += distanceMultiplier * currentSpeed` used `int` arithmetic with the result implicitly widened on assignment | Cast both operands to `unsigned long` before the multiply. The product never overflows in normal operation but the cast guards against compilers that promote differently. |

### Dead Code Removed

| Symbol / construct | Why removed |
|--------------------|-------------|
| `nowRB5` (file scope) | Shadowed by the function-local of the same name inside the RBIF body; the global was never read. |
| `deltaCount` | Declared `volatile` but never read or written anywhere. |
| `tempCurrentSpeed`, `timerCountSpeed` | Declared but never referenced. |
| `bitsTimer2` | Declared `volatile` but never referenced. |
| `readData` | Was set in the frame-finish branch, but the `if (readData)` gate around the ISR scheduler was already commented out, so it was a write-only flag. The ISR now runs the scheduler unconditionally (which is what the comment-out indicated was intended). |
| `shiftVal` (local in `writeBytes`) | Never read. |
| `#define batterySamplingDelay` | Never used. |
| Dropped `volatile` on `temp` (local in `bitsCalculation6`) | A local of an ISR-only function, not visible outside; `volatile` was preventing the compiler from keeping it in a register. |

---

## Optimisations

| Area | Change | Benefit |
|------|--------|---------|
| ADC EMA | Float `0.5*x + 0.5*y` -> `(x + y) >> 1` | Eliminates the software float library along the hot path. |
| Battery EMA | Same change in `batteryDisplay` | Same. |
| Battery thresholds | `int[4]` rebuilt on stack -> `static const` table indexed by RB2 / reading | Removes the 8-byte stack frame and 4 element-construct ops every 3.3 ms. |
| Volatile correctness | All ISR-shared digit / level / state registers carry `volatile` | Prevents the compiler from eliding ISR-visible writes. |
| Distance rollover | Re-add after modulo removed | No more potential double-count of one tick's contribution at every km boundary. |
| Distance accumulator | Operands cast to `unsigned long` before multiply | Compiler-independent guarantee against `int` promotion mishaps. |
| EEPROM write parameters | `long long int` -> `unsigned long` | Saves a few hundred bytes of code that the long-long support library would have pulled in. |
| Dead-code purge | Six dead globals + one dead local + one unused define | Smaller `.bss`, smaller stack frames, less noise for future readers. |

---

## Customer Configuration

| Define / value | Default | Description |
|----------------|---------|-------------|
| `tmrh` / `tmrl` | `0xEB` / `0x10` | Timer1 reload pair — produces the ~333 us tick the RBIF decoder counts. |
| `T1CON` | `0x01` | Timer1 on, internal Fosc, prescaler 1:1. **Do not change.** |
| `distanceMultiplier` | 46 | Internal-unit -> meter-equivalent factor for distance accumulation. |
| `batterySamplingDown` | 20 | Consecutive calls below threshold required to drop one bar. |
| `batterySamplingUp` | 1 | Consecutive calls above threshold required to raise one bar. |
| `HYSTERESIS_BUFFER` | 1 | ADC-count buffer added to the increase threshold. |
| `WARM_UP_PERIOD` | 0 | Initial ADC samples discarded (off by default; the first reading seeds the EMA). |
| `eepromAddress` | 1 | Base address of the 3-byte distance group. |
| `batteryMultiplierAddress` | 5 | Offset (added to `eepromAddress`) of the battery multiplier byte. |
| `BATTERY_TABLE` | flash | 3 x 4 ADC-count thresholds (60 V / 48 V / 72 V x L4 / L3 / L2 / L1). |
| `adc_multiplier` | 0.0005855 | Float ADC count -> volts conversion. Used in two non-hot paths only. |
| `EMA_ALPHA` | 0.5 | Documentation only after the integer EMA conversion; not multiplied at runtime. |

---

## Limitations / Future Work

- **`adc_multiplier * batteryMultiplier` is still float.** The product is computed every `flag_batteryDisplay` tick (~3.3 ms) inside `batteryDisplay`, and once at boot inside `batteryMultiplierCalculation`. Converting to integer arithmetic (e.g. `raw * batteryMultiplier / 1708`) would change calibration values by ~0.06 % — this fix was deliberately *not* applied because the goal of v5.0.1 is to fix bugs without altering observable behaviour. A v5.1 calibration pass should fold these constants into a single integer scale and re-tune the threshold table to match.
- **`T1CON` prescaler "fix" does not apply here.** Other speedometers in the family had the prescaler set 8x too fast and needed `T1CON = 0b00110001`. Zelio's `T1CON = 0x01` is the *correct* configuration; the RBIF edge-time math depends on the 333 us tick. Do not import that fix.
- **`voltageStepFunction` does not exist on Zelio.** Speed is decoded from the serial frame, not derived from an ADC voltage; the family-wide `voltageStepFunction` rewrite has nothing to rewrite.
- **`Memory_Write` from inside an ISR does not happen here.** Every call site is a main-loop task (`distanceWriteCalculations`, `resetDistanceEEPROM`, `batteryMultiplierCalculation` at boot, `eeprom_distance_read`'s erase-detect), so the saarthak family's "defer EEPROM writes via `pendingDistanceWrite`" fix has nothing to defer.
- **`EECON1 |= 0x10` space-bug** was *not* present in the source — it is correctly written.
- **`ADC_Read` already returns 0 on timeout** — the early-return-without-value bug from the saarthak family is not present.
- **Boot pack-detection** uses one ADC reading; a noisy supply at boot could land on the wrong threshold row. `batteryDisplay` re-evaluates every call though, so a single boot misdetect is self-healing within ~3.3 ms.
- **`upTimer` / `downTimer`** are signed `int`. With `batterySamplingDown = 20` and the call rate of ~3.3 ms there is no realistic path to overflow, but a defensive clamp would make the FSM robust against future tuning.
- **`updateResetSequence` race**: the FSM advances inside `processFaultData` (main loop). If `processFaultData` runs slower than the user toggles reverse / brake (sub-millisecond input edges are not realistic for a thumb-pressed switch, but worth flagging), a step could be missed. The "other" reset on out-of-turn input keeps this safe.

---

## Build

| Parameter | Value |
|-----------|-------|
| Compiler | CMS / PICC-compatible C compiler for the CMS79F1xx series |
| Header | `cms.h` (vendor MCU header) |
| Clock | 16 MHz internal oscillator (`OSCCON = 0x71`) |
| Timer1 | Reload `0xEB10`, prescaler 1:1, period ~333 us |
| ADC reference | Internal 2.5 V (`ADCON1` set per channel inside `ADC_Read`) |
| ADC resolution | 12-bit, left-justified (`ADRESH<<4 \| ADRESL>>4`) |
| Float usage | `adc_multiplier * batteryMultiplier * raw` only (battery scaling); the EMA path is integer after v5.0.1 |
| Dependencies | None beyond `cms.h` |

To build, open the project in the vendor IDE, ensure `zelio_v5.0.1.c` is the sole source file, select the CMS79F133 device, and compile. No external libraries are required.
