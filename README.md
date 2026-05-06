# Zelio v6.0.4 — EV Speedometer Firmware

This is the production firmware for the **Zelio EV** speedometer, targeting a **CMS79F133** (8-bit PIC-class) microcontroller running at **16 MHz** on its internal oscillator. Unlike the `cityLife` family — which derives speed from a hall/throttle ADC channel — Zelio receives speed, gear, fault state, parking, and direction information from the vehicle controller as a **12-byte serial frame** clocked into RB5. The frame is decoded by an interrupt-on-change handler (RBIF) that captures inter-edge timing, and the resulting fields drive a multiplexed 7-segment + LED display through three VCC phases.

Version 6.0.4 builds on the v5.0.1 architecture (same MCU, same RBIF frame decoder, same display chain) and adds:

1. A **fault lookup chain** that decodes a wide set of single, double, triple, and quad fault combinations into a structured `faultValue` bitmask, falling back to the v5 bit-pattern heuristics only when no entry matches.
2. A **`batteryLevelLimit`** configurable cap (48 / 60 / 72 V) selected at boot from RB2 plus a one-shot ADC read, used both to choose the battery thresholds and to print a "configured pack voltage" splash on first boot.
3. A **`maxCurrentSpeed`** configurable cap (50 or 25 km/h) selected at boot from RB3, applied independently of the per-gear caps already enforced inside `processFaultData`.
4. A **main-loop display preparation** stage. In v5 the bit-plane builders (`bitsCalculation1..6`) ran inside the Timer1 ISR; in v6 they run in the main loop and a small flag-handshake (`flag_displayReady`, `flag_latchNow`, `displayPending`) lets the ISR latch and rotate VCC phases without re-entering the bit builders.

This README also documents the firmware fixes applied on top of the upstream source: defensive clamping of the configurable caps, a `frameComplete` producer/consumer handshake so the fault decoder never sees a half-built frame, dead-state cleanup in the bit-stream decoder timeout / overflow paths, and the removal of dead variables that were never read.

---

## Hardware Overview

### Pin Assignments

| Pin  | Direction | Function                                                                          |
|------|-----------|-----------------------------------------------------------------------------------|
| RA1  | Output    | Shift-register DATA (bit-banged into the LED driver)                              |
| RA2  | Output    | Shift-register CLOCK                                                              |
| RA3  | Output    | Shift-register LATCH                                                              |
| RA4  | Output    | Display power / boot sequencing                                                   |
| RA5  | Output    | VCC1 — display multiplexer phase 1                                                |
| RA6  | Output    | VCC2 — display multiplexer phase 2                                                |
| RB0  | Output    | VCC3 — display multiplexer phase 3                                                |
| RB2  | Input (pull-up) | Battery type select (0 -> force 60 V pack)                                  |
| RB3  | Input (pull-up) | Speed cap select (0 -> force 25 km/h cap)                                   |
| RB4  | Input (pull-down) | Left indicator switch (passed straight through to display)                |
| RB5  | Input     | Vehicle-controller serial frame (12 bytes, edge-timed)                            |
| RB6  | Input (pull-down) | Right indicator switch (passed straight through to display)               |
| AN9  | Analog in | Battery voltage (ADC channel 9)                                                   |

The interrupt-on-change mask (`IOCB = 0b00100000`) enables RBIF only on RB5; the other input pins are sampled by polling.

### Configurable Caps (boot-strapped)

| Pin  | When low (0) | When high (1) | Variable          |
|------|--------------|---------------|-------------------|
| RB2  | force 60 V   | sniff via ADC | `batteryLevelLimit` |
| RB3  | cap 25 km/h  | cap 50 km/h   | `maxCurrentSpeed`   |

If RB2 is high the firmware reads `emaBattery` once at boot and decides between 48 V (`emaBattery < 550`) and 72 V (`emaBattery >= 550`). RB2 low overrides this to 60 V regardless.

After the boot decision, both caps are clamped to safe ranges (`maxCurrentSpeed in [1, 60]`, `batteryLevelLimit in {48, 60, 72}`) so a transient pin glitch or a stuck-at fault during initialisation cannot push the firmware past its hardware envelope.

### EEPROM Layout

| Address                                         | Bytes | Contents                          |
|-------------------------------------------------|-------|-----------------------------------|
| 1 (`eepromAddress`)                             | 1     | Distance units group (00 to 99)   |
| 2                                               | 1     | Distance tens group (00 to 99)    |
| 3                                               | 1     | Distance thousands group (00 to 99) |
| 6 (`eepromAddress + batteryMultiplierAddress`)  | 1     | `batteryMultiplier - 300`         |

Distance is stored as three packed 2-digit bytes: `totalDistance = byte3 * 10000 + byte2 * 100 + byte1`. A blank EEPROM (all 0xFF) is detected at boot and zeroed.

---

## Architecture

The firmware has three concurrent producers/consumers running on a cooperative-with-ISR model.

### 1. RBIF edge-timing (interrupt)

Every change on RB5 triggers RBIF. The handler:

1. Reads the current RB5 level.
2. If at least one Timer1 tick has elapsed since the previous edge AND the level actually flipped, it captures `lastDelta = tickCount`, `lastLevel = nowRB5`, sets `edgePending = 1`, and resets `tickCount = 0`.
3. Records `lastRB5` for the next entry.

This produces a stream of (delta, level) pairs at the resolution of the Timer1 tick (~333 us) which the main loop consumes.

### 2. Timer1 ISR — task scheduler + display latch

Timer1 fires every ~333 us. It performs four jobs:

1. **Tick housekeeping** — `TMR1L/H` reload, `tickCount++`, watchdog clear.
2. **Battery-low blink** — when `batteryLevel == 0`, increments `batteryLowCount`; every 1200 ticks toggles `batteryLowFlag` so the low-battery indicator blinks at the display rate.
3. **Task dispatch** — increments `timer1Count` (wraps at 5000) and sets one of four `flag_*` semaphores at fixed counts:

    | timer1Count | Flag set                  | Approx. period |
    |-------------|---------------------------|----------------|
    | 10          | `flag_batteryDisplay`     | first hit      |
    | 800         | `flag_distanceWrite`      | ~265 ms        |
    | 2000        | `flag_distanceVoltageAlt` | ~665 ms        |
    | 3500        | `flag_currentSpeedDistance` | ~1.16 s      |

4. **Display latch** — every 10 ticks (`bitsTimer >= 10`), if the main loop has signalled `flag_displayReady`, the ISR clears it, sets `flag_latchNow`, calls `latchBytes()`, drives the next VCC phase, advances `displayPhase` (0 to 1 to 2 to 0), and clears `displayPending` so the main loop is free to prep the next frame.

### 3. Main loop — frame decoder, bit-plane prep, deferred work

The main loop runs continuously and:

1. Drains pending edges from the RBIF handler. The first long edge (`delta > 10`) is treated as the sync pulse; subsequent edges are decoded as Manchester-style bit pairs (one timing reference followed by one data edge per bit). Bits are packed into `tempBytes` in MSB-first order; every 8 bits write one byte into `frameBuffer[byte_position]`. After 12 bytes, the XOR checksum (`calculate_xor(frameBuffer[0]) == frameBuffer[11]`) is verified, and on success `frameBuffer` is snapshotted into `frameCopy` under `GIE=0`/`GIE=1` and `frameComplete = 1` is raised.
2. Prepares the next display frame whenever `!displayPending && !flag_displayReady && !flag_latchNow`. Three pairs of bit-plane builders are called depending on `displayPhase`:
   - `displayPhase == 0` -> `bitsCalculation4()` + `bitsCalculation1()`
   - `displayPhase == 1` -> `bitsCalculation5()` + `bitsCalculation2()`
   - `displayPhase == 2` -> `bitsCalculation6()` + `bitsCalculation3()`

   Each builder shifts 16 bits into the LED driver via `writeBytes()`. Once both planes for the phase are queued, `flag_displayReady = 1` and `displayPending = 1` hand control over to the ISR to latch and switch VCC.
3. Consumes the `flag_*` task flags. `flag_processFaultData` is gated on `frameComplete`: it only runs when the producer has handed off a stable frame, and it clears `frameComplete` once consumed.
4. Drains `resetDistance` (the Reverse / Brake combo lock that lets the rider zero the trip odometer at standstill).

This split — bit-plane build in main, latch in ISR — keeps each ISR entry short (the bit builders are the expensive part) which reduces jitter on the RBIF edge timing.

---

## 12-Byte Serial Frame Layout

The frame is captured into `frameBuffer[0..11]` and snapshotted to `frameCopy[0..11]` after XOR validation. The byte-by-byte mapping observed in `processFaultData` is:

| Index | Field                          | Notes                                                         |
|-------|--------------------------------|---------------------------------------------------------------|
| 0     | XOR seed                       | Folded into `calculate_xor` together with frame[1..10]        |
| 1..2  | Status / mode                  | Bit 1 of `frameCopy[2]` is parking                            |
| 3     | Reference byte for diffs       | Used as the subtrahend in `d53n` and `d43n`                   |
| 4     | Direction / fault diff         | Forms `d43n = frameCopy[4] - frameCopy[3]`                    |
| 5     | Brake / reverse / fault diff   | Forms `d53n = frameCopy[5] - frameCopy[3]`                    |
| 6     | Reserved (must be 0)           | Frame is rejected if non-zero                                 |
| 7..9  | Speed encoding                 | `diff = b8 - b7`, `diff2 = b7 - b9`, `speed = (diff2<<8) + diff`, divided by 14, capped per gear |
| 10    | Reserved                       | Folded into XOR                                               |
| 11    | XOR checksum                   | Must equal `calculate_xor(frame[0])`; must not be 0x00 / 0xFF |

### Frame-Field -> Display Mapping

| Source                             | Display element                              |
|------------------------------------|----------------------------------------------|
| `frameCopy[7..9]` -> `currentSpeed`| Speed digits (capped at `maxCurrentSpeed`, then per gear) |
| `frameCopy[2] & 0b10`              | Parking indicator + parking digit pattern    |
| `(frameCopy[4] - frameCopy[3]) & 0x03` | Gear segment (1, 2, 3)                   |
| `d53n` / `d43n` lookup chain       | Reverse, brake, motor, throttle, controller, cruise indicators |
| `eeprom_distance`, `trip_distance` | Distance digits (5-digit + 2-digit)          |
| `emaBattery`                       | Bottom-row battery bars and low-battery LED  |
| `batteryLevelLimit`                | Splash digits at boot                        |

---

## Fault Lookup Chain

`processFaultData` decodes the controller's fault state from two derived 8-bit values:

```
d53n = frameCopy[5] - frameCopy[3]
d43n = frameCopy[4] - frameCopy[3]
```

These are matched against a chain of named combinations. Each match writes a `faultValue` bitmask using the flag set:

| Flag       | Bit | Meaning     |
|------------|-----|-------------|
| `R_FLAG`   | 0   | Reverse     |
| `B_FLAG`   | 1   | Brake       |
| `M_FLAG`   | 2   | Motor       |
| `T_FLAG`   | 3   | Throttle    |
| `E_FLAG`   | 4   | Controller (E for "electronics") |
| `C_FLAG`   | 5   | Cruise      |

### Representative entries

| Combination | `d53n` | `d43n` | `faultValue`                              |
|-------------|--------|--------|-------------------------------------------|
| B (brake)   | 0      | 33     | `B_FLAG`                                  |
| C (cruise)  | 252    | 61     | `C_FLAG`                                  |
| E (controller) | 248 | 249    | `E_FLAG`                                  |
| M (motor)   | 192    | 193    | `M_FLAG`                                  |
| R (reverse) | 4      | 1      | `R_FLAG`                                  |
| T (throttle)| 224    | 225    | `T_FLAG`                                  |
| B+E         | 248    | 25     | `B_FLAG \| E_FLAG`                        |
| B+M         | 192    | 225    | `B_FLAG \| M_FLAG`                        |
| R+B+E       | 252    | 25     | `R_FLAG \| B_FLAG \| E_FLAG`              |
| B+M+T       | 160    | 193    | `B_FLAG \| M_FLAG \| T_FLAG`              |
| R+B+E+T     | 216    | 249    | `B_FLAG \| E_FLAG \| T_FLAG` (R suppressed) |
| B+M+E+T     | 152    | 185    | `B_FLAG \| M_FLAG \| E_FLAG \| T_FLAG`    |

The full list contains 6 singles, 8 doubles, 5 triples, and 2 quads (21 entries). When no entry matches, the decoder sets `oldData = 1` and falls back to v5's bit-pattern heuristics on `frameCopy[5] - frameCopy[3]` to recover Motor / Throttle / Reverse / Cruise / Brake / Controller. After the chain, the final per-flag booleans (`reverse`, `brake`, `motor`, `throttle`, `controller`, `cruise`) are extracted from `faultValue` only when `oldData == 0`.

---

## Gear, Parking, and Speed Caps

### Gear

Gear is decoded as the low two bits of `(frameCopy[4] - frameCopy[3])`. The displayed gear segment is selected by `bitsCalculation6` (bits 4, 5, 6 of the second VCC3 frame).

### Parking

Parking is signalled by bit 1 of `frameCopy[2]`. When set, `isParking = 1` causes the speed digits to render the special pattern `0b1100111` (a "P") and clears the "ready" indicators in `bitsCalculation6`.

### Speed caps

```
if (gear == 1 && speed > 25) speed = 25;
if (gear == 2 && speed > 35) speed = 35;
if (gear == 3 && speed > 50) speed = 50;
```

Then the computed `currentSpeedDisplay` is additionally clamped at `maxCurrentSpeed` (50 by default, 25 if RB3 is held low). The hard ceiling `MAX_SPEED_HARD_CAP = 60` clamps the configurable cap itself in `initialize()` so a stuck pin cannot disable the limit.

---

## Battery Display

Battery voltage is read on AN9 via a small EMA (`ADC_Read_avg` -> `currentBatteryInstant -> emaBattery`). The threshold table is selected by `batteryLevelLimit`:

| `batteryLevelLimit` | Thresholds (L4 / L3 / L2 / L1) | Notes                              |
|---------------------|--------------------------------|------------------------------------|
| 60                  | 605 / 585 / 555 / 525          | Forced when RB2 is low at boot     |
| 48                  | 485 / 465 / 445 / 425          | Selected when boot ADC < 550       |
| 72                  | 725 / 696 / 665 / 636          | Selected when boot ADC >= 550      |

Hysteresis: a level increase requires `batterySamplingUp` consecutive ticks above `threshold + HYSTERESIS_BUFFER`; a level decrease requires `batterySamplingDown` ticks below the next-lower threshold. Both progress timers are reset by 20 consecutive opposite-direction ticks (`upResetCounter` / `downResetCounter`).

Warm-up: the first `WARM_UP_PERIOD` battery samples are discarded; on sample `WARM_UP_PERIOD + 1` the initial level is chosen directly from `emaBattery`.

---

## Reset-Distance Combo Lock

The trip odometer is reset by a 16-step Reverse / Brake sequence enforced by `updateResetSequence` and consumed in main as `if (resetDistance) resetDistanceEEPROM()`. The sequence is:

```
R, NR, B, NB, B, NB, B, NB, B, NB, R, NR, B, NB, B, NB
```

Any out-of-turn R/B input or any speed change, gear change, motor/throttle/cruise activity resets the counter to 0. Only at step 16 (the final NB) does `resetDistance` go high and the EEPROM bytes are zeroed in the main loop.

---

## Function Reference

| Function                            | Purpose                                                                    | Called By                |
|-------------------------------------|----------------------------------------------------------------------------|--------------------------|
| `main`                              | Hardware init, edge drain, frame decode, display prep, flag dispatch       | Startup                  |
| `initialize`                        | Configure I/O, calibrate `batteryMultiplier`, set `batteryLevelLimit`/`maxCurrentSpeed`, clamp them | `main`         |
| `timer1_Initialize`                 | Configure Timer1 for ~333 us ISR                                           | `initialize`             |
| `isr` (Timer1 + RBIF)               | Edge timing on RB5, task-flag scheduling, display latch + VCC phase rotate | Hardware                 |
| `latchBytes`                        | Pulse RA3 to latch display data                                            | ISR, init                |
| `writeBytes`                        | Bit-bang 16 bits into the LED driver                                       | `bitsCalculation*`       |
| `bitsCalculation1` ... `bitsCalculation6` | Build the six bit-planes (two per VCC phase)                         | main loop (per `displayPhase`) |
| `calculate_xor`                     | Fold frame[1..10] into XOR seed                                            | `processFaultData`, main |
| `updateResetSequence`               | Step the 16-state R/B combo lock                                           | `processFaultData`       |
| `processFaultData`                  | Decode speed, gear, parking, fault chain; produce display flags            | main loop                |
| `ADC_Read`                          | Single 12-bit ADC conversion with timeout                                  | `ADC_Read_avg`           |
| `ADC_Read_avg`                      | EMA-smoothed ADC read                                                      | `batteryDisplay`, init   |
| `Memory_Read`                       | Read one EEPROM byte                                                       | EEPROM helpers, init     |
| `Memory_Write`                      | Write one EEPROM byte (unlock sequence; defers GIE)                        | EEPROM helpers, main     |
| `eeprom_distance_read`              | Reconstruct 5-digit odometer                                               | `initialize`, main       |
| `eeprom_distance_write`             | Persist 5-digit odometer if changed                                        | `distanceWriteCalculations` |
| `batteryMultiplierCalculation`      | Calibrate ADC scale; clamp result to [350, 400] (default 380)              | `initialize`             |
| `batteryDisplay`                    | EMA + hysteresis battery level                                             | main (`flag_batteryDisplay`) |
| `distanceVoltageAlternatorFunction` | Rotate among voltage cap / odometer / trip displays                        | main (`flag_distanceVoltageAlt`) |
| `distanceWriteCalculations`         | km rollover and EEPROM write                                               | main (`flag_distanceWrite`) |
| `resetDistanceEEPROM`               | Zero the 3 distance bytes after a successful combo lock                    | main (when `resetDistance`) |

---

## Bugs Fixed

These are the changes applied in the `fix(zelio-v6.0.4): apply firmware fixes` commit on this branch — only fixes that genuinely apply to the v6 architecture were made, no padding.

### Concurrency

| # | Issue | Fix |
|---|-------|-----|
| C-1 | `processFaultData` was triggered solely by `flag_processFaultData`. If the flag was set after a successful XOR but before `frameCopy` was fully written (compiler reordering, partial loop), or if it remained set from a previous frame whose copy was overwritten, the decoder could observe a half-built or stale frame | Added a `volatile unsigned char frameComplete` handshake. The producer sets it inside the same `GIE=0` ... `GIE=1` block as the `frameBuffer -> frameCopy` copy. The consumer (main) decodes only when `frameComplete` is set, and clears it after processing |

### Bit-stream decoder hardening

| # | Issue | Fix |
|---|-------|-----|
| D-1 | The 12-byte buffer was guarded by `if (byte_position < 12)`, but the `else` branch only cleared `syncDetected`. `byte_position` and `tempBytes` were left at their over-the-cliff values, so the very next bit could resume tail-stomping | The overflow branch now resets `byte_position` and `tempBytes` along with `syncDetected` |
| D-2 | After a successful 12-byte frame, `byte_position` was not reset; it was reset only on the next sync detect. A spurious bit between frames could write into `frameBuffer[12]` (out of bounds) before the next sync arrived | `byte_position = 0` is now unconditional after the 12th byte, regardless of XOR pass/fail |
| D-3 | The `bitIndex >= 96` timeout reset only `syncDetected`, `charLength`, and `bitIndex`. `byte_position` and `tempBytes` carried garbage into the next frame | Timeout now clears all five decode-state vars |

### Configurable-cap safety

| # | Issue | Fix |
|---|-------|-----|
| K-1 | `maxCurrentSpeed` is set in `initialize` based on RB3 alone, with no clamp. A stuck-low input plus a corrupted boot path could leave it at zero (display always 0), or in principle at any 8-bit value if it ever became writable from the frame | Added a clamp `if (maxCurrentSpeed == 0 \|\| maxCurrentSpeed > MAX_SPEED_HARD_CAP) maxCurrentSpeed = MAX_SPEED_HARD_CAP;` |
| K-2 | `batteryLevelLimit` had no clamp; if its boot-time selector path was perturbed it could land at a value that the threshold table did not understand, producing nonsense levels | Added a clamp restricting it to {48, 60, 72} (else default to 72) |

### Dead code removed

| Symbol             | Reason removed                                                                       |
|--------------------|--------------------------------------------------------------------------------------|
| `nowRB5` (global)  | Shadowed by a local `unsigned char nowRB5` inside the ISR; the global was never read |
| `deltaCount`       | Declared `volatile`, never assigned, never read                                      |
| `tempCurrentSpeed` | Declared, never read or written                                                      |
| `timerCountSpeed`  | Declared, never read or written                                                      |
| `startByte`        | `#define startByte 0x25` was never referenced (the decoder is sync-driven, not byte-matched) |
| `volatile` on `bitPos`, `bitIndex` | Both are touched only by main-loop frame-decoder code; volatile pessimised codegen for no concurrency benefit |

---

## Skipped fixes (do not apply on this codebase)

Several fixes that were applied to PIC16F-with-ADC firmware (`cityLifeNew`, `allfine`, `yatri`) do not transfer to Zelio v6 and were intentionally skipped.

| Skipped fix                              | Why it does not apply                                                                       |
|------------------------------------------|---------------------------------------------------------------------------------------------|
| `T1CON` prescaler 1:8                    | v6 deliberately uses Timer1 as a fast 333 us tick to drive the RBIF edge resolution and the display latch cadence; the wider prescaler used in `cityLife` would break the 10-tick `bitsTimer` and the per-edge timing |
| `ADC_Read` missing `return 0` on timeout | v6's `ADC_Read` already returns `0` on timeout (line is `if ((--timeout) == 0) return 0;`)  |
| `voltageStepFunction` removal            | v6 has no `voltageStepFunction` — speed comes from the 12-byte serial frame, not from an ADC throttle channel |
| Float EMA on ADC -> fixed point          | `batteryDisplay` reads ADC at most once per ~265 ms from main loop, never from the ISR. The float ops aren't on the critical path and the integer rewrite would change the calibrated thresholds |
| `batteryMultiplier` clamp                | Already clamped to `[350, 400]` with default 380 in v6's `batteryMultiplierCalculation`     |
| `EECON1 \| = 0x10` space bug             | v6's source already reads `EECON1 \|= 0x10` (no space)                                      |
| `Memory_Write` from ISR                  | v6 only writes EEPROM from `distanceWriteCalculations` and `resetDistanceEEPROM`, both invoked from the main loop via deferred flags. No ISR-path EEPROM writes exist to hoist |
| Fault lookup table to flash              | v6 implements the lookup as an `if` / `else if` chain over computed deltas, not as a `static const` array. Moving to flash would require a different (and slower) decode shape |
| Distance type widening to `unsigned long long` | v6 already uses `unsigned long int` for distance accumulation; the rollover formula does not require 64-bit arithmetic on the path that survives |

---

## Limitations / Future Work

- **v5/v6 architectural divergence**. v5.0.1 and v6.0.4 share the same MCU and the same 12-byte serial-frame format, but the display path differs: v5 builds the bit planes inside the Timer1 ISR, v6 builds them in main and uses an ISR/main handshake to latch. The `bugs fixed` lists for the two branches are therefore not interchangeable — a fix applied to v5's ISR-resident bit builder may be moot in v6 (and vice versa).
- **Edge-timing resolution**. The bit-stream decoder uses `tickCount` measured in ~333 us units. A burst of edges arriving faster than the Timer1 tick will be merged into a single `lastDelta`. The decoder relies on the controller's frame timing being well-separated relative to this resolution.
- **No CRC, only XOR**. Frame validation is an 11-byte XOR with a single seed byte. Two-bit errors that cancel are undetectable. A controller-side CRC-8 would be a strict improvement, but is outside the scope of a speedometer-side change.
- **`readData` flag**. The variable is set to 1 on every successful frame and is never cleared. It is currently informational only; if a future revision hides the task scheduler behind it (the gating block in the ISR is commented), the flag will need a clear path.
- **Battery cap "60 V" / "48 V" labelling**. The splash digits use `batteryLevelLimit` directly. If a future pack chemistry is introduced, the splash will need a real lookup rather than printing the limit verbatim.
- **`distanceMultiplier`**. Hardcoded at 46 (commented previous value 27). This is the per-tick distance accumulator constant; if the wheel circumference changes, this must be recomputed.

---

## Build

| Parameter             | Value                                                                                  |
|-----------------------|----------------------------------------------------------------------------------------|
| Target MCU            | CMS79F133                                                                              |
| Compiler              | CMS / PICC-compatible C compiler                                                       |
| Header                | `cms.h`                                                                                |
| Clock                 | 16 MHz internal oscillator (`OSCCON = 0x71`)                                           |
| Timer1                | Reload `(tmrh=0xEB, tmrl=0x10)`, prescaler 1:1, period ~333 us                         |
| Display refresh       | 3 VCC phases x 10 ticks per latch ~= 100 Hz per phase, 33 Hz full frame                |
| Frame decoder         | RBIF on RB5, sync detect at `delta > 10`, 8 bits per byte, 12 bytes per frame, XOR     |
| ADC                   | 12-bit, left-justified; `data = (ADRESH << 4) \| (ADRESL >> 4)`                        |
| Float usage           | Only in `batteryDisplay` (EMA) and one boot-time multiplier divide; not on ISR path    |
| Sole source file      | `zelio_v6.0.4.c`                                                                       |

To build, open the project in the vendor IDE, select the CMS79F133 device, and compile `zelio_v6.0.4.c`. No external libraries are required beyond `cms.h`.
