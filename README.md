# Yatri v1.0.0 — Yatri EV Speedometer Firmware

This is the production firmware for the **Yatri EV** speedometer, targeting a **PIC16F (CMS79F series)** microcontroller running at **16 MHz** on an internal oscillator. The firmware drives a multiplexed 7-segment + LED display over a serial shift-register chain, reads vehicle speed via ADC, accumulates trip distance, manages a 4-bar battery level indicator with hysteresis, and persists odometer data to EEPROM. Version 1.0.0 supports four battery configurations (48 V Lithium, 48 V Lead Acid, 60 V Lithium, and 60 V Lead Acid) selected at boot via two GPIO pins, caps the maximum displayed speed at 40 km/hr, drives the turn indicators via direct hardware passthrough (no software blink), shows the trip distance only while moving, and incorporates 16 targeted firmware fixes that eliminate float arithmetic, ISR-unsafe EEPROM writes, dead code, and integer-type hazards.

---

## Hardware Overview

### Pin Assignments

| Pin  | Direction | Function                                              |
|------|-----------|-------------------------------------------------------|
| RA1  | Output    | Shift-register DATA                                   |
| RA2  | Output    | Shift-register CLOCK                                  |
| RA3  | Output    | Shift-register LATCH                                  |
| RA4  | Output    | Display power / boot sequencing                       |
| RA5  | Output    | VCC1 — display multiplexer segment 1                  |
| RA6  | Output    | VCC2 — display multiplexer segment 2                  |
| RB0  | Output    | VCC3 — display multiplexer segment 3                  |
| RB2  | Input (pull-up) | Battery voltage select (0 = 60 V, 1 = 48 V) + headlight indicator bit |
| RB3  | Input     | Reverse signal (12 V = ON, 0 V = OFF)                 |
| RB4  | Input (pull-up) | Left turn indicator switch (passthrough to display) |
| RB5  | Input     | Right turn indicator switch (passthrough to display)  |
| RB6  | Input (pull-up) | Battery chemistry select (0 = Lithium, 1 = Lead Acid) |
| AN9  | Analog in | Battery voltage (ADC channel 9)                       |
| AN15 | Analog in | Speed/throttle voltage (ADC channel 15)               |

### Battery Type Detection (RB2 x RB6 matrix)

Battery type is read **once at boot** and stored in `batteryTypeIndex`. Subsequent battery work indexes into the constant `BATTERY_TABLE`, so wire noise during the ride cannot move the device between battery profiles.

| RB2 | RB6 | batteryTypeIndex | Battery Type   | ADC Thresholds (L4/L3/L2/L1) |
|-----|-----|-----------------|----------------|-------------------------------|
| 1   | 0   | 0               | 48 V Lithium   | 510 / 503 / 493 / 478         |
| 1   | 1   | 1               | 48 V Lead Acid | 461 / 441 / 421 / 411         |
| 0   | 0   | 2               | 60 V Lithium   | 630 / 623 / 613 / 598         |
| 0   | 1   | 3               | 60 V Lead Acid | 583 / 563 / 543 / 533         |

Index formula: `batteryTypeIndex = (rb2 ? 0 : 2) + (rb6 ? 1 : 0)`.

Thresholds represent the EMA-smoothed `emaBattery` ADC count at which each bar lights up (L4 = full, L1 = nearly empty). All thresholds incorporate a -2 ADC-count offset that was previously applied at runtime; in v1.0.0 the offset is baked into the constants for free.

---

## Architecture

### Timer1 ISR (~32 ms) — Task Scheduler

The firmware is entirely event-driven from a single Timer1 ISR that fires every ~32 ms. The ISR rotates display bit-planes and dispatches tasks on a `timer1Count` schedule:

| timer1Count value | Task                              | Approx. period |
|-------------------|-----------------------------------|----------------|
| 5                 | `currentSpeedDistanceCalculations` | 160 ms        |
| 15                | `speedDisplay`                    | 480 ms         |
| 20                | `batteryDisplay`                  | 640 ms         |
| 30                | `distanceVoltageAlternatorFunction` | 960 ms       |
| 40 (reset to 0)   | `distanceWriteCalculations`       | 1280 ms        |

Display bit-planes rotate via `bitsTimer` (1 -> 2 -> 3 -> 0) every ISR tick, giving a ~96 ms full-frame refresh at three multiplexed VCC segments. Each tick drives two bit-planes (one upper, one lower) and pulses the latch.

Indicator handling is unique to Yatri: `bitsCalculation1` mirrors RB5 directly into the right-indicator bit, and `bitsCalculation6` mirrors RB4 directly into the left-indicator bit. The blink frequency is therefore controlled by the external indicator-relay hardware, not by firmware. The internal `timer1IndicatorCountLeft / Right` and `leftIndicatorFlag / rightIndicatorFlag` counters still tick (toggling on a 100-tick window for diagnostic purposes) but are deliberately not used to gate the output bit.

### EEPROM Layout

| Address                       | Bytes | Contents                         | Notes                              |
|-------------------------------|-------|----------------------------------|------------------------------------|
| 1 (`eepromAddress`)           | 1     | Distance units group (00-99)     | Rightmost 2-digit group            |
| 2                             | 1     | Distance tens group (00-99)      | Middle 2-digit group               |
| 3                             | 1     | Distance thousands group (00-99) | Leftmost 2-digit group             |
| 5 (`eepromAddress + memoryAddressInitial`) | 1 | Standstill state byte  | Written = 2 at standstill          |
| 6 (`eepromAddress + batteryMultiplierAddress`) | 1 | batteryMultiplier - 300 | Calibration offset              |

Distance is encoded as three 2-digit packed bytes. `totalDistance = byte3 x 10000 + byte2 x 100 + byte1`, computed with explicit `unsigned long` casts to avoid 16-bit overflow on the largest term.

If the three distance bytes all read 0xFF (erased EEPROM) at boot, `eeprom_distance_read` clears them to 0 and returns 0; otherwise it returns the reconstructed kilometre count.

### Speed Algorithm

1. ADC channel 15 is read via `ADC_Read_avg` (fixed-point integer EMA, alpha ~0.1).
2. Raw ADC value is scaled to internal voltage units: `currentSpeedVoltage = raw x 21361 / 100000` (replaces the float chain `adc_multiplier_speed * speedMultiplier * raw`).
3. A 7-count hysteresis suppresses sub-step jitter: if the new reading differs from `initialSpeedVoltage` by less than 7 counts, the previous value is kept.
4. Mapping to km/hr is a single continuous integer expression:
   - if `currentSpeedVoltage >= 240`: speed = 40 (saturate at `maxSpeed`).
   - if `currentSpeedVoltage > 30`: `currentSpeed = (currentSpeedVoltage - 30) x 40 / 210`.
   - otherwise: speed = 0.

This replaces the original `voltageStepFunction` (which introduced 5-count quantisation steps) and the float `adc_multiplier_speed * maxSpeedMultiplier` chain entirely with integer arithmetic.

### Distance Algorithm

Distance accumulates in `distance_meters` (internal units where 100000 = 1 km):

```
distance_meters += (currentSpeed + initialSpeed) x 21545 / 10000
```

The factor 21545 derives from `distanceMultiplier (0.173) x 13.9 (km/hr to m/s factor /2 for trapezoidal integration) x 1000 x 100`. When `distance_meters` exceeds 100000, the whole-km count is added to `distance_kilometers` and `distance_meters` is reduced via modulo. The post-modulo re-add of the old code (which double-counted meters accumulated during the rollover tick) is removed.

The **trip distance is shown only while the vehicle is moving** (`currentSpeed > 0`). At a standstill, the display alternates between distance and battery voltage using a timer/counter pair that resets each time the vehicle moves again.

The actual EEPROM write is deferred to the main loop via `pendingDistanceWrite`. The main loop snapshots `distance_kilometers` and `eeprom_distance` under `GIE = 0; ... GIE = 1;` (atomic 32-bit read), calls `eeprom_distance_write`, then commits `eeprom_distance = distance_kilometers` under the same guard.

### Battery Algorithm (single-step display gate)

Battery voltage is read via ADC channel 9, smoothed with a fixed-point EMA (alpha ~0.1) into `emaBattery`. `currentBatteryThreshold` snapshots the EMA every `batterySamplingDelayStill` (10) battery ticks, then `batteryMapping` looks up the level (0..4) from `BATTERY_TABLE[batteryTypeIndex]`.

`updateBatteryLevels` enforces a one-step-per-update slew-rate so the displayed battery bar count changes by at most 1 per battery tick (every ~6.4 s with the default sampling delay). This produces the smooth 2-5 second per-bar animation specified in the source comments.

A short hysteresis loop adds `HYSTERESIS_BUFFER` (4 ADC counts) above each threshold for level *increases*, so a battery hovering near a threshold does not visibly hunt between bars.

Warm-up: the first `WARM_UP_PERIOD` (5) battery samples are discarded; on sample 6 the initial `batteryLevel` is set directly from the live mapping, so the display is never blank at boot.

### Voltage Display Rounding

When the vehicle is at a standstill and the alternator is in voltage-display mode, `roundBatteryValue` divides the displayed value by 10 with round-half-up so the user sees whole-volt readings (e.g. an internal value of 487 displays as 49). Voltage display also clamps the per-update delta to 15 ADC counts so a voltage transient cannot snap the displayed value visibly between frames.

---

## Customer Configuration

| Define                       | Default | Description                                              |
|------------------------------|---------|----------------------------------------------------------|
| `batterySamplingDelayStill`  | 10      | Battery ticks between threshold re-snapshots at standstill |
| `batterySamplingDelayMoving` | 10      | Battery ticks between threshold re-snapshots while moving |
| `HYSTERESIS_BUFFER`          | 4       | ADC count hysteresis added to increase threshold         |
| `WARM_UP_PERIOD`             | 5       | Battery samples discarded at startup                     |
| `maxSpeed`                   | 40      | Maximum displayed speed (km/hr)                          |
| `speedMultiplier`            | 350     | Resistor divider ratio for speed ADC                     |
| `speedVoltageThreshold`      | 10      | ADC threshold below which the controller is considered idle |
| `ADC_ALPHA_FP`               | 26      | EMA alpha numerator out of 256 (~0.1)                    |
| `BATTERY_MULT_MIN`           | 300     | Lower clamp for `batteryMultiplier`                      |
| `BATTERY_MULT_MAX`           | 554     | Upper clamp for `batteryMultiplier`                      |
| `BATTERY_TABLE[4][4]`        | see code | ADC thresholds per battery type (4 types x 4 levels)   |

---

## Function Reference

| Function | Purpose | Called By |
|----------|---------|-----------|
| `main` | Hardware init, boot sequence, main loop (deferred EEPROM writes) | Startup |
| `timer1_Initialize` | Configure Timer1 for ~32 ms ISR (1:8 prescaler) | `main` |
| `Timer1_Isr` | Display multiplex, task dispatch on `timer1Count` | Hardware ISR |
| `ADC_Read` | Single raw 12-bit ADC conversion with timeout (returns 0 on timeout) | `ADC_Read_avg` |
| `ADC_Read_avg` | Fixed-point EMA-smoothed ADC read per channel | Speed, battery functions |
| `Memory_Read` | Read single byte from EEPROM | EEPROM helpers, init |
| `Memory_Write` | Write single byte to EEPROM with unlock sequence | EEPROM helpers, main loop |
| `eeprom_distance_read` | Read 5-digit odometer from EEPROM; reset to 0 on erased flash | `main` |
| `eeprom_distance_write` | Write 5-digit odometer to EEPROM (only changed bytes) | main loop deferred path |
| `batteryMultiplierCalculation` | Calibrate `batteryMultiplier` from EEPROM or live ADC; clamp to safe range | `main` |
| `currentSpeedDistanceCalculations` | Compute speed (fixed-point) and accumulate distance | ISR case 5 |
| `speedDisplay` | EMA-smooth speed for display (every call, no gate) | ISR case 15 |
| `batteryDisplay` | EMA battery, threshold mapping, single-step level update | ISR case 20 |
| `distanceVoltageAlternatorFunction` | Route display: distance only while moving; alternator when stopped | ISR case 30 |
| `distanceWriteCalculations` | km rollover, set `pendingDistanceWrite` | ISR case 40 |
| `handleStandstillLogic` | Display voltage at standstill; set `pendingStandstillWrite` | `distanceVoltageAlternatorFunction` |
| `handleFirstAndSecondFlags` | Boot display sequence (distance / voltage alternation) | `distanceVoltageAlternatorFunction` |
| `setDisplayAndTimer` | Set display timer counters | `handleFirstAndSecondFlags` |
| `resetDisplayCounters` | Reset display rotation counters | `handleFirstAndSecondFlags` |
| `roundBatteryValue` | Round ADC voltage value /10 with half-up | `handleFirstAndSecondFlags` |
| `batteryMapping` | Index into `BATTERY_TABLE[batteryTypeIndex]`, apply hysteresis | `batteryDisplay` |
| `updateBatteryLevels` | Step-limit displayed battery level by 1 per call | `batteryDisplay` |
| `writeBytes` | Shift 16 bits into display shift registers | All `bitsCalculationN` |
| `latchBytes` | Pulse latch pin to update display outputs | All `bitsCalculationN`, ISR |
| `display_number` | Encode 0-9 to 7-segment pattern | All `bitsCalculationN` |
| `bitsCalculation1` | Bit-plane 1: km/hr label, headlight, RB5 right indicator, reverse, km/V labels, distance units digit | ISR bitsTimer==1 |
| `bitsCalculation2` | Bit-plane 2: speed units digit, distance 2nd digit | ISR bitsTimer==2 |
| `bitsCalculation3` | Bit-plane 3: speed units digit, distance 3rd digit (only when numberLength >= 3) | ISR bitsTimer==3 |
| `bitsCalculation4` | Bit-plane 4: speed tens digit, distance 4th digit (only when numberLength >= 3) | ISR bitsTimer==1 |
| `bitsCalculation5` | Bit-plane 5: speed tens digit, company logo, distance 5th digit (only when numberLength >= 3) | ISR bitsTimer==2 |
| `bitsCalculation6` | Bit-plane 6: ready x2, logo x2, RB4 left indicator, low-battery LED, 4-bar battery level | ISR bitsTimer==3 |
| `calculate_abs` | Integer absolute value | utility |

---

## Bugs Fixed

### Critical

| # | Bug | Fix Applied |
|---|-----|-------------|
| FIX-1 | `T1CON = 0b00000001` set the prescaler to 1:1; Timer1 fired 8x too fast, making every time-based calculation wrong (distance, battery sampling, indicator counters) | Set `T1CON = 0b00110001` (prescaler 1:8) |
| FIX-2 | `EECON1 \| = 0x10` (space inside the compound operator) was a syntax error / silent no-op leaving EECON1 unset; EEPROM writes silently failed | Changed to `EECON1 \|= 0x10` |
| FIX-3 | `ADC_Read` timeout path returned from a `long int` function with no value (undefined behaviour; garbage on stack used as ADC reading) | Added `return 0;` |
| FIX-6 | `Memory_Write` called from inside ISR-dispatched functions (`handleStandstillLogic`, `distanceWriteCalculations`); EEPROM write timing loop stalled the 32 ms display refresh for ~2.5 ms per write | Both writes deferred to main loop via `pendingDistanceWrite` / `pendingStandstillWrite` flags |
| FIX-9 | ISR-shared globals (`currentSpeed`, `distance_meters`, `distance_kilometers`, `eeprom_distance`, `batteryLevel`, `emaBattery`, `timer1Count`, `bitsTimer`, `isFirst`, `isSecond`) not declared `volatile`; the compiler was free to cache them in registers, making ISR updates invisible to main and vice-versa | Added `volatile` to all ISR-shared globals plus the new pending-write flags |
| Critical type | `eeprom_distance_write` took `long long int` parameters; an 8-bit MCU does not need 64-bit math for a 5-digit odometer | Changed to `unsigned long` |
| FIX-14 | Distance reconstruction `distanceTravelled3 * 10000 + distanceTravelled2 * 100 + ...` used `int` multiplication; the `* 10000` term overflows a signed 16-bit int well before the odometer reaches 100 000 km | Cast each term to `(unsigned long)` and use `10000UL` / `100UL` literals |
| FIX-16 | 32-bit `distance_kilometers` and `eeprom_distance` were read from main without disabling interrupts; an ISR firing mid-read would tear the value | Snapshot in main loop with `GIE = 0; ... GIE = 1;` guards |

### Major

| # | Bug | Fix Applied |
|---|-----|-------------|
| FIX-4 | `flag[3]` initialised to `{0,0,0}`; if a byte did not need rewriting the flag for that index stayed 0 and the success check (`flag[0] && flag[1] && flag[2]`) always returned failure | Initialised to `{1,1,1}`; bytes that need writing set their flag to 0 before entering the retry loop |
| FIX-5 | After km rollover the function re-added the meter-formula below the modulo, double-counting the meters accumulated during the rollover tick | Removed the re-add; rollover path is clean with a single `%=` |
| FIX-7 | `ADC_Read_avg` used `EMA_ALPHA * raw + (1 - EMA_ALPHA) * acc` in floats from inside an ISR-callable path; PIC16F has no FPU and software float emits dozens of instructions per op | Replaced with fixed-point integer EMA: `acc = (26 * raw + 230 * acc) >> 8` |
| FIX-8 | `voltageStepFunction` introduced 5-count ADC quantisation steps causing speed to jump discretely; the float speed multiply via `adc_multiplier_speed * maxSpeedMultiplier` produced visible jitter | Removed `voltageStepFunction`; replaced with a single continuous linear integer formula; max speed clamped to 40 |
| FIX-10 | `isSecond--` had no underflow guard; `isSecond` was `char` (signed) and wrapped to 127 at 0, re-triggering standstill logic indefinitely | Changed to `unsigned char`; guard added: `if (isSecond > 0) isSecond--` |
| FIX-11 | `speedDisplay` updated `currentSpeedDisplay` only every 8 calls (gated by `timerCountSpeed`); display lagged speed by ~3.8 s | Removed the 8-call gate; `currentSpeedDisplay` is updated every call |
| FIX-12 | Battery threshold arrays were rebuilt on the stack as a local `int[4]` in every `batteryMapping` call (every 640 ms) | Moved to `static const unsigned int BATTERY_TABLE[4][4]` in flash, indexed in O(1) |
| FIX-13 | `batteryDisplay` re-read `RB2` and `RB6` every battery tick and rebuilt the threshold profile from if/else; wire noise could flip the device between battery profiles mid-ride | Battery type pins are read **once at boot** into `batteryTypeIndex`; all subsequent calls index into `BATTERY_TABLE` |
| FIX-15 | `batteryMultiplier` had no bounds clamp; corrupt EEPROM or a bad live calibration could produce out-of-range values silently | Clamped to [`BATTERY_MULT_MIN`, `BATTERY_MULT_MAX`] = [300, 554] after both EEPROM read-back and live calibration |
| FIX-batteryMultiplierCalc | `batteryMultiplierCalculation` used a float divide (`502 / batteryZero`) to compute the per-board scale factor at boot | Replaced with 64-bit integer divide: `5020000000 / (raw * 5855)`, with a denom > 0 guard |

### Dead Code Removed

| Symbol | Reason removed |
|--------|----------------|
| `speedVoltage` | Read by the original `batteryDisplay` / `batteryMapping` to switch a "moving / still" branch that is gone in v1.0.0; written but never read elsewhere |
| `voltageStepFunction()` | Replaced by the FIX-8 inline continuous formula |
| Float `ADC_Read_avg` (original) | Replaced by FIX-7 fixed-point version |
| `EMA_ALPHA` float define (0.2) | Replaced by `ADC_ALPHA_FP = 26` |
| `adc_multiplier` float define (0.0005855) | Folded into integer constants in `batteryDisplay` and `batteryMultiplierCalculation` |
| `adc_multiplier_speed` float define (0.0006103) | Folded into the integer constant 21361 in the speed formula |
| `distanceMultiplier` float define (0.173) | Folded into the integer constant 21545 in the distance accumulator |
| `maxSpeedMultiplier` float define (0.148) | Replaced by the FIX-8 `(v - 30) * 40 / 210` formula |
| `batteryDecreaseVoltageFlag` / `batteryDecreaseVoltageValue` | Defined but never read in any decision branch |
| `DELAY_THRESHOLD` / `delayCounter` | Defined but never used |
| `timerCountSpeed` | Removed with FIX-11 (8-call gate gone) |

---

## Optimisations

| Area | Change | Benefit |
|------|--------|---------|
| ADC averaging | Float EMA replaced with fixed-point integer EMA (alpha = 26/256) | Eliminates the software float library (~300-500 bytes flash) and is safe to call from ISR-dispatched paths |
| Speed formula | `voltageStepFunction` + float multiply replaced with single integer expression `(v - 30) x 40 / 210` | Removes quantisation artefacts; ~5x fewer instructions per call |
| Battery calibration | Float divide replaced with 64-bit integer divide done once at boot | Float library is no longer pulled into the boot path |
| Battery thresholds | Stack-allocated `int[4]` rebuilt every battery tick replaced with `static const unsigned int[4][4]` in flash | Eliminates the per-call stack frame and four-element construction; threshold lookup is now O(1) array index |
| Battery type selection | Nested if/else over `RB2`/`RB6` re-evaluated every 640 ms replaced with one-time boot read into `batteryTypeIndex` | Constant-time lookup; eliminates GPIO re-read on every battery tick and the noise-driven profile-flip risk |
| EEPROM safety | EEPROM writes moved out of the ISR path to deferred flags consumed in the main loop | Prevents multi-millisecond ISR stalls; the display no longer drops frames during writes |
| Volatile correctness | All ISR-shared globals and pending-write flags marked `volatile` | Prevents the compiler from eliding ISR-visible writes |
| Distance rollover | Re-add after modulo removed | Eliminates potential double-add of ~2 km per rollover event |
| `isSecond` underflow | `unsigned char` + guard | Eliminates phantom standstill re-trigger at counter wrap |
| Distance reconstruction | Explicit `unsigned long` cast on each multiplied byte term | Prevents 16-bit overflow on the most-significant byte at high odometer values |
| Speed display latency | 8-call gate removed | Display now follows speed within one tick (~480 ms) instead of ~3.8 s |

---

## Known Limitations / Future Work

- **Indicator passthrough**: Yatri intentionally drives the left/right indicator LED bits directly from RB4/RB5. The internal `timer1IndicatorCount*` and `*IndicatorFlag` variables still tick but are not used to gate the output. They are kept in the source so a future SKU that needs software-driven blinking can re-enable the gate without re-introducing the variables.
- **EEPROM wear**: The odometer is committed roughly every 1.28 s of driving (Timer1 case 40, deferred to main loop). At 1000 km this is ~780 000 writes, comfortably within the 1 M erase-cycle limit. The `eeprom_distance_write` skip-if-equal check (`distanceTravelled[i] != initialDistance[i]`) reduces actual write frequency further.
- **batteryMultiplier live calibration**: The live-calibration path averages a single EMA reading at boot before the display warm-up has completed. A more robust approach would average several readings with a real delay between them; for now the post-calibration clamp to [300, 554] catches bad readings.
- **Speed dual-read removed**: The original code read `ADC_Read_avg(15)` twice per `currentSpeedDistanceCalculations` tick (once into `currentSpeedVoltage`, once into `speedVoltage`). The second read was used only by the now-removed `speedVoltage > speedVoltageThreshold` branch in `batteryDisplay`; both reads are coalesced into one in v1.0.0.
- **EEPROM valid flag**: Unlike some sister SKUs, Yatri does not write a magic-byte validity flag. Erased EEPROM is detected only via the all-0xFF distance check. A future revision could add a flag at address 4 to detect partial writes.

---

## Build

| Parameter | Value |
|-----------|-------|
| Compiler | CMS / PICC-compatible C compiler for PIC16F |
| Header | `cms.h` (vendor MCU header) |
| Clock | 16 MHz internal oscillator (`OSCCON = 0x71`) |
| Timer1 prescaler | 1:8, reload `0x05FF`, period ~32 ms |
| ADC reference | Internal 2.4 V LDO (`ADCON1 \|= 0b100`) |
| ADC resolution | 12-bit (left-justified, `ADRESH << 4 \| ADRESL >> 4`) |
| Float usage | None (all arithmetic is integer after the v1.0.0 fixes) |
| Dependencies | None beyond `cms.h` |

To build, open the project in the vendor IDE, ensure `yatri v1.0.0.c` is the sole source file, select the correct PIC16F (CMS79F-series) device, and compile. No external libraries are required.
