# Saarthak v1.0.1 — EV Speedometer Firmware

This is the production firmware for the **Saarthak EV** speedometer, targeting a **PIC16F (CMS79F series)** microcontroller running at **16 MHz** on an internal oscillator. The firmware drives a multiplexed 7-segment + LED display through a three-VCC shift-register chain, reads vehicle speed via ADC channel 15, accumulates trip distance, manages a 4-bar battery level indicator with up/down hysteresis timers, and persists odometer data to EEPROM. Version 1.0.1 supports four battery chemistries (48 V Lead Acid, 60 V Lead Acid, 48 V Lithium, 60 V Lithium) selected at boot via two GPIO pins, raises the maximum displayed speed to 45 km/hr, switches all per-tick arithmetic to integer math, defers EEPROM writes out of the Timer1 ISR, and incorporates targeted firmware fixes that eliminate float arithmetic on the hot path, ISR-unsafe EEPROM writes, dead code, and integer-type hazards.

---

## Hardware Overview

### Pin Assignments

| Pin  | Direction        | Function                                              |
|------|------------------|-------------------------------------------------------|
| RA1  | Output           | Shift-register DATA                                   |
| RA2  | Output           | Shift-register CLOCK                                  |
| RA3  | Output           | Shift-register LATCH                                  |
| RA4  | Output           | Display power / boot sequencing                       |
| RA5  | Output           | VCC1 — display multiplexer segment 1                  |
| RA6  | Output           | VCC2 — display multiplexer segment 2                  |
| RB0  | Output           | VCC3 — display multiplexer segment 3                  |
| RB2  | Input (pull-up)  | Battery type select bit 1 + headlight indicator       |
| RB3  | Input            | Reverse signal                                        |
| RB4  | Input (pull-up)  | Left indicator switch                                 |
| RB5  | Input            | Right indicator switch                                |
| RB6  | Input (pull-up)  | Battery type select bit 0                             |
| AN9  | Analog in        | Battery voltage (ADC channel 9)                       |
| AN15 | Analog in        | Speed/throttle voltage (ADC channel 15)               |

### Battery Type Detection (RB2 x RB6 matrix)

Battery type is read **once at boot** and stored in `batteryTypeIndex`; it is not re-sampled afterwards, so wire noise during operation cannot change the configured chemistry.

| RB2 | RB6 | batteryTypeIndex | Battery Type     | ADC Thresholds (L4 / L3 / L2 / L1) |
|-----|-----|------------------|------------------|------------------------------------|
| 1   | 1   | 0                | 48 V Lead Acid   | 498 / 489 / 480 / 473              |
| 0   | 1   | 1                | 60 V Lead Acid   | 618 / 609 / 600 / 593              |
| 1   | 0   | 2                | 48 V Lithium     | 525 / 518 / 509 / 500              |
| 0   | 0   | 3                | 60 V Lithium     | 623 / 612 / 602 / 596              |

Thresholds represent the computed `emaBattery` ADC count (after `batteryMultiplier` scaling) at which each bar lights up — L4 = full, L1 = nearly empty, L0 = battery-low LED on.

---

## Architecture

### Timer1 ISR (~32 ms) — Task Scheduler

The firmware is entirely event-driven from a single Timer1 interrupt that fires every ~32 ms (prescaler 1:8, reload `TMR1H:TMR1L = 0x05FF`). The ISR rotates the three display bit-planes and dispatches periodic tasks on a `timer1Count` schedule:

| timer1Count value | Task                                | Approx. period |
|-------------------|-------------------------------------|----------------|
| 5                 | `currentSpeedDistanceCalculations`  | 160 ms         |
| 15                | `speedDisplay`                      | 480 ms         |
| 20                | `batteryDisplay`                    | 640 ms         |
| 30                | `distanceVoltageAlternatorFunction` | 960 ms         |
| 40 (reset to 0)   | `distanceRolloverCheck`             | 1280 ms        |

Display bit-planes rotate through `bitsTimer = 1 -> 2 -> 3` once per ISR tick, giving a ~96 ms full-frame refresh across the three multiplexed VCC segments. Each plane writes two paired words (`bitsCalculationN` + `bitsCalculationN+3`) into the shift register, then `latchBytes()` commits them to the outputs.

The ISR never blocks on EEPROM. Two flag globals — `pendingDistanceWrite` and `pendingStandstillWrite` — are raised inside the ISR's task functions; the main loop polls them and performs the actual `Memory_Write` calls outside the interrupt context. This prevents the 2.5 ms EEPROM cycle from stalling display refresh.

Boot sequencing uses `isFirst` to step through an initial display state (distance / voltage alternation timing differs at boot vs steady-state). Standstill mode is gated by `isSecond > 190`: the value is loaded from EEPROM at boot, decrements at every standstill display tick, and triggers a single deferred EEPROM write at the threshold value of 200 to record the standstill state.

### EEPROM Layout

| Address                                            | Bytes | Contents                          | Notes                                      |
|----------------------------------------------------|-------|-----------------------------------|--------------------------------------------|
| 1 (`eepromAddress`)                                | 1     | Distance units group (0-99)       | `distanceTravelled1`, ones group           |
| 2                                                  | 1     | Distance hundreds group (0-99)    | `distanceTravelled2`, x100 group           |
| 3                                                  | 1     | Distance ten-thousands group (0-99) | `distanceTravelled3`, x10000 group       |
| 5 (`eepromAddress + memoryAddressInitial`)         | 1     | Standstill marker                 | Written = 2 once at standstill             |
| 6 (`eepromAddress + batteryMultiplierAddress`)     | 1     | `batteryMultiplier - 300`         | 255 = uncalibrated (triggers live cal)     |

Distance is encoded as three packed 2-digit bytes:

```
totalDistance = (unsigned long) distanceTravelled3 * 10000UL
              + (unsigned long) distanceTravelled2 * 100UL
              + (unsigned long) distanceTravelled1
```

If all three distance bytes read 0xFF (factory-fresh EEPROM), the firmware clears them to 0 and starts a fresh odometer.

### Speed Algorithm

Per tick (~160 ms, Timer1 case 5):

1. ADC channel 15 is sampled into `emaSpeedRaw` via `ADC_Read_avg_fp` (fixed-point EMA, alpha = 77/256 ≈ 0.30 — slightly more responsive than the battery filter).
2. The smoothed raw is scaled to a "voltage-equivalent" integer:
   ```
   speedVoltageScaled = (rawAdc * 21361) / 100000
   ```
   This replaces the original `adc_multiplier_speed (0.0006103) * speedMultiplier (350) * raw` float chain with equivalent integer arithmetic. (The literal `21361` is `0.21361 * 100000`.)
3. The scaled value is mapped to km/hr through a continuous linear formula:
   - `>= maxSpeedThreshold (300)`  → `currentSpeed = maxSpeed (45)`
   - `> 30`                        → `currentSpeed = ((scaled - 30) * maxSpeed) / (maxSpeedThreshold - 30)`
   - otherwise                    → `currentSpeed = 0`
4. A zero-deadband (`SPEED_ZERO_DEADBAND = 5`) floors any sub-5 km/hr output to 0 to suppress display flicker at rest.

There is no longer a quantising `voltageStepFunction`: the rewrite uses a single linear map across the full ADC range.

### Distance Algorithm

Distance accumulates internally in millimetres (`distance_mm`, `1 km = 1 000 000 mm`):

```
delta = ((currentSpeed + initialSpeed) * DIST_K) / 2          // trapezoidal, DIST_K = 22
delta = (delta * DISTANCE_CAL_NUM) / DISTANCE_CAL_DEN          // customer calibration
distance_mm += delta
```

The `DIST_K` constant (22) is derived from `(km/h) * (1000 m/km) / (3600 s/hr) * 0.16 s/sample * 1000 mm/m ≈ 44 / 2`, with the divide-by-two folded into the trapezoidal average step. Customer odometer correction is applied as a rational scaling `DISTANCE_CAL_NUM / DISTANCE_CAL_DEN` (default 10/10 = no correction).

Once per `distanceRolloverCheck` (~1.28 s):

```
if (distance_mm >= 1 000 000) {
    new_km           = distance_mm / 1 000 000;
    distance_mm     %= 1 000 000;            // keep sub-km remainder
    distance_kilometers += new_km;
    pendingDistanceWrite = 1;                // main loop writes EEPROM
}
```

The modulo preserves any sub-km remainder so the next tick's accumulation is not lost. The actual EEPROM write happens in `main`'s loop, which atomically snapshots `distance_kilometers` and `eeprom_distance` with `GIE = 0; ... GIE = 1;` to avoid torn reads across an ISR-driven rollover, then calls `eeprom_distance_write`. Only after a successful write does `eeprom_distance` (the "last saved" value) get updated, so a failed or interrupted write attempt is retried on the next rollover.

### Battery Algorithm (upTimer / downTimer hysteresis)

Per tick (~640 ms, Timer1 case 20):

1. ADC channel 9 is sampled into `emaBatteryRaw` via `ADC_Read_avg_fp` (fixed-point EMA, alpha = 51/256 ≈ 0.20).
2. The smoothed raw is scaled by `batteryMultiplier`, calibrated at boot:
   ```
   currentBatteryInstant = (rawBatt * batteryMultiplier * 5855) / 10000000
   ```
3. For the first `WARM_UP_PERIOD` (5) samples, the level engine is suppressed; on sample 6, `emaBattery` is seeded from the current scaled reading and `batteryLevel` is set directly by walking the threshold table from L4 down to L0.
4. Thereafter `emaBattery` advances by a fixed-point EMA on `currentBatteryInstant`. Two hysteresis timers gate level changes:
   - **Up**: `emaBattery >= threshold + HYSTERESIS_BUFFER (2)` for `batterySamplingUp (100)` consecutive samples.
   - **Down**: `emaBattery < threshold - HYSTERESIS_BUFFER_DOWN (5)` for `batterySamplingDown (1300)` consecutive samples.
   - A reversal counter (`upResetCounter`, `downResetCounter`) decays the in-progress timer if 20 consecutive samples go the opposite direction. This prevents a single voltage spike or sag from triggering a full-bar transition.

The asymmetry — fast bar increase, slow bar decrease, wider down-direction buffer — biases the indicator toward stability under load (a fully loaded battery sags briefly under acceleration; a well-tuned filter must not interpret this as actual depletion).

The threshold row is selected once per call from `BATTERY_TABLE[batteryTypeIndex]`, where `batteryTypeIndex` itself was sampled once at boot from RB2/RB6.

### Battery Multiplier Auto-Calibration

On first boot, address 6 of EEPROM reads 0xFF (255). The firmware then:

1. Performs a brief busy-wait, then samples the battery ADC.
2. Computes `batteryMultiplier = (int)(502.0 / batteryZero)` against the assumed 50.2 V reference. (This is the only float operation that survives in the firmware — it runs once per device life.)
3. Clamps the result to `[300, 554]` and stores `batteryMultiplier - 300` in EEPROM byte 6.
4. Zeroes the three distance bytes.

On every subsequent boot the EEPROM byte is read and `300` is added back. The result is **also** clamped to `[300, 554]` after addition so a corrupted EEPROM byte cannot produce out-of-range scaling. The sentinel value 255 is reserved for "uncalibrated" and is intentionally outside the clamped range.

---

## Customer Configuration

| Define                  | Default | Description                                              |
|-------------------------|---------|----------------------------------------------------------|
| `DISTANCE_CAL_NUM`      | 10      | Odometer correction numerator                            |
| `DISTANCE_CAL_DEN`      | 10      | Odometer correction denominator                          |
| `maxSpeed`              | 45      | Maximum displayed speed (km/hr)                          |
| `batterySamplingUp`     | 100     | ISR ticks above threshold required to raise one bar      |
| `batterySamplingDown`   | 1300    | ISR ticks below threshold required to drop one bar       |
| `HYSTERESIS_BUFFER`     | 2       | ADC count hysteresis on bar-up direction                 |
| `HYSTERESIS_BUFFER_DOWN`| 5       | ADC count hysteresis on bar-down direction (wider)       |
| `WARM_UP_PERIOD`        | 5       | Battery samples discarded before level engine starts     |
| `EMA_ALPHA_FP`          | 51      | Battery EMA alpha numerator (out of 256, ~0.20)          |
| `SPEED_EMA_ALPHA_FP`    | 77      | Speed EMA alpha numerator (out of 256, ~0.30)            |
| `SPEED_ZERO_DEADBAND`   | 5       | km/hr floor below which display reads 0                  |
| `DIST_K`                | 22      | Distance accumulation constant (mm per (km/h * tick))    |
| `speedMultiplier`       | 350     | Folded into integer 21361 in speed scaling formula       |
| `maxSpeedThreshold`     | 300     | Scaled-voltage value above which speed clips to maxSpeed |
| `BATTERY_TABLE[4][4]`   | flash   | ADC thresholds per battery type (4 types x 4 bars)       |

Odometer correction examples:

| Observed reading                   | Correction | NUM | DEN |
|------------------------------------|------------|-----|-----|
| 0.9 km per real km                 | x1.11      | 10  | 9   |
| 0.8 km per real km                 | x1.25      | 10  | 8   |
| 1.0 km per real km (no correction) | x1.00      | 10  | 10  |

Force re-calibration of `batteryMultiplier` by writing 0xFF to EEPROM byte 6 before boot.

---

## Function Reference

| Function | Purpose | Called By |
|----------|---------|-----------|
| `main` | Hardware init, boot sequence, deferred EEPROM writes, atomic 32-bit snapshots | Startup |
| `timer1_Initialize` | Configure Timer1 for ~32 ms period (prescaler 1:8, reload 0x05FF) | `main` |
| `Timer1_Isr` | Display multiplex + task dispatch on `timer1Count` | Hardware ISR |
| `ADC_Read` | Single 12-bit ADC conversion with timeout return-zero on stall | `ADC_Read_avg_fp` |
| `ADC_Read_avg_fp` | Fixed-point EMA-smoothed ADC read with caller-supplied accumulator | Speed, battery, calibration |
| `Memory_Read` | Read single byte from EEPROM | EEPROM helpers, init |
| `Memory_Write` | Write single byte to EEPROM with 0x55/0xAA unlock sequence | EEPROM helpers, main |
| `eeprom_distance_read` | Read three-byte odometer from EEPROM; init on factory-fresh 0xFF triple | `main` |
| `eeprom_distance_write` | Write only changed odometer bytes; retry up to 10x per byte | main loop |
| `batteryMultiplierCalculation` | Calibrate `batteryMultiplier` from EEPROM or live ADC; clamp [300, 554] | `main` |
| `currentSpeedDistanceCalculations` | Integer speed scaling and trapezoidal distance accumulation | ISR case 5 |
| `speedDisplay` | Single-stage average smoothing of speed for display | ISR case 15 |
| `batteryDisplay` | EMA battery, warm-up, hysteresis level engine | ISR case 20 |
| `distanceVoltageAlternatorFunction` | Route display between distance and battery voltage | ISR case 30 |
| `distanceRolloverCheck` | km rollover, set `pendingDistanceWrite` | ISR case 40 |
| `handleStandstillLogic` | Show voltage at standstill; set `pendingStandstillWrite` | `distanceVoltageAlternatorFunction` |
| `handleFirstAndSecondFlags` | Boot display sequence (distance / voltage alternation) | `distanceVoltageAlternatorFunction` |
| `setDisplayAndTimer` | Set display rotation timer counters | `handleFirstAndSecondFlags` |
| `resetDisplayCounters` | Reset display rotation counters at end of cycle | `handleFirstAndSecondFlags` |
| `writeBytes` | Shift 16 bits LSB-first into the display shift register chain | All `bitsCalculationN` |
| `latchBytes` | Pulse RA3 to commit shift register state to outputs | `Timer1_Isr` |
| `display_number` | Encode digit 0-9 to 7-segment bitmask | All `bitsCalculationN` |
| `bitsCalculation1` | VCC1 low word: km/hr label, headlight, right indicator, reverse, km/V, units | ISR bitsTimer==1 |
| `bitsCalculation2` | VCC2 low word: speed units, distance 2nd digit | ISR bitsTimer==2 |
| `bitsCalculation3` | VCC3 low word: speed units, distance 3rd digit | ISR bitsTimer==3 |
| `bitsCalculation4` | VCC1 high word: speed tens, distance 4th digit (or voltage hundreds) | ISR bitsTimer==1 |
| `bitsCalculation5` | VCC2 high word: speed tens, company logo, distance 5th digit | ISR bitsTimer==2 |
| `bitsCalculation6` | VCC3 high word: ready, logo, left indicator, battery bars, low LED | ISR bitsTimer==3 |
| `calculate_abs` | Integer absolute value | utility |

---

## Bugs Fixed

The saarthak v1.0.1 rewrite (commit `4c7ca47`) collapsed many of the historical defects into the initial commit. The follow-up audit in commit `80520bd` identified these still-outstanding issues and corrected them on the `saarthak-v1.0.1` branch.

### Critical

| # | Bug | Fix Applied |
|---|-----|-------------|
| FIX-9  | Several ISR-shared globals lacked `volatile` (`bitsTimer`, `isSecond`, `timer1Count`, `timer1IndicatorCountLeft`/`Right`, `currentBatteryInstant`, `emaBattery`, `emaBatteryRaw`, `initialSpeed`, `emaSpeedRaw`, `timerCountSpeed`, `tempCurrentSpeed`, `numberLength`, `distanceVoltageTimer`, `displayVoltageCount`, `displayDistanceCount`). The compiler could cache them in registers, hiding ISR updates from the main loop and vice versa. | All such globals declared `volatile`. |
| FIX-14 | `eeprom_distance_read` reconstructed total distance as `distanceTravelled3 * 10000`. With `distanceTravelled3` a 16-bit `unsigned int`, the multiply overflowed at byte values `>= 7`, corrupting the odometer on boot for any vehicle with > ~70 000 km. | Cast each byte to `unsigned long` before multiplying: `(unsigned long)distanceTravelled3 * 10000UL + ...`. |
| FIX-16 | `eeprom_distance_write` was called from the main loop with two 32-bit volatile arguments (`distance_kilometers`, `eeprom_distance`) read non-atomically. On an 8-bit MCU the four-byte read can be interrupted by a Timer1 ISR mid-rollover, yielding a torn value mixing pre- and post-rollover state. | Wrapped both reads with `GIE = 0; ... GIE = 1;` to take an atomic snapshot, then passed the snapshot to `eeprom_distance_write`. The post-write update of `eeprom_distance` is also wrapped in the same critical section. |
| Critical (broken speed) | `speedVoltageScaled = (long int) adc_multiplier_speed * speedMultiplier * rawAdc`. The cast `(long int) 0.0006103` truncates to 0, so the entire expression always evaluates to 0 — speed displayed zero in every condition, regardless of throttle. | Replaced with the integer formula `(rawAdc * 21361L) / 100000L`. |
| Critical (broken battery seed) | `emaBattery = (long int) adc_multiplier * batteryMultiplier * initBatt;` had the same float-truncation pattern; the boot-time seed was always 0, so the warm-up could converge from the wrong starting point. | Replaced with `(initBatt * batteryMultiplier * 5855L) / 10000000L`, matching the per-tick scaling. |

### Major

| # | Bug | Fix Applied |
|---|-----|-------------|
| FIX-10 | `isSecond` was switched to `unsigned char` but `isSecond--` had no underflow guard. At zero, the next decrement wraps to 255, re-triggering standstill display logic indefinitely. | Wrapped the decrement: `if (isSecond > 0) isSecond--;`. |
| FIX-15 | `batteryMultiplier` was clamped only after live calibration. The EEPROM-restore branch (`Memory_Read(...) + 300`) had no clamp, so a corrupted EEPROM byte could produce out-of-range scaling indefinitely. | Clamp `[300, 554]` applied after EEPROM read as well; the live-calibration upper bound was tightened from 555 to 554 (255 is the uncalibrated sentinel and must not be writable). |
| FIX-7 (residual) | `batteryDisplay` still scaled by `adc_multiplier (0.0005855) * batteryMultiplier * raw` using the float library on every 640 ms tick. | Replaced with integer scaling `(raw * batteryMultiplier * 5855) / 10000000`. |
| FIX-8 (residual) | km/hr conversion still used `(scaled - 30) * 0.165` — float multiply inside the 160 ms speed tick. | Replaced with `((scaled - 30) * maxSpeed) / (maxSpeedThreshold - 30)`. |
| Logic — last-saved tracking | `currentSpeedDistanceCalculations` ended with `eeprom_distance = distance_kilometers;`, overwriting the last-saved comparison value every 160 ms. `eeprom_distance_write` then saw `current == initial` byte-for-byte and never wrote anything. | Removed the stray assignment. The main loop now updates `eeprom_distance` only after a successful EEPROM write, inside the same `GIE = 0 / GIE = 1` critical section as the snapshot read. |

### Already Correct in the Initial Rewrite

These fixes from the standard 16-fix list were already applied in commit `4c7ca47` and required no further changes:

| # | Status |
|---|--------|
| FIX-1  | `T1CON = 0b00110001` (prescaler 1:8) |
| FIX-2  | `EECON1 |= 0x10` (no space in compound operator) |
| FIX-3  | `ADC_Read` returns 0 on timeout from a `long int` function |
| FIX-4  | `flag[3] = {1, 1, 1}` default success, cleared per-byte before each write attempt |
| FIX-5  | Distance rollover uses `%=` only (no double-add re-application after modulo) |
| FIX-6  | `Memory_Write` calls deferred via `pendingDistanceWrite` and `pendingStandstillWrite` flags consumed in `main` |
| FIX-7 (per-tick speed EMA) | `ADC_Read_avg_fp` is the integer fixed-point EMA, no float in the speed/battery EMA path |
| FIX-11 | `speedDisplay` updates `currentSpeedDisplay` every call (no 8-call gate) |
| FIX-12 | `BATTERY_TABLE` is `static const int [4][4]` in flash, not a stack-rebuilt local |
| FIX-13 | `batteryTypeIndex` derived once at boot from RB2/RB6, not re-sampled on each battery tick |

### Dead Code Status

| Symbol | Status |
|--------|--------|
| `roundBatteryValue()`           | Already removed in initial rewrite |
| `voltageStepFunction()`         | Already removed in initial rewrite |
| `currentSpeedDecimal`, `initialSpeedDecimal` | Already removed in initial rewrite |
| `speedVoltage` second read      | Already collapsed to a single `ADC_Read_avg_fp` per tick |
| Float `EMA_ALPHA` / `ADC_Read_avg` | Already replaced by `ADC_Read_avg_fp` and the FP alpha defines |
| `adc_multiplier`, `adc_multiplier_speed` defines | Retained — used only by the once-per-life calibration path and as documentation of the magnitude folded into the integer constants |

---

## Optimisations

| Area | Change | Benefit |
|------|--------|---------|
| Per-tick float removal | Speed scaling and battery scaling rewritten as `(raw * K1) / K2` integer expressions | Eliminates the software float library on the hot path; saves several hundred bytes of float runtime; the per-tick speed and battery formulas are now ~5x fewer instructions |
| Atomic 32-bit access | `distance_kilometers` / `eeprom_distance` reads in the main loop wrapped with `GIE=0; ... GIE=1;` | Prevents torn reads across an ISR-driven kilometre rollover; eliminates a class of latent off-by-one km errors after long rides |
| Volatile correctness | Added `volatile` to all ISR-shared globals discovered in audit | Prevents the compiler from eliding writes the ISR observes or hoisting reads the main loop should re-read |
| EEPROM safety (already in rewrite) | `Memory_Write` deferred to the main loop via `pendingDistanceWrite` and `pendingStandstillWrite` flags | Keeps the 2.5 ms EEPROM cycle out of the ISR; display refresh is no longer interrupted during writes |
| Battery type binding (already in rewrite) | `batteryTypeIndex` sampled once at boot, used as `BATTERY_TABLE[batteryTypeIndex]` row index thereafter | O(1) threshold lookup; eliminates RB2/RB6 GPIO re-read every 640 ms; immune to wire noise on the configuration pins after boot |
| Battery thresholds (already in rewrite) | `static const int BATTERY_TABLE[4][4]` in flash | Eliminates per-call stack-allocated `int[4]` and four threshold assignments |
| Distance integer math (already in rewrite) | `distance_mm` accumulator with `DIST_K = 22` and customer-rational scaling | Replaces the float distance multiplier; trapezoidal-rule integration in pure integer |
| ADC EMA (already in rewrite) | `ADC_Read_avg_fp` with caller-supplied accumulator, alpha = 51 (battery) or 77 (speed) out of 256 | Per-channel EMA accumulators; identical filter response to the original float EMA without pulling in the float library |
| isSecond underflow guard | `if (isSecond > 0) isSecond--` | Eliminates phantom standstill re-trigger after counter wrap |
| Customer config block | All vehicle-tunable defines hoisted into a single block at the top of the file | One place to change per-vehicle settings — no logic edits needed |
| Odometer calibration | `DISTANCE_CAL_NUM` / `DISTANCE_CAL_DEN` rational scaling | Per-customer odometer drift correction without recompiling logic |

---

## Known Limitations / Future Work

- **Indicator blink period**: `timer1IndicatorCountLeft` / `timer1IndicatorCountRight` are advanced inside the ISR but no consumer currently toggles a flag based on a count threshold. The shift-register output for the indicator pins reads `RB5` / `RB4` directly (hardware passthrough). If software-driven blink is ever required, the conventional approach is a counter limit of ~15-16 (~0.5 s half-period) gated against a `XOR`-toggled flag.
- **EEPROM wear**: Distance is written each km rollover (deferred to main loop). At 1 000 km that is ~3 000 byte writes (three bytes per rollover); well within the 1 M erase-cycle limit. The write-on-change check (`distanceTravelled[i] != initialDistance[i]`) further reduces actual erase frequency.
- **Battery calibration**: The live-calibration path (first boot, EEPROM byte = 255) uses a single `ADC_Read_avg_fp` reading after a short busy-wait. A more robust approach would average several readings with a real delay; currently the single-sample seed is acceptable because the alpha-filter quickly converges thereafter.
- **`adc_multiplier` / `adc_multiplier_speed` floats**: These remain as `#define` magnitudes for documentation, used only by the once-per-life calibration float divide. The hot path uses the integer-folded constants (`5855`, `21361`). A future cleanup could remove the float divide in `batteryMultiplierCalculation` entirely with a 64-bit integer divide (citylife v2.1.4 does this); kept as-is here because it runs only at first boot.
- **Standstill marker semantics**: `isSecond` is read at boot from EEPROM but only decremented at standstill display ticks; the `> 190` threshold is a magic constant inherited from the original. Consider promoting it to a named `#define` in a future cleanup.
- **`DIST_K = 22` approximation**: The exact value is 22.222...; the integer floor accumulates ~1% odometer drift per km. Use `DISTANCE_CAL_NUM` / `DISTANCE_CAL_DEN` to compensate per vehicle if hardware confirms drift.

---

## Build

| Parameter | Value |
|-----------|-------|
| Compiler | CMS / PICC-compatible C compiler for PIC16F |
| Header | `cms.h` (vendor MCU header) |
| Clock | 16 MHz internal oscillator (`OSCCON = 0x71`) |
| Timer1 prescaler | 1:8, reload `TMR1H:TMR1L = 0x05FF`, period ~32 ms |
| ADC reference | Internal 2.4 V LDO (`ADCON1 |= 0b100`) |
| ADC resolution | 12-bit (left-justified, `ADRESH << 4 | ADRESL >> 4`) |
| Float usage | First-boot calibration only; per-tick path is integer |
| Dependencies | None beyond `cms.h` |

To build, open the project in the vendor IDE, ensure `saarthak v1.0.1.c` is the sole source file, select the correct PIC16F device, and compile. No external libraries are required.
