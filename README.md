# City Life Lithium v2.1.4 — EV Speedometer Firmware

This is the production firmware for the **City Life EV** speedometer, targeting a **PIC16F (CMS79F series)** microcontroller running at **16 MHz** on an internal oscillator. The firmware drives a multiplexed 7-segment + LED display over a serial shift-register chain, reads vehicle speed via ADC, accumulates trip distance, manages a 4-bar battery level indicator with hysteresis, and persists odometer data to EEPROM. Version 2.1.4 adds support for four battery chemistries (48 V Lithium, 60 V Lithium, 64 V Lithium, and 48 V Lead Acid) selected at boot via two GPIO pins, raises the maximum displayed speed to 45 km/hr, introduces an EEPROM validity flag, and incorporates 16 targeted firmware fixes that eliminate float arithmetic, ISR-unsafe EEPROM writes, dead code, and integer-type hazards.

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
| RB2  | Input (pull-up) | Battery type select bit 1 (MSB)                |
| RB3  | Input     | Reverse signal (active-LOW: 0 V = reverse ON)         |
| RB4  | Input (pull-up) | Left indicator switch                          |
| RB5  | Input     | Right indicator switch                                |
| RB6  | Input (pull-up) | Battery type select bit 0 (LSB)                |
| AN9  | Analog in | Battery voltage (ADC channel 9)                       |
| AN15 | Analog in | Speed/throttle voltage (ADC channel 15)               |

### Battery Type Detection (RB2 x RB6 matrix)

Battery type is read **once at boot** and stored in `batteryTypeIndex`.

| RB2 | RB6 | batteryTypeIndex | Battery Type   | ADC Thresholds (L4/L3/L2/L1) |
|-----|-----|-----------------|----------------|-------------------------------|
| 1   | 1   | 0               | 48 V Lithium   | 525 / 518 / 509 / 500         |
| 1   | 0   | 1               | 64 V Lithium   | 659 / 651 / 638 / 600         |
| 0   | 1   | 2               | 60 V Lithium   | 623 / 612 / 602 / 595         |
| 0   | 0   | 3               | 48 V Lead Acid | 498 / 489 / 480 / 473         |

Index formula: `batteryTypeIndex = (rb2 ? 0 : 2) + (rb6 ? 0 : 1)`

Thresholds represent the computed `emaBattery` ADC count at which each bar lights up (L4 = full, L1 = nearly empty).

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

Display bit-planes rotate via `bitsTimer` (1 to 2 to 3 to 0) every ISR tick, giving a ~96 ms full-frame refresh at three multiplexed VCC segments.

Indicator blinking: `timer1IndicatorCountLeft/Right` count ISR ticks; at 200 ticks (~6.4 s) the flag toggles.

### EEPROM Layout

| Address                       | Bytes | Contents                         | Notes                              |
|-------------------------------|-------|----------------------------------|------------------------------------|
| 1 (`eepromAddress`)           | 1     | Distance units group (00-99)     | Rightmost 2-digit group            |
| 2                             | 1     | Distance tens group (00-99)      | Middle 2-digit group               |
| 3                             | 1     | Distance thousands group (00-99) | Leftmost 2-digit group             |
| 4 (`EEPROM_VALID_ADDR`)       | 1     | Valid flag = 0xA5                | Checked on read; set on write      |
| 5 (`eepromAddress + memoryAddressInitial`) | 1 | Standstill state byte  | Written = 2 at standstill          |
| 6 (`eepromAddress + batteryMultiplierAddress`) | 1 | batteryMultiplier - 300 | Calibration offset              |

Distance is encoded as three 2-digit packed bytes. `totalDistance = byte3 x 10000 + byte2 x 100 + byte1`.

The **EEPROM valid flag** (address 4, value 0xA5) is checked whenever the distance is read at boot. If absent or any byte is 0xFF (erased), all distance bytes are cleared and the flag is written. The flag is re-written after every successful distance write, so partial writes are detected on the next boot.

### Speed Algorithm

1. ADC channel 15 is read via `ADC_Read_avg` (fixed-point EMA, alpha ~0.1).
2. Raw ADC value is scaled: `scaledVoltage = raw x 21361 / 100000`.
3. Clipped to [0, 218].
4. If `scaledVoltage < 14`: speed = 0.
5. Otherwise: `currentSpeed = (scaledVoltage - 14) x 45 / 204` (km/hr, max 45).

This replaces the original `voltageStepFunction` and float-based formula entirely with integer arithmetic.

### Distance Algorithm

Distance accumulates in `distance_meters` (internal units where 100000 = 1 km):

```
distance_meters += (currentSpeed + initialSpeed) x 21545 / 100000
```

The factor 21545 = 155 x 139 derives from `distanceMultiplier (0.155) x 13.9 (m/s conversion factor) x 1000 x 100`. When `distance_meters` exceeds 100000, one kilometre is added to `distance_kilometers` and `distance_meters` is reduced by modulo. The write to EEPROM is deferred to the main loop via `pendingDistanceWrite`.

### Battery Algorithm (upTimer/downTimer hysteresis)

Battery voltage is read via ADC channel 9, scaled by `batteryMultiplier` (calibrated at boot from EEPROM), and smoothed with a fixed-point EMA (alpha ~0.1).

Level transitions require sustained readings above/below threshold:

- **Level increase**: `emaBattery >= threshold + HYSTERESIS_BUFFER` for `batterySamplingUp` (100) consecutive ISR calls at timer1Count==20.
- **Level decrease**: `emaBattery < threshold` for `batterySamplingDown` (1300) consecutive calls.
- A reversal counter (`upResetCounter`, `downResetCounter`) resets the progress timer if 20 consecutive readings go the opposite direction, preventing false transitions from momentary voltage spikes or dips.

Warm-up: the first `WARM_UP_PERIOD` (5) battery samples are discarded; on sample 6 the initial `batteryLevel` is set directly from the raw EMA.

---

## Customer Configuration

| Define                  | Default | Description                                              |
|-------------------------|---------|----------------------------------------------------------|
| `batterySamplingDown`   | 1300    | ISR ticks below threshold required to drop one bar       |
| `batterySamplingUp`     | 100     | ISR ticks above threshold required to raise one bar      |
| `HYSTERESIS_BUFFER`     | 2       | ADC count hysteresis added to increase threshold         |
| `WARM_UP_PERIOD`        | 5       | Battery samples discarded at startup                     |
| `maxSpeed`              | 45      | Maximum displayed speed (km/hr)                          |
| `speedMultiplier`       | 350     | Resistor divider ratio for speed ADC                     |
| `ADC_ALPHA_FP`          | 26      | EMA alpha numerator out of 256 (~0.1)                    |
| `EEPROM_VALID_FLAG`     | 0xA5    | Magic byte for EEPROM validity check                     |
| `BATTERY_TABLE[4][4]`   | see code | ADC thresholds per battery type (4 types x 4 levels)   |

---

## Function Reference

| Function | Purpose | Called By |
|----------|---------|-----------|
| `main` | Hardware init, boot sequence, main loop (deferred EEPROM writes) | Startup |
| `timer1_Initialize` | Configure Timer1 for ~32 ms ISR | `main` |
| `Timer1_Isr` | Display multiplex, task dispatch on `timer1Count` | Hardware ISR |
| `ADC_Read` | Single raw 12-bit ADC conversion with timeout | `ADC_Read_avg` |
| `ADC_Read_avg` | Fixed-point EMA-smoothed ADC read per channel | Speed, battery functions |
| `Memory_Read` | Read single byte from EEPROM | EEPROM helpers, init |
| `Memory_Write` | Write single byte to EEPROM with unlock sequence | EEPROM helpers, main |
| `eeprom_distance_read` | Read 5-digit odometer from EEPROM; validate flag | `main` |
| `eeprom_distance_write` | Write 5-digit odometer to EEPROM; update valid flag | main loop |
| `batteryMultiplierCalculation` | Calibrate `batteryMultiplier` from EEPROM or live ADC | `main` |
| `currentSpeedDistanceCalculations` | Compute speed (fixed-point) and accumulate distance | ISR case 5 |
| `speedDisplay` | EMA-smooth speed for display | ISR case 15 |
| `batteryDisplay` | EMA battery, hysteresis level logic | ISR case 20 |
| `distanceVoltageAlternatorFunction` | Route display between distance and voltage | ISR case 30 |
| `distanceWriteCalculations` | km rollover, set `pendingDistanceWrite` | ISR case 40 |
| `handleStandstillLogic` | Display voltage at standstill; set `pendingStandstillWrite` | `distanceVoltageAlternatorFunction` |
| `handleFirstAndSecondFlags` | Boot display sequence (distance / voltage alternation) | `distanceVoltageAlternatorFunction` |
| `setDisplayAndTimer` | Set display timer counters | `handleFirstAndSecondFlags` |
| `resetDisplayCounters` | Reset display rotation counters | `handleFirstAndSecondFlags` |
| `writeBytes` | Shift 16 bits into display shift registers | All `bitsCalculationN` |
| `latchBytes` | Pulse latch pin to update display outputs | All `bitsCalculationN` |
| `display_number` | Encode 0-9 to 7-segment pattern | All `bitsCalculationN` |
| `bitsCalculation1` | Bit-plane 1: indicators, km/V labels, units digit | ISR bitsTimer==1 |
| `bitsCalculation2` | Bit-plane 2: speed units, distance 2nd digit | ISR bitsTimer==2 |
| `bitsCalculation3` | Bit-plane 3: speed units, distance 3rd digit | ISR bitsTimer==3 |
| `bitsCalculation4` | Bit-plane 4: speed tens, distance 4th digit | ISR bitsTimer==1 |
| `bitsCalculation5` | Bit-plane 5: speed tens, distance 5th digit | ISR bitsTimer==2 |
| `bitsCalculation6` | Bit-plane 6: ready/logo, battery bars, left indicator | ISR bitsTimer==3 |
| `calculate_abs` | Integer absolute value | utility |

---

## Bugs Fixed

### Critical

| # | Bug | Fix Applied |
|---|-----|-------------|
| FIX-1 | `T1CON = 0b00000001` set prescaler 1:1; Timer1 fired 8x too fast, making all time-based calculations wrong | Set `T1CON = 0b00110001` (prescaler 1:8) |
| FIX-2 | `EECON1 | = 0x10` (space in compound operator) was a compile/runtime error leaving EECON1 unset; EEPROM writes silently failed | Changed to `EECON1 |= 0x10` |
| FIX-3 | `ADC_Read` timeout path returned from a `long int` function with no value (undefined behaviour; garbage on stack used as ADC reading) | Added `return 0;` |
| FIX-6 | `Memory_Write` called from inside ISR-dispatched functions; EEPROM write timing loop stalled display refresh for 2.5 ms per write | All EEPROM writes deferred to main loop via `pendingDistanceWrite` / `pendingStandstillWrite` flags |
| FIX-9 | ISR-shared globals (`currentSpeed`, `distance_*`, `batteryLevel`, `emaBattery`, `timer1Count`, etc.) not declared `volatile`; compiler cached them in registers making ISR updates invisible to main | Added `volatile` to all ISR-shared globals |
| Critical type | `eeprom_distance_write` took `long long` parameters; unnecessary 64-bit on 8-bit MCU | Changed to `unsigned long` |
| Critical type | Distance reconstruction used `int` multiplication overflowing on a 16-bit target | Changed to `(unsigned long)distanceTravelled3 * 10000UL + ...` |
| Critical type | 32-bit `distance_kilometers` / `eeprom_distance` read/written non-atomically from both ISR and main | Wrapped with `GIE=0; ... GIE=1;` guards |

### Major

| # | Bug | Fix Applied |
|---|-----|-------------|
| FIX-4 | `flag[3]` initialised to `{0,0,0}`; if a byte did not need rewriting the flag stayed 0 and the success check always failed, preventing valid flag from being set | Initialised to `{1,1,1}`; bytes needing writing set flag to 0 before the write loop |
| FIX-5 | After km rollover a re-add of the distance formula below the modulo could double-count meters accumulated during the rollover tick | Removed the re-add; rollover path is clean with a single `%=` |
| FIX-7 | `ADC_Read_avg` used float EMA called from ISR; PIC16F has no FPU — each float op emits dozens of instructions | Replaced with fixed-point integer EMA: `acc = (26 * raw + 230 * acc) >> 8` |
| FIX-8 | `voltageStepFunction` introduced 5-count ADC quantisation steps causing speed to jump discretely; float speed multiply via `adc_multiplier_speed` | Removed `voltageStepFunction`; replaced with continuous linear integer formula; max speed corrected to 45 |
| FIX-10 | `isSecond--` had no underflow guard; `isSecond` was `char` (signed) and wrapped to 127 at 0, re-triggering standstill logic indefinitely | Changed to `unsigned char`; guard: `if (isSecond > 0) isSecond--` |
| FIX-11 | `speedDisplay` updated `currentSpeedDisplay` only every 8 calls; display lagged speed by ~3.8 s | Removed the 8-call gate; `currentSpeedDisplay` updated every call |
| FIX-13 | `batteryDisplay` re-read `RB2` and `RB6` every 640 ms and rebuilt threshold array from if-else; wire noise could change battery type mid-ride | Battery type pins read once at boot into `batteryTypeIndex`; all calls index into `BATTERY_TABLE` |
| FIX-15 | `batteryMultiplier` had no bounds clamp; corrupt EEPROM values could produce out-of-range multipliers silently | Clamped to [300, 554] after both EEPROM read-back and live calibration |
| FIX-batteryMultiplierCalc | `batteryMultiplierCalculation` used float divide to compute `batteryMultiplier` | Replaced with integer: `502 x 10000000 / (raw x 5855)` |
| FIX-12 | Battery threshold arrays rebuilt on stack every 640 ms as local `int[4]` | Moved to `static const unsigned int BATTERY_TABLE[4][4]` in flash |

### Dead Code Removed

| Symbol | Reason removed |
|--------|----------------|
| `currentSpeedDecimal` | Written but never read in any calculation |
| `initialSpeedDecimal` | Written but never read |
| `speedVoltage` | Assigned redundantly alongside `currentSpeedVoltage`; never read elsewhere |
| `roundBatteryValue()` | Defined but never called |
| `voltageStepFunction()` | Replaced by FIX-8 inline formula |
| Float `ADC_Read_avg` (original) | Replaced by FIX-7 fixed-point version |
| `EMA_ALPHA` float define (0.2) | Replaced by `ADC_ALPHA_FP = 26` |
| `adc_multiplier` float define | Folded into integer constants in battery functions |
| `adc_multiplier_speed` float define | Folded into integer constant 21361 in speed formula |
| `maxSpeedVoltage`, `maxSpeedMultiplier` | Replaced by FIX-8 formula constants |

---

## Optimisations

| Area | Change | Benefit |
|------|--------|---------|
| ADC averaging | Float EMA replaced with fixed-point integer EMA (alpha = 26/256) | Eliminates software float library (~300-500 bytes); safe to call from ISR |
| Speed formula | `voltageStepFunction` + float multiply replaced with single integer expression | Removes quantisation artefacts; ~5x fewer instructions |
| Battery calibration | Float divide replaced with 64-bit integer divide done once at boot | Float library not pulled in for boot path |
| Battery thresholds | Stack-allocated `int[4]` rebuilt every call replaced with `static const` in flash | Eliminates 8-byte stack frame and 4-element construction per call |
| Battery type selection | if/else if/else re-evaluated every 640 ms replaced with index into `BATTERY_TABLE` at boot | Constant-time O(1) lookup; eliminates GPIO re-read |
| EEPROM safety | EEPROM writes moved out of ISR to deferred flags consumed in main loop | Prevents multi-millisecond ISR stalls; display no longer drops frames during writes |
| Volatile correctness | All ISR-shared globals marked `volatile` | Prevents compiler from eliding ISR-visible writes |
| Distance rollover | Re-add after modulo removed | Eliminates potential double-add of ~4 km per rollover event |
| isSecond underflow | unsigned char + guard | Eliminates phantom standstill re-trigger at counter wrap |

---

## Known Limitations / Future Work

- **Indicator blink period**: `timer1IndicatorCountLeft/Right` wraps at 200 ticks (200 x 32 ms = 6.4 s). This is unusually slow; the counter limit should be reduced to ~15-16 (~0.5 s half-period) to match legal blink rates.
- **EEPROM wear**: Distance is written every ~1.28 s of driving. At 1000 km this is roughly 780 000 writes, within the 1 M erase cycle limit. The write-on-change-only check (`distanceTravelled[i] != initialDistance[i]`) reduces actual write frequency; verify all rollover cases preserve this.
- **batteryMultiplier calibration**: The live calibration path averages a single EMA reading at boot before the display warm-up completes. A more robust approach would average several readings with a short real delay.
- **Speed dual-read removed**: The original code read `ADC_Read_avg(15)` twice per tick (`currentSpeedVoltage` and `speedVoltage`). The second read was dead and is removed. The EMA accumulator now advances only once per speed tick, which is correct.

---

## Build

| Parameter | Value |
|-----------|-------|
| Compiler | CMS / PICC-compatible C compiler for PIC16F |
| Header | `cms.h` (vendor MCU header) |
| Clock | 16 MHz internal oscillator (`OSCCON = 0x71`) |
| Timer1 prescaler | 1:8, reload 0x05FF, period ~32 ms |
| ADC reference | Internal 2.4 V LDO (`ADCON1 |= 0b100`) |
| ADC resolution | 12-bit (left-justified, `ADRESH<<4 | ADRESL>>4`) |
| Float usage | None (all arithmetic is integer after v2.1.4 fixes) |
| Dependencies | None beyond `cms.h` |

To build, open the project in the vendor IDE, ensure `cityLifeNew Lithium v2.1.4.c` is the sole source file, select the correct PIC16F device, and compile. No external libraries are required.
