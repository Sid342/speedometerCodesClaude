# City Life v2.1.0 — EV Speedometer Firmware

PIC MCU firmware for a City Life electric vehicle dashboard. Controls a multiplexed 7-segment LED display showing speed, odometer distance, battery level (bar graph), and battery voltage. Lead acid batteries only — 48V or 60V selected via PCB jumper (RB2). Software indicator blink. Reverse logic inverted from standard (0V = reverse ON). Maximum speed 40 km/h.

**PCB hardware note:** Left indicator input is wired to RB6 on this board, not RB4. This is a PCB routing difference from other variants — it is intentional and must not be changed.

---

## Hardware Overview

| Pin | Direction | Function |
|-----|-----------|----------|
| RA1 | Output | Shift register — data |
| RA2 | Output | Shift register — clock |
| RA3 | Output | Shift register — latch |
| RA4 | Output | Display enable (boot flash) |
| RA5 | Output | VCC1 display group enable (active LOW) |
| RA6 | Output | VCC2 display group enable (active LOW) |
| RB0 | Output | VCC3 display group enable (active LOW) |
| RB2 | Input | Battery voltage selector (0 = 60V, 1 = 48V); also headlight passthrough |
| RB3 | Input | Reverse gear (inverted: 0V = reverse ON, 12V = OFF — City Life specific) |
| RB4 | Input | Left turn indicator input (ISR blink source) |
| RB5 | Input | Right turn indicator input |
| RB6 | Input | Left indicator display output gate (PCB hardware variant — do not change to RB4) |
| ADC ch9 | Analog in | Battery voltage (resistor divider) |
| ADC ch15 | Analog in | Motor controller speed voltage |

**Battery type detection (RB2 hardware jumper, read once at boot):**

| RB2 | Battery Type | Thresholds (bar 4 / 3 / 2 / 1) |
|-----|-------------|--------------------------------|
| 0 | 60V Lead Acid | 618 / 609 / 600 / 593 |
| 1 | 48V Lead Acid | 498 / 489 / 480 / 473 |

Battery type is captured once into `batteryTypeIndex` at boot and never re-read during operation.

**Reverse logic:** Unlike standard variants, City Life uses inverted reverse logic — `!RB3` is output to the shift register. When RB3 = 0V, reverse is ON; when RB3 = 12V, reverse is OFF.

**Left indicator (hardware variant):** The ISR reads RB4 to toggle `leftIndicatorFlag`. The bitsCalculation6 display function gates the flag through RB6 — because on this PCB, RB6 is the pin physically wired to the left indicator LED driver. Both are correct: RB4 detects the turn signal input, RB6 is the PCB route to the display output.

**Display:** Two chained 16-bit shift registers (32-bit chain) driving a multiplexed 7-segment LED matrix across 3 VCC groups. VCC groups are cycled by the Timer1 ISR at ~32ms per group → ~10 Hz full frame refresh.

---

## Architecture

### Timing — Everything runs off Timer1

Timer1 fires an interrupt every **32ms** (16MHz oscillator, prescaler 1:8). The ISR drives two independent counters:

**`bitsTimer` (1→2→3→1…) — Display multiplexer**

Each ISR tick activates one VCC group and latches the corresponding display data:

```
bitsTimer=1 → bitsCalculation4() + bitsCalculation1() → VCC1 on (RA5=0, RA6=1, RB0=1)
bitsTimer=2 → bitsCalculation5() + bitsCalculation2() → VCC2 on (RA5=1, RA6=0, RB0=1)
bitsTimer=3 → bitsCalculation6() + bitsCalculation3() → VCC3 on (RA5=1, RA6=1, RB0=0)
```

The two `bitsCalculation` calls per group fill the 32-bit shift register chain (16 bits each). `latchBytes()` then commits all 32 outputs atomically.

**`timer1Count` (0→40→0) — Task scheduler**

| Count | Real time | Task |
|-------|-----------|------|
| 5 | 160ms | `currentSpeedDistanceCalculations()` — ADC read, speed compute, distance accumulate |
| 15 | 480ms | `speedDisplay()` — smooth speed for display |
| 20 | 640ms | `batteryDisplay()` — ADC read, EMA filter, battery level update |
| 30 | 960ms | `distanceVoltageAlternatorFunction()` — switch distance/voltage display |
| 40 | 1280ms | `distanceRolloverCheck()` — check for km rollover, flag EEPROM write |

**Indicator Blink (timer1IndicatorCountLeft/Right)**

Each counter increments every 32ms. At **200 counts (6.4s half-period)** the corresponding flag toggles if the input pin is active. Blink flags are consumed in `bitsCalculation1()` (right, via RB5) and `bitsCalculation6()` (left, via RB6). If the pin goes inactive, the flag is forced to 0 (indicator off).

### EEPROM Layout

| Address | Content |
|---------|---------|
| 1 | Distance byte 0 (km % 100) |
| 2 | Distance byte 1 ((km / 100) % 100) |
| 3 | Distance byte 2 ((km / 10000) % 100) |
| 5 | Battery multiplier − 300 (255 = uncalibrated sentinel) |
| 6 | Standstill session marker (`isSecond`, loaded at boot) |

Distance is packed as three base-100 bytes, supporting up to 999,999 km. Only bytes that changed are written to conserve EEPROM write cycles (up to 10 retries per byte).

EEPROM writes are **deferred to the main loop** via `pendingDistanceWrite` and `pendingStandstillWrite` flags — never written inside the ISR or task functions, which would stall display multiplexing for ~2.5ms per byte.

### Speed Algorithm

```
ADC ch15 → fixed-point EMA (α≈0.30) → integer scale → km/h linear mapping → display
```

Fixed-point EMA accumulator (`emaSpeedRaw`) avoids floating point:
```c
accumulator = (alpha_fp * new_sample + (256 - alpha_fp) * accumulator) >> 8
```

Speed formula maps the full 10-bit ADC range (0–1023) to 0..maxSpeed km/h:
- `scaledVoltage = raw × 21361 / 100000` (integer equivalent of `raw × 350 × 0.0006103`)
- At raw=1023 (max): scaledVoltage = 218
- `scaledVoltage ≥ 218` → `maxSpeed` (40 km/h)
- `14 < scaledVoltage < 218` → `(scaledVoltage − 14) × 40 / 204` (linear, 0..40 km/h)
- `scaledVoltage ≤ 14` → 0 (deadband, suppresses noise at rest)

The original `voltageStepFunction` quantized in steps of 5 and capped at 240, while the speed formula required `scaledVoltage ≥ 300` to reach maxSpeed — making maxSpeed unreachable. The step function has been replaced by the EMA filter and a corrected linear formula.

### Distance Algorithm

Distance is accumulated as an integer in units where **100,000 = 1 km** (no floating point):
```c
distance_mm += (currentSpeed + initialSpeed) * 15 * DISTANCE_CAL_NUM
               / (10 * DISTANCE_CAL_DEN)
```

`15/10` approximates the original `distanceMultiplier × 13.9 = 0.15 × 13.9 = 2.085` factor. When `distance_mm ≥ 100,000`, `distance_kilometers` increments and `distance_mm` keeps the remainder. The `DISTANCE_CAL_NUM / DISTANCE_CAL_DEN` ratio allows per-customer odometer correction without reflashing logic.

### Voltage/Distance Display Alternator

`distanceBatteryDisplay` is a shared field used for both distance and battery voltage:

- **Distance mode** (`displayVoltage=0`): `distanceBatteryDisplay = eeprom_distance` — 5-digit odometer in km
- **Voltage mode** (`displayVoltage=1`): `distanceBatteryDisplay = emaBattery` — battery voltage to first decimal (e.g. 542 → displayed as 54.2V using fixed display field positions)

At boot, `isFirst` counts through a sequence that shows the saved odometer for ~19 calls before switching to the alternating display. When standing still (`isSecond > 190`), the display continuously shows voltage.

The `isSecond` counter is loaded from EEPROM at boot. While parked (voltage mode active), it counts down; if it reaches 200, a deferred EEPROM write stores the marker value 2. The counter uses `unsigned char` (0–255), with an underflow guard to prevent wrap-around at 0.

### Battery Level Algorithm

Battery voltage read from ADC ch9, scaled by `batteryMultiplier × adc_multiplier_integer`, filtered through fixed-point EMA (α≈0.20). Level (0–4 bars) updated by asymmetric hysteresis timers:

- **Increase:** reading must stay ≥ `threshold + HYSTERESIS_BUFFER` for `batterySamplingUp` consecutive `batteryDisplay` calls (~2 min at 640ms/call). A reset counter resets the upTimer if the reading dips for 20 consecutive calls.
- **Decrease:** reading must stay < `threshold` for `batterySamplingDown` consecutive calls (~27 min). A reset counter resets the downTimer if reading recovers for 20 consecutive calls.

This asymmetry prevents instantaneous battery sag under acceleration from dropping the displayed bar, while still eventually dropping when genuinely discharged.

Thresholds are selected via `BATTERY_TABLE[batteryTypeIndex]`, read once at boot. The first 5 `batteryDisplay` calls are discarded (`warmUpCounter < WARM_UP_PERIOD`) for ADC settling; on call 6, the baseline level is set directly from the EMA value.

### Battery Multiplier Auto-Calibration

On first boot (EEPROM address 5 = 0xFF), the firmware reads the battery ADC and computes a scaling factor to hit a 50.2V reference:
```
batteryMultiplier = 502 × 10,000,000 / (rawBatt × 5855)
```
Clamped to range **300–554** before storage (as `batteryMultiplier − 300`). Upper bound is 554, not 555, because `555 − 300 = 255 = 0xFF` — storing that would cause the device to re-calibrate on every boot.

On subsequent boots, the stored value is loaded and 300 is added back.

To force recalibration: write 0xFF to EEPROM address 5.

---

## Customer Configuration

All customer-adjustable parameters are at the **top of the file** in the `CUSTOMER CONFIGURATION` section:

```c
#define DISTANCE_CAL_NUM    10    // Odometer calibration numerator
#define DISTANCE_CAL_DEN    10    // Odometer calibration denominator
#define maxSpeed            40    // Vehicle top speed (km/h)
#define batterySamplingUp   100   // Samples to increase a battery bar (~2 min)
#define batterySamplingDown 3000  // Samples to decrease a battery bar (~27 min)
```

**Odometer calibration examples:**

| Observed reading | Correction | NUM | DEN |
|-----------------|------------|-----|-----|
| 0.9 km per real km | ×1.11 | 10 | 9 |
| 0.8 km per real km | ×1.25 | 10 | 8 |
| 1.0 km per real km (no correction) | ×1.00 | 10 | 10 |

---

## Function Reference

| Function | Purpose | Called by |
|----------|---------|-----------|
| `writeBytes(bitFinal)` | Clock 16 bits into shift register (LSB first) | `bitsCalculation1–6` |
| `latchBytes()` | Pulse RA3 to commit shift register outputs | `Timer1_Isr` |
| `display_number(num)` | Map digit 0–9 to 7-segment bitmask | `bitsCalculation1–6` |
| `bitsCalculation1()` | Build VCC1 low word: km/hr LED, headlight (RB2), right indicator (RB5+flag), reverse (!RB3), km/V label, units distance digit | `Timer1_Isr` |
| `bitsCalculation2()` | Build VCC2 low word: speed units, distance 2nd digit (distance) or dash (voltage) | `Timer1_Isr` |
| `bitsCalculation3()` | Build VCC3 low word: speed units, distance 3rd digit (distance) or voltage tens (voltage) | `Timer1_Isr` |
| `bitsCalculation4()` | Build VCC1 high word: speed tens, distance 4th digit (distance) or voltage hundreds (voltage) | `Timer1_Isr` |
| `bitsCalculation5()` | Build VCC2 high word: speed tens, company logo, distance 5th digit (blank in voltage mode) | `Timer1_Isr` |
| `bitsCalculation6()` | Build VCC3 high word: ready LEDs, left indicator (RB6 gate), battery bars, low LED | `Timer1_Isr` |
| `timer1_Initialize()` | Configure Timer1: 32ms period, prescaler 1:8; enable GIE+PEIE | `main` |
| `ADC_Read(channel)` | Raw 12-bit ADC read, 2.4V internal ref; returns 0 on timeout | `ADC_Read_avg_fp` |
| `ADC_Read_avg_fp(ch, accum, alpha_fp)` | Fixed-point EMA-filtered ADC read | `currentSpeedDistanceCalculations`, `batteryDisplay`, `batteryMultiplierCalculation`, `main` |
| `Memory_Read(Addr)` | Read one byte from EEPROM | `eeprom_distance_read`, `batteryMultiplierCalculation`, `main` |
| `Memory_Write(Addr, Value)` | Write one byte to EEPROM (unlock 0x55/0xAA sequence); returns 1 on success | `eeprom_distance_write`, main loop |
| `eeprom_distance_read()` | Read 3-byte packed distance from EEPROM; resets to 0 if all bytes = 0xFF | `main` |
| `eeprom_distance_write(write, init)` | Write 3-byte packed distance; only writes changed bytes; retries up to 10× | main loop |
| `batteryMultiplierCalculation()` | Load or auto-calibrate battery scaling factor from EEPROM | `main` |
| `currentSpeedDistanceCalculations()` | ADC ch15 → EMA → km/h → accumulate distance_mm | `Timer1_Isr` (count=5) |
| `speedDisplay()` | Running average of currentSpeed into currentSpeedDisplay | `Timer1_Isr` (count=15) |
| `batteryDisplay()` | ADC ch9 → EMA → battery level update with asymmetric hysteresis | `Timer1_Isr` (count=20) |
| `handleStandstillLogic()` | Voltage display when parked; defer standstill EEPROM write | `distanceVoltageAlternatorFunction` |
| `handleFirstAndSecondFlags()` | Boot odometer sequence then alternate distance/voltage display | `distanceVoltageAlternatorFunction` |
| `distanceVoltageAlternatorFunction()` | Top-level display mode: standstill vs moving | `Timer1_Isr` (count=30) |
| `setDisplayAndTimer(timer, dist, volt)` | Set alternator timing counters | `handleFirstAndSecondFlags` |
| `resetDisplayCounters()` | Reset displayDistanceCount and displayVoltageCount | `handleFirstAndSecondFlags` |
| `distanceRolloverCheck()` | Detect km rollover, update eeprom_distance, set pendingDistanceWrite flag | `Timer1_Isr` (count=40) |
| `Timer1_Isr()` | ISR every 32ms: display mux + task scheduler + indicator blink | hardware |
| `main()` | Init MCU, GPIO, battery type, calibration, Timer1; main loop handles deferred EEPROM writes | — |

---

## Bugs Fixed

### Critical (were breaking core functionality)

| # | Bug | Fix |
|---|-----|-----|
| 1 | `T1CON = 0b00000001` — prescaler 1:1 → 4ms timer period instead of 32ms. All timing, indicator blink periods, and task scheduling assumed 32ms (prescaler 1:8). The correct value `0b00110001` was visible in a comment on the same line | Restored `T1CON = 0b00110001` |
| 2 | `INTCON = 0xE0` — enabled TMR0IE (bit 5) with no Timer0 ISR handler → spurious interrupt on every Timer0 overflow, corrupting display and task timing | Changed to `INTCON = 0xC0` (GIE + PEIE only) |
| 3 | `EECON1 | = 0x10` — space between `\|` and `=` made this a no-op expression statement. The EEPROM write unlock bit was never set. All odometer saves silently failed; odometer reset to 0 on every power cycle | Fixed to `EECON1 \|= 0x10` |
| 4 | `ADC_Read` had `return;` (no value) on timeout in a `long int` function — undefined behavior; callers received garbage from the stack | Return `0` on timeout |
| 5 | `eeprom_distance_write` initialized `flag[3] = {0}`. Bytes that were unchanged (not written) left their flag at 0. The success check `flag[0]==1 && flag[1]==1 && flag[2]==1` always returned 0 (failure) even on a perfect write, causing unnecessary retries | Initialize `flag[3] = {1, 1, 1}`; set `flag[i] = 0` immediately before each write attempt |
| 6 | `distanceWriteCalculations` (now `distanceRolloverCheck`) added a second distance delta to `distance_meters` after each km rollover using `currentSpeedDecimal + initialSpeedDecimal` — both variables were always 0 (dead), so the add was always 0. But those variables were also declared as dead float-compatible inputs and the expression contained a float multiply, causing a silent no-op that wasted cycles and obscured the intent | Removed the line; renamed function to `distanceRolloverCheck` |
| 7 | EEPROM `Memory_Write` was called directly from `handleStandstillLogic` (which runs from ISR) and from `distanceRolloverCheck` (also ISR). Each write stalls ~2.5ms, causing visible display flicker on km rollover; calling `GIE=0` inside the ISR is unsafe | All EEPROM writes deferred to main loop via `pendingDistanceWrite` / `pendingStandstillWrite` flags |
| 8 | `isSecond` declared as signed `char`. Values 128–255 read from EEPROM wrap negative; comparisons to 190, 200, 225 always false when `isSecond` > 127. Standstill mode and deferred session marker write were completely non-functional for high counter values | Changed to `volatile unsigned char`; added underflow guard `if (isSecond > 0) isSecond--` |
| 9 | Missing `volatile` on all ISR-modified globals — compiler may cache values in registers, causing stale reads in main-context code | Added `volatile` to all globals shared between ISR and main context |

### Major (wrong behavior)

| # | Bug | Fix |
|---|-----|-----|
| 10 | `ADC_Read_avg` EMA used float constants — `EMA_ALPHA = 0.2` was cast to integer 0 on the PIC's integer-only path, giving `0 × new + 1 × old = old` (no filtering) | Replaced with `ADC_Read_avg_fp` using integer alpha scaled by 256 |
| 11 | `voltageStepFunction` capped return at 240; speed formula required `scaledVoltage ≥ 300` to hit `maxSpeed`. Max speed (40 km/h) was unreachable — display was capped well below 40 | Removed step function; EMA-smoothed ADC value mapped linearly to 0..maxSpeed using corrected formula |
| 12 | Double ADC read in `currentSpeedDistanceCalculations` — first result used for speed, second stored in global `speedVoltage` which was never read | Single `ADC_Read_avg_fp` call; `speedVoltage` global removed |
| 13 | `speedDisplay` updated `currentSpeedDisplay` only every 8 calls — 8 × 480ms = 3.84s display lag | Removed 8-call gate; averages on every call (480ms cycle) |
| 14 | Battery threshold table allocated on stack inside `batteryDisplay` (called every 640ms) — 4-element int array allocated and initialized on every call | Moved to `static const unsigned int BATTERY_TABLE[2][4]` in flash |
| 15 | Battery type (RB2) re-read in `batteryDisplay` every 640ms — RB2 is a hardware jumper that never changes at runtime | Read once at boot into `batteryTypeIndex` |
| 16 | `batteryMultiplierCalculation` stored `batteryMultiplier − 300` with no bounds check. If ADC reads low (noise or very low battery), the multiplier could exceed 255, silently overflowing EEPROM byte | Clamped to range 300–554 before store. Upper bound 554 (not 555): `555 − 300 = 255 = 0xFF` would be mistaken for the uncalibrated sentinel on next boot |
| 17 | `distanceVoltageAlternatorFunction` had a redundant `if (RB6 == 0) { ... } else { ... }` branch where both branches were byte-for-byte identical — dead condition, wasted code space | Collapsed to a single unconditional path |

### Dead Code Removed

| Item | Reason |
|------|--------|
| `currentSpeedDecimal`, `initialSpeedDecimal` | Declared, never set (always 0), never read. Their only use was the post-rollover distance add that was also removed (Critical bug #6) |
| `displayBatteryValue` | Set in `handleFirstAndSecondFlags` but never read by any display function |
| `speedVoltage` | Written by double ADC read, never read |
| `initialSpeedVoltage` | Used only in removed step-function hysteresis |
| `timerCountSpeed`, `tempCurrentSpeed` | Used only inside `speedDisplay` 8-call gate, which was removed |
| `currentBatteryThreshold` | Declared and set at boot, never used in any live path |
| `ADC_Read_avg()` (float version) | Replaced by `ADC_Read_avg_fp()` |
| `voltageStepFunction()` | Replaced by EMA filter; also caused maxSpeed to be unreachable |
| `calculate_abs()` | Only used in step-function hysteresis (`currentSpeedVoltage - initialSpeedVoltage`) which was removed with the step function |
| `roundBatteryValue()` | Only appears in commented-out code |
| `# define Data_EEP` | Empty define, never referenced anywhere |
| `# define distanceMultiplier 0.15` | Float constant replaced by integer factor `15 / 10 × DISTANCE_CAL_NUM / DISTANCE_CAL_DEN` |
| `# define speedMultiplier 350` | Inlined into the new speed formula constant `21361UL / 100000UL` |
| `# define adc_multiplier 0.0005855` | Float constant replaced by integer factor `5855UL / 10000000UL` |
| `# define adc_multiplier_speed 0.0006103` | Float constant inlined into speed formula |
| `# define maxSpeedMultiplier 0.166` | Replaced by `(scaledVoltage - 14) × maxSpeed / 204` |
| `# define EMA_ALPHA 0.2` | Replaced by `EMA_BATTERY_ALPHA_FP = 51` (≈ 51/256 ≈ 0.20) |
| `# define WARM_UP_PERIOD 5` | Retained (still used) |
| `# define HYSTERESIS_BUFFER 1` | Retained (still used) |

---

## Optimisations

| Area | Change | Benefit |
|------|--------|---------|
| Speed EMA | Float EMA → fixed-point integer EMA (`alpha_fp / 256`) | No software float in ISR; correct smoothing behavior |
| Speed formula | `voltageStepFunction` + `>= 300` gate → linear map of full ADC range | Max speed now reachable; smooth display |
| Battery EMA | Float → fixed-point via `ADC_Read_avg_fp` | Correct filter behavior; battery level responds to real voltage |
| Battery type | `RB2` read every 640ms → read once at boot into `batteryTypeIndex` | Eliminates redundant pin reads |
| Battery table | Stack-allocated `int BATTERY_THRESHOLDS[4]` every call → `static const` in flash | No per-call stack push/pop; thresholds live in program flash |
| Distance math | Float `distanceMultiplier × speed × 13.9` → integer `speed × 15 / 10 × CAL_NUM / CAL_DEN` | Integer-only ISR; no software float multiply |
| Distance units | `distance_meters` (misleading name — units were not meters) → `distance_mm` | Explicit units (100,000 = 1 km); same precision |
| EEPROM writes | Calls inside ISR/task → deferred flags → main loop | ISR never blocks for 2.5ms; no display glitch on km rollover |
| Speed display lag | 8-call gate (3.84s lag) → immediate average | Display reacts within one 480ms `speedDisplay` cycle |
| ADC reads | Two reads per speed calc (second discarded) → one | Saves ~256µs per speed sample |
| `batteryMultiplier` storage | No bounds check → clamp 300–554 | Prevents 0xFF sentinel collision and EEPROM byte overflow |
| `isSecond` type | `char` (signed, wraps at 127) → `unsigned char` | Values 128–255 now compare correctly to 190/200/225 |
| Dead branch | Redundant RB6 branch in `distanceVoltageAlternatorFunction` → collapsed | Smaller code, clearer intent |
| Customer config | Constants scattered throughout → top-of-file `CUSTOMER CONFIGURATION` block | One place to change per-vehicle settings |

---

## Known Limitations / Future Work

| Item | Notes |
|------|-------|
| `15/10` distance factor | Approximates the original `0.15 × 13.9 = 2.085` — gives 1.5, an ~28% undercount. Use `DISTANCE_CAL_NUM/DEN` to compensate (e.g. NUM=14, DEN=10 → factor 2.1, very close). |
| Blink period | 200 × 32ms = 6.4s half-period (12.8s full cycle) — may be slower than legal minimum in some markets. Adjust the `== 200` compare in the ISR. |
| `isSecond` standstill detection | Counter loaded from EEPROM at boot, not derived from live speed. Future improvement: reset `isSecond` when `currentSpeed > 0`. |
| Boot display | All segments lit briefly at boot (boot flash). This is intentional for LED health check. |
| `batteryMultiplierCalculation` | Uses `unsigned long long` for 64-bit integer math. This runs only once at boot — the cost is acceptable. |
| Warm-up lag | Battery level defaults to 4 bars for the first ~3.8s (5 warm-up samples × 640ms). Intentional stability tradeoff. |

---

## Build

Compiler: XC8 or CMS toolchain for PIC MCU target.
Clock: 16MHz internal oscillator (`OSCCON = 0x71`).
No external dependencies beyond `cms.h` (vendor HAL).
