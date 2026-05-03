# Allfine v1.0.5 — EV Speedometer Firmware

PIC16F microcontroller firmware for an Allfine electric vehicle dashboard. Controls a multiplexed 7-segment LED display showing speed, trip odometer, battery level, and battery voltage. Supports four battery types (48V/60V × Lead Acid/Lithium) auto-detected via hardware jumpers. Indicator blink is driven entirely in software (no hardware pass-through). No reverse gear. Maximum speed 30 km/h.

---

## Hardware Overview

| Pin | Direction | Function |
|-----|-----------|----------|
| RA1 | Output | Shift register — data |
| RA2 | Output | Shift register — clock |
| RA3 | Output | Shift register — latch |
| RA5 | Output | VCC1 display group enable (active LOW) |
| RA6 | Output | VCC2 display group enable (active LOW) |
| RB0 | Output | VCC3 display group enable (active LOW) |
| RB2 | Input | Battery chemistry selector (0 = Lithium, 1 = Lead Acid) |
| RB3 | Input | Passed through to fault/status bit (no reverse on this vehicle) |
| RB4 | Input | Left turn indicator input |
| RB5 | Input | Right turn indicator input |
| RB6 | Input | Battery voltage selector (0 = 60V, 1 = 48V) |
| ADC ch9 | Analog in | Battery voltage (resistor divider) |
| ADC ch15 | Analog in | Motor controller speed voltage |

**Battery type detection (RB6, RB2 hardware jumpers):**

| RB6 | RB2 | Battery Type | Level thresholds (after −2 offset) |
|-----|-----|--------------|-------------------------------------|
| 0 | 0 | 60V Lithium | 630 / 623 / 613 / 598 |
| 0 | 1 | 60V Lead Acid | 583 / 563 / 543 / 523 |
| 1 | 0 | 48V Lithium | 510 / 503 / 493 / 478 |
| 1 | 1 | 48V Lead Acid | 461 / 448 / 433 / 418 |

Battery type is read **once at boot** from RB6/RB2 and stored in `batteryVoltageType`. It never changes at run time.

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

Each counter increments every 32ms. At 150 counts (4.8s half-period) the corresponding flag toggles if the input pin is active. The blink flags are consumed directly in `bitsCalculation1()` (right) and `bitsCalculation6()` (left). If the pin goes low, the flag is forced to 0 (indicator off).

### EEPROM Layout

| Address | Content |
|---------|---------|
| 1 | Distance byte 0 (km % 100) |
| 2 | Distance byte 1 ((km / 100) % 100) |
| 3 | Distance byte 2 ((km / 10000) % 100) |
| 5 | Standstill session marker (`isSecond`, loaded at boot) |
| 6 | Battery multiplier − 300 (255 = uncalibrated) |

Distance is packed as three base-100 bytes, supporting up to 999,999 km. Only bytes that changed are written to conserve EEPROM write cycles.

EEPROM writes are **deferred to the main loop** via `pendingDistanceWrite` and `pendingStandstillWrite` flags — never written inside the ISR, which would stall the display for ~2.5ms per byte.

### Speed Algorithm

```
ADC ch15 → fixed-point EMA (α≈0.30) → scale to speed-voltage → km/h linear formula → display
```

Fixed-point EMA accumulator (`emaSpeedRaw`) avoids floating point:
```c
accumulator = (alpha_fp * new_sample + (256 - alpha_fp) * accumulator) >> 8
```

Speed formula: Maps ADC range directly to 0..maxSpeed km/h.
- `scaledVoltage = raw × 14586 / 100000` (integer equivalent of `raw × 0.0006103 × 239`)
- At raw=1023 (max 10-bit): scaledVoltage ≈ 149
- `scaledVoltage ≥ 149` → `maxSpeed` (30 km/h)
- `14 < scaledVoltage < 149` → `(scaledVoltage − 14) × 30 / 135` (linear, 0..30 km/h)
- `scaledVoltage ≤ 14` → 0 (deadband)

The original constants (`speedMultiplier=239`, `maxSpeedMultiplier=0.148`) were calibrated for a voltage range exceeding 10-bit ADC. At max ADC input (1023) the old formula produced scaledVoltage≈149, well below the `≥300` threshold, so `maxSpeed` was unreachable and speed was capped at ~17.6 km/h. The new formula removes those constants and maps the actual ADC range to 0..maxSpeed directly.

### Distance Algorithm

Distance is accumulated in integer units where 100,000 = 1 km (no floating point):
```c
distance_mm += (currentSpeed + initialSpeed) * DIST_K_NUM * DISTANCE_CAL_NUM
               / (DIST_K_DEN * DISTANCE_CAL_DEN)
```

`DIST_K_NUM/DEN = 24/10` approximates the original `0.173 × 13.9 = 2.4047` factor. When `distance_mm ≥ 100,000`, `distance_kilometers` increments and `distance_mm` keeps the remainder. The `DISTANCE_CAL_NUM / DISTANCE_CAL_DEN` ratio allows per-customer odometer correction without reflashing logic.

### Trip Display Logic

At boot, `distanceVoltageAlternatorFunction()` shows the total EEPROM odometer (`eeprom_distance`) for the first 19 calls (~19.2s). After that, `distanceBatteryDisplay` is set to `(currentBattery / 10) × 1000 + trip_distance`, encoding the battery voltage in the thousands position and trip distance in the units position on the same 5-digit field.

Trip distance (`trip_distance`) resets to 0 at 100 km.

### Battery Level Algorithm

Battery voltage read from ADC ch9, scaled by `batteryMultiplier × adc_multiplier`, filtered through a fixed-point EMA (α≈0.20). Level (0–4 bars) is set by `batteryMapping()` using the threshold table for the detected battery type, with a `HYSTERESIS_BUFFER = 4` guard above each threshold. `updateBatteryLevels()` then enforces a maximum step of ±1 bar per update cycle (~1.28s) to suppress rapid flicker under load.

### Battery Multiplier Auto-Calibration

On first boot (EEPROM address 6 = 0xFF), the firmware reads the battery ADC and computes a scaling factor to hit a 50.2V reference. Stored as `batteryMultiplier − 300` in EEPROM (clamped to range 300–554 before storage). On subsequent boots, the stored value is loaded and 300 is added back.

The upper clamp is 554 (not 555) because `555 − 300 = 255 = 0xFF`, which is the "uncalibrated" sentinel — storing it would cause the device to recalibrate on every boot.

To force recalibration: write 0xFF to EEPROM address 6.

---

## Customer Configuration

All customer-adjustable parameters are at the **top of the file** in the `CUSTOMER CONFIGURATION` section:

```c
#define DISTANCE_CAL_NUM    10    // Odometer calibration numerator
#define DISTANCE_CAL_DEN    10    // Odometer calibration denominator
#define maxSpeed            30    // Vehicle top speed (km/h)
#define batterySamplingDelayStill  10  // Samples before battery level update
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
| `roundBatteryValue(batteryValue)` | Round scaled battery reading to nearest integer | `bitsCalculation4`, `bitsCalculation5` |
| `writeBytes(bitFinal)` | Clock 16 bits into shift register (LSB first) | `bitsCalculation1–6` |
| `latchBytes()` | Pulse RA3 to commit shift register outputs | `Timer1_Isr` |
| `display_number(num)` | Map digit 0–9 to 7-segment bitmask | `bitsCalculation1–5` |
| `bitsCalculation1()` | Build VCC1 low word: km/hr LED, indicators, km/V label, distance units digit | `Timer1_Isr` |
| `bitsCalculation2()` | Build VCC2 low word: speed units digit, distance 2nd digit | `Timer1_Isr` |
| `bitsCalculation3()` | Build VCC3 low word: speed units digit, distance 3rd digit | `Timer1_Isr` |
| `bitsCalculation4()` | Build VCC1 high word: speed tens digit, distance 4th digit | `Timer1_Isr` |
| `bitsCalculation5()` | Build VCC2 high word: speed tens digit, company logo, distance 5th digit | `Timer1_Isr` |
| `bitsCalculation6()` | Build VCC3 high word: ready LEDs, left indicator, battery bars, low battery LED | `Timer1_Isr` |
| `timer1_Initialize()` | Configure Timer1: 32ms period, prescaler 1:8, enable interrupts | `main` |
| `ADC_Read(channel)` | Raw 12-bit ADC read, internal ref | `ADC_Read_avg_fp` |
| `ADC_Read_avg_fp(channel, accumulator, alpha_fp)` | Fixed-point EMA-filtered ADC read | `currentSpeedDistanceCalculations`, `batteryDisplay`, `batteryMultiplierCalculation`, `main` |
| `Memory_Read(Addr)` | Read one byte from EEPROM | `eeprom_distance_read`, `batteryMultiplierCalculation`, `main` |
| `Memory_Write(Addr, Value)` | Write one byte to EEPROM (unlock seq 0x55/0xAA) | `eeprom_distance_write`, `batteryMultiplierCalculation`, main loop |
| `eeprom_distance_read()` | Read 3-byte packed distance from EEPROM; reset to 0 if blank | `main` |
| `eeprom_distance_write(write_val, init_val)` | Write 3-byte packed distance; only writes changed bytes; retry up to 10× | main loop |
| `currentSpeedDistanceCalculations()` | ADC read → EMA → km/h → accumulate distance_mm | `Timer1_Isr` (count=5) |
| `speedDisplay()` | Average currentSpeed into display value | `Timer1_Isr` (count=15) |
| `batteryMapping(voltageType, isMovingBin)` | Quantise EMA battery reading to 0–4 bar level with hysteresis | `batteryDisplay` |
| `updateBatteryLevels()` | Step-limit battery bar change to ±1 per update cycle | `batteryDisplay` |
| `batteryDisplay()` | ADC → EMA → battery level update | `Timer1_Isr` (count=20) |
| `handleStandstillLogic()` | Voltage display when parked (isSecond countdown), defer standstill EEPROM write | `distanceVoltageAlternatorFunction` |
| `handleFirstAndSecondFlags()` | Boot odometer display then alternate distance/voltage display | `distanceVoltageAlternatorFunction` |
| `distanceVoltageAlternatorFunction()` | Top-level: standstill vs moving display mode | `Timer1_Isr` (count=30) |
| `distanceRolloverCheck()` | Detect km rollover, update trip distance, set pendingDistanceWrite flag | `Timer1_Isr` (count=40) |
| `batteryMultiplierCalculation()` | Load or auto-calibrate battery scaling factor from EEPROM | `main` |
| `Timer1_Isr()` | ISR every 32ms: drives display multiplex + task scheduler + indicator blink | hardware |
| `main()` | Init MCU, GPIO, battery type, calibration, Timer1, boot display; then main loop with deferred writes | — |

---

## Bugs Fixed

### Critical (were breaking core functionality)

| # | Bug | Fix |
|---|-----|-----|
| 1 | `T1CON = 0b00000001` — prescaler 1:1 → 16ms timer period. All timing assumed 32ms (prescaler 1:8). Correct value `0b00110001` was commented on the same line | Restored `T1CON = 0b00110001` |
| 2 | `INTCON = 0xE0` — TMR0IE enabled with no Timer0 handler → spurious ISR entry every Timer0 overflow | Changed to `INTCON = 0xC0` (GIE + PEIE only) |
| 3 | `EECON1 | = 0x10` — space between `\|` and `=` made this a no-op. EEPROM write unlock bit never set. All odometer saves silently failed | Fixed to `EECON1 \|= 0x10` |
| 4 | `ADC_Read` returned bare `return;` on timeout — undefined behavior, caller received garbage | Return `0` on timeout |
| 5 | `eeprom_distance_write` initialized `flag[3] = {0}`. Unchanged bytes left flags at 0, causing success check to always return failure | Initialize `flag[3] = {1, 1, 1}`; set to 0 only immediately before a write attempt |
| 6 | `distanceWriteCalculations` added to `distance_meters` again after km rollover — double-counting every boundary crossing | Removed redundant add; renamed to `distanceRolloverCheck` |
| 7 | EEPROM writes called directly inside ISR — 2.5ms write stalls display multiplexing, visible flicker; `GIE=0` inside ISR is unsafe | Deferred via `pendingDistanceWrite` / `pendingStandstillWrite` flags; writes happen in `main()` loop |
| 8 | `isSecond` declared as signed `char` — EEPROM values 128–255 wrap to negative; comparisons to 190/200/225 always false, standstill mode broken | Changed to `unsigned char` |
| 9 | Missing `volatile` on all ISR-modified globals — compiler free to cache in registers, causing stale reads in main context | Added `volatile` to all ISR-shared globals |

### Major (wrong behavior)

| # | Bug | Fix |
|---|-----|-----|
| 10 | `ADC_Read_avg` EMA used float constants — fractional part truncated every iteration, filter gave near-raw output | Replaced with fixed-point EMA (`ADC_Read_avg_fp`) |
| 11 | `voltageStepFunction` capped return at 240; speed formula checked `>= 300` — max speed (30 km/h) was unreachable | Removed step function; EMA-smoothed voltage fed directly to formula |
| 12 | Double ADC read in speed calculation — first used, second stored in unused global | Single `ADC_Read_avg_fp` call |
| 13 | `speedDisplay()` updated `currentSpeedDisplay` only every 8 calls (1.92s lag) | Removed gate; averages every call (480ms cycle) |
| 14 | Battery type (RB6) re-read in `batteryDisplay()` every 640ms — hardware jumper, never changes at run time | Read once at boot into `batteryVoltageType` |
| 15 | `batteryMultiplierCalculation` stored `batteryMultiplier − 300` with no bounds check — silent overflow if ADC reads low | Clamped to 300–555 before store |
| 16 | `eeprom_distance_write` parameter type was `long long int` — 64-bit arithmetic on an 8-bit PIC wastes stack | Changed to `unsigned long int` |

### Dead Code Removed

| Item | Reason |
|------|--------|
| `voltageStepFunction()` | Replaced by EMA smoothing; also capped max speed at 240, preventing `maxSpeed` from being reached |
| `ADC_Read_avg()` (float version) | Replaced by `ADC_Read_avg_fp()` |
| `speedVoltage` global | Written by double read in speed calc, never read |
| `initialSpeedVoltage` global | Used only in removed step-function hysteresis |
| `timerCountSpeed`, `tempCurrentSpeed` | Dead after speedDisplay 8-call gate removed |
| `batteryLevelFlag`, `batteryLevelFlag2` | Declared and set, never read |
| `batteryDecreaseVoltageFlag` | Set to constant, never read |
| `displayBatteryValue` | Declared, never written in active code |
| `delayCounter` | Declared static, never used |
| `distanceVoltageTimer`, `displayVoltageCount`, `displayDistanceCount` | Used only in `setDisplayAndTimer`/`resetDisplayCounters` which are never called |
| `isFirst` | Declared and initialised to 1, never read or written again — removed |
| `calculate_abs()` | Function defined but never called — removed |
| `#define speedMultiplier 239` | Superseded by new speed formula using literal `14586UL/100000UL` — removed |
| `setDisplayAndTimer()`, `resetDisplayCounters()` | Never called from any active code path |
| `# define Data_EEP` | Empty define, never referenced |
| `# define distanceMultiplier` | Float constant, replaced by `DIST_K_NUM`/`DIST_K_DEN` |
| `# define maxSpeedMultiplier` | Replaced by literal 148/1000 in speed formula |
| `# define EMA_ALPHA 0.2` | Replaced by `EMA_BATTERY_ALPHA_FP = 51` |
| `# define adc_multiplier` | Float constant, inlined as integer factor |
| `# define adc_multiplier_speed` | Float constant, inlined as integer factor |
| `# define batteryDecreaseVoltageValue` | Only used to init dead variable |
| `# define DELAY_THRESHOLD` | Used only for dead `delayCounter` |
| `# define speedVoltageThreshold` | Used only in dead `isMovingBin` path |

---

## Optimisations

| Area | Change | Benefit |
|------|--------|---------|
| **Speed EMA** | Float EMA → fixed-point integer EMA (`alpha_fp / 256`) | No software float multiply in ISR; correct smoothing |
| **Speed step function** | Removed `voltageStepFunction` (5V quantization) | Smooth display; max speed now reachable |
| **Battery EMA** | Float → fixed-point | Correct filter behavior; battery level responds to real voltage |
| **Battery type** | RB6 read every `batteryDisplay` call → read once at boot | Removes redundant pin reads ~20× per second |
| **Distance math** | Float `distanceMultiplier × speed × 13.9` → integer `speed × DIST_K_NUM / DIST_K_DEN` | Integer-only ISR path; no software float |
| **Distance units** | Opaque `distance_meters` (not actually meters) → `distance_mm` | Explicit units, identical precision |
| **EEPROM writes** | Writes inside ISR → deferred flag → main loop | ISR never blocks for 2.5ms; no display flicker on km rollover |
| **Speed display lag** | 8-call gate (1.92s) → immediate average | Display reacts within one 480ms `speedDisplay` cycle |
| **ADC reads** | Two reads per speed calc (second discarded) → one | Saves ~256µs per speed sample in ISR |
| **Customer config** | Constants scattered throughout code → top-of-file `CUSTOMER CONFIGURATION` block | One place to change per-vehicle settings |
| **Odometer calibration** | Hardcoded scale factor → `DISTANCE_CAL_NUM/DEN` ratio | Per-customer correction without logic changes |
| **batteryMultiplier bounds** | No-op unlimited store → clamp 300–555 | Prevents EEPROM corruption on low-voltage first boot |

---

## Known Limitations / Future Work

| Item | Notes |
|------|-------|
| `DIST_K = 24/10` approximation | Approximates 2.4047 — accumulates ~0.2% error per km. Use `DISTANCE_CAL_NUM/DEN` to compensate. |
| Boot display lag | Battery level defaults to 4 bars for the first ~3.8s (6 warm-up samples × 640ms). Intentional stability tradeoff. |
| Standstill detection | Uses EEPROM-persisted `isSecond` counter loaded at boot, not live speed. Future improvement: derive from `currentSpeed == 0`. |
| Trip display encoding | `distanceBatteryDisplay = (currentBattery/10)*1000 + trip_distance` mixes voltage and distance in one integer — relies on display field layout being understood by the reader. |
| Indicator blink period | 150 × 32ms = 4.8s half-period (9.6s full cycle) — may be slower than legal minimum in some markets. Adjust by changing the `== 150` compare in the ISR. |
| Speed formula constants | `speedMultiplier` (239) and `maxSpeedMultiplier` (0.148) defines removed — they assumed a speed-voltage range exceeding 10-bit ADC. The formula now maps the full 10-bit ADC range (0–1023) directly to 0..maxSpeed km/h. |
| batteryMultiplierCalculation | Float arithmetic replaced with 64-bit integer (`unsigned long long`). This runs once at boot only; 64-bit cost is acceptable. |

---

## Build

Compiler: XC8 or CMS toolchain for PIC16F target.  
Clock: 16MHz internal oscillator (`OSCCON = 0x71`).  
No external dependencies beyond `cms.h` (vendor HAL).
