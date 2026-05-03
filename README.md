# Saarthak v1.0.1 — EV Speedometer Firmware

PIC16F microcontroller firmware for an electric vehicle dashboard. Controls a multiplexed 7-segment LED display showing speed, odometer, battery level, and battery voltage. Supports four battery types (48V/60V × Lead Acid/Lithium) auto-detected via hardware jumpers.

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
| RB2 | Input | Headlight status + battery type selector |
| RB3 | Input | Reverse gear indicator |
| RB4 | Input | Left turn indicator |
| RB5 | Input | Right turn indicator |
| RB6 | Input | Battery type selector |
| ADC ch9 | Analog in | Battery voltage (resistor divider) |
| ADC ch15 | Analog in | Motor controller speed voltage |

**Battery type detection (RB2, RB6 hardware jumpers):**

| RB2 | RB6 | Battery Type |
|-----|-----|-------------|
| 1 | 1 | 48V Lead Acid |
| 0 | 1 | 60V Lead Acid |
| 1 | 0 | 48V Lithium |
| 0 | 0 | 60V Lithium |

**Display:** Two chained 16-bit shift registers (32-bit chain) driving a multiplexed 7-segment LED matrix across 3 VCC groups. VCC groups are cycled by the Timer1 ISR at ~32ms per group → ~10Hz full frame refresh.

---

## Architecture

### Timing — Everything runs off Timer1

Timer1 fires an interrupt every **32ms** (16MHz oscillator, prescaler 1:8). The ISR drives two independent counters:

**`bitsTimer` (1→2→3→1…) — Display multiplexer**

Each ISR tick activates one VCC group and latches the corresponding display data:

```
bitsTimer=1 → bitsCalculation4() + bitsCalculation1() → VCC1 on (RA5=0)
bitsTimer=2 → bitsCalculation5() + bitsCalculation2() → VCC2 on (RA6=0)
bitsTimer=3 → bitsCalculation6() + bitsCalculation3() → VCC3 on (RB0=0)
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

### EEPROM Layout

| Address | Content |
|---------|---------|
| 1 | Distance byte 0 (km % 100) |
| 2 | Distance byte 1 ((km / 100) % 100) |
| 3 | Distance byte 2 ((km / 10000) % 100) |
| 5 | Battery multiplier − 300 (255 = uncalibrated) |
| 6 | Standstill session marker |

Distance is packed as three base-100 bytes, supporting up to 999,999 km. Only bytes that changed are written to conserve EEPROM write cycles.

EEPROM writes are **deferred to the main loop** via `pendingDistanceWrite` and `pendingStandstillWrite` flags — never written inside the ISR, which would stall the display.

### Speed Algorithm

```
ADC ch15 → fixed-point EMA (α≈0.30) → scale to speed-voltage → km/h linear formula → zero deadband → display
```

Fixed-point EMA accumulator (`emaSpeedRaw`) scaled ×256 to preserve fractional precision without floating point:
```c
accumulator = (alpha_fp * new_sample + (256 - alpha_fp) * accumulator) >> 8
```

Speed formula: `km/h = (speedVoltage - 30) × 0.165` for voltages 30–300. Above 300 → `maxSpeed`.

Zero deadband: speeds below `SPEED_ZERO_DEADBAND` (5 km/h) are displayed as 0 to suppress noise at rest.

### Distance Algorithm

Distance is accumulated in **millimeters** (integer, no floating point):
```c
delta_mm = (currentSpeed + initialSpeed) * DIST_K / 2
delta_mm = delta_mm * DISTANCE_CAL_NUM / DISTANCE_CAL_DEN   // customer calibration
distance_mm += delta_mm
```

When `distance_mm ≥ 1,000,000` (= 1 km), `distance_kilometers` increments and `distance_mm` keeps the remainder. The `DISTANCE_CAL_NUM / DISTANCE_CAL_DEN` ratio allows per-customer odometer correction without reflashing logic.

### Battery Level Algorithm

Battery voltage read from ADC ch9, scaled by `adc_multiplier × batteryMultiplier`, filtered through a fixed-point EMA (α≈0.20). Level (0–4 bars) updated via asymmetric hysteresis timers:

- **Increase** (faster): reading must stay above `threshold + HYSTERESIS_BUFFER` for `batterySamplingUp` consecutive samples (~2 min)
- **Decrease** (slower): reading must stay below `threshold − HYSTERESIS_BUFFER_DOWN` for `batterySamplingDown` consecutive samples (~27 min)

Asymmetry prevents battery sag under acceleration load from dropping the displayed bar.

Thresholds are selected at boot from a 4×4 const table indexed by `batteryTypeIndex` (derived once from RB2/RB6 jumpers).

### Battery Multiplier Auto-Calibration

On first boot (EEPROM address 5 = 0xFF), the firmware reads the battery ADC and computes a scaling factor to hit a 50.2V reference. Stored as `batteryMultiplier − 300` in EEPROM (range 300–555). On subsequent boots, the stored value is loaded. This compensates for resistor divider tolerance variation between units.

To force recalibration: write 0xFF to EEPROM address 5.

---

## Customer Configuration

All customer-adjustable parameters are at the **top of the file** in the `CUSTOMER CONFIGURATION` section:

```c
#define DISTANCE_CAL_NUM    10    // Odometer calibration numerator
#define DISTANCE_CAL_DEN    10    // Odometer calibration denominator
#define maxSpeed            45    // Vehicle top speed (km/h)
#define batterySamplingUp   100   // Samples to increase a battery bar (~2 min)
#define batterySamplingDown 1300  // Samples to decrease a battery bar (~27 min)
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
| `calculate_abs(value)` | Integer absolute value | `currentSpeedDistanceCalculations` |
| `writeBytes(bitFinal)` | Clock 16 bits into shift register (LSB first) | `bitsCalculation1–6` |
| `latchBytes()` | Pulse RA3 to commit shift register outputs | `Timer1_Isr` |
| `display_number(num)` | Map digit 0–9 to 7-segment bitmask | `bitsCalculation1–5` |
| `bitsCalculation1()` | Build VCC1 low word: km/hr LED, headlight, indicators, km/V label, distance units digit | `Timer1_Isr` |
| `bitsCalculation2()` | Build VCC2 low word: speed units digit, distance 2nd digit | `Timer1_Isr` |
| `bitsCalculation3()` | Build VCC3 low word: speed units digit, distance 3rd digit | `Timer1_Isr` |
| `bitsCalculation4()` | Build VCC1 high word: speed tens digit, distance 4th digit | `Timer1_Isr` |
| `bitsCalculation5()` | Build VCC2 high word: speed tens digit, company logo, distance 5th digit | `Timer1_Isr` |
| `bitsCalculation6()` | Build VCC3 high word: ready LEDs, left indicator, battery bars, low battery LED | `Timer1_Isr` |
| `timer1_Initialize()` | Configure Timer1: 32ms period, prescaler 1:8, enable interrupts | `main` |
| `ADC_Read(channel)` | Raw 12-bit ADC read, 2.4V internal ref, ~256µs conversion | `ADC_Read_avg_fp` |
| `ADC_Read_avg_fp(channel, accumulator, alpha_fp)` | Fixed-point EMA-filtered ADC read | `currentSpeedDistanceCalculations`, `batteryDisplay`, `batteryMultiplierCalculation`, `main` |
| `Memory_Read(Addr)` | Read one byte from EEPROM | `eeprom_distance_read`, `batteryMultiplierCalculation`, `main` |
| `Memory_Write(Addr, Value)` | Write one byte to EEPROM (unlock seq 0x55/0xAA) | `eeprom_distance_write`, `batteryMultiplierCalculation`, main loop |
| `eeprom_distance_read()` | Read 3-byte packed distance from EEPROM; reset to 0 if blank | `main` |
| `eeprom_distance_write(write_val, init_val)` | Write 3-byte packed distance; only writes changed bytes; retry up to 10× | main loop |
| `currentSpeedDistanceCalculations()` | ADC read → EMA → km/h → accumulate distance_mm | `Timer1_Isr` (count=5) |
| `speedDisplay()` | Average currentSpeed into display value | `Timer1_Isr` (count=15) |
| `batteryDisplay()` | ADC → EMA → hysteresis timers → batteryLevel | `Timer1_Isr` (count=20) |
| `setDisplayAndTimer(timer, dist, volt)` | Set display alternator timing | `handleFirstAndSecondFlags` |
| `resetDisplayCounters()` | Reset display cycle counters | `handleFirstAndSecondFlags` |
| `handleStandstillLogic()` | Voltage display when parked (isSecond countdown) | `distanceVoltageAlternatorFunction` |
| `handleFirstAndSecondFlags()` | Alternate distance/voltage with timing counters | `distanceVoltageAlternatorFunction` |
| `distanceVoltageAlternatorFunction()` | Top-level: standstill vs moving display mode | `Timer1_Isr` (count=30) |
| `distanceRolloverCheck()` | Detect km rollover, set pendingDistanceWrite flag | `Timer1_Isr` (count=40) |
| `batteryMultiplierCalculation()` | Load or auto-calibrate battery scaling factor from EEPROM | `main` |
| `Timer1_Isr()` | ISR every 32ms: drives display multiplex + task scheduler | hardware |
| `main()` | Init MCU, GPIO, calibration, Timer1, boot display; then main loop | — |

---

## Bugs Fixed

### Critical (were breaking core functionality)

| # | Bug | Fix |
|---|-----|-----|
| 1 | `isSecond` declared as signed `char` — EEPROM values 128–255 wrapped to negative, comparisons to 190/200/225 always false, entire standstill mode broken | Changed to `unsigned char` |
| 2 | `T1CON = 0b00000001` — prescaler 1:1 → 16ms timer period. All timing code assumed 32ms (prescaler 1:8). Correct value `0b00110001` was literally sitting commented out on the same line | Restored `T1CON = 0b00110001` |
| 3 | `ADC_Read` returned bare `return;` (no value) on timeout — undefined behavior, caller received garbage register contents as ADC reading | Return `0` on timeout |
| 4 | `EECON1 | = 0x10` — space between `\|` and `=` made this a no-op. EEPROM write unlock bit never set. All odometer saves silently failed | Fixed to `EECON1 \|= 0x10` |
| 5 | `eeprom_distance_write` initialized `flag[3] = {0}`. Unchanged bytes left flags at 0, causing success check to return failure. Odometer not written even when it should be | Initialize `flag[3] = {1, 1, 1}`; set to 0 only before a write attempt |
| 6 | `distanceWriteCalculations` added distance again after km rollover modulo — double-counting every time the odometer crossed a km boundary | Removed redundant distance add; renamed to `distanceRolloverCheck` |
| 7 | EEPROM writes called directly inside ISR (`handleStandstillLogic`, `distanceWriteCalculations`) — 2.5ms write blocks display multiplexing → visible flicker; also called `GIE=0` inside an ISR | Deferred via `pendingDistanceWrite` / `pendingStandstillWrite` flags; actual writes happen in `main()` loop |
| 8 | `voltageStepFunction` capped return at 240; speed formula checked `>= 300` for max speed — max speed was unreachable, `maxSpeed = 45` was never displayed | Removed step function; EMA-smoothed voltage now reaches 300+ |
| 9 | Missing `volatile` on all ISR-modified globals — compiler free to cache in registers, causing stale reads | Added `volatile` to all ISR-shared globals |

### Major (wrong behavior)

| # | Bug | Fix |
|---|-----|-----|
| 10 | `ADC_Read_avg` EMA used float constants with integer accumulator — fractional part truncated every iteration, filter gave near-raw output | Replaced with fixed-point EMA (`ADC_Read_avg_fp`) |
| 11 | Double ADC read in speed calc — first result used, second stored in unused global `speedVoltage` | Single read using `ADC_Read_avg_fp` |
| 12 | `speedDisplay` only updated `currentSpeedDisplay` every 8 calls (1.92s lag) | Updates every call |
| 13 | `BATTERY_THRESHOLDS[4]` stack-allocated inside `batteryDisplay` on every call | Moved to `static const BATTERY_TABLE[4][4]` — allocated once in flash |
| 14 | Battery type (RB2/RB6) read inside `batteryDisplay` on every call — those are hardware jumpers, never change | Derived once at boot, stored in `batteryTypeIndex` |
| 15 | `batteryMultiplierCalculation` stored `batteryMultiplier − 300` in EEPROM (`unsigned char`) with no bounds check — overflow silent | Clamped to 300–555 before store |
| 16 | `TMR0IE` enabled in `INTCON = 0xE0` with no Timer0 handler — spurious ISR entries | Changed to `INTCON = 0xC0` |
| 17 | `isFirst` declared as `signed char`, incremented past 127 — undefined behavior overflow | Changed to `unsigned char` |
| 18 | `eeprom_distance_write` took `long long int` parameters — 64-bit on a PIC wastes stack | Changed to `unsigned long int` |

### Dead Code Removed

| Item | Reason |
|------|--------|
| `roundBatteryValue()` | Defined but never called anywhere |
| `voltageStepFunction()` | Replaced by EMA smoothing |
| `ADC_Read_avg()` | Replaced by `ADC_Read_avg_fp()` |
| `leftIndicatorFlag`, `rightIndicatorFlag` | Declared, never read or written |
| `currentBatteryThreshold` | Set but never used |
| `speedVoltage` (global) | Written in speed calc, never read |
| `initialSpeedVoltage` | Part of removed step-function hysteresis |
| `# define Data_EEP` | Empty define, never referenced |
| `# define maxSpeedVoltage 340` | Defined but speed formula hardcoded 300 |
| `# define maxSpeedMultiplier` | Replaced by literal in formula |
| `# define EMA_ALPHA 0.2` | Replaced by `EMA_ALPHA_FP = 51` |
| `# define distanceMultiplier` | Replaced by `DIST_K` |

---

## Optimisations

| Area | Change | Benefit |
|------|--------|---------|
| **Speed EMA** | Float EMA → fixed-point integer EMA (`alpha_fp / 256`) | No software float multiply in ISR; correct smoothing |
| **Speed step function** | Removed `voltageStepFunction` (5V quantization) | Smooth display; no step-boundary jumps |
| **Battery EMA** | Same fix — float → fixed-point | Correct filter behavior; battery level responds to real voltage |
| **Battery table** | Stack-allocated local array → `static const` flash array | Eliminates per-call stack allocation; one lookup |
| **Battery type** | RB2/RB6 read every `batteryDisplay` call → read once at boot | Removes redundant pin reads 20× per second |
| **Distance math** | Float `distanceMultiplier × speed × 13.9` → integer `speed × DIST_K` | Integer-only ISR path; no software float |
| **Distance units** | Opaque "distance_meters" (not actually meters) → `distance_mm` in millimeters | Explicit units, same precision |
| **EEPROM writes** | Writes inside ISR → deferred flag → main loop | ISR never blocks for 2.5ms; no display flicker on km rollover |
| **Speed display lag** | 8-call gate (1.92s) → immediate average | Display reacts within one 480ms `speedDisplay` cycle |
| **ADC reads** | Two reads per speed calc (second discarded) → one | Saves ~256µs per speed sample in ISR |
| **Customer config** | Constants scattered in code → top-of-file `CUSTOMER CONFIGURATION` block | One place to change per-vehicle settings |
| **Odometer calibration** | Hardcoded 0.9× error baked into constant → `DISTANCE_CAL_NUM/DEN` ratio | Per-customer correction without logic changes |

---

## Known Limitations / Future Work

| Item | Notes |
|------|-------|
| Indicator blink | `timer1IndicatorCountLeft/Right` increment but blink output logic not implemented. Indicators pass through RB4/RB5 directly. |
| Boot display lag | Battery level defaults to 4 bars for first ~3.2s (5 warm-up samples × 640ms). Intentional stability tradeoff. |
| Float in boot calibration | `batteryMultiplierCalculation` uses one float divide — acceptable since it runs once at boot only. |
| `DIST_K = 22` approximation | Approximate of 22.22 — accumulates ~0.9% error per km. Use `DISTANCE_CAL_NUM/DEN` to compensate. |
| Standstill detection | Currently uses EEPROM-persisted `isSecond` counter, not live speed. Future improvement: derive from `currentSpeed == 0`. |

---

## Build

Compiler: XC8 or CMS toolchain for PIC16F target.  
Clock: 16MHz internal oscillator (`OSCCON = 0x71`).  
No external dependencies beyond `cms.h` (vendor HAL).
