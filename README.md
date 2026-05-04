# City Life v2.1.1 — EV Speedometer Firmware

City Life v2.1.1 is production firmware for the City Life electric vehicle speedometer cluster. It runs on a CMS79F133-family PIC16F-compatible MCU at 16 MHz, uses a Timer1 ISR at approximately 32 ms to schedule all sensor reads and display multiplexing, and supports four battery chemistries (60 V / 48 V x Lead Acid / Lithium) via a two-pin boot-time detection scheme. The firmware accumulates distance in EEPROM across power cycles, shows real-time speed on a multiplexed 7-segment display, and drives left/right indicator blink and a 4-bar battery gauge with hysteresis — all without any floating-point arithmetic.

---

## Hardware Overview

### Pin Assignments

| Pin     | Direction  | Function                                        | Notes                                       |
|---------|------------|-------------------------------------------------|---------------------------------------------|
| RA1     | Output     | Shift-register data (SER)                       | Serial data to 74HC595 chain                |
| RA2     | Output     | Shift-register clock (SRCLK)                    | Rising edge clocks one bit                  |
| RA3     | Output     | Shift-register latch (RCLK)                     | Rising edge latches output                  |
| RA4     | Output     | VCC control (boot display only)                 | Pulled low after boot splash                |
| RA5     | Output     | VCC1 — display group enable                     | Low = active during VCC1 mux cycle          |
| RA6     | Output     | VCC2 — display group enable                     | Low = active during VCC2 mux cycle          |
| RB0     | Output     | VCC3 — display group enable                     | Low = active during VCC3 mux cycle          |
| RB2     | Input      | Battery type bit 1 (pull-up)                    | 0 = 60V variant, 1 = 48V variant            |
| RB3     | Input      | Reverse gear signal                             | Active low — inverted in display bit        |
| RB4     | Input      | Left indicator switch                           | High when indicator stalk is active         |
| RB5     | Input      | Right indicator switch                          | High when indicator stalk is active         |
| RB6     | Input      | Battery type bit 0 (pull-up)                    | 1 = Lead Acid, 0 = Lithium                  |
| AN9     | Analog In  | Battery voltage sense                           | ADC channel 9                               |
| AN15    | Analog In  | Speed sense (motor controller output)           | ADC channel 15                              |

### Battery Type Detection

RB6 and RB2 are read once at boot and combined into `batteryTypeIndex` which selects a row from the flash threshold table.

| RB6 | RB2 | Type          | batteryTypeIndex | Thresholds (ADC counts, bars 4 to 1) |
|-----|-----|---------------|-----------------|--------------------------------------|
| 1   | 0   | 60V Lead Acid | 0               | 618 / 609 / 600 / 593                |
| 1   | 1   | 48V Lead Acid | 1               | 498 / 489 / 480 / 473                |
| 0   | 0   | 60V Lithium   | 2               | 623 / 618 / 610 / 601                |
| 0   | 1   | 48V Lithium   | 3               | 503 / 498 / 490 / 481                |

Formula: `batteryTypeIndex = (RB6 ? 0 : 2) + (RB2 ? 1 : 0)`

---

## Architecture

### Timer1 ISR (~32 ms)

Timer1 fires every approximately 32 ms (prescaler 1:8, 16 MHz, reload 0x05FF). It drives display multiplexing on every interrupt and dispatches heavier tasks through a `timer1Count` scheduler. EEPROM writes are never done inside the ISR; flags are set and consumed in the main loop instead.

| timer1Count | Task                                  | Effective period | Purpose                           |
|-------------|---------------------------------------|-----------------|-----------------------------------|
| 5           | currentSpeedDistanceCalculations      | ~160 ms         | Speed ADC read and distance accrual |
| 15          | speedDisplay                          | ~480 ms         | EMA speed display update          |
| 20          | batteryDisplay                        | ~640 ms         | Battery ADC and level hysteresis  |
| 30          | distanceVoltageAlternatorFunction     | ~960 ms         | km / voltage display toggle       |
| 40 reset    | Set pendingDistanceWrite = 1          | ~1280 ms        | Defer EEPROM km write to main     |

Display multiplexing (bitsTimer 1-2-3) cycles through three VCC groups every 3 interrupts, giving approximately 96 ms frame time and approximately 10 Hz refresh per segment group.

### EEPROM Layout

| Address          | Bytes | Contents                            | Notes                                       |
|------------------|-------|-------------------------------------|---------------------------------------------|
| 1 (eepromAddress)| 1     | Distance low byte (km mod 100)      | Units and tens of km                        |
| 2                | 1     | Distance mid byte (km/100 mod 100)  | Hundreds and thousands                      |
| 3                | 1     | Distance high byte (km/10000 mod 100)| Ten-thousands                              |
| 5 (eepromAddr+4) | 1     | Standstill marker                   | Written as 2 when stopped for >6.4 s        |
| 6 (eepromAddr+5) | 1     | batteryMultiplier minus 300         | 255 = uncalibrated sentinel; triggers recal |

All-0xFF in bytes 1-3 means uninitialized EEPROM; firmware zeroes these on first run.

### Speed Algorithm

The speed sense pin (AN15) is driven by the motor controller as an analog voltage proportional to vehicle speed.

1. Raw 12-bit ADC value is smoothed with a fixed-point EMA (alpha approximately 0.1, implemented as 26/256).
2. Scaled to a voltage proxy: `scaledVoltage = raw * 21361 / 100000`
3. Dead-band check: if scaledVoltage < 14 then speed = 0 (vehicle stationary).
4. Linear map to km/hr: `speed = (scaledVoltage - 14) * 40 / 204`
5. Hard clamp to maxSpeed (40 km/hr).

Constants explanation:
- `21361 / 100000` converts ADC counts to the working voltage proxy units.
- Offset 14 = minimum active threshold (dead zone below approximately 0.8 V equivalent).
- `40 / 204` = maxSpeed / (218 - 14) = full-scale mapping across the active range.

### Distance Algorithm

Distance is accumulated in `distance_meters` (long int) each speed-calculation cycle using the trapezoidal rule:

```
distance_meters += (currentSpeed + initialSpeed) * 2085 / 1000
```

Derivation: distanceMultiplier (0.15) times period factor (13.9 = 500/18/2) approximately equals 2.085. Both speeds are in km/hr; the period is approximately 0.16 s. The factor 2085/1000 approximates the conversion to meters.

When distance_meters exceeds 100000 (= 1 km), the overflow is converted: `distance_kilometers` is incremented, `distance_meters` is reduced by modulo, and the EEPROM is updated (deferred to main loop via flag). There is no double-add — `distance_meters` retains only its sub-km remainder.

### Battery Algorithm

`batteryDisplay()` runs every approximately 640 ms.

1. Raw ADC (AN9) is smoothed by fixed-point EMA (alpha approximately 0.1).
2. The smoothed value (`emaBattery`) is compared against the four thresholds for the selected battery type.
3. A hysteresis timer scheme prevents rapid level changes:
   - `upTimer` accumulates consecutive samples above threshold + HYSTERESIS_BUFFER. When it reaches `batterySamplingUp` (100 samples approximately 64 s), the level increments.
   - `downTimer` accumulates consecutive samples below the current threshold. When it reaches `batterySamplingDown` (3000 samples approximately 32 min), the level decrements.
   - If the reading reverses direction for 20 consecutive samples, the respective timer resets.
4. A warm-up period of 5 samples is discarded; on the 6th sample the baseline is established.

upTimer / downTimer hysteresis summary:

| Direction      | Samples needed | Time at 640ms/sample | Purpose                               |
|----------------|---------------|----------------------|---------------------------------------|
| Up (increase)  | 100           | ~64 s                | Fast response to charge events        |
| Down (decrease)| 3000          | ~32 min              | Slow decay to avoid load-sag drops    |

---

## Customer Configuration

All user-adjustable parameters are `#define` constants at the top of the file.

| Constant              | Default | Unit    | Description                                                    |
|-----------------------|---------|---------|----------------------------------------------------------------|
| batterySamplingDown   | 3000    | samples | Consecutive low readings before dropping a battery bar         |
| batterySamplingUp     | 100     | samples | Consecutive high readings before gaining a battery bar         |
| maxSpeed              | 40      | km/hr   | Hard speed ceiling displayed                                   |
| HYSTERESIS_BUFFER     | 1       | ADC cnt | Extra counts above threshold before battery level increases    |
| WARM_UP_PERIOD        | 5       | samples | Battery samples discarded at boot                              |
| ADC_ALPHA_FP          | 26      | 1/256   | Fixed-point EMA alpha approximately 26/256 = 0.1              |
| speedMultiplier       | 350     | —       | Resistor divider ratio for speed sense (hardware-matched)      |
| NUM_CHANNELS          | 16      | —       | ADC channel array size; increase if more channels added        |

Example: to make the battery level drop faster, reduce `batterySamplingDown` from 3000 to 600 (approximately 6.4 min). To make it more stable, increase it further.

---

## Function Reference

| Function                              | Purpose                                                         | Called by                     |
|---------------------------------------|-----------------------------------------------------------------|-------------------------------|
| calculate_abs(value)                  | Integer absolute value                                          | available utility              |
| writeBytes(bitFinal)                  | Clock 16 bits into shift-register chain (LSB first)             | bitsCalculation1-6             |
| latchBytes()                          | Pulse RCLK to latch shift-register outputs                      | Timer1_Isr                    |
| display_number(num)                   | Return 7-segment encoding for digit 0-9                         | bitsCalculation1-6             |
| bitsCalculation1()                    | Compose VCC1 bits group A: km label, indicators, distance units | Timer1_Isr                    |
| bitsCalculation2()                    | Compose VCC2 bits group A: speed units, distance 2nd digit      | Timer1_Isr                    |
| bitsCalculation3()                    | Compose VCC3 bits group A: speed units, distance 3rd digit      | Timer1_Isr                    |
| bitsCalculation4()                    | Compose VCC1 bits group B: speed tens, distance 4th digit       | Timer1_Isr                    |
| bitsCalculation5()                    | Compose VCC2 bits group B: speed tens, logo, distance 5th digit | Timer1_Isr                    |
| bitsCalculation6()                    | Compose VCC3 bits group B: battery bars, left indicator, ready  | Timer1_Isr                    |
| timer1_Initialize()                   | Configure Timer1 for 32 ms ISR, enable interrupts               | main                          |
| ADC_Read(channel)                     | Raw 12-bit ADC conversion with timeout; returns 0 on timeout    | ADC_Read_avg                  |
| ADC_Read_avg(channel)                 | Fixed-point EMA-smoothed ADC (alpha = 26/256, no float)         | speed, battery functions       |
| Memory_Read(Addr)                     | Read one byte from EEPROM                                       | batteryMultiplierCalculation, eeprom_distance_read |
| Memory_Write(Addr, Value)             | Write one byte to EEPROM with GIE guard and unlock sequence     | eeprom_distance_write, handleStandstillLogic |
| eeprom_distance_read()                | Read 3-byte packed distance from EEPROM                         | main                          |
| eeprom_distance_write(val, init)      | Write 3-byte packed distance; only changed bytes; retry up to 10x | main loop (flag-driven)     |
| currentSpeedDistanceCalculations()    | ADC speed read, integer speed formula, distance accumulation    | Timer1_Isr case 5             |
| speedDisplay()                        | EMA-smooth speed for display; update currentSpeedDisplay        | Timer1_Isr case 15            |
| batteryDisplay()                      | ADC battery read, EMA, hysteresis timers, battery level update  | Timer1_Isr case 20            |
| setDisplayAndTimer(tv, dc, vc)        | Set alternator timer values                                     | handleFirstAndSecondFlags     |
| resetDisplayCounters()                | Reset voltage/distance display counters                         | handleFirstAndSecondFlags     |
| handleStandstillLogic()               | Standstill EEPROM marker; switch to voltage display             | distanceVoltageAlternatorFunction |
| handleFirstAndSecondFlags()           | Boot-time km/voltage alternation sequence                       | distanceVoltageAlternatorFunction |
| distanceVoltageAlternatorFunction()   | Top-level alternator: standstill vs. normal display             | Timer1_Isr case 30            |
| distanceWriteCalculations()           | Roll over distance_meters to km; write EEPROM                   | main loop via pendingDistanceWrite |
| batteryMultiplierCalculation()        | Read or calibrate batteryMultiplier from EEPROM                 | main                          |
| Timer1_Isr()                          | ISR every 32 ms: display mux, indicator blink, task scheduler   | hardware interrupt             |
| main()                                | Init, boot display, battery type detect, main loop              | startup                       |

---

## Bugs Fixed

### Critical

| ID             | Bug                               | Symptom                                                                    | Fix                                                               |
|----------------|-----------------------------------|----------------------------------------------------------------------------|-------------------------------------------------------------------|
| FIX-1          | Timer1 prescaler wrong            | T1CON=0b00000001 = 1:1 prescaler; timer fired 8x too fast; all timing off | T1CON = 0b00110001 (1:8)                                         |
| FIX-2          | EECON1 space syntax bug           | `EECON1 | = 0x10` is a parse error or silent NOP; unlock bit never set; all EEPROM writes silently fail | EECON1 |= 0x10                                    |
| FIX-3          | ADC_Read void return              | bare `return;` in long int function = UB; caller received garbage register value as ADC reading | return 0                                          |
| FIX-6          | EEPROM writes inside ISR          | Memory_Write takes 2.5 ms and disables/re-enables GIE inside an active ISR; display flicker, potential ISR lockup | Set pendingDistanceWrite=1 in ISR; write in main loop |
| FIX-9          | Missing volatile on ISR globals   | Compiler may cache globals in registers; ISR updates invisible to main; stale speed/battery/distance values | volatile added to all ISR-shared globals         |

### Major

| ID                    | Bug                                 | Symptom                                                              | Fix                                                           |
|-----------------------|-------------------------------------|----------------------------------------------------------------------|---------------------------------------------------------------|
| FIX-4                 | EEPROM flag init {0}                | All-zero flags skip the write-success check; EEPROM not written even when bytes changed | flag[3] = {1, 1, 1}; cleared to 0 only before a write attempt |
| FIX-5                 | Distance double-add after rollover  | After km rollover, remaining meters added again; odometer advanced approximately 2x too fast | Removed redundant add; modulo leaves correct remainder       |
| FIX-7                 | Float EMA in ADC_Read_avg           | float on 8-bit PIC = soft-float library; 100+ cycles per multiply; can overflow ISR timing budget | Fixed-point EMA: (26 * raw + 230 * accum) >> 8               |
| FIX-8                 | voltageStepFunction quantization    | Step size 5 introduced +/-5 ADC count jumps in speed; non-monotonic display | Removed; replaced with smooth linear formula                  |
| FIX-10                | isSecond/isFirst signed underflow   | char isSecond decrements below 0; unsigned comparisons like ==200 never trigger after wrap | unsigned char with if (isSecond > 0) isSecond-- guard        |
| FIX-11                | speedDisplay 8-call gate            | Speed display updated only every 8 calls (~3.8 s lag at 480 ms period) | Gate removed; update every call                              |
| FIX-12                | Battery thresholds on stack         | int BATTERY_THRESHOLDS[4] allocated every batteryDisplay call; wastes cycles and RAM | static const BATTERY_TABLE[4][4] in flash                    |
| FIX-13                | Battery pins re-read every call     | RB6/RB2 polled inside batteryDisplay 640 ms; susceptible to glitch mid-call | Read once at boot into batteryTypeIndex                       |
| FIX-15                | batteryMultiplier unbounded         | No clamp; value could write 255 to EEPROM, triggering infinite recalibration loop at next boot | Clamped to [300, 554]                                        |
| FIX-Speed             | Corrected speed formula             | Old formula via voltageStepFunction could never reach maxSpeed; dead zone too wide | New: scaledVoltage = raw*21361/100000; speed = (sv-14)*40/204 |
| FIX-batteryMultiplierCalc | Float battery calibration      | float divide in batteryMultiplierCalculation; pulls in soft-float library | Integer: 502 * 10000000 / (raw * 5855) in unsigned long long  |

### Dead Code Removed

| Item                  | Reason for removal                                              |
|-----------------------|-----------------------------------------------------------------|
| currentSpeedDecimal   | Declared and assigned but never used in any output path        |
| initialSpeedDecimal   | Same — dead variable                                           |
| speedVoltage global   | Assigned from ADC but result never consumed after fix          |
| roundBatteryValue()   | Function defined but never called anywhere                     |
| voltageStepFunction() | Replaced by corrected linear speed formula                     |
| Float ADC_Read_avg    | Replaced by fixed-point version                                |
| EMA_ALPHA float define| Replaced by ADC_ALPHA_FP integer constant                      |
| adc_multiplier defines| Replaced by integer scaling inline in calibration function     |
| maxSpeedMultiplier float | Replaced by integer division in new speed formula           |

---

## Optimisations

| Area                  | Change                                                   | Benefit                                                   |
|-----------------------|----------------------------------------------------------|-----------------------------------------------------------|
| ADC averaging         | Float EMA replaced by (26 * raw + 230 * accum) >> 8      | No soft-float library; runs in ~10 cycles vs ~200         |
| Battery thresholds    | Runtime int array replaced by static const flash table   | Saves 8 bytes RAM per call; data in flash, not stack       |
| Battery type detect   | Per-call RB6/RB2 read replaced by boot-time batteryTypeIndex | Eliminates branch tree in hot 640 ms path; glitch-immune |
| Speed formula         | voltageStepFunction with float scaling replaced by integer linear | Smooth monotonic output; no step boundary jumps     |
| batteryMultiplier calc| Float divide replaced by unsigned long long integer      | Eliminates float library dependency entirely               |
| EEPROM deferral       | ISR write replaced by flag and main-loop write           | ISR exits in bounded time; no display flicker on km events |
| Distance integer math | Float distanceMultiplier * speed * 13.9 replaced by speed * 2085 / 1000 | Pure integer; predictable ISR timing          |
| Speed display lag     | 8-call gate (approximately 3.8 s) removed                | Display reacts within one 480 ms speedDisplay cycle       |

---

## Known Limitations / Future Work

1. **bitsTimer type** — declared as `int`; cycles only 0-3, so `unsigned char` would save a byte. Future: change to `unsigned char`.
2. **handleStandstillLogic direct EEPROM write** — this function still calls Memory_Write directly when called from the ISR-scheduled alternator. Future improvement: defer via `pendingStandstillWrite` fully through to main, not just set and then re-call.
3. **Indicator blink period** — currently fixed at 200 x 32 ms = 6.4 s half-period. Standard automotive blink is approximately 0.5 s. Adjust the `timer1IndicatorCountLeft/Right == 200` comparison to 15 for standard blink.
4. **Speed calibration constants** — 21361, 14, and 204 are empirically derived for the City Life motor controller voltage range. If the throttle output range changes, these three constants must be recalculated together.
5. **EEPROM wear** — every 1 km triggers an EEPROM write. At PIC EEPROM rating of approximately 100000 write cycles per byte, this allows approximately 33000 km before wear risk on the low byte (changed most frequently). Consider write-leveling or skipping writes when distance change is below a threshold.
6. **Distance units** — `distance_meters` is named for clarity but the accumulation constant (2085/1000) already incorporates the 0.15 scaling factor. The unit is effectively scaled meters; 100000 units = 1 km. This is internally consistent but the variable name could mislead future maintainers.

---

## Build

| Item             | Value                                                                  |
|------------------|------------------------------------------------------------------------|
| Compiler         | MPLAB XC8 v2.x or CMS IDE compiler for CMS79F133                      |
| Clock            | 16 MHz internal (OSCCON = 0x71)                                        |
| MCU              | CMS79F133 (PIC16F-compatible, #include cms.h)                         |
| Instruction cycle| 250 ns (4 clocks per instruction at 16 MHz)                            |
| Timer1 ISR       | 32 ms (prescaler 1:8, reload 0x05FF)                                   |
| EEPROM           | Built-in, byte-addressable, via EEADR/EEDAT/EECON1/EECON2             |
| ADC              | 12-bit, 2.4 V internal reference, channel select via ADCON0/ADCON1    |
| Dependencies     | cms.h only — no stdlib, no float library                               |
| Float usage      | None — all arithmetic is integer or fixed-point                        |
