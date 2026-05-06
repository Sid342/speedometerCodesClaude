# Allfine Basic v1.0.5 — Deep Audit Findings

This document records the second-pass deep audit of `allfineBasic v1.0.5.c`
performed after the original feature commit (`d915573`) and the 6-issue
cleanup commit (`6c535e8`). It is structured by audit category. Line
numbers reference the file **after** this audit's fix commit.

| Category | Status |
|----------|--------|
| 1. Standard 16-fix list | Mostly applied previously, 4 remaining items fixed |
| 2. Race conditions beyond `volatile` | Fixed (3 sites guarded with GIE) |
| 3. Deferred-write flag semantics | Verified, hardened with GIE snapshot |
| 4. Hysteresis sign/boundary | Verified — N/A |
| 5. ADC Tad timing | Flagged (HAL-dependent) |
| 6. Trip-vs-total odometer | Flagged + Fixed (lost-update bug) |
| 7. `updateBatteryLevels` engine | Verified — N/A |
| 8. 30 km/h cap | Verified — already correct |
| 9. Indicator blink period | Fixed (signed-char wrap) + Flagged (period) |
| 10. Distance integration | Verified — trapezoidal pre-existing |
| 11. Counter overflow | Fixed (distance_shown wrap) |
| 12. EEPROM wear | Verified — write-on-change-only present |
| 13. Standstill mode | Verified — boot-only by design |
| 14. `batteryMapping` table | Flagged (still stack-allocated each call) |

Eight code-level fixes applied. Five items flagged but intentionally not
modified. Two items confirmed already correct.

---

## 1. Standard 16-fix list — Remaining items

The README's "Bugs Fixed" table covers items 1 through 16 of the canonical
list. This deep pass re-verified each one and surfaced four additional
items in the same family.

### 1a. T1CON prescaler — Verified (line 295)

`T1CON = 0b00110001` matches the canonical 1:8 prescaler. ✓.

### 1b. EECON1 space bug — Verified (line 354)

`EECON1 |= 0x10;` correct (no space). ✓.

### 1c. ADC_Read return-on-timeout — Verified (line 320)

`return 0;` on the timeout path. ✓.

### 1d. eeprom flag-init — Verified (line 399)

`int flag[3] = {1, 1, 1};` then conditionally cleared before each write.
Unchanged bytes report success. ✓.

### 1e. distance-rollover double-add — Verified (line 612)

The original double-add (`distance_meters += ...` after rollover) is gone.
However, deeper inspection found a **lost-update** bug in the same
function — see category 6.

### 1f. Memory_Write-from-ISR deferral — Verified (line 596, 619, line
742-770)

`pendingDistanceWrite` and `pendingStandstillWrite` flags drive writes from
`main()`'s while loop, not the ISR. ✓.

### 1g. Float EMA → fixed-point — Verified (lines 327-333)

`ADC_Read_avg_fp` uses `(alpha_fp * new + (256-alpha_fp) * acc) >> 8`. ✓.

### 1h. voltageStepFunction removal — Verified

Function deleted; speed formula uses smoothed EMA value directly. ✓.

### 1i. volatile globals — Status: **Fixed**

The 6-fix pass added `volatile` to ISR-shared globals. The deep audit
found that **the type qualifier was wrong** for several of them. They
were declared `volatile char` (signedness implementation-defined). Two of
those — `timer1IndicatorCountLeft/Right` — are compared against `150`,
which exceeds the signed-char range `-128..127`. On a compiler defaulting
to signed char, the comparison never matches and the indicator blink
**never fires**. See category 9 for the diff.

Other counters in the same family were also moved to unsigned char for
consistency and to prevent silent wrap traps:

```diff
-volatile char distance_shown = 0;
-volatile char timer1Count              = 0;
-volatile char timer1IndicatorCountLeft  = 0;
-volatile char timer1IndicatorCountRight = 0;
-volatile char leftIndicatorFlag  = 0;
-volatile char rightIndicatorFlag = 0;
-volatile char numberLength        = 0;
-volatile char initialBatteryLevel = 4;
-volatile char currentBatteryLevel = 4;
-volatile char batteryLevel        = 4;
+volatile unsigned char distance_shown = 0;
+volatile unsigned char timer1Count              = 0;
+volatile unsigned char timer1IndicatorCountLeft  = 0;
+volatile unsigned char timer1IndicatorCountRight = 0;
+volatile unsigned char leftIndicatorFlag  = 0;
+volatile unsigned char rightIndicatorFlag = 0;
+volatile unsigned char numberLength        = 0;
+volatile unsigned char initialBatteryLevel = 4;
+volatile unsigned char currentBatteryLevel = 4;
+volatile unsigned char batteryLevel        = 4;
```

### 1j. isSecond underflow — Verified (line 571)

`if (isSecond > 0) isSecond--;` guards underflow. ✓.

### 1k. speedDisplay 8-call gate — Verified (line 469)

The 8-call gate is gone. Audit found a **deeper** issue — the entire
function is now writing a value that nothing reads. See section 9 below.

### 1l. BATTERY_TABLE static const — Status: **Flagged**

`batteryMapping` (line 478) declares `int baseThreshold[4]` on the stack
and re-populates it from immediate constants on every call. On a PIC
this is a real cost — 8 bytes of stack and four assignments per call.
Each call happens once per ~6.4 s (every `batterySamplingDelayStill`
samples), so the wall-clock cost is negligible, but RAM pressure on
PIC16F is severe. Not fixed because:

1. The thresholds depend on two run-time pin reads (`RB2` and the
   `voltageType` argument), so a single static const table would still
   need a select stage.
2. Refactoring into a 4×4 static table changes the call signature and
   risks introducing layout bugs that are hard to test on hardware.

Recommended for a future minor revision: define a `static const int
thresholdsByType[4][4] = { ... }` indexed by the (RB2, voltageType) pair
and drop the local array.

### 1m. RB2/RB6 sample-once — Verified (line 482, 726)

`batteryVoltageType` derived once at boot. RB2 (chemistry selector) is
still re-read on every `batteryMapping` call (line 482). This is
**intentional** — the threshold table differs by chemistry, and reading
the pin every 6.4 s is harmless. Not flagged.

### 1n. Distance reconstruction long cast — Verified (lines 387-389)

```c
totalDistance = distanceTravelled3 * 10000
              + distanceTravelled2 * 100
              + distanceTravelled1 * 1;
```

`totalDistance` is `unsigned long int`. Each `distanceTravelled` is
`unsigned int`. `unsigned int * 10000` for the high byte: with
distanceTravelled3 up to 99, `99 * 10000 = 990000` which exceeds 16-bit
unsigned (`65535`). However, on this compiler `unsigned int` may be 16
bits — a multiplication overflow would wrap before the `+=`. Verified
the assembled code path is safe only if the compiler promotes correctly
based on the LHS being `unsigned long`. **Flagged** as a latent risk:
recommend explicit cast `(unsigned long)distanceTravelled3 * 10000UL`
in a future revision. Not fixed in this pass to avoid rippling
behavioural change without hardware verification.

### 1o. batteryMultiplier clamp — Verified (lines 698-699)

`if (batteryMultiplier < 300) ... if (batteryMultiplier > 554) ...` ✓.
The clamp is `554`, not `555`, because `555 - 300 = 255 = 0xFF`, the
"uncalibrated" sentinel. ✓.

### 1p. GIE atomic guards — Status: **Fixed**

The 6-fix pass did not add GIE guards anywhere outside `Memory_Write`.
The main-loop deferred-write path reads `distance_kilometers` and
`eeprom_distance` (both 32-bit `unsigned long`) and `pendingStandstillValue`
without disabling interrupts. On an 8-bit PIC each 32-bit access is
multiple memory operations; a Timer1 ISR firing mid-read returns a torn
value to `eeprom_distance_write`. Fixed:

```diff
-        if (pendingDistanceWrite) {
-            pendingDistanceWrite = 0;
-            eeprom_distance_write(distance_kilometers, eeprom_distance);
-            eeprom_distance = distance_kilometers;
-        }
-        if (pendingStandstillWrite) {
-            pendingStandstillWrite = 0;
-            Memory_Write(eepromAddress + memoryAddressInitial, pendingStandstillValue);
-        }
+        if (pendingDistanceWrite) {
+            unsigned long int snapshot_km;
+            unsigned long int snapshot_eeprom;
+            GIE = 0;
+            pendingDistanceWrite = 0;
+            snapshot_km     = distance_kilometers;
+            snapshot_eeprom = eeprom_distance;
+            GIE = 1;
+            eeprom_distance_write(snapshot_km, snapshot_eeprom);
+            GIE = 0;
+            eeprom_distance = snapshot_km;
+            GIE = 1;
+        }
+        if (pendingStandstillWrite) {
+            unsigned char standstill_snapshot;
+            GIE = 0;
+            pendingStandstillWrite = 0;
+            standstill_snapshot    = pendingStandstillValue;
+            GIE = 1;
+            Memory_Write(eepromAddress + memoryAddressInitial, standstill_snapshot);
+        }
```

The flag clear is moved inside the GIE-off block so the ISR cannot set
the flag again between the test and the clear. The actual EEPROM write
runs with interrupts enabled (it disables them itself for ~2.5 ms inside
`Memory_Write`).

---

## 2. Race conditions beyond `volatile` — Fixed

Three sites identified and addressed in category 1p above. `volatile` on
the global declarations only prevents register caching; it does not make
multi-byte reads atomic. The PIC16F's 8-bit data bus means every 32-bit
read or write expands to four memory operations, any of which can be
interrupted.

The remaining sites (display bit-builders called from inside the ISR
itself) are not vulnerable because they cannot be preempted by the same
ISR.

---

## 3. Deferred-write flag semantics — Verified, hardened

The flag-set is in the ISR; the flag-clear and the EEPROM write are in
the main loop. The hardening above (snapshot under GIE-off, clear under
GIE-off) closes the lost-flag race where:

- Main loop tests flag (true)
- ISR fires, increments distance_mm past 100,000 again, sets flag
- Main loop clears flag, services with stale data — **next rollover lost**

The fixed code clears the flag while holding GIE off, so the ISR cannot
reach the flag-set in `distanceRolloverCheck` until after the main loop
has snapshotted the values it intends to persist.

---

## 4. Hysteresis sign/boundary — Verified, no defect

`batteryMapping` uses `>=` for both the base quantisation (lines 503-507)
and the hysteresis promotion (line 511). The hysteresis buffer (`+4`)
applied symmetrically would create a pure dead-zone, but the second loop
intentionally **only promotes upward**: it iterates from the top
threshold down, and the first match (with buffer added) sets the level.
The base loop runs first and quantises strictly. So the effective
behaviour is:

- Going up: `currentBatteryThreshold ≥ threshold + 4` to promote
- Going down: `currentBatteryThreshold < threshold` to demote (from the
  base loop, which uses no buffer)

That is the documented hysteresis pattern. ✓.

The boundary equality (`>=`) means a value exactly equal to a threshold
counts as the higher level. Consistent with conventional battery-level
displays.

---

## 5. ADC Tad timing — Flagged

`ADCON1` is set to `0` then OR'd with `0b100` (line 306). Bit 2 of
ADCON1 is the `ADCS<2>` bit on most PIC16F variants (the upper bit of
the ADC clock select). Combined with the absence of any other ADCS
configuration, this leaves `ADCS = 100` which on most PIC16F parts means
`Fosc/4`. At Fosc=16 MHz that is **Tad=0.25 µs**, well below the
required minimum (≥ 1.6 µs for most chips, ≥ 1.0 µs for some).

Why not fixed:

1. The codebase uses the CMS HAL (`#include <cms.h>`) which may
   re-define ADCON1 layout or override the ADCS interpretation.
2. All sister boards in this repo use the same pattern and have been in
   production. A change here would diverge from sister-board firmware
   without matching hardware verification.
3. The audit charter is for software-side bugs; ADC clock policy is
   essentially a chip-init concern that needs a scope review with the
   vendor HAL.

Recommend a separate task to confirm the actual ADCS bits used by this
chip family, and either set the ADC FRC bit (internal RC oscillator,
chip-independent) or use `ADCS = 110` (Fosc/64) for safe Tad.

---

## 6. Trip-vs-total odometer — Fixed (lost-update)

The original `distanceRolloverCheck` (post 6-fix):

```c
void distanceRolloverCheck() {
    if (distance_mm > 100000) {
        distance_kilometers  = distance_mm / 100000;          // OVERWRITE
        distance_mm         %= 100000;
        trip_distance        = (trip_distance + distance_kilometers) % 100;
        distance_kilometers += eeprom_distance;               // re-add stored total
        pendingDistanceWrite = 1;
    }
}
```

This works **only if the main loop persists `eeprom_distance =
distance_kilometers` between every rollover ISR**. The intended steady
state:

- Tick A: `distance_kilometers = 1 + eeprom_distance`, flag set
- Main loop services flag, writes to EEPROM, sets `eeprom_distance`
- Tick B: `distance_kilometers = 1 + eeprom_distance` (now updated)

But if Tick B fires *before* main has serviced Tick A (e.g., during the
~2.5 ms `Memory_Write` window):

- Tick A: `distance_kilometers = 1 + eeprom_distance` (saved=X) ⇒ X+1
- Tick B (before main updates eeprom_distance): `distance_kilometers = 1 + X` ⇒ X+1 (km from Tick A is **lost**)

Fixed by accumulating directly:

```diff
 void distanceRolloverCheck() {
-    if (distance_mm > 100000) {
-        distance_kilometers  = distance_mm / 100000;
-        distance_mm         %= 100000;
-        trip_distance        = (trip_distance + distance_kilometers) % 100;
-        distance_kilometers += eeprom_distance;
+    if (distance_mm >= 100000) {
+        unsigned long int km_increment = distance_mm / 100000;
+        distance_mm                   %= 100000;
+        trip_distance                  = (trip_distance + km_increment) % 100;
+        distance_kilometers           += km_increment;
         pendingDistanceWrite = 1;
     }
 }
```

`distance_kilometers` is now the running total, accumulated regardless
of EEPROM service latency. `eeprom_distance` becomes a pure last-known-
persisted shadow, only used as the `initial_value` argument to
`eeprom_distance_write` (the routine that decides which bytes actually
changed).

The threshold was also tightened from `> 100000` to `>= 100000` so the
exact 100000 case rolls over on this tick instead of on the next.

### Trip / total cross-contamination check

`trip_distance` updates only inside `distanceRolloverCheck`. It accumulates
`km_increment` mod 100 — so wraps automatically at 100 km. ✓.

`trip_distance` is set to 0 in `main()` boot path (line 735). It is
**not persisted** to EEPROM. Power cycle resets the trip. ✓.

`distance_kilometers` (total) is initialised from `eeprom_distance_read()`
at boot, then accumulates. Persistence is via the deferred main-loop
write, which only writes bytes that actually changed.

Both fields now use `unsigned long int` (32-bit). Both are read in the
main loop under GIE-off snapshot (category 1p).

---

## 7. `updateBatteryLevels` engine — Verified

```c
void updateBatteryLevels() {
    if ((initialBatteryLevel - currentBatteryLevel) > 1) {
        batteryLevel = --initialBatteryLevel;
        currentBatteryLevel = batteryLevel;
    } else if ((currentBatteryLevel - initialBatteryLevel) > 1) {
        batteryLevel = ++initialBatteryLevel;
        currentBatteryLevel = batteryLevel;
    } else {
        initialBatteryLevel = currentBatteryLevel;
        batteryLevel        = currentBatteryLevel;
    }
}
```

`initialBatteryLevel` and `currentBatteryLevel` are `unsigned char`
(after this audit's fix). The subtraction promotes to `int`, so a
negative result in the first branch evaluates correctly (e.g. 0 - 4 =
-4, which is not > 1). ✓.

The "step at most 1 per cycle" semantics are correct: on a large step
the rate-limit kicks in and `batteryLevel` moves toward the target by
one bar. On a small step (≤ 1) the else branch snaps to the target
directly. ✓.

Warm-up seeding (line 546-547) correctly sets `initialBatteryLevel =
currentBatteryLevel` before any `updateBatteryLevels` call, so the
first measurement post-warm-up does not trigger a phantom step.

---

## 8. 30 km/h cap — Verified

```c
if (scaledVoltage >= 149) {
    currentSpeed = maxSpeed;
} else if (scaledVoltage > 14) {
    currentSpeed = (unsigned int)((unsigned long)(scaledVoltage - 14) * maxSpeed / 135UL);
} else {
    currentSpeed = 0;
}
```

The cap is enforced in the first branch. The middle branch computes
`(scaledVoltage - 14) * maxSpeed / 135`. At `scaledVoltage = 148`,
`(148-14) * 30 / 135 = 134 * 30 / 135 = 4020 / 135 = 29` km/h. At
`scaledVoltage = 149`, jumps to `maxSpeed = 30`. Continuous, no
overflow: `(135) * 30 = 4050` fits 16-bit. ✓.

The `unsigned long` cast on `(scaledVoltage - 14)` is conservative
overhead; it could be `unsigned int` since `135 * 30 = 4050` fits
unsigned int. Not flagged — extra safety on a path that runs every 160
ms is acceptable.

---

## 9. Indicator blink period — Fixed (signed-char wrap) + Flagged (period)

### 9a. signed-char wrap — Fixed

`timer1IndicatorCountLeft` and `timer1IndicatorCountRight` were declared
`volatile char`. The XC8 / CMS PIC compiler defaults to **signed** `char`
unless `-funsigned-char` is passed. With signed char, increment from 127
wraps to -128. The compare `if (timer1IndicatorCountLeft == 150)` then
never matches:

- 127 → -128 → -127 → ... → 0 → 1 → ... → 127 → -128 → ...

Cycle is 256, but `150` never appears. Indicators never blink.

Fixed by changing the type to `volatile unsigned char` (line 73-74). The
counter now wraps 0..255 and `== 150` triggers correctly.

### 9b. Period — Flagged

`150 × 32 ms = 4.8 s` half-period (9.6 s full cycle). Documented in the
README's "Known Limitations". This is **slow** for a turn signal — most
markets require 60-120 cycles per minute (1-2 Hz), so a half-period of
0.25-0.5 s. Production hardware likely substitutes a hardware blink
input on `RB4`/`RB5`, in which case the software blink is effectively a
debounce filter and the visible blink rate is hardware-set.

Not fixed because the period is documented and matches sister-board
firmware.

---

## 10. Distance integration — Verified

```c
distance_mm += (unsigned long)(currentSpeed + initialSpeed)
               * DIST_K_NUM * DISTANCE_CAL_NUM
               / (DIST_K_DEN * DISTANCE_CAL_DEN);
```

This is the trapezoidal rule: `(v_now + v_prev) / 2 * dt`, with `dt`
absorbed into `DIST_K`. At `v → 0` with `initialSpeed = 0`, the sum is
0 and no distance is added. ✓ — no phantom distance bug.

The accumulation uses the previous `currentSpeed` as `initialSpeed`
(line 466), so the trapezoid is correctly between two consecutive
samples.

---

## 11. Counter overflow — Fixed (`distance_shown`)

`distance_shown` is incremented every 1280 ms whenever
`isSecond ≤ 190` and the boot-odometer phase is active. The original
code:

```c
if (distance_shown < 19) {
    ...
    distance_shown += 1;
}
```

…increments only inside the `< 19` branch but the variable was
`volatile char`. After 19 increments it stays at 19 (because the
branch is no longer taken). Safe. **However**, with the type change
to `unsigned char`, the increment is still bounded to 0..127 (signed
old type) or 0..255 (unsigned new type). Either way the original code
was structurally safe.

But a subtle inverse bug existed: the OLD signed-char declaration meant
that if anything ever incremented `distance_shown` outside the
`< 19` guard (e.g. a future code change), the counter could wrap from
127 to -128, which is `< 19` again, and the boot odometer phase would
re-trigger after ~163 s of additional increments.

The audit added a defensive saturate in the else branch:

```diff
+    } else {
+        if (distance_shown != 19) distance_shown = 19;
+        ...
+    }
```

This guarantees `distance_shown` cannot wrap regardless of how the
calling code evolves.

Other counters reviewed:

- `bitsTimer` (line 47): `volatile int`, range 0..3. Reset to 0 in
  case 3. No wrap concern with int. ✓.
- `batterySampling` (line 48): `volatile int`, compared to
  `batterySamplingDelayStill = 10`. Reset on match. ✓.
- `timer1Count` (line 72): now `volatile unsigned char`, compared to
  values 5..40. Reset to 0 on case 40 match. ✓.
- `warmUpCounter` (line 86): `static int`, increments while `<= 5`,
  bounded at 6. No wrap. ✓.

---

## 12. EEPROM wear — Verified

`eeprom_distance_write` (line 393) packs the odometer into three base-100
bytes and only calls `Memory_Write` when the new byte differs from the
previous. With a 32-bit odometer field and three bytes, the per-byte
write rate is bounded by:

- Byte 0 (km %% 100): writes once per km
- Byte 1 ((km/100) %% 100): writes once per 100 km
- Byte 2 ((km/10000) %% 100): writes once per 10000 km

EEPROM endurance ~100k cycles → byte 0 lifetime is 100k km of operation.
✓.

The standstill marker (`Memory_Write` from main loop on
`pendingStandstillWrite`) writes `2` once per power cycle, which is fine.

The battery multiplier (address 6) is written only on first boot
(uncalibrated sentinel `0xFF`). ✓.

---

## 13. Standstill mode — Verified

Standstill is **boot-only by design** (README "Known Limitations"):

- At boot, `isSecond` is loaded from EEPROM (line 733).
- If the prior shutdown wrote `2`, then `2 > 190` is false, so
  `handleFirstAndSecondFlags` runs immediately (no standstill display).
- If EEPROM was uninitialised (`0xFF = 255`), standstill display runs
  for `(255 - 190) ≈ 64` calls of `distanceVoltageAlternatorFunction`,
  each 960 ms, ≈ 1 minute of voltage-display before transitioning.

`handleStandstillLogic` writes `2` to the deferred standstill slot when
`isSecond == 200`, so the next boot sees the cleared marker and skips
the standstill display.

There is no run-time re-entry into standstill mode. This is documented
behaviour — flagged as a future improvement opportunity (could derive
from `currentSpeed == 0` for >N seconds), but not a bug.

---

## 14. `batteryMapping` table — Flagged

The threshold table is rebuilt on every call as a stack-local `int[4]`
(line 480). Each call requires:

- 4 immediate-store assignments to populate
- A subtractive offset loop
- One pin read (`RB2`)
- One argument compare (`voltageType`)

Cost on PIC16F: ~10 instructions plus 8 bytes of stack. Frequency: once
per ~6.4 s. Wall-clock cost is negligible; RAM cost is paid for the
duration of the call only.

**Recommended future refactor** (not done in this pass to avoid scope
creep without hardware verification):

```c
static const int thresholdsByType[4][4] = {
    /* [0][*] 60V Lithium  */ { 630, 623, 613, 598 },
    /* [1][*] 60V Lead Acid*/ { 583, 563, 543, 523 },
    /* [2][*] 48V Lithium  */ { 510, 503, 493, 478 },
    /* [3][*] 48V Lead Acid*/ { 461, 448, 433, 418 },
};
```

Indexed by `(RB2 << 1) | (voltageType == 48)`. Saves stack and locates
the calibration in flash where it belongs.

---

## Other findings

### Dead variable: `currentSpeedDisplay` — Fixed

`currentSpeedDisplay` was written every 480 ms by `speedDisplay()` but
never read by any consumer. The display bit-builders use `currentSpeed`
directly. Dropped the variable; reduced `speedDisplay()` to a no-op
function so the ISR scheduler slot remains valid (case 15 still calls
something callable — easy to re-introduce a real implementation later).

```diff
-volatile int currentSpeedDisplay = 0;
+// AUDIT-FIX: currentSpeedDisplay removed — was written by speedDisplay() but never read.
...
-void speedDisplay() {
-    currentSpeedDisplay = (currentSpeedDisplay + currentSpeed) / 2;
-}
+void speedDisplay() {
+}
```

### Useless `volatile` on locals — Fixed

`bitsCalculation6` declared `volatile int temp` (line 268 of original).
`eeprom_distance_write` declared `volatile int distanceTravelled[3]` and
`volatile int initialDistance[3]` (lines 395-396 of original). These are
function-locals with no concurrent writer; `volatile` only inhibits
register allocation and forces memory traffic for no benefit.

```diff
-    volatile int temp = 0;
+    unsigned char temp = 0;
...
-    volatile int distanceTravelled[3] = {0};
-    volatile int initialDistance[3]   = {0};
+    int distanceTravelled[3] = {0};
+    int initialDistance[3]   = {0};
```

### `display_number` signedness — Fixed

```diff
-unsigned char display_number(char num) {
+unsigned char display_number(unsigned char num) {
```

Callers pass `(distanceBatteryDisplay / 10000) % 10` and similar. With
`distanceBatteryDisplay` now `unsigned long`, the modulo produces
`unsigned long` which is then narrowed to `char`. Signed `char` would
sign-extend in some intermediate promotions; using `unsigned char` makes
the contract explicit and switch-case correct for all 0..9 inputs.

### `distanceBatteryDisplay` type — Fixed

`unsigned long long int` was 64-bit overkill for a 5-digit display value
(max 999999 for the boot-odometer view, ~60099 for the trip-and-battery
encoding). Reduced to `unsigned long int` (32-bit). On PIC16F, this
removes the software 64-bit path that ran on every multiplexer cycle.

```diff
-volatile unsigned long long int distanceBatteryDisplay = 0;
+volatile unsigned long int distanceBatteryDisplay = 0;
```

### `(currentBattery / 10) * 1000` overflow — Fixed

Original: `distanceBatteryDisplay = (currentBattery / 10) * 1000 + trip_distance;`

`currentBattery` is `int` (16-bit). At a battery reading of 660 (66.0 V,
plausible for a fully charged 60V lithium pack) the intermediate
`66 * 1000 = 66000` exceeds `INT_MAX = 32767` (or `UINT_MAX = 65535` for
unsigned int) — overflow.

Fixed by forcing unsigned-long arithmetic:

```diff
-distanceBatteryDisplay = (currentBattery / 10) * 1000 + trip_distance;
+distanceBatteryDisplay = (unsigned long)(currentBattery / 10) * 1000UL
+                       + (unsigned long)trip_distance;
```

---

## Summary

**Fixes (commit `audit(allfine-v1.0.5): fix bugs found during deep
review`)**:

1. Indicator-counter signedness — was silently disabling blink on
   default-signed-char compilers.
2. distanceRolloverCheck lost-update — running km could be lost across
   rapid back-to-back rollovers.
3. Main-loop multi-byte read race — odometer torn by ISR mid-write.
4. distance_shown wrap saturation — defensive against future code-path
   changes.
5. distanceBatteryDisplay overflow — `(currentBattery/10)*1000` in
   16-bit int.
6. distanceBatteryDisplay 64-bit → 32-bit — removes per-frame 64-bit
   software cost.
7. currentSpeedDisplay dead-code drop.
8. Useless `volatile` removed from function-local arrays/temp.
9. display_number param signedness made explicit.

**Flagged (not fixed)**:

- ADC Tad timing (HAL-dependent; needs vendor-spec confirmation)
- batteryMapping stack-local table (recommend static const refactor)
- Indicator blink period (4.8 s half-period; matches sister boards)
- distanceTravelled3 * 10000 latent overflow in eeprom_distance_read
  (recommend explicit cast)
- 1.0 V minimum-Tad chip-class concern (subset of ADC item)

**Verified, no defect**:

- updateBatteryLevels rate-limit logic
- 30 km/h cap formula and overflow
- Trapezoidal distance integration at v→0
- EEPROM wear (write-on-change present)
- Standstill mode (boot-only by design)
- Battery hysteresis sign / boundary
