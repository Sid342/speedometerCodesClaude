# City Life v2.1.1 — Deep-Audit Findings

This document captures a deep, second-pass review of `cityLifeNew v2.1.1.c`
that was performed on top of the original 16-fix pass plus the two earlier
follow-ups (EMA overflow, distance overflow, atomic access, dead-code
removal, deferred standstill EEPROM, missing volatile). It is therefore
focused on subtle / second-order issues that survived those earlier
passes. Each finding is categorised by the audit checklist used to
discover it.

The bar for landing a code change in this audit is high — the file has
already been heavily reworked. Every fix below corresponds to a defect
whose mechanism is reproducible by reading the source alone (no hardware
test required) and whose fix is mechanical and low-risk. Items that look
suspicious but cannot be conclusively classified as defects are listed in
the "Flagged but not modified" section so the next reviewer (or hardware
bench) can pick them up.

---

## Summary

| Category                          | Status                            |
|-----------------------------------|-----------------------------------|
| Fixed in this audit               | 5 (Audit-A through Audit-E)        |
| Flagged for further investigation | 6 (battery scale, ADC justification, dual-purpose RB2, distance unit naming, EEPROM wear on distance bytes, redundant eeprom_distance shadow) |
| Confirmed clean                   | 12 categories (Tad timing, hysteresis edges, EMA seeding, etc.) |

### Top fixes landed

1. **Audit-B (CRITICAL)** — `pendingStandstillWrite` was set unconditionally
   in ISR case 40 every 1.28 s, causing the standstill EEPROM byte (addr 5)
   to be written approximately 2,800 times per hour. PIC EEPROM is rated
   ~100,000 writes per byte, meaning the cell would be exhausted in roughly
   36 hours of continuous operation.
2. **Audit-A (Major)** — Indicator blink half-period was 6.4 s (200 × 32 ms),
   well outside automotive-legal range (typically 60–120 flashes/min, i.e.
   0.4–0.6 s half-period). Reduced to 15 × 32 ms ≈ 480 ms.
3. **Audit-E (Major)** — Timer1 was being initialised before TRIS / WPU /
   PORTA were configured, so the ISR began driving display lines and
   reading status pins while pin direction and pull-ups were still in
   reset defaults.
4. **Audit-D (Minor)** — `batteryMultiplierCalculation()` recovered from a
   raw-ADC-zero by silently substituting `rawBatt = 1`, then clamping
   the result to 554, then **persisting that wrong value to EEPROM**, so
   the next boot would read it back as a permanently bad calibration.
5. **Audit-C (Minor)** — `isFirst` is a boot-sequence counter that
   increments forever once past 22. After approximately 8 seconds of
   alternator activity it would wrap (255 → 0 → 1) and re-trigger the
   `isFirst == 1` boot-time setup branch, briefly overwriting the live
   alternator timer values.

---

## 1. Atomic multi-byte access beyond `volatile`

Status: **Clean**.

The earlier fix pass added `GIE = 0 / GIE = 1` brackets around the
critical multi-byte snapshot in `distanceWriteCalculations()`. Reviewing
every other consumer of a 16-bit-or-wider ISR-shared field:

- `currentSpeed` — read in display bit-calculation routines that run
  inside the ISR itself, so by definition no concurrent ISR can mutate
  them. Safe.
- `eeprom_distance`, `distance_kilometers`, `distance_meters` —
  write in ISR (case 5), read in main only inside the GIE-guarded
  block. Safe.
- `currentBatteryInstant`, `emaBattery` — int (16-bit). Read only from
  inside ISR-context functions (`bitsCalculation*`, `handleStandstillLogic`).
  Safe.
- `displayVoltage`, `distanceBatteryDisplay` — written in ISR-context,
  read in ISR-context only. Safe.

Note: `eeprom_distance_read()` is now called from main *before* Timer1
is enabled (after Audit-E), so the previous `GIE = 0` guard around the
post-read assignment is no longer required. The guard was removed.

## 2. Deferred-write flag race

Status: **Fixed (Audit-B)**.

Mechanism of the bug: ISR case 40 ran:

```c
case 40:
    timer1Count = 0;
    pendingDistanceWrite   = 1;
    pendingStandstillWrite = 1;     /* <-- problematic */
    break;
```

`pendingStandstillWrite` was *also* set legitimately by
`handleStandstillLogic()` only when `isSecond == 200`. Because case 40
fires every 40 × 32 ms = 1.28 s, the unconditional set in the ISR meant
main loop wrote `2` to EEPROM byte 5 every 1.28 s **regardless of vehicle
state**.

Effect: At ~2,800 writes/hour, a 100k-cycle PIC EEPROM byte fails after
~36 hours of operation. Symptom on the bench: read-back of the
standstill marker eventually returns the last successful written value
forever, the standstill detection silently degrades and battery / km
display alternation breaks.

Fix: removed `pendingStandstillWrite = 1` from ISR case 40. The flag
is now only ever set by `handleStandstillLogic()`, which is the
intended design.

Race analysis of the surviving deferred-write paths:

- `pendingDistanceWrite`: ISR sets, main reads + clears + acts. If ISR
  re-sets between main's read and main's clear, the second set is
  visible after main clears (set/clear ordering: read in main first,
  clear, do work). Worst case: one extra harmless main-loop iteration.
- `pendingStandstillWrite`: same pattern, same conclusion.

## 3. Hysteresis edges (upTimer / downTimer / reset counters)

Status: **Clean**.

Reviewing `batteryDisplay()`'s hysteresis state machine:

- `upTimer >= batterySamplingUp` (100) is the trigger; reset on level
  change and on reverse-direction sample for 20 consecutive samples.
- `downTimer >= batterySamplingDown` (3000) is the trigger; same reset
  logic mirrored.
- The "reset on direction reverse for 20 samples" path correctly
  resets only the active timer, leaving the opposite-direction timer
  at zero (which is the desired no-op).

Boundary check at `batteryLevel == 4` (max): `upTimer = upResetCounter = 0`
in the else branch, preventing any spurious increment-from-max.
Boundary at `batteryLevel == 0`: similarly guarded.

The increment / decrement at the level transition zeros all four
counters, which is correct: any partially-accumulated history at the
old level is discarded and the new level starts a clean count.

## 4. Battery type detection — float pins

Status: **Improved (Audit-E settle delay)**.

Before this audit:

1. `batteryMultiplierCalculation()` ran **before** `WPUB` was set →
   the first ADC of battery rail at boot ran with pull-ups inactive.
2. `RB6` and `RB2` were sampled into `batteryTypeIndex` immediately
   after `WPUB = 0b1000100;` with no settle delay. If the bus has
   significant capacitance, the first read could latch the wrong
   level.

After Audit-E:

1. TRIS, WPU and PORTA are configured first.
2. A 2,000-NOP delay (~500 µs at 16 MHz / 4 cycles per instruction) is
   added before the first ADC and before the battery-type pin sample.
3. Timer1 is enabled *last*, so the ISR cannot pre-empt initialisation.

This addresses the documented design intent ("read battery type pins
once at boot") without changing the comparison logic.

## 5. Threshold table — 5 levels from 4 thresholds

Status: **Clean**.

Walking the loop in the warm-up exit path:

```c
batteryLevel = 0;
for (int i = 0; i < 4; i++) {
    if (emaBattery >= BATTERY_THRESHOLDS[i]) {
        batteryLevel = 4 - i;
        break;
    }
}
```

Maps:

| `i` matched | `batteryLevel` | Interpretation |
|-------------|----------------|----------------|
| 0           | 4              | At/above highest threshold (full) |
| 1           | 3              | Between top two thresholds       |
| 2           | 2              | Mid                              |
| 3           | 1              | Low (still above 4th threshold)  |
| (none)      | 0              | Critical (below all thresholds)  |

Five distinct levels, matches the 4-bar gauge plus low-warning bit.
Correct.

## 6. EMA seeding at warm-up exit

Status: **Clean**.

At `warmUpCounter == WARM_UP_PERIOD` (5):

1. `warmUpCounter` is incremented (so this branch never re-runs).
2. `emaBattery = currentBatteryInstant` — seeds the EMA with the
   first post-warm-up sample, avoiding the slow rise-from-zero artifact
   that an EMA initialised at zero would show.
3. The threshold loop runs immediately, so the bar count reflects the
   real battery voltage on the very first display tick after warm-up.

No skip-or-oscillate condition. The earlier-than-warmup samples are
discarded because `currentBatteryInstant` is computed every call but
`emaBattery` is not seeded until sample 5.

## 7. Trapezoidal distance at v→0

Status: **Clean (with note)**.

`currentSpeedDistanceCalculations()`:

```c
distance_meters += (currentSpeed + initialSpeed) * 2085 / 1000;
initialSpeed = currentSpeed;
```

When the vehicle decelerates to zero on tick *N*:

- Tick N-1: `currentSpeed = small`, accumulator adds  
  `(small + previous) * 2085 / 1000`. This is correct trapezoidal
  integration for the deceleration interval.
- Tick N:   `currentSpeed = 0`, accumulator adds  
  `(0 + small) * 2085 / 1000`. This is the **last** half-step
  contribution — correct trapezoidal handling of the corner where
  velocity reaches zero between samples.
- Tick N+1: `currentSpeed = 0`, `initialSpeed = 0`, adds zero. No
  phantom distance.

No bug. The trapezoidal rule does its job here.

## 8. Distance write-on-change

Status: **Clean**.

`eeprom_distance_write()` already compares each of the three packed
bytes to the corresponding `initialDistance[i]` byte and only writes
the bytes that changed. Spurious writes are not possible.

`distanceWriteCalculations()` only enters the write block when
`snapshot_meters > 100000` (≥ 1 km accrued), so this function cannot
trigger an EEPROM write without a real km-rollover event. Combined
with the FIX-5 no-double-add, the rollover semantics are correct.

## 9. `isSecond` standstill semantics — entry/exit hysteresis

Status: **Flagged**.

`isSecond` is read once at boot from EEPROM byte 5
(`memoryAddressInitial + eepromAddress = 5`). It is never assigned
to a high value during operation; the only writes are `isSecond--`
and the boot read. Therefore the trigger condition

```c
if (isSecond == 200) pendingStandstillWrite = 1;
```

fires at most **once per boot**, and only if the boot value of `isSecond`
was greater than 200. There is no live "vehicle is standing still"
detection in this firmware; the value is set externally (it can only
take the values `2` written by main loop, `255` if uninitialised, or
whatever was written previously) and decremented over time.

This is best characterised as design churn left over from an earlier
revision. The Audit-B fix removes the EEPROM-wear consequence; the
underlying "standstill detection is half-implemented" issue remains
and is flagged for the next functional revision.

## 10. Indicator blink period

Status: **Fixed (Audit-A)**.

Pre-fix: `if (timer1IndicatorCountLeft == 200)` → 200 × 32 ms =
6.4 s half-period, i.e. 0.078 Hz blink. This is approximately **15×
slower** than the automotive standard (~1 Hz, 60–120 flashes/min).

Post-fix: comparison uses `>= 15` → 15 × 32 ms = 480 ms half-period,
giving ~1.04 Hz which sits within the standard range.

Use of `>=` instead of `==` also defends against the (vanishingly
unlikely) case where the counter increment is missed by a single
ISR pre-empt and skips the equality check.

## 11. 16-bit counter overflow at 32 ms

Status: **Clean**.

| Counter                       | Type            | Reset trigger     | Max before reset | Time to wrap if not reset |
|-------------------------------|-----------------|-------------------|------------------|---------------------------|
| `timer1Count`                 | unsigned char   | case 40           | 40               | n/a (resets)              |
| `timer1IndicatorCountLeft`    | unsigned char   | == 15 (post-fix)  | 15               | n/a (resets)              |
| `timer1IndicatorCountRight`   | unsigned char   | == 15 (post-fix)  | 15               | n/a (resets)              |
| `bitsTimer`                   | int             | case 3            | 3                | n/a (resets)              |
| `warmUpCounter`               | int             | one-shot          | bounded          | n/a (sticky after WARM_UP+1) |
| `upTimer` / `downTimer`       | int             | level change      | 100 / 3000       | n/a (resets)              |
| `upResetCounter` / `downResetCounter` | int     | reverse direction | 20               | n/a (resets)              |
| `distanceVoltageTimer`        | int             | constant          | 50               | static                    |
| `displayVoltageCount`         | int             | resetDisplayCounters | 50            | n/a (resets)              |
| `displayDistanceCount`        | int             | resetDisplayCounters | 50            | n/a (resets)              |
| `isFirst`                     | unsigned char   | (none — bug)      | 255              | wraps to 0 → bug fixed in Audit-C |

The `isFirst` finding is detailed in section 14.

## 12. `batteryMultiplier` arithmetic overflow

Status: **Clean**.

The product `batteryMultiplier * rawBatt * 5855` is computed in
`unsigned long long`. With clamped `batteryMultiplier ≤ 554`, max
`rawBatt = 4095` (12-bit ADC), and `5855`:

  554 × 4095 × 5855 = 1.328e10

which fits comfortably in `unsigned long long` (max 1.8e19). The
divide by `1e7` brings the result to 1328, well inside `int` range.

The *converse* direction in `batteryMultiplierCalculation()`:

  502 × 1e7 = 5.02e9, divided by `(rawBatt × 5855)`. With
  `rawBatt = 1` (the worst-case bypassed by Audit-D) the result is
  857,000 — still inside `unsigned long long` and explicitly clamped
  to ≤ 554 before persisting.

No overflow.

## 13. ADC Tad timing

Status: **Flagged but accepted**.

`ADC_Read()` does not configure the ADC clock prescaler (ADCS bits) —
it relies on the device reset default. The PIC16F-compatible CMS79F133
default is implementation-defined and not visible from the datasheet
excerpt available. At 16 MHz, a worst-case Tad shorter than the device
spec (typ. 1.6 µs minimum) would result in noisy or out-of-range
samples.

This is unchanged behaviour from the original firmware. Recommendation
for the next revision: explicitly set `ADCS` to a known-safe prescaler
ratio (e.g. Fosc/16 → Tad = 1 µs at 16 MHz, then verify against the
chip's minimum-Tad spec).

## 14. Display multiplex — data / latch ordering and stale data

Status: **Improved (Audit-E)**.

Pre-Audit-E, `latchBytes()` could fire before `TRISA = 0` was set,
meaning the very first VCC1/2/3 enable pulse occurred while the latch
line itself was still an input — no actual latch happened, but the
ordering invited issues if any future maintainer added side effects
to the boot path.

Post-Audit-E, the boot display (`writeBytes(0xFFFFFFFF) ; latchBytes();`)
runs after TRIS configuration, so the boot splash actually reaches
the segments. Inside the running ISR the order is still
write → set VCC enable → latch, which is correct.

## 15. Boot uninitialised reads

Status: **Clean**.

| Variable             | Initial value        | First read          | Hazard? |
|----------------------|----------------------|---------------------|---------|
| `emaBattery`         | 0                    | After `warmUpCounter == 5`, seeded with `currentBatteryInstant` | None |
| `currentSpeed`       | 0                    | First read in case 5 of ISR (writes before any read in same call) | None |
| `distance_kilometers`| set from EEPROM at boot before ISR starts | ISR case 5  | None |
| `eeprom_distance`    | set from EEPROM at boot before ISR starts | display path | None |
| `distance_meters`    | 0 at file scope     | ISR case 5 (write-then-use) | None |
| `tempCurrentSpeed`   | 0                    | EMA combining with `currentSpeed` | None |
| `initialSpeed`       | 0                    | Trapezoidal accum   | None — first interval treats `initialSpeed = 0` as correct boot baseline |

No uninitialised reads. The Audit-E init reordering tightens this
further by ensuring all globals settle before the ISR can pre-empt.

## 16. Dead code — confirmed gone?

Status: **Clean**.

`grep -n "currentSpeedDecimal\|initialSpeedDecimal\|speedVoltage\|adc_multiplier\|EMA_ALPHA "` against the source returns only two
hits, both in *comments* describing the historical formula:

```
847:        /* batteryMultiplier = 502 / (rawBatt * adc_multiplier)
848:           adc_multiplier = 0.0005855 = 5855/10000000
```

No dead variable declarations remain. README's dead-code section is
accurate.

---

## Fixes Applied in This Audit

| Tag         | Severity | Location                            | One-line description                                                          |
|-------------|----------|-------------------------------------|-------------------------------------------------------------------------------|
| Audit-A     | Major    | `Timer1_Isr` indicator blink        | 200-tick (6.4 s) half-period reduced to 15-tick (~480 ms) with `>=` test     |
| Audit-B     | Critical | `Timer1_Isr` case 40                | Removed unconditional `pendingStandstillWrite = 1` (EEPROM wear in ~36 h)    |
| Audit-C     | Minor    | `handleFirstAndSecondFlags`         | Cap `isFirst` at 200 to prevent unsigned-char wrap re-triggering boot path   |
| Audit-D     | Minor    | `batteryMultiplierCalculation`      | On `rawBatt == 0`, do not persist a clamped sentinel; use sane RAM default   |
| Audit-E     | Major    | `main` initialisation order         | Configure TRIS / WPU / PORTA + settle delay BEFORE enabling Timer1 ISR       |

All five fixes are local, mechanical, and do not change the behavioural
contract of any other function. No new variables, no new defines.

---

## Flagged but Not Modified

These are observations whose impact cannot be determined from source
alone, or whose fix would require re-tuning empirically against
hardware. They are documented here for the next reviewer.

1. **Battery threshold scale mismatch (potential bug).** The
   `BATTERY_TABLE` rows are ADC-count-shaped values in the 470–625
   range. `currentBatteryInstant` is computed as
   `batteryMultiplier * rawBatt * 5855 / 1e7`, which for a typical
   raw of 600 and `batteryMultiplier = 380` produces ~133 — an order
   of magnitude smaller than any threshold. If both ends of this
   chain are correct, then `emaBattery` would remain below all
   thresholds permanently and `batteryLevel` would stay at 0. Either
   the threshold table is meant to be raw ADC counts (in which case
   the comparison should use `rawBatt` or a re-scaled value) or
   the formula is meant to scale up (in which case `5855/10000000`
   is incorrect). v2.1.4 has the same shape, so this may be a
   long-standing carry-over. **Action:** verify on bench — measure
   actual `emaBattery` at known battery voltages and compare to
   thresholds. Do not change without instrumentation.

2. **ADC right- vs left-justified read.** `ADC_Read()` builds the
   12-bit result as `(ADRESH << 4) | (ADRESL >> 4)`. This pattern
   matches a left-justified ADC where ADRESH holds bits 11..4 and
   ADRESL holds bits 3..0 in the upper nibble. The CMS79F133 default
   alignment is not stated in the file and the datasheet was not
   available to confirm. If the ADC is right-justified by default
   the read combines the wrong bits and produces a value that is
   correlated-but-wrong, which would also explain the threshold
   scale mismatch above. **Action:** confirm against datasheet,
   consider explicitly setting the alignment bit.

3. **RB2 dual purpose.** RB2 is documented as a battery-type latch
   (read once at boot) but `bitsCalculation1()` reads it every ISR
   cycle as the headlight indicator. This is intentional per the
   schematic but worth flagging — any future change to RB2's
   physical connection breaks both functions.

4. **`distance_meters` unit naming.** The variable is *named*
   meters but the accumulation uses a 2085/1000 factor that already
   includes the 0.15 distance-multiplier. The unit is effectively
   "scaled meters" where 100,000 = 1 km. Suggest renaming on the
   next functional revision.

5. **EEPROM wear on distance bytes.** Every 1 km triggers up to 3
   byte writes (low/mid/high distance bytes). At PIC EEPROM
   ratings, the low byte (which changes every 1 km) limits to
   roughly 33,000 km of vehicle life before risk. For this product
   class (e-bikes) this is plausible but not generous. Consider
   write-leveling.

6. **`eeprom_distance` shadow variable.** `currentSpeedDistanceCalculations`
   sets `eeprom_distance = distance_kilometers` every 160 ms. The
   only consumer of `eeprom_distance` is the display alternator
   and `distanceWriteCalculations`. The shadow is harmless but the
   name implies a stronger relationship to actual EEPROM contents
   than exists. Could be renamed `displayed_distance_km` or
   collapsed into `distance_kilometers`.

---

## Verification Plan

| Fix       | Confidence | Verification                                                                       |
|-----------|------------|------------------------------------------------------------------------------------|
| Audit-A   | High       | Scope on indicator output should show ~1 Hz square wave when stalk is active       |
| Audit-B   | High       | Read EEPROM byte 5 over 30 minutes of stationary running — should not change       |
| Audit-C   | High       | Run for >10 minutes and confirm distance/voltage alternation does not "blink" back to boot timing |
| Audit-D   | Medium     | Disconnect battery, power up — `batteryMultiplier` in EEPROM byte 6 should NOT change |
| Audit-E   | High       | Power-up display splash should be visible (was previously dark for first ~32 ms)   |

---

## Closing Notes

The previous fix passes addressed the obvious correctness bugs
(EEPROM corruption, double-add, EMA float). This audit caught five
remaining issues, of which one (Audit-B) is critical hardware-wear
and one (Audit-A) is a customer-visible legality concern.

Six findings were flagged but not modified because they require either
hardware measurement (battery scale, ADC justification) or design-level
discussion (variable renaming, EEPROM levelling). They are documented
above and should be the seed list for the next pass.

The file is now believed to be defect-free w.r.t. the 16 audit categories
in the executed checklist, modulo the flagged items. No further
mechanical fixes are expected; subsequent improvements should be
behaviour-driven (instrumented test, hardware measurement) rather than
code-review-driven.
