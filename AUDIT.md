# Deep Audit — City Life Lithium v2.1.4

Branch: `citylife-v2.1.4-audit`  •  Worktree: `/tmp/spd-audit-citylife-v2.1.4`
Source: `cityLifeNew Lithium v2.1.4.c`
Baseline: 16 fixes already applied on `citylife-v2.1.4` (see `README.md`).

This audit is a focused second pass after the README's 16-fix sweep. The
bar was set deliberately high — only subtle bugs and behavioural defects
that survived the first review. Every category from the audit checklist
is reviewed below with a status verdict and reasoning. Five real fixes
(FIX-A1 .. FIX-A5) were applied; the rest are documented as pass /
acceptable / future work.

---

## Status summary

| Category | Status |
|----------|--------|
| 1. Indicator blink period | FIX-A1, FIX-A3 — fixed |
| 2. batteryMultiplier boot calibration | FIX-A2 — fixed |
| 3. Atomic multi-byte access | Pass — already guarded |
| 4. Deferred-write flag race | Pass — analysed safe |
| 5. Hysteresis edges | Pass |
| 6. EEPROM valid flag ordering | FIX-A4 — fixed |
| 7. Threshold tables | Pass |
| 8. EMA seeding at warm-up exit | Pass — works as designed |
| 9. Trapezoidal distance at v→0 | Acceptable — caveat documented |
| 10. Distance write-on-change | Pass — verified |
| 11. `isSecond` standstill | Pass |
| 12. Counter overflow | Pass |
| 13. `batteryMultiplier * emaBattery` overflow | Pass |
| 14. ADC Tad timing | Open — vendor datasheet required |
| 15. Display multiplex stale-data tick | FIX-A5 — fixed |
| 16. Boot uninitialised reads | Pass |

Counts: **5 fixed**, **9 pass**, **1 acceptable / documented**, **1 open
(vendor-dependent)**.

---

## 1. Indicator blink period — FIX-A1, FIX-A3

The README flagged `timer1IndicatorCountLeft/Right == 200` (200 × ~32 ms
= 6.4 s) as too slow. Confirmed; no turn signal lights at this rate, and
6.4 s far exceeds the legal half-period of ~0.5 s (≈90 flashes/min UN
ECE / Indian CMVR norms).

**Fix applied**:

- New compile-time constant `INDICATOR_BLINK_TICKS = 16U` (~512 ms
  half-period) replaces the magic 200.
- Comparison changed from `==` to `>=`. The `==` form is fragile if the
  counter ever advances past the boundary without being reset — for
  example if a higher-priority ISR were ever introduced, or if the
  variable were ever modified outside the ISR. `>=` is defence-in-depth.

Counter type is still `unsigned char` (max 255), well above the new 16
threshold, so wrap behaviour is unchanged.

## 2. batteryMultiplier boot calibration — FIX-A2

Two flaws in the previous calibration path:

1. The whole calibration leaned on a single `ADC_Read_avg(9)` call at
   boot. Because the EMA is unseeded for that channel, the first call
   simply returns the raw ADC sample — no averaging actually happens
   even though the function name implies it does.
2. Calibration runs before the display warm-up (`WARM_UP_PERIOD`)
   completes, so any switching-supply transient or LDO startup ripple
   directly biases the multiplier.

**Fix applied**: a bounded loop in `batteryMultiplierCalculation` that
takes 8 samples with a small `nop` spacer between each, sums them, and
calibrates from the mean. Each iteration kicks the watchdog. A
divide-by-zero guard (`if (rawBatt == 0) rawBatt = 1`) protects the
subsequent integer divide. The clamp at `[300, 554]` from FIX-15 is
preserved.

8 samples × ~200 nop cycles is a few hundred microseconds total — well
inside the existing power-on settling block — and avoids pulling the
Timer1 dependency into pre-init code.

## 3. Atomic multi-byte access

ISR-shared multi-byte globals: `distance_kilometers`, `eeprom_distance`
(both `unsigned long int`, 32-bit on PIC16F → four byte-loads),
`emaBattery` and `currentSpeed` (16-bit), and `distanceBatteryDisplay`
(32-bit, but only ever read/written inside the ISR — main does not
touch it).

Audit findings:

- `main()` reads `distance_kilometers` and `eeprom_distance` only inside
  `GIE = 0; ... GIE = 1;` blocks (initial load and pending-write
  snapshot). **Pass**.
- `currentSpeed` is read in display bit-plane functions, but those are
  called from inside the ISR, where re-entry of Timer1 is not possible.
  Effectively atomic. **Pass**.
- `emaBattery` is read in `handleFirstAndSecondFlags` (assigned to
  `distanceBatteryDisplay`), again ISR-context. **Pass**.

No additional GIE guards are required; existing discipline is correct.

## 4. Deferred-write flag race — Pass

`pendingDistanceWrite` and `pendingStandstillWrite` are set in the ISR
and consumed in the main loop. Order in main:

```
if (pendingDistanceWrite) {
    pendingDistanceWrite = 0;
    GIE = 0; snap_km = ...; snap_ee = ...; GIE = 1;
    eeprom_distance_write(snap_km, snap_ee);
    GIE = 0; eeprom_distance = snap_km; GIE = 1;
}
```

Reasoning about the race:

- Clear-then-snapshot is the correct order. If the ISR re-fires between
  the clear and the snapshot, it may set `pendingDistanceWrite = 1`
  again and bump `distance_kilometers`. The snapshot then captures the
  newer value, which is fine — we write the most recent state. The flag
  is now `1`, so the *next* main-loop iteration will re-enter the
  branch. No data is lost.
- The post-write writeback `eeprom_distance = snap_km` is also guarded.
  This is necessary because the ISR's `currentSpeedDistanceCalculations`
  reads `distance_kilometers` (not `eeprom_distance`) for accumulation
  decisions — but `eeprom_distance` is used as the "last persisted" base
  by both `distanceVoltageAlternatorFunction` (for display) and
  `eeprom_distance_write` (for the changed-byte diff). Updating it
  atomically after a successful write keeps these consistent.

`pendingStandstillWrite` follows the same clear-then-write pattern with
no shared payload, so the race window is benign.

## 5. Hysteresis edges — Pass

Increase: `if (emaBattery >= increaseThreshold + HYSTERESIS_BUFFER)` →
strict-equal threshold, fires at exact boundary. After
`upTimer >= batterySamplingUp` (>= 100) the level increments.

Decrease: `if (emaBattery < decreaseThreshold)` → strict less-than.
After `downTimer >= batterySamplingDown` (>= 1300) the level
decrements. Cooldown counters use `>= 20` for opposite-direction
reversal.

No off-by-one between increase and decrease boundaries:
`increaseThreshold + 2` vs `decreaseThreshold` define the dead band, and
they map to different table rows
(`BATTERY_THRESHOLDS[3 - batteryLevel]` vs `[4 - batteryLevel]`), so the
band is at least one threshold-row apart. Boundary conditions verified.

## 6. EEPROM valid flag ordering — FIX-A4

Original sequence in `eeprom_distance_write`:

1. Compare new vs initial bytes; if different, write changed bytes.
2. If all three writes succeed, ensure the valid flag (0xA5) is set.

Failure mode: at boot the flag was already valid. A power loss between
distance-byte writes (each Memory_Write blocks for ~2.5 ms) could leave
two of the three distance bytes updated and one stale — yet the valid
flag remains 0xA5 from the previous boot. Next boot reads garbage as
the odometer with no validity error.

**Fix applied**: invalidate the flag (write 0x00) BEFORE the first
distance byte is touched; rewrite 0xA5 only after all three bytes
report success. This makes a torn write detectable: any boot reading a
non-0xA5 flag falls back to the zeroed-distance path.

The single-byte flag write is itself atomic (single EEPROM word write),
so the new sequence is correct.

Trade-off: we now perform up to **two extra** byte writes per rollover
(invalidate, then revalidate) — one every ~4 km (one km per
`distanceWriteCalculations` rollover, but the write only fires when the
top-level `distanceTravelled[i]` byte differs, so on most rollovers the
high byte is unchanged and only one extra write happens). Endurance is
still inside the 1 M cycle envelope.

## 7. Threshold tables — Pass

`BATTERY_TABLE` is `static const unsigned int BATTERY_TABLE[4][4]` — in
flash. Comparison chain is a `for (i = 0; i < 4; i++)` with an early
break at the first match, plus a default `batteryLevel = 0` if none
match. This yields exactly 5 distinct levels (0 through 4) with no
off-by-one between bars.

The lookup index `(rb2 ? 0 : 2) + (rb6 ? 0 : 1)` maps the four pin
combinations to the four rows correctly per README, and is set once at
boot only — wire noise during ride no longer toggles the battery type
(FIX-13).

## 8. EMA seeding at warm-up exit — Pass

```
} else if (warmUpCounter == WARM_UP_PERIOD) {
    warmUpCounter++;
    emaBattery = currentBatteryInstant;
    ...
}
```

On the sample after warm-up, `emaBattery` is seeded directly from the
freshly computed `currentBatteryInstant` (not zero, not stale). Future
samples then update via the fixed-point EMA. This is correct and avoids
the long ramp-from-zero artefact a naïve seeded-at-zero EMA would show.

Note: `currentBatteryInstant` itself depends on `ADC_Read_avg(9)`, which
*is* EMA-smoothed. So at warm-up exit the seed is the smoothed-by-tick-6
ADC value × multiplier — already a reasonable estimate, not a one-shot
sample.

## 9. Trapezoidal distance at v→0 — Acceptable

Distance accumulator:

```
distance_meters += (currentSpeed + initialSpeed) * 21545 / 100000;
initialSpeed = currentSpeed;
```

This is a trapezoidal Riemann sum: at deceleration to a stop, the last
non-zero `currentSpeed` is averaged with `initialSpeed` from the prior
tick, then `initialSpeed` is set to `currentSpeed` (which is now 0).
Subsequent ticks contribute (0 + 0) = 0. So phantom distance is bounded
to **at most one tick** of the residual decelerating speed — physically
reasonable as the actual remaining inertia distance.

Acceptable; no fix.

## 10. Distance write-on-change — Pass

`eeprom_distance_write` decomposes the new and previous distance into
three packed-BCD bytes and only writes a byte if it differs from the
prior value. After FIX-4 the success flag is initialised to 1 so an
unchanged byte does not cause the success aggregator to falsely
report failure. After FIX-A4 the valid flag is rewritten only when
`any_byte_changed`, so unchanged-distance call paths produce zero
EEPROM writes — important for the standstill case where
`distanceWriteCalculations` may fire without forward progress.

## 11. `isSecond` standstill — Pass

`isSecond` is `volatile unsigned char`, initialised at boot from
`Memory_Read(memoryAddressInitial + eepromAddress)` (so it survives
power cycles). FIX-10 made it unsigned with an `if (isSecond > 0)
isSecond--` underflow guard. The branch `if (isSecond == 200)` sets
the deferred standstill EEPROM-write flag exactly once per countdown
crossing.

`isSecond` is only ever decremented, never incremented; the value is
re-seeded by the standstill write itself (which writes the constant
`2` — note: this writes `2`, not the running counter, which appears to
be intentional given the `if (isSecond < 225)` voltage-display branch).
Behaviour is consistent across reboots.

## 12. Counter overflow — Pass

- `timer1Count`: `unsigned char`, reset to 0 at case 40. Max value 40.
  No overflow.
- `bitsTimer`: `int`, reset to 0 at case 3. Cycles 1→2→3→0→1. No
  overflow.
- `timer1IndicatorCountLeft/Right`: `unsigned char`, reset at
  `INDICATOR_BLINK_TICKS = 16` (post-FIX-A1). Wrap at 256 still happens
  before the limit is reached only if RB4/RB5 are momentarily released
  during the count — now that we use `>=`, even an over-shot value
  triggers reset on the next ISR.
- `warmUpCounter`: `int`, only incremented during boot (5 times then
  one more increment past `WARM_UP_PERIOD`). Stays at 6 forever after.
  No overflow.
- `upTimer/downTimer`: `int`, capped by transition triggers at 100 /
  1300 respectively. Reset on transition or 20-cycle reversal. No
  overflow.

## 13. `batteryMultiplier * emaBattery` overflow — Pass

`currentBatteryInstant = rawBatt * batteryMultiplier * 5855 / 10000000`,
computed in `unsigned long long`. Worst case: rawBatt = 4095 (12-bit
max), batteryMultiplier clamped to 554 (FIX-15). Intermediate:

```
4095 × 554 × 5855 = 13_287_768_660
```

Fits in `unsigned long long` (>2^32 but well under 2^64). After the
÷10000000 the result is ~1328, comfortably within `int` (16-bit signed
max 32767). **Pass**.

## 14. ADC Tad timing — Open / vendor-dependent

`ADCON1 |= 0b100` selects the ADC clock prescaler bits 0–2. At
Fosc = 16 MHz, Tad must be ≥ 1.6 µs (typical PIC16F minimum). The
mapping of `0b100` to a divider depends on the exact CMS79F variant —
on Microchip-equivalent parts it would be Fosc/4 = 250 ns, which is
**too fast** and could cause incomplete acquisition. On other CMS79F
revisions it may be Fosc/16 = 1 µs (still too fast) or Fosc/32 = 2 µs
(OK).

This audit cannot resolve the question without the vendor datasheet.
**Recommendation**: confirm `ADCON1` ADCS bit decoding from the CMS79F
datasheet for this part number, and if Tad is below 1.6 µs change to
the next-slower divider (typically `0b110` or `0b111`). The existing
single `nop` between channel select and `GODONE = 1` is far below the
required acquisition time at any plausible setting.

Not fixed in this audit; flagged as the only Open item.

## 15. Display multiplex stale-data tick — FIX-A5

Original sequence in each multiplex case:
1. Call `bitsCalculationN()` → shifts new bits into the SR.
2. Drive RA5/RA6/RB0 to select the next segment.
3. Call `latchBytes()` → SR contents go to the output pins.

Step 2 enables the *new* segment while the SR output still carries the
*previous* latch contents. The new segment briefly displays stale data
until step 3 latches the new data — a classic ghosting source on
multiplexed 7-segment displays.

**Fix applied**: re-ordered as blank → shift → latch → enable:
1. Blank all three segment-select pins (RA5=1, RA6=1, RB0=1) before
   shifting. While shifting, no segment is driven.
2. Call `bitsCalculationN()` to shift the new data.
3. Call `latchBytes()` to update SR output pins to the new value.
4. Enable exactly one segment-select pin (RA5/RA6/RB0 LOW depending
   on which case) — the new segment lights with the correct data
   already on the outputs.

This eliminates both the new-segment-with-stale-data window and the
old-segment-with-new-data window. The blanking adds a couple of
microseconds of dark time per multiplex tick, which is invisible at
~96 ms full-frame refresh.

## 16. Boot uninitialised reads — Pass

- `emaBattery` is initialised in `main()` from the multiplier-scaled
  raw ADC after `batteryMultiplierCalculation` completes, before
  Timer1 enables. The first ISR-context read sees a valid value.
- `currentSpeed` is `volatile int = 0` at file scope, so the first
  read is a defined zero. The first
  `currentSpeedDistanceCalculations` write happens after Timer1 starts
  but before any display function reads `currentSpeed` for output —
  one ISR tick later — so the display sees zero only on the first
  ~32 ms after boot, which is masked by the warm-up display
  sequence.
- `tempCurrentSpeed`: `int = 0` at file scope, smoothed-in over the
  first ~10 ticks via the 4:6 weighted blend.
- `currentBatteryInstant`: `volatile int = 0` at file scope; the first
  display tick during warm-up shows 0 V briefly, but the display
  alternator suppresses voltage display during the warm-up window.

Boot path is clean.

---

## What was changed in code

`cityLifeNew Lithium v2.1.4.c`:

- `#define INDICATOR_BLINK_TICKS 16U` added.
- ISR comparison switched from `== 200` to `>= INDICATOR_BLINK_TICKS`.
- `batteryMultiplierCalculation` now takes the mean of 8 ADC samples
  with `nop` spacing and a divide-by-zero guard; clamp preserved.
- `eeprom_distance_write` now invalidates the valid flag (writes
  `0x00`) before any distance byte is rewritten and rewrites `0xA5`
  only on full success.
- The Timer1 ISR multiplex sequence is now blank → shift → latch →
  enable, in all three cases.

## What was not changed (and why)

- `ADC_ALPHA_FP`, `WARM_UP_PERIOD`, `batterySamplingUp/Down` — tuned
  values, no defect found.
- Distance algorithm — trapezoidal sum is correct.
- Pending-flag race ordering — already safe, see §4.
- ADC `Tad` configuration — open question, vendor datasheet needed.
- `bitsCalculation6`'s `volatile int temp` — needlessly volatile but
  harmless; left unchanged to keep the diff minimal.
- `calculate_abs` is unused outside this file but matches the family
  style; left in place.

## Build impact

Change is source-only. No new symbols beyond `INDICATOR_BLINK_TICKS`
and `CAL_SAMPLES`. Code size delta: a handful of additional bytes for
the calibration loop and the extra valid-flag write path. No new ISR
work — the multiplex re-order is the same number of pin writes,
re-arranged.
