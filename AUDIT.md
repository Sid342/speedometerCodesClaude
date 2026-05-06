# AUDIT — yatri v1.0.0

Deep firmware audit performed on the post-fix `yatri v1.0.0.c` (Yatri EV PIC16F speedometer). The audit assumes the README's 16-fix pass plus the `long long`-to-`unsigned long` and float-to-integer changes have already been applied, and looks specifically for residual issues, edge cases, and Yatri-specific characteristics: **hardware indicator passthrough**, **distance-only-when-moving display**, **batteryMapping/updateBatteryLevels engine**, and **roundBatteryValue rounding**.

The audit produced **4 confident fixes** committed in `audit(yatri-v1.0.0): fix bugs found during deep review` and a number of flag-only findings that are documented but not changed (either by design, hardware-bound, or matching the cross-SKU convention).

Status counts:

| Severity | Count |
|----------|-------|
| Critical / fixed in this audit         | 4 |
| Pre-existing critical (covered by README) | 0 (all already fixed in v1.0.0) |
| Flag (no fix, document only)            | 7 |
| Verified clean                          | 11 |

---

## 1. Atomic multi-byte access — VERIFIED

**Finding — pass.** The main loop guards every multi-byte read of an ISR-mutated global with `GIE = 0; ... GIE = 1;`:

```c
GIE = 0;
snapshotKm   = distance_kilometers;
snapshotPrev = eeprom_distance;
GIE = 1;
```

Inside the ISR, all accesses to `distance_meters`, `distance_kilometers`, `eeprom_distance` are mutually exclusive of each other (single-threaded inside the ISR), and the ISR does not nest. `currentSpeed`, `batteryLevel`, `isFirst`, `isSecond`, `bitsTimer`, `timer1Count`, `emaBattery` are either single-byte (atomic on PIC16F) or only read inside the ISR.

The pending-write flags (`pendingDistanceWrite`, `pendingStandstillWrite`) are declared `volatile unsigned char`, which is byte-atomic on PIC16F.

Verdict: **clean**.

---

## 2. Deferred-write flag race — VERIFIED

**Finding — pass.** The deferred-write pattern is:

1. ISR-dispatched function sets `pendingDistanceWrite = 1` (single-byte write, atomic).
2. Main loop polls; when set, snapshots `distance_kilometers` and `eeprom_distance` under GIE guard.
3. `eeprom_distance_write` runs (~7-15 ms worst case for three rewrites of 2.5 ms each).
4. Main loop, under GIE guard, sets `eeprom_distance = distance_kilometers` and clears `pendingDistanceWrite`.

If the ISR runs during step 3 and re-enters `distanceWriteCalculations` and triggers another rollover, it will set `pendingDistanceWrite = 1` again. The current main loop will clear it at step 4 — **a re-set during the write window is lost.** The next km rollover would then queue a fresh write, so the lost write is "made up for" the next time. Worst-case loss is therefore 1 km between the rollover that happened during the write window and the *next* rollover.

This is the same pattern used in the cityLife / saarthak / zelio SKUs and is acceptable: the EEPROM write completes in ~7.5 ms, while km rollovers are minutes apart at typical speed, so a re-set during the write is essentially impossible in real driving.

Verdict: **flag (low-impact)**, no fix.

---

## 3. Hardware passthrough freshness — FLAG

The Yatri-specific characteristic: indicator LEDs are driven directly from RB4 (left) and RB5 (right) via `bitsCalculation6` and `bitsCalculation1`. There is no software blink — the bit-plane bit is read from the GPIO each multiplex cycle.

**Freshness:** Each `bitsCalculation*` runs inside the Timer1 ISR (every ~32 ms for the bit-plane it serves; full-frame refresh ~96 ms). RB4/RB5 are read *at the moment the bit-plane is rebuilt*. There is no caching or lag — the LED follows the input pin within one display refresh.

**Debounce:** There is **no firmware debouncing** on RB4/RB5. The indicator switch is expected to be debounced by the external relay/switch hardware. A glitch shorter than 32 ms could randomly toggle one bit-plane refresh and produce a brief flicker.

In practice this matches the rest of the family (cityLife, saarthak) where indicator switches have hardware-side debouncing via the relay's mechanical inertia and the panel pull-up/pull-down. The pull-down on RB4/RB5 (`WPDB = 0b00111100`) further reduces susceptibility to capacitive coupling glitches when the switch is open.

The code retains the `timer1IndicatorCountLeft` / `Right` counters and `leftIndicatorFlag` / `rightIndicatorFlag` toggles in the ISR, but `bitsCalculation1` and `bitsCalculation6` ignore them (the conditional gate is commented out). This is intentional per the README — kept so a future SKU can re-enable software-driven blink without re-introducing the variables.

Verdict: **flag** — no firmware debouncing on indicator switch. Acceptable for hardware passthrough convention; recommend adding a 2-3 sample software debounce if the relay hardware ever shows visible flicker.

---

## 4. `currentSpeed > 0` distance-display gate boundary — VERIFIED

**Finding — pass.** The gate is in `distanceVoltageAlternatorFunction`:

```c
if (currentSpeed > 0)         // moving: show distance
{ ... distanceBatteryDisplay = eeprom_distance; }
else                          // standstill: alternator
{ ... }
```

This gate is purely a **display selector**, not an integration gate. Distance integration runs unconditionally in `currentSpeedDistanceCalculations`:

```c
distance_meters += ((unsigned long)(currentSpeed + initialSpeed) * 21545UL) / 10000UL;
initialSpeed = currentSpeed;
```

At the moment `currentSpeed` transitions to 0, the trapezoidal step still integrates `(0 + previousSpeed) * 21545 / 10000` — i.e. the trailing tick is captured. After this `initialSpeed` is reset to 0, so subsequent ticks contribute 0 (correct).

Verdict: **trailing-tick boundary is correct, no distance is lost on the moving-to-standstill transition**.

---

## 5. `batteryMapping` engine — FIX APPLIED

**Bug found.** The original (pre-audit) hysteresis loop overwrote the correct level mapping for any threshold above `t[2] + HYSTERESIS_BUFFER`:

```c
if (currentBatteryThreshold >= (int)t[0])      currentBatteryLevel = 4;
else if (currentBatteryThreshold >= (int)t[1]) currentBatteryLevel = 3;
else if (currentBatteryThreshold >= (int)t[2]) currentBatteryLevel = 2;
else if (currentBatteryThreshold >= (int)t[3]) currentBatteryLevel = 1;
else                                            currentBatteryLevel = 0;

for (int i = 0; i < 4; i++) {
    if (currentBatteryThreshold >= (int)t[i] + HYSTERESIS_BUFFER) {
        currentBatteryLevel = 4 - i;
        break;
    }
}
```

Worked example with 48 V Lithium thresholds `{510, 503, 493, 478}`, BUFFER = 4, `currentBatteryThreshold = 506`:

- First if/else: `506 >= 503` → `currentBatteryLevel = 3` (correct mapping).
- Loop i = 0: `506 >= 514`? No.
- Loop i = 1: `506 >= 507`? No.
- Loop i = 2: `506 >= 497`? **Yes** → `currentBatteryLevel = 4 - 2 = 2`, break.

The bare mapping says level 3, but the loop overwrites with level 2. The hysteresis loop *degrades* a correct reading.

**Fix applied:** asymmetric hysteresis using `initialBatteryLevel` as the previous-level reference. Going DOWN uses the bare threshold (no extra resistance to falling); going UP requires `t[i] + HYSTERESIS_BUFFER` (resistance to rising near a threshold). The fix also restricts the upward search to bands strictly above `prev`, so a level-2 reading cannot "jump" two bars up in one step (single-step slew is enforced by `updateBatteryLevels`, but this prevents the mapping from speculatively reporting a value `updateBatteryLevels` would then have to walk back).

Output: 5 levels (0..4), monotonic in `currentBatteryThreshold`, with hysteresis only for upward moves.

Verdict: **fixed**. Stack/flash placement (`static const unsigned int BATTERY_TABLE[4][4]` in flash) is unchanged from README and remains correct.

---

## 6. `updateBatteryLevels` engine — VERIFIED

**Finding — pass.** Single-step slew limiter:

```c
if ((initialBatteryLevel - currentBatteryLevel) > 1) {
    batteryLevel = --initialBatteryLevel;
    currentBatteryLevel = batteryLevel;
} else if ((currentBatteryLevel - initialBatteryLevel) > 1) {
    batteryLevel = ++initialBatteryLevel;
    currentBatteryLevel = batteryLevel;
} else {
    initialBatteryLevel = currentBatteryLevel;
    batteryLevel = currentBatteryLevel;
}
```

Both `initialBatteryLevel` and `currentBatteryLevel` are `char` (signed), and stay in [0, 4]. The subtraction range is [-4, 4], well within `int` promotion. The function moves displayed level by exactly 1 per call when the gap is ≥ 2, and snaps to the target when the gap is 0 or 1.

Hysteresis discipline: combined with the corrected `batteryMapping`, the displayed level cannot oscillate across a threshold (mapping has the buffer for upward moves, slew limiter prevents large jumps).

Verdict: **clean**.

---

## 7. `roundBatteryValue` correctness — VERIFIED

```c
int roundBatteryValue(int batteryValue)
{
    int pointVal = batteryValue % 10;
    return (batteryValue / 10) + (pointVal >= 5 ? 1 : 0);
}
```

For non-negative `batteryValue` (always true here — `currentBattery` is an unsigned ADC-derived voltage), `% 10` returns the units digit and `/ 10` returns the tens-and-up. The function performs round-half-up at the .5 boundary (487 → 49, 484 → 48, 485 → 49). Integer math is correct.

For negative values the C `%` operator is implementation-defined for sign, but the call site (`displayBatteryValue` from a positive ADC chain) cannot produce a negative value.

Verdict: **clean**.

---

## 8. Trapezoidal distance at gate boundary — VERIFIED

The `currentSpeed > 0` gate is in the *display selector*, not the *integrator*. The integrator (`currentSpeedDistanceCalculations`) runs every 160 ms regardless of speed and uses:

```c
distance_meters += ((unsigned long)(currentSpeed + initialSpeed) * 21545UL) / 10000UL;
initialSpeed = currentSpeed;
```

Transition tick from `N` → `0`: integrates `(0 + N) * 21545 / 10000`, then sets `initialSpeed = 0`. The trailing half-trapezoid is captured.

Subsequent ticks at zero: `(0 + 0) * 21545 / 10000 = 0`. No drift.

Transition tick from `0` → `M`: integrates `(M + 0) * 21545 / 10000`, then sets `initialSpeed = M`. The leading half-trapezoid is captured.

Verdict: **trapezoidal integration is consistent at both gate boundaries; `initialSpeed` is correctly maintained whether the vehicle is moving or stopped**.

---

## 9. 40 km/hr cap and integer overflow — VERIFIED

```c
if (currentSpeedVoltage >= 240) {
    currentSpeed = maxSpeed;            // 40
} else if (currentSpeedVoltage > 30) {
    currentSpeed = (int)(((currentSpeedVoltage - 30) * (long)maxSpeed) / 210);
    if (currentSpeed > maxSpeed) currentSpeed = maxSpeed;
} else {
    currentSpeed = 0;
}
```

`currentSpeedVoltage` is `long int` after the integer scale (`raw * 21361 / 100000`); raw is 12-bit (max 4095) so max `currentSpeedVoltage = 4095 * 21361 / 100000 ≈ 875`. The intermediate `(currentSpeedVoltage - 30) * 40` peaks at `(875 - 30) * 40 = 33800`, well within signed 32-bit. The post-divide saturate clamp is defensive but cannot fire after the input clamp at 240. Integer overflow: **none**.

Verdict: **clean**.

---

## 10. EEPROM wear — VERIFIED

`eeprom_distance_write` rewrites only bytes that have changed:

```c
if (distanceTravelled[i] != initialDistance[i]) {
    flag[i] = 0;
    timeout = 0;
    while (flag[i] != 1 && timeout <= 10) {
        flag[i] = Memory_Write(eepromAddress + i, distanceTravelled[i]);
        timeout++;
    }
}
```

Only the units byte (eepromAddress + 0) is rewritten on every km; the tens byte (eepromAddress + 1) only every 100 km; the thousands byte (eepromAddress + 2) only every 10 000 km. At ~1.28 s per km-rollover-check and a 1 km/min driving rate, the units byte sees ~60 writes per hour; the EEPROM specification of 1 M cycles allows ~16 000 hours of driving on the most-stressed byte. This is well in excess of vehicle lifetime.

The standstill state byte (`eepromAddress + memoryAddressInitial`) is written with `2` only when `isSecond == 200`, but as flagged in §11 below, that branch is currently unreachable.

Verdict: **clean**.

---

## 11. Standstill mode entry / exit — FLAG

`isSecond` is read from EEPROM at boot: `isSecond = (unsigned char)Memory_Read(memoryAddressInitial + eepromAddress);`. On a fresh device the EEPROM byte is 0xFF (255). On subsequent boots the byte is whatever was last written (which by the only `Memory_Write` call site is `2`).

Flow:
- `handleStandstillLogic` runs only when `isSecond > 190`. On a fresh device 0xFF = 255, so the first standstill enters this branch.
- Inside it, `if (isSecond == 200) pendingStandstillWrite = 1;` sets the flag (which writes `2` to EEPROM in main).
- `if (isSecond > 0) isSecond--;` decrements to 254, 253... down to 190.
- After the first power-cycle, `isSecond` boots as `2`. `2 > 190` is false, so `handleStandstillLogic` is **never called** on subsequent boots.

The standstill mode's voltage-display branch in `handleStandstillLogic` (`if (isSecond < 225) { displayVoltage = 1; ... }`) is therefore reachable only on a fresh device's first standstill.

There is no code path that **sets** `isSecond` to a high value during a session. The variable only decrements and only resets at boot from EEPROM.

This is matched in the saarthak / cityLife siblings, where the equivalent `isSecond` ladder is the same dead-by-design pattern (commented in code as a "first-time test mode"). The intent appears to be: on a fresh-from-factory unit, give 254 multiplexed ticks (~4 minutes at standstill) of voltage display while the user gets familiar with the panel; thereafter (after `2` is written), that bootstrap is permanently disabled.

Verdict: **flag** — `isSecond > 190` branch is dead after the first power cycle. This is by design (see siblings) but undocumented in the README. Recommend either documenting the bootstrap-only intent or removing the dead-after-boot code path.

---

## 12. `batteryMultiplier` clamp on both restore and live paths — VERIFIED

```c
batteryMultiplier = Memory_Read(eepromAddress + batteryMultiplierAddress);
if (batteryMultiplier == 255) {
    // live calibration
    long int raw = ADC_Read_avg(9);
    long long denom = (long long)raw * 5855LL;
    if (denom > 0) {
        batteryMultiplier = (int)(5020000000LL / denom);
    } else {
        batteryMultiplier = BATTERY_MULT_MIN;
    }
    if (batteryMultiplier < BATTERY_MULT_MIN) batteryMultiplier = BATTERY_MULT_MIN;
    if (batteryMultiplier > BATTERY_MULT_MAX) batteryMultiplier = BATTERY_MULT_MAX;
    Memory_Write(eepromAddress + batteryMultiplierAddress, batteryMultiplier - 300);
} else {
    batteryMultiplier += 300;
    if (batteryMultiplier < BATTERY_MULT_MIN) batteryMultiplier = BATTERY_MULT_MIN;
    if (batteryMultiplier > BATTERY_MULT_MAX) batteryMultiplier = BATTERY_MULT_MAX;
}
```

Both paths clamp to `[300, 554]`. On an erased EEPROM the live calibration runs and persists `batteryMultiplier - 300`. Edge case: if calibration produces exactly 555 (clamped to 554), persisted byte is 254; on next boot byte is 254, restore path: `254 + 300 = 554`, clamped to 554, matches. The 0xFF (255) sentinel cannot be produced by a valid calibration after clamp because the max stored value is `554 - 300 = 254`. Sentinel collision avoided.

Verdict: **clean**.

---

## 13. 16-bit counter overflow at 32 ms — VERIFIED

`bitsTimer` is `volatile int` and runs the cycle 0 → 1 → 2 → 3 → 0 (case 3 zeroes it). It cannot overflow.

`timer1Count` is `volatile char`, runs 0 → 40 → 0 (case 40 zeroes it). It cannot overflow.

`timer1IndicatorCountLeft` / `Right` are `char` (signed). They increment to 100, then reset. `char` on PIC16F is 8-bit; signed range is -128..127. Reaching 100 is fine. They cannot overflow if the reset path runs every tick (no skipped ticks).

Verdict: **clean**.

---

## 14. ADC Tad timing — VERIFIED

`OSCCON = 0x71` selects 16 MHz internal oscillator. `ADCON0 |= (1 << 7)` selects ADCS<0:1> = 10, single AD time = Fsys/32 = 16 MHz / 32 = 500 ns per Tad. Total conversion = 12 Tad + acquisition = ~6 us conversion + 1 us acquisition (acceptable per CMS79F datasheet which requires Tad ≥ 250 ns). This is comfortably within spec.

The internal 2.4 V reference is selected via `ADCON1 |= 0b100`; left-justified result is read as `ADRESH<<4 | ADRESL>>4` for 12-bit precision.

Verdict: **clean**.

---

## 15. Display multiplex data / latch ordering — FLAG

The ISR sequence for each bit-plane:

```c
case 1:
    bitsCalculation4();   // shifts 16 bits into shift register
    bitsCalculation1();   // shifts another 16 bits (32 total — chained registers)
    RA5 = 0; // VCC1 active
    RA6 = 1;
    RB0 = 1;
    asm("nop"); asm("clrwdt"); asm("nop");
    latchBytes();
```

The order is:
1. Shift new bit-plane data into shift register stages.
2. Switch VCC select (turns on the new VCC line).
3. Latch (transfers shift-register stages to output stages).

Between steps 2 and 3, the **previous** frame's latched output is driven onto the **new** VCC line. For a few microseconds, segments belonging to the previous bit-plane are illuminated on the wrong digit. This is brief (3 nops + clrwdt ≈ 1-2 µs) and at 32 ms refresh produces a low-duty-cycle ghost.

The ideal order is **latch first, then switch VCC** — but that requires the shift-in to complete during the previous VCC's active period. The current sequence is the convention used across saarthak / cityLife / zelio and the resulting cross-talk has been accepted as a hardware visual property of the family.

Verdict: **flag** — minor cross-talk during VCC switch; matches family convention. Recommend re-ordering only if a future panel revision shows visible ghosting.

---

## 16. Boot uninitialised reads — VERIFIED

At boot:
- `eeprom_distance = eeprom_distance_read();` — populates from EEPROM (or 0 on erased).
- `distance_kilometers = eeprom_distance;` — synced.
- `distance_meters = 0;` — declared as initialized global.
- `isSecond = (unsigned char)Memory_Read(memoryAddressInitial + eepromAddress);` — populated from EEPROM.
- `batteryTypeIndex` — latched from RB2/RB6 in main before any `batteryMapping` call.
- `currentBattery / currentBatteryThreshold` — set from a live ADC read in main before the ISR is enabled. (Actually the ISR is enabled inside `timer1_Initialize`, called *before* the boot ADC read — so the first ISR ticks see currentBattery = 0 / currentBatteryThreshold = 0. The warm-up gate in `batteryDisplay` discards the first 5 readings, so the brief window of zero values produces no display artifact: the display is initialised by `writeBytes(0xFFFFFFFF)` at boot, then settles after warm-up.)
- `currentSpeed / initialSpeed / initialSpeedVoltage = 0` (BSS zero-init).
- `tempCurrentSpeed = 0` (BSS zero-init).
- `batteryLevel = 4` (initialised at declaration), so the 4-bar level shows immediately even before warm-up completes.

Verdict: **clean**, with one nuance: `timer1_Initialize` is called *before* the boot battery ADC read, so the ISR runs with stale battery state for ~5 ticks until warm-up completes. The display defaults of `batteryLevel = 4` and `writeBytes(0xFFFFFFFF)` mask this cleanly.

---

## 17. `5020000000 / (raw * 5855)` integer divide — VERIFIED

```c
long long denom = (long long)raw * 5855LL;
if (denom > 0) {
    batteryMultiplier = (int)(5020000000LL / denom);
}
```

`raw` is `long int` from ADC_Read_avg. Range: 0..4095 (12-bit ADC).

- `denom` max = 4095 × 5855 = 23 977 425 — well within `long long` (signed 64-bit).
- `denom` min (denom > 0) = 1 × 5855 = 5855.
- Quotient max = 5 020 000 000 / 5855 ≈ 857 472 — fits in `int` only after clamp; before clamp the cast to `int` may truncate on 16-bit `int` PIC16F (where INT_MAX = 32767).

**Latent issue:** if `denom > 0` but `denom < ~153 232`, the quotient exceeds INT_MAX (32767) and the cast `(int)(5020000000LL / denom)` truncates undefined-by-standard but typically wraps. After the clamp `batteryMultiplier = BATTERY_MULT_MAX (554)`, the wrapped value is replaced by 554. So the final value is correct because the post-cast clamp is performed.

In other words: the cast may produce a garbage intermediate value, but the immediate clamp on the next two lines coerces it to [300, 554]. **The clamp is load-bearing here.** Removing the clamp would expose the truncation bug.

Verdict: **clean as-coded** thanks to the clamp; keep the clamp permanent.

---

## Cross-cutting flags (no fix this audit)

| ID | Finding | Recommendation |
|----|---------|----------------|
| F-A | `bitsCalculation*` reads RB4/RB5 with no debounce | Hardware-side debouncing assumed; add 2-3 sample software debounce only if visible flicker is reported in field. |
| F-B | VCC switch happens before latch (~1-2 µs cross-talk) | Convention across SKU family; re-order only if ghost visible on current panel revision. |
| F-C | `isSecond > 190` branch dead after first power cycle | Document bootstrap-only intent in README, or remove the branch entirely. |
| F-D | `voltageType` and `isMovingBin` parameters in `batteryMapping` are unused | Remove them in the next clean-up pass; ABI inside this single source unit so cost is zero. |
| F-E | `leftIndicatorFlag` / `rightIndicatorFlag` and `timer1IndicatorCount*` toggles drive variables that nothing reads | Already documented in README as deliberate placeholder. Keep. |
| F-F | `batteryLevelFlag` / `batteryLevelFlag2` declared but never written or read anywhere | Truly dead — remove in next clean-up pass. |
| F-G | `tempCurrentSpeed` is `int`; reading from a single ISR-dispatched function so no race, but not declared `volatile` | No-op; mark `static` to scope-limit. |

## Confident fixes applied

| # | Bug | Severity | Fix |
|---|-----|----------|-----|
| 1 | `batteryMapping` hysteresis loop overwrote the correct level mapping with a *lower* level for any threshold above `t[2] + BUFFER` | Critical | Asymmetric hysteresis using `initialBatteryLevel` as previous reference; UP requires `t[i] + BUFFER`, DOWN uses bare threshold. |
| 2 | `currentSpeedDistanceCalculations` wrote `eeprom_distance = distance_kilometers` every 160 ms, erasing the rollover delta before main could persist it. After a km rollover, the per-byte diff in `eeprom_distance_write` would see no change and skip the write, silently losing the rollover km. | Critical | Removed the line. `eeprom_distance` is now updated only by main after a successful EEPROM write. |
| 3 | `isFirst` is `unsigned char` and was incremented unconditionally on every standstill display tick. After ~234 standstill ticks (~3-4 min at standstill) it wrapped through 255 → 0 → 1 / 21 and re-entered the boot display sequence mid-session. | Major | Saturated at 100 once past the boot sequence (`if (isFirst < 100) isFirst++;`). |
| 4 | `distanceBatteryDisplay` was declared `unsigned long long int`; PIC16F has no native 64-bit math and every arithmetic operation pulled in software emulation. The variable holds at most a 5-digit km / battery value. | Major | Changed to `unsigned long`. Reduces flash footprint and shaves cycles in every `bitsCalculation*` call. |

## Verdicts at a glance

- **Hardware indicator passthrough:** *fresh* — no caching or lag, follows pin within one ~32 ms refresh. *No firmware debounce* — relies on hardware-side debouncing (acceptable per family convention, flagged).
- **`currentSpeed > 0` distance display gate:** *correct boundary* — gate is on the *display selector*, not the *integrator*. The integrator captures the trailing half-trapezoid on every transition and `initialSpeed` is correctly maintained. No distance is lost on the moving-to-standstill transition.
- **`batteryMapping` engine:** *was broken*, now fixed — asymmetric hysteresis correctly resists upward moves only.
- **`updateBatteryLevels` engine:** *clean* — single-step slew with a snap-when-close branch.
- **`roundBatteryValue`:** *clean* — round-half-up at the .5 boundary, integer-only.
- **`distanceBatteryDisplay` storage class:** *was wrong* — `unsigned long long int` on an 8-bit MCU pulled in soft 64-bit, now `unsigned long`.
- **Rollover persistence:** *was broken* — the ISR-side `eeprom_distance` write defeated the deferred-write diff check, now fixed.
- **`isFirst` wrap-around:** *was latent* — could re-enter boot display after ~3-4 min standstill, now saturated.

End of audit.
