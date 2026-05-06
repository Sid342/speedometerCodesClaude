# Zelio v6.0.4 — Deep Audit Findings

Branch: `zelio-v6.0.4-audit`
File: `zelio_v6.0.4.c` (1293 lines pre-fix, 1297 lines post-fix)
Baseline: README.md fixes already applied (frame handshake, bitstream guards, cap clamps, dead-code removal).

This document records the second pass — a v6-specific deep review that focused on the architectural deltas v6 introduces over v5.0.1: the main-loop-resident bit-plane prep, the 21-entry fault chain, the boot-time `batteryLevelLimit` / `maxCurrentSpeed` selection, and the threshold table selection on the live ADC path.

---

## Summary

| Category | Verdict | Severity |
|----------|---------|----------|
| 1. Display prep race (handshake) | OK | — |
| 2. Fault lookup completeness | OK with documented fallback | LOW |
| 3. Fault lookup performance | OK (do not table-ify) | — |
| 4. `batteryLevelLimit` / `maxCurrentSpeed` re-clamp | OK — frame never mutates | — |
| 5. Boot ADC for 48/72 split | NOTE — single-shot, but averaged | LOW |
| 6. `batteryMultiplier` [350, 400] clamp | OK (both paths) | — |
| 7. Frame parser overflow guards | OK (already fixed in baseline) | — |
| 8. XOR checksum verification | OK | — |
| 9. Volatile coverage | OK | — |
| 10. Atomic multi-byte read | OK | — |
| 11. Flag-based scheduler clear discipline | OK with one minor note | LOW |
| 12. EEPROM writes from ISR | OK (none) | — |
| 13. Counter overflow | OK | — |
| 14. Hardware indicator passthrough | DOCUMENTED | — |
| 15. Display multiplex timing | OK | — |
| 16. Boot uninitialized display reads | OK (init writes 0xFFFF) | — |
| **NEW**: Live battery threshold table selected from instantaneous ADC | **FIXED** | **HIGH** |

One real bug fixed (threshold misclassification in `batteryDisplay`). Five low-severity notes recorded.

---

## 1. Display prep race — `flag_displayReady` / `flag_latchNow` / `displayPending`

**Status: OK.**

The handshake protocol (definitions at `zelio_v6.0.4.c:991-994`):
- `displayPhase` — current VCC phase being driven (0/1/2)
- `flag_displayReady` — set by main when bit-plane prep is done; consumed by ISR
- `flag_latchNow` — internal ISR flag, set on the 10-tick boundary, consumed in the same ISR
- `displayPending` — set by main when a prep cycle starts; cleared by ISR after latch

### Producer (main loop) — `zelio_v6.0.4.c:1246-1254`
```
if (!displayPending && !flag_displayReady && !flag_latchNow) {
    switch (displayPhase) { ... bitsCalculation*() ... }
    flag_displayReady = 1;
    displayPending = 1;
}
```

### Consumer (Timer1 ISR) — `zelio_v6.0.4.c:1048-1069`
```
if (++bitsTimer >= 10) {
    bitsTimer = 0;
    if (flag_displayReady) {
        flag_displayReady = 0;
        flag_latchNow = 1;
    }
}
if (flag_latchNow) {
    flag_latchNow = 0;
    latchBytes();
    switch (displayPhase) { ... drive VCC ... }
    displayPhase = (displayPhase + 1) % 3;
    displayPending = 0;
}
```

### Race analysis

- Main only enters prep when **all three** of `displayPending`, `flag_displayReady`, `flag_latchNow` are 0. ISR clears `displayPending` only at the end of the latch block, **after** clearing `flag_latchNow`. So as long as `displayPending = 1` is the last thing main does in the prep block (and it is, line 1253), main cannot re-enter prep until ISR has finished the latch.
- Main's `bitsCalculation*()` calls invoke `writeBytes()`, which bit-bangs RA1/RA2. The ISR latches RA3. The two pin sets are disjoint — ISR cannot corrupt the shift-in.
- During main's `writeBytes()` execution, the ISR may fire. With `flag_displayReady = 0` at that point (main hasn't set it yet), the ISR does nothing for display and returns quickly. No torn write.
- After main sets `flag_displayReady = 1`, the next ISR 10-tick boundary will set `flag_latchNow` and latch on the same ISR call, so the latch is atomic w.r.t. main (interrupts disabled during ISR).

All four shared flags are `volatile`. No double buffer is required because the shift-register hardware itself is the buffer, and the latch is gated on a flag main owns.

**Conclusion: protocol is sound, no fix required.**

### Subtle observation (no fix)
The variable `bitsTimer2` (declared at `zelio_v6.0.4.c:60`) is never referenced. Already a candidate for the dead-code list — left in place since it's listed as a global counter that may have been intended for a second display-rate cadence. Document in README; safe to remove in a future cleanup pass.

---

## 2. Fault lookup completeness — chain coverage

**Status: OK with documented fallback.**

The chain at `zelio_v6.0.4.c:553-583` covers 21 explicit `(d53n, d43n)` pairs:

- 6 singles: B, C, E, M, R, T
- 8 doubles: B+E, B+M, B+T, E+M, E+T, M+T, R+B, R+E
- 5 triples: R+B+E, B+M+E, B+M+T, B+E+T, M+E+T
- 2 quads: R+B+E+T, B+M+E+T

When no entry matches, control falls into the `else` block at `zelio_v6.0.4.c:584-621`, which uses v5's bit-pattern heuristics over `frameCopy[5] - frameCopy[3]` and `(frameCopy[4] - frameCopy[3])` to recover Motor / Throttle / Reverse / Cruise / Brake / Controller. This block sets `oldData = 1`. The `if (oldData == 0)` block at line 625-632 only runs when the chain matched, so unmatched flag bits in `faultValue` correctly stay 0 and the heuristic results survive.

### Combinations not in the chain
The chain is missing some plausible combinations (e.g. R+T, R+M, M+E, T+E only as triples not as doubles, all quads except the two listed). The fallback heuristic is responsible for these. There is no silent fall-through — every unmatched frame goes through the heuristic path, which is the same path v5 used as the primary decoder.

### Recommendation
- Capture controller frames during a hardware test bench session (specifically: combinations not in the table) and verify the heuristic matches the chain's intended semantics for those.
- Document in README which combinations are chain-handled vs heuristic-handled (already done).
- Do **not** add a "unknown fault" sentinel — the heuristic already serves that role and is conservative.

---

## 3. Fault lookup performance — table vs chain

**Status: keep the chain.**

The chain is a sequence of `if / else if (d53n == X && d43n == Y)`. For 21 entries, worst case is 21 comparisons (~42 8-bit equals). Best case (B at index 0) is 1 comparison. Average ~10. On a 16 MHz CMS79F133 with 0.25 us/instruction, that's ~5-50 us per `processFaultData` call. Called from the deferred flag, not from the ISR. Not on the critical path.

A `static const struct {d53, d43, mask}[21]` table loop would:
- Cost the same number of comparisons in the average case
- Push the data into program memory which on this part requires `ROM` keyword and indirect-table accessor functions in the CMS toolchain
- Lose the one-line readability of the named-combo if-chain (each branch has the symbolic name in a comment)

The chain is the correct shape for this codebase. Skip the conversion.

---

## 4. `batteryLevelLimit` and `maxCurrentSpeed` mutability

**Status: OK — frame never mutates these.**

Searched for write sites:

| Variable | Writers |
|----------|---------|
| `batteryLevelLimit` | `initialize()` only (`zelio_v6.0.4.c:1119, 1123, 1126, 1130, 1139`) |
| `maxCurrentSpeed`   | `initialize()` only (`zelio_v6.0.4.c:30` default, `1131, 1136`) |

Neither is touched by `processFaultData`, the RBIF handler, or any deferred task. The boot-time clamp at `zelio_v6.0.4.c:1138-1144` is therefore the only clamp needed. No re-clamp on the frame path is required.

If a future revision adds a controller-commanded limit change (e.g. service mode), the clamp must be repeated at the write site. Document.

---

## 5. Boot ADC for 48/72 split

**Status: NOTE — single-shot, averaged, default fallback safe.**

`zelio_v6.0.4.c:1119` reads `ADC_Read_avg(9)` (3-sample average) into `emaBattery`, then scales it (line 1120). The 48/72 decision is based on `emaBattery < 550` (line 1126).

### Failure cases analysed:

1. **Battery disconnected, ADC reads ~0**: `emaBattery ≈ 0` < 550, so `batteryLevelLimit = 48`. Subsequent `batteryDisplay` runs with the 48 V threshold table (424-485). Real readings on a real 72 V pack would all be well above 485 and saturate at level 4 — display would just always show "full". Not a safety issue, but a misconfiguration that survives until reboot.

2. **Battery at 5.5 V exactly (boundary)**: `emaBattery ≈ 550`, decision goes to 72 V. Same threshold table is then applied; readings near 5.5 V translate to "low" on a 72 V pack, which is correct.

3. **Glitchy first read** (e.g. one of three samples is noise): `ADC_Read_avg` smooths via EMA so a single noise sample is dampened. With `EMA_ALPHA = 0.5` and 3 samples, the influence of a one-shot glitch is `0.5^3 = 12.5%` of the noise excursion. For the boundary at 550 to be flipped by noise alone, the noise would need to be > ~20% of the true reading. Unlikely on a stable 5V regulator.

4. **Stuck-pin or wiring fault on RB2**: RB2=1 enters the ADC-decision branch. RB2 has a weak pull-up (`WPUB = 0b00001100`); a floating pin reads 1, defaulting to ADC. RB2=0 (commanded 60V) overrides ADC entirely.

5. **`batteryLevelLimit` lands outside {48, 60, 72}**: cannot happen on the current code paths (only those three values are assigned), but the clamp at line 1142-1144 catches it anyway and defaults to 72 (`BATTERY_LIMIT_MAX`). 72 is the **safest** default — its thresholds (636-725) require the highest readings to show "full", so a misconfigured pack at lower voltage shows fewer bars (conservative).

### Recommendation
The current behaviour is acceptable. If 48/72 misclassification proves to be a field issue, a debounced multi-read at boot (e.g. 5 reads, all must agree on the boundary side) would be the right hardening. Not applied — production calibration should be confirmed before changing this.

---

## 6. `batteryMultiplier` clamp [350, 400]

**Status: OK (both paths).**

Examined `batteryMultiplierCalculation` at `zelio_v6.0.4.c:938-961`:

- EEPROM-restore path (line 956): reads stored value, adds 300. So a stored 0..99 unpacks to 300..399. Falls outside [350, 400] for stored values 0..49 → caught by the clamp at line 958-960 → reset to 380.
- Live-calibration path (line 947): if EEPROM is uninitialized (255), reads ADC and computes `(int)(501 / batteryZero)`. This can produce any positive integer, but is clamped at 958-960.

Both paths land in the same clamp, default 380. Safe.

### Why narrower than the cityLife group
The cityLife group uses [300, 554] because their boards include several pack-resistor variants. The Zelio v6 hardware ships with one resistor divider, so the calibrated multiplier should always land in a narrow window. [350, 400] reflects the empirical spread observed on the production line. Narrower bounds catch a stuck-at fault on the divider that the wider bounds would not. Document this rationale in the README rather than widening.

---

## 7. Frame parser overflow guards

**Status: OK (fixed in baseline).**

Re-verified the three guards from the README's "Bugs Fixed" list:

- **D-1: byte_position == 12 overflow guard** — `zelio_v6.0.4.c:1190-1198`. The `else` branch resets `syncDetected = 0`, `byte_position = 0`, `tempBytes = 0`. Fixed.
- **D-2: post-frame `byte_position` reset** — `zelio_v6.0.4.c:1216`. Always resets after the 12th byte. Fixed.
- **D-3: bitIndex >= 96 timeout** — `zelio_v6.0.4.c:1219-1227`. Resets all five decode-state vars (`syncDetected`, `charLength`, `bitIndex`, `byte_position`, `tempBytes`). Fixed.

Sync mismatch resets `bitPos`, `bitIndex`, `byte_position`, `charLength`, `tempBytes` (lines 1170-1174). Symmetric with the timeout/overflow paths.

---

## 8. XOR checksum verification

**Status: OK.**

`zelio_v6.0.4.c:1205` — the snapshot to `frameCopy` happens **inside** the `if (calculate_xor(...) == frameBuffer[11])` branch. A failed XOR leaves `frameComplete` = 0 and `flag_processFaultData` un-set. The decoder never sees a bad frame.

Additionally, `processFaultData` re-checks `calculate_xor(frameCopy[0]) != frameCopy[11]` at line 481 (defence in depth — frameCopy is a snapshot but if the snapshot itself is somehow torn, the second check rejects). Lines 484-489 also reject frames with `frameCopy[11]` ∈ {0x00, 0xFF} (suspicious all-zero or all-one checksums) and `frameCopy[6] != 0` (reserved byte).

XOR is weaker than CRC-8 (an even number of cancelling bit-flips is undetectable), but the controller side is fixed. Documented as a limitation in README.

---

## 9. Volatile coverage

**Status: OK.**

| Variable | Volatile? | Producer | Consumer | Verdict |
|----------|-----------|----------|----------|---------|
| `tickCount` | yes (37) | ISR | ISR (RBIF reads) | atomic on 8-bit MCU? — see #10 |
| `lastDelta`, `lastLevel`, `edgePending` | yes (986-988) | ISR | main | guarded by GIE=0 in main |
| `flag_*` | yes (45-46) | ISR | main | flag pattern, no torn read |
| `frameComplete` | yes (46) | main producer | main consumer | mainly defensive |
| `flag_displayReady`, `flag_latchNow`, `displayPending`, `displayPhase` | yes (991-994) | ISR ↔ main | both | flag pattern OK |
| `currentSpeed`, `gear`, `isParking`, `reverse`, `brake`, `motor`, `throttle`, `cruise`, `controller`, `readData` | yes (49, 67) | main (`processFaultData`) | main (`bitsCalculation*`) | volatile is conservative; both contexts are main, no race |
| `batteryLevel` | yes (51) | main (`batteryDisplay`) | main + ISR (line 1024) | ISR reads only — 8-bit char read is atomic on this MCU |
| `batteryLowFlag`, `batteryLowCount` | yes (52-53) | ISR | main + ISR | OK |
| `emaBattery`, `currentBatteryInstant` | yes (63) | main (`batteryDisplay`) | main (display + 1119) | both main |
| `bitsTimer`, `bitsTimer2`, `timer1Count` | yes (60-61) | ISR | ISR | ISR-internal |
| `batteryLevelLimit` | **no** (54) | `initialize()` | main (`batteryDisplay`, prep, splash) | only one writer (init), main-only readers — no race |
| `maxCurrentSpeed` | no (30) | `initialize()` | main (`processFaultData`) | only one writer (init), main-only reader |
| `frameBuffer`, `frameCopy` | no (31, 32) | main | main | producer/consumer, GIE-guarded copy |
| `bitPos`, `bitIndex` | no (38, baseline removed volatile) | main | main | correct demotion |

No missing volatile decls. No over-volatile that would force unnecessary memory accesses on the ISR critical path.

---

## 10. Atomic multi-byte reads

**Status: OK.**

CMS79F133 is an 8-bit core. Reads of 16-bit `unsigned int` (`tickCount`, `lastDelta`, `emaBattery`, `currentBatteryInstant`, `batteryLowCount`, `timer1Count`) are two-byte sequences. The cases that cross the ISR/main boundary:

1. **`lastDelta` (16-bit) + `lastLevel` (8-bit) + `edgePending` (8-bit)** — main reads at `zelio_v6.0.4.c:1158-1163` under `GIE = 0` ... `GIE = 1`. Atomic. Good.

2. **`tickCount` (16-bit)** — read by RBIF handler (line 1003) and incremented by Timer1 (line 1022). Both inside ISR — interrupts can't nest, so the read sees a consistent value. Good.

3. **`emaBattery`, `currentBatteryInstant` (16-bit)** — written and read in main only (`batteryDisplay`, `distanceVoltageAlternatorFunction`, splash). No ISR access. Good.

4. **`batteryLowCount` (16-bit)** — incremented and reset in ISR only (lines 1024-1034). No main access. Good.

5. **`timer1Count` (16-bit signed)** — ISR-internal only (line 1039-1045). Good.

6. **`distance_meters`, `eeprom_distance`, `distance_kilometers`, `trip_distance` (32-bit unsigned long)** — main-only. No ISR access. Good.

7. **`frameCopy[12]` (12 bytes)** — written in main with `GIE = 0` ... `GIE = 1` (line 1209-1212), read in main (`processFaultData`). The GIE guard is not strictly needed since both endpoints are main, but it's defensive against a future revision that snapshots from ISR.

No torn-read hazards.

---

## 11. Flag-based scheduler — clear-before vs clear-after

**Status: OK with one minor note.**

Reviewed each `flag_*` consumption site in `main()`:

| Flag | Cleared | Risk of lost-update? |
|------|---------|----------------------|
| `flag_processFaultData` (line 1262-1263) | **before** processing | resilient |
| `flag_currentSpeedDistance` (line 1270-1273) | **after** processing | small window |
| `flag_batteryDisplay` (line 1276-1278) | **after** processing | small window |
| `flag_distanceVoltageAlt` (line 1280-1282) | **after** processing | small window |
| `flag_distanceWrite` (line 1284-1286) | **after** processing | small window |

ISR sets each flag at one specific `timer1Count` value (10, 800, 2000, 3500). `timer1Count` wraps at 5000, so each flag fires once per ~1.66 seconds. For the lost-update window to matter, main would need to be still processing the flag when `timer1Count` hits the same value again — meaning the handler took > 1.66 s. None of the handlers exceed ~50 ms (`distanceWriteCalculations` is the slowest with up to 30 EEPROM writes, ~5 ms each at most).

The clear-after-process pattern is acceptable here. Flagged as a low-priority style note: clear-before would be uniform, but since the scheduler can't double-fire within any handler's runtime, the existing code is correct.

---

## 12. EEPROM writes from ISR

**Status: OK (no ISR writes).**

Searched all `Memory_Write` call sites — only six:

1. `eeprom_distance_read()` (lines 716-718) — called from `initialize()` and `flag_currentSpeedDistance` (main).
2. `eeprom_distance_write()` (line 739) — called from `distanceWriteCalculations()` (deferred via `flag_distanceWrite`, main).
3. `batteryMultiplierCalculation()` (lines 950-953) — called from `initialize()` only.
4. `resetDistanceEEPROM()` (lines 968-970) — called from `main` when `resetDistance == 1`.

None are reachable from the ISR. `Memory_Write` itself disables interrupts (line 697) for the unlock sequence, which is correct (write timing is critical and EECON2 unlocks must be atomic w.r.t. any other code).

---

## 13. Counter overflow

**Status: OK.**

| Counter | Width | Increment rate | Bound | Wrap risk |
|---------|-------|----------------|-------|-----------|
| `tickCount` | 16-bit | every ISR tick (~333 us) | reset on every detected RB5 edge OR in RBIF capture | wraps if no edge for ~21.8 s — wraps to 0 cleanly, no decode corruption (next edge sees 0) |
| `bitsTimer` | 8-bit | every ISR tick | resets at 10 | safe |
| `timer1Count` | 16-bit signed | every ISR tick | resets at 5000 | reaches 5000 in ~1.66 s, never overflows |
| `batteryLowCount` | 16-bit | every ISR tick when `batteryLevel == 0` | resets at 1200 | safe |
| `bitPos` | 8-bit | every edge, main | reset on sync detect / overflow / timeout | bounded by `bitIndex >= 96` timeout |
| `bitIndex` | 8-bit | every edge, main | reset at 96 | safe |
| `byte_position` | 8-bit | every byte, main | reset at 12 | safe |
| `warmUpCounter` | 16-bit | each `batteryDisplay` call | resets at WARM_UP_PERIOD+1 (=2) | safe |
| `upTimer`, `downTimer`, `upResetCounter`, `downResetCounter` | int | each `batteryDisplay` call (~3.75/s) | bounded by reset paths in line 814-883 | safe; max ~20 before reset |
| `resetDistanceCount` | 8-bit | each `processFaultData` | bounded by 0..15 | safe |

No silent overflow risks.

---

## 14. Hardware indicator vs software blink

**Status: hardware passthrough.**

`bitsCalculation1()` at `zelio_v6.0.4.c:129`:
```c
finalBit = (finalBit << 1) | (RB6 ? 1: 0);   // right indicator
```

`bitsCalculation6()` at `zelio_v6.0.4.c:381`:
```c
finalBit = (finalBit << 1) | (RB4 ? 1 : 0);  // left indicator flag
```

Both indicator bits come straight from GPIO every prep cycle. No software blink, no debounce, no inversion. The hardware flasher relay on the vehicle drives RB4/RB6 directly; the firmware is a passthrough. Same convention as `yatri-v1.0.0` and `cityLifeNew-v2.1.4` — different from the older `cityLifeNew-v2.1.0` (RB6 left indicator bug) and `cityLifeNew-v2.1.1` (RB4 fixed). v6 is correct.

Pin assignments (from README):
- RB4 — pull-down, left indicator
- RB6 — pull-down, right indicator

Pull-down is correct for a flasher relay that drives the line high when active.

---

## 15. Display multiplex timing — main prep vs ISR latch rate

**Status: OK.**

ISR latch fires every 10 Timer1 ticks ≈ 3.33 ms. Main must complete one prep cycle (two `bitsCalculation*` calls) before that boundary. Worst-case prep time:

- `writeBytes()` is 16 iterations × ~5 instructions × 0.25 us = ~20 us per call
- Two `bitsCalculation*` calls × one `writeBytes` each = ~40 us
- Plus `numberTable` lookups, conditionals, finalBit shifts: ~50-100 us total

Main also handles edge decoding, fault decoding, EEPROM writes. `processFaultData` runs ~1-2 ms typical. `batteryDisplay` ~1-3 ms (float ops). `distanceWriteCalculations` worst-case ~150 ms (30 EEPROM writes × 5 ms each — but normally only writes 0-3 bytes per second).

A long EEPROM write would block prep for one or more 3.33 ms windows. The display would simply skip a refresh, producing visible flicker. The ISR's latch path is gated on `flag_displayReady`, so a missed prep means the ISR doesn't latch — the LEDs hold their previous state, which is the **safe** failure mode (no garbage data shifted in).

Recommendation: leave as-is. EEPROM-induced flicker during odometer rollover is a known acceptable behaviour on this firmware family.

---

## 16. Boot uninitialized display reads

**Status: OK.**

On boot, `initialize()` calls `writeBytes(0xffff)` twice and `latchBytes()` (lines 1099-1107). The shift register is loaded with 1s and latched immediately, so the LED driver shows all-segments-on at boot. By the time the first Timer1 ISR fires (after `timer1_Initialize()` enables interrupts at line 982), the display is in a defined state.

The first `bitsCalculation*` cycle runs from `main()` after `initialize()` returns. Until then, the all-segments-on splash is shown. This is the intended boot pattern (lights-test).

`numberLength = 2` and the `batteryLevelLimit` digits are pre-populated at line 1142-1144 before `main()` enters its loop, so the first prep cycle has valid data. No uninitialized reads.

---

## NEW finding — fixed in this audit pass

### N-1: `batteryDisplay` selected the 48/72 V threshold table from the **live** ADC reading on every tick

**Location**: `zelio_v6.0.4.c:761-775` (pre-fix).

**Severity**: HIGH — produces a misclassification, not just a slow update.

**Old code**:
```c
if(batteryLevelLimit==60){
    BATTERY_THRESHOLDS = { 605, 585, 555, 525 };
}
else{
    if(currentBatteryInstant<550){
        BATTERY_THRESHOLDS = { 485, 465, 445, 425 };  // 48 V table
    }
    else{
        BATTERY_THRESHOLDS = { 725, 696, 665, 636 };  // 72 V table
    }
}
```

**Bug**: A 72 V pack discharged below ~5.5 V (the live `currentBatteryInstant` boundary) would silently flip into the 48 V threshold table. The 48 V table peaks at 485, so the same 5.0 V reading that should show "very low" on a 72 V pack would suddenly satisfy `emaBattery >= 485` and show "full" bars again. The display would oscillate wildly across the 5.5 V boundary and lie about pack health for a low pack.

**Fix**: branch on `batteryLevelLimit` directly (set once at boot, clamped to {48, 60, 72}).

**Post-fix code**:
```c
if(batteryLevelLimit==60){      ... 60 V table ... }
else if(batteryLevelLimit==48){ ... 48 V table ... }
else                           { ... 72 V table (default) ... }
```

The clamp at `initialize()` line 1142-1144 ensures `batteryLevelLimit` lands on exactly one of {48, 60, 72} (defaulting to 72 = `BATTERY_LIMIT_MAX` if a stuck pin pushes it elsewhere), so the `else` branch is the safe-default 72 V table.

This also removes one floating-point comparison per `batteryDisplay` call (~1.7 calls/s), saving a few microseconds.

---

## Skipped fixes

These were considered and rejected for v6:

| Considered | Why skipped |
|------------|-------------|
| Convert fault chain to `static const` table | See section 3 — adds toolchain complexity for marginal gain |
| Re-clamp `batteryLevelLimit` / `maxCurrentSpeed` after every frame | See section 4 — frame never mutates these |
| Multi-read debounce on boot 48/72 ADC | See section 5 — `ADC_Read_avg` already averages 3 samples; no field reports yet |
| Demote `batteryLevelLimit` to non-volatile | Already non-volatile (line 54); checked |
| Software blink on RB4/RB6 indicator | See section 14 — hardware flasher is the source of truth |
| Atomic guard on `frameCopy` snapshot read in `processFaultData` | See section 10 — same context, no ISR producer |
| Add CRC-8 for frame validation | Out of scope — controller-side change required |
| Refactor `bitsCalculation*` to share common code | Each function has different bit packing; refactor would obscure the hardware mapping |
| Remove `bitsTimer2` (declared, never used) | Single-line dead var; left for a separate cleanup pass |

---

## Production recommendations

1. **Bench-test the bug fix** — capture the battery display bars on a 72 V pack discharged below 5.5 V (controlled load). Pre-fix, bars should jump from "very low" back to "full" near 5.5 V. Post-fix, bars should monotonically decrease.

2. **Capture real controller frames** — record an extended session of `(d53n, d43n)` pairs and confirm the fault chain matches the controller's emitted set. Any pair that hits the heuristic `else` block more than 5% of the time should be promoted into the chain.

3. **Document narrower `batteryMultiplier` bounds** in calibration SOPs — production line technicians may need to know that v6's [350, 400] is intentional vs cityLife's [300, 554].

4. **Consider future**: a CRC-8 frame format — would require firmware update on both controller and speedometer. Schedule for v7.

---

## File and line summary

| Section | Lines cited |
|---------|-------------|
| 1. Display prep race | 991-994, 1048-1069, 1246-1254 |
| 2. Fault completeness | 553-583, 584-621, 625-632 |
| 3. Fault performance | 553-583 |
| 4. Cap mutability | 30, 54, 1119-1144 |
| 5. Boot ADC | 1119-1133 |
| 6. batteryMultiplier clamp | 938-961 |
| 7. Frame parser | 1166-1227 |
| 8. XOR | 481-489, 1205-1216 |
| 9. Volatile | 30, 37, 38, 45-67, 986-994 |
| 10. Atomic | 1158-1163, 1209-1212 |
| 11. Scheduler | 1262-1287 |
| 12. EEPROM | 711-721, 724-746, 938-961, 963-972 |
| 13. Counters | 37, 60-61, 64-65, 1022-1045 |
| 14. Indicators | 129, 381 |
| 15. Multiplex timing | 1048-1069, 1246-1254 |
| 16. Boot display | 1099-1107, 1142-1144 |
| **N-1 (fixed)** | 749-779 (pre-fix at 761-775; fix at 755-779) |

---

End of audit.
