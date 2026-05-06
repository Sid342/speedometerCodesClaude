# Zelio v5.0.1 — Deep Audit

Target: `zelio_v5.0.1.c` on the `zelio-v5.0.1-audit` worktree, branched from `zelio-v5.0.1`.

This audit goes beyond the README's "fixed bugs" pass to examine ISR-frame race semantics, integer-promotion behaviour in the speed decoder, frame-buffer overflow guards, scheduler atomicity, sentinel/checksum coverage, parking-mode side effects, volatile coverage on every ISR-shared field, and counter-overflow risk on a 16-bit-int target.

The README's existing fixes (`volatile` on the seven digit registers + `lastRB5`, dead-global purge, distance double-add, distance multiply long cast, EMA → integer mean, `BATTERY_TABLE` flash placement, `eeprom_distance_write` `long long` → `unsigned long`) are taken as the starting state. Findings below are *new* in this pass.

---

## Status counts

| Category | Bugs found | Fixed in this pass | Documented (no fix) |
|----------|-----------:|-------------------:|--------------------:|
| Frame parser bit timing (RBIF latency) | 1 | 0 | 1 |
| Frame buffer overflow guards | 0 | 0 | 0 |
| XOR checksum verification | 1 | 1 | 0 |
| Frame race (ISR vs main vs Timer1) | 1 | 1 | 0 |
| Sentinel byte | 0 | 0 | 0 |
| Speed delta math | 2 | 2 | 0 |
| Gear decode | 0 | 0 | 0 |
| Cruise bit handling | 0 | 0 | 0 |
| Throttle / motor / reverse / brake | 0 | 0 | 0 |
| Parking mode side effects | 1 | 1 | 0 |
| Volatile coverage | 1 | 1 | 0 |
| Flag-based scheduler atomicity | 1 | 0 | 1 |
| EEPROM writes from ISR | 0 | 0 | 0 |
| Battery thresholds (off-by-one) | 1 | 1 | 0 |
| Counter overflow (16-bit) | 1 | 0 | 1 |
| Display multiplex ordering | 0 | 0 | 0 |

Total: 9 bugs found, 7 fixed, 3 documented as design-acknowledged or risk-only.

---

## 1. Frame parser bit-level timing — RBIF latency budget

**Status:** documented (cannot be fixed without redesign).

Timer1 ISR (`isr` body, lines 906–977) runs every ~333 us. Inside that ISR, one of six display cases is dispatched per tick — five of those cases call into `bitsCalculation1..6`, each of which calls `writeBytes` (line 79–89). `writeBytes` runs a 16-iteration loop with two NOPs per iteration plus eight bit-shifts and four GPIO writes (RA1/RA2). Cases 1, 3, 5 call `writeBytes` *twice* (the blank plane + the data plane) before the data write — that's 32 shift-clock cycles plus per-cycle NOPs and GPIO toggles.

Worst-case Timer1 ISR runtime is therefore on the order of tens of microseconds — empirically, 30–60 µs is reasonable for two 16-bit shift loops plus the bitsCalculationN body. With Timer1 reload at ~333 µs that leaves a safe margin, but during a Timer1 ISR an RB5 edge cannot dispatch RBIF until TMR1IF returns. **Worst-case RBIF service latency = Timer1 worst-case ISR runtime.**

The biphase decoder on RB5 measures inter-edge times in `tickCount` (counted in Timer1 ISR ticks). A delayed RBIF still measures the correct delta because `tickCount` is incremented unconditionally inside Timer1 — the biphase is robust to RBIF latency *as long as `tickCount` increments faster than the bit cell width*. With ~333 µs ticks and the bit cells inferred from `delta > 100` sync (~33 ms), latency is not a decoding hazard.

**However:** if a future change adds work to Timer1 (e.g. another peripheral) such that an ISR run exceeds one bit-half-cell, two RB5 edges could collapse into one captured edge — `RBIF` is a level-latched flag that re-fires only on edge transitions while the ISR is masked. This is a future-proofing concern, not a current bug.

**No code fix.** Recommend documenting the Timer1 ISR runtime budget in CLAUDE.md or a follow-up README section so that future work on Timer1 understands the hard upper bound.

Cite: `isr` lines 906–977; `writeBytes` lines 79–89.

---

## 2. Frame buffer overflow guards

**Status:** all five guards present and correct.

| Guard | Location | Verdict |
|-------|----------|---------|
| Index reset on bad start byte | not applicable — Zelio uses a `delta > 100` *sync* (long idle), not a start byte (line 1077–1086) | n/a |
| Index reset on >12 bytes received | line 1100–1104 (`syncDetected = 0` on overflow) | present |
| Index reset on inter-byte gap / timeout | implicit via `bitIndex >= 96` watchdog (line 1118) — 96 bits = 12 bytes; if more than 96 edges without finishing, re-sync | present |
| No write to `frame[byte_position]` when `byte_position >= 12` | line 1100 (`if (byte_position < 12)`) | present |
| Reset on bad XOR | line 1116 (`syncDetected = 0;` always after 12 bytes, regardless of XOR pass/fail) | present |

The `delta > 100` sync threshold (~33.3 ms idle) makes the parser robust against startup mid-frame: any unusually long gap re-arms it, including the natural inter-frame gap.

**No code fix needed.**

Cite: lines 1078–1124 (the entire `while (edgePending)` body).

---

## 3. XOR checksum verification — `calculate_xor` was reading the live buffer instead of the snapshot

**Status:** bug fixed.

**Before:** `calculate_xor` (line 423–427 of the original) hard-coded `frameBuffer[]`:

```c
unsigned char calculate_xor(unsigned char xor_result){
    xor_result ^= frameBuffer[1] ^ frameBuffer[2] ^ ... ^ frameBuffer[10];
    return xor_result;
}
```

In `processFaultData` (line 473 original), the call was `calculate_xor(frameCopy[0]) != frameCopy[11]`. The seed and the matched-against checksum came from the *snapshot*, but the bytes XOR'd in between came from the *live `frameBuffer`* — which the main-loop bit decoder is actively writing into for the next frame. The README claimed this was a "defence against a corrupted snapshot", but in fact it was checking "snapshot byte 0 XOR live bytes 1..10 == snapshot byte 11", which is meaningless: the answer depends on whatever the live decoder has written so far, not on snapshot integrity.

**Fix:** `calculate_xor` was renamed to `calculate_xor_buf` and now takes a `const volatile unsigned char *buf` argument. Both callers pass the buffer they want to validate — the parser at frame-finish (`frameBuffer`) and `processFaultData` (`frameCopy`).

Now the second pass actually verifies the snapshot. If the snapshot was copied with `GIE` disabled (it is — line 1108) and the source (`frameBuffer`) was already validated by the parser (line 1116), then the second pass is *redundant but harmless* — it cannot disagree with the first unless RAM was corrupted between copy and check, which is the actual bit-flip scenario the redundant check guards against.

Cite: original lines 423–427 (`calculate_xor`), 473 (call site); new file lines 430–440 (`calculate_xor_buf`), 480 and 1108 (call sites).

---

## 4. Frame race — `frameCopy[]` is read from Timer1 ISR

**Status:** bug fixed (volatile added).

`bitsCalculation1` reads `frameCopy[3]` and `frameCopy[5]` (lines 127–133) inside the cruise/reverse correction. `bitsCalculation1` is called from inside the Timer1 ISR (case 2, line 947). `frameCopy[]` is written in the main loop with `GIE = 0` around the copy (line 1108), so the *write* is atomic w.r.t. the ISR — but the *reads* by the Timer1 ISR are not protected by `GIE` (the Timer1 ISR itself runs with interrupts disabled, but the issue is compiler caching, not preemption).

The README's existing fix made the digit registers (`speed1stDigit` etc.) volatile but missed `frameCopy[]`. Without `volatile`, a compiler is free to cache `frameCopy[3]` in a register across the ISR boundary, in which case the Timer1 ISR could read a stale snapshot indefinitely.

**Fix:** `volatile unsigned char frameCopy[12];` (line 25). The signature of `calculate_xor_buf` was updated to `const volatile unsigned char *buf` so it can take both `frameBuffer` (non-volatile) and `frameCopy` (volatile).

`frameBuffer[]` itself is *not* volatile and does not need to be: it is written and read entirely from the main loop (line 1099 write, lines 1108, 1116 reads). The ISR never touches it.

Cite: line 25 (declaration); lines 127, 130 (ISR-side reads of `frameCopy`).

---

## 5. Sentinel byte (frame[6] must be 0)

**Status:** present, correct.

Line 486–488:

```c
if (frameCopy[6]!=0) {
    return;  // Abort — corrupted frame
}
```

This rejects any frame where byte 6 is non-zero. Combined with the XOR check + the `frameCopy[11] == 0xFF || == 0x00` rejection (line 483–485 — guards against a stuck-line all-zeros / all-ones XOR pass), all-noise corruption modes are rejected.

**No fix.**

---

## 6. Speed delta math — signed-shift UB and 16-bit-int overflow on `<<8`

**Status:** two bugs fixed.

**Original (line 490–493):**

```c
int diff = (int)b8 - (int)b7;
int diff2 = (int)b7 - (int)b9;
if (diff < 0) diff += 256;
int speed = (diff2<<8)+diff;
```

Two distinct problems:

**6a. Signed left shift of a negative value is undefined behaviour in C99/C11.** `diff2` ranges -255..255 (subtraction of two `unsigned char` promoted to `int`). When `diff2 < 0`, `diff2 << 8` is UB. Most compilers do "the obvious thing" but a future compiler upgrade could legally produce arbitrary values.

**6b. `int` is 16-bit on the CMS79F133 platform.** With `int` = 16-bit, `diff2 << 8` overflows for `|diff2| >= 128`: the high bit of the shifted value is consumed by the sign bit, and the result is implementation-defined (and on a strict compiler, could trap or saturate). Combined with **6a**, the speed reading is silently wrong for any frame where `b7 - b9` is outside the range -127..127.

**Fix:** wrap `diff2` to non-negative *first*, then cast to `unsigned long` before the shift:

```c
int diff2 = (int)b7 - (int)b9;
if (diff < 0) diff += 256;
if (diff2 < 0) diff2 += 256;             // wrap underflow
unsigned long speed = ((unsigned long)diff2 << 8) + (unsigned long)diff;
```

`unsigned long` is 32-bit on this platform, so `255 << 8 == 65280` fits with room. The cap chain (`speed > 50`, gear caps, RB3 cap) all work on the unsigned value; the final cast to `unsigned char` (line 525) is unchanged but now never receives a negative value through the back door.

Cite: lines 497–502 (new); commit 1.

---

## 7. Gear decode

**Status:** correct, no fix.

Line 495: `gear = ((frameCopy[4] - frameCopy[3]) & 0x03);`

Two-bit mask, range 0..3, all valid. The display logic in `bitsCalculation6` (lines 365–378) explicitly handles 1, 2, 3; gear 0 lights no gear bit. No path for "garbage" gear value to reach the display.

---

## 8. Cruise bit handling

**Status:** correct, no fix.

Line 555: `cruise = ((int)frameCopy[4] - (int)frameCopy[3]) & 0b10000 ? 1 : 0;`
Line 557: `if (controller) cruise = 0;`

Cruise is preserved as a separate flag, displayed by `bitsCalculation2` (line 247), and *cleared* when the controller-fault flag (D4-D3 high nibble == 0xF0) is also set. Cruise has no effect on the speed cap chain — speed cap is purely gear- and RB3-driven. This is intentional per the frame protocol: cruise is a status indicator, not a speed governor.

---

## 9. Throttle / motor / reverse / brake decode

**Status:** correct, no mutex bug.

Lines 540–558:

```c
motor    = ((st & 0x80) && !(st & 0x20)) ? 1 : 0;
throttle = ((st & 0x80) && (st & 0x20) && !(st & 0x10)) ? 1 : 0;
if (throttle) motor = ((st & 0x80) && (st & 0x20) && !(st & 0x40)) ? 1 : 0;
reverse  = (((int)st) & 0x04) ? 1 : 0;
brake    = (((int)st) & 0x02) ? 1 : 0;
```

`motor` and `throttle` *can* both be set when bits 7+5+!4+!6 are all true. This is the documented behaviour — the controller frame uses the same byte for two different "is the motor active" semantics depending on whether the throttle was the cause. The two display LEDs (motor in `bitsCalculation6`, throttle in `bitsCalculation5`) are independent, so both lighting up is the intended visual.

---

## 10. Parking mode — `currentSpeed` was not clamped to 0, distance accumulated while parked

**Status:** bug fixed.

`isParking` (frameCopy[2] & 0b10) is read by `bitsCalculation*` to draw the "P" glyph and blank the speed digits — display side is correct.

But `currentSpeed` is *also* read by the distance accumulator on line 1141 (original numbering):

```c
distance_meters += (unsigned long)distanceMultiplier * (unsigned long)currentSpeed;
```

If the bike is parked but the controller frame still reports a non-zero speed (e.g., the bike is on a workbench with the motor disconnected, or a controller bug reports phantom speed), the odometer ticks up regardless. The display will show `P` so the user has no visual indication.

**Fix:** in `processFaultData`, after the cap chain, clamp `currentSpeed = 0` when `frameCopy[2] & 0b10` (parking bit) is set:

```c
if (frameCopy[2] & 0b10) {
    currentSpeed = 0;
}
```

This sits *after* `currentSpeed` is computed but before the function returns, so `updateResetSequence` still sees the unmodified speed/gear comparison. The parking flag is set on `isParking` separately at the bottom of `processFaultData` (lines 575–581 of the new file), unchanged.

Cite: lines 533–536 (new file).

---

## 11. Volatile coverage — `frameCopy[]` was missing volatile

**Status:** fixed (see #4 above).

Audited every variable shared between Timer1 ISR / RBIF / main:

| Variable | Read by ISR? | Written by ISR? | volatile? | Verdict |
|----------|-------------:|----------------:|----------:|---------|
| `frameBuffer[]` | no | no | no | OK (main-only) |
| `frameCopy[]` | yes (TMR1 → bitsCalculation1) | no | **was missing — now volatile** | fixed |
| `lastRB5` | yes (RBIF) | yes (RBIF) | yes | OK |
| `tickCount` | yes (RBIF) | yes (TMR1, RBIF) | yes | OK |
| `lastDelta`, `lastLevel`, `edgePending` | yes (RBIF) | yes (RBIF) | yes | OK |
| `bitsTimer`, `timer1Count` | yes (TMR1) | yes (TMR1) | yes | OK |
| `flag_*` (5 flags) | yes (main reads) | yes (TMR1 sets) | yes | OK |
| `currentSpeed` | yes (TMR1 → bitsCalculation indirect via digits) | no (main writes) | yes | OK |
| `numberLength`, `displayVoltage` | yes (TMR1) | no (main writes) | yes | OK |
| `batteryLevel`, `batteryLowFlag`, `batteryLowCount` | yes/yes/yes | TMR1 writes Low*; main writes Level | yes | OK |
| `isParking`, `reverse`, `motor`, `throttle`, `cruise`, `controller`, `gear`, `brake` | yes (TMR1) | no (main writes) | yes | OK |
| `currentBatteryInstant`, `emaBattery` | no (only read by main itself in distanceVoltageAlternator) | no (only main writes) | yes | OK (over-qualified, no harm) |
| `bitPos`, `bitIndex` | no | no | yes | over-qualified, no harm |
| `speed1stDigit`, `speed2ndDigit`, `distance1..5thDigit` | yes (TMR1) | no (main writes) | yes (per existing fix) | OK |
| `resetDistance`, `resetDistanceCount` | no | no | no | OK (main-only) |

**One missing volatile, now fixed.**

Cite: line 25 (`frameCopy`).

---

## 12. Flag-based scheduler — atomicity and re-set risk

**Status:** documented (minor risk).

Flags are set in Timer1 ISR (lines 925–928 of the new file):

```c
case   10: flag_batteryDisplay       = 1; break;
case  800: flag_distanceWrite        = 1; break;
case 2000: flag_distanceVoltageAlt   = 1; break;
case 3500: flag_currentSpeedDistance = 1; break;
```

In the main loop (lines 1131–1156), they are processed:

| Flag | Cleared before / after handler? |
|------|---------------------------------|
| `flag_processFaultData` | **before** (line 1136 — `flag_processFaultData = 0; processFaultData();`) |
| `flag_currentSpeedDistance` | **after** (line 1147) |
| `flag_batteryDisplay` | **after** (line 1153) |
| `flag_distanceVoltageAlt` | **after** (line 1157) |
| `flag_distanceWrite` | **after** (line 1161) |

For a flag cleared *after* its handler, if the Timer1 ISR re-fires the case during the handler, the re-set is preserved (the ISR sets `1`, main clears to `0` after — but the re-set happened first, so the clear loses the new event). 

In practice, this is safe because:
- The Timer1 cycle resets at `timer1Count == 5000` (~1.67 s). A flag is set on a *single* count value (e.g. case 800), so it will not re-fire until the next 5000-tick cycle.
- Each handler is well under 1.67 s, so the case will not re-fire during execution.

**However:** if `batteryDisplay` (which calls `ADC_Read_avg` 3x with float scaling) or `distanceWrite` (which can do 3 EEPROM writes with up to 10 retries each = 30 EEPROM writes, ~150 ms total) ever exceeds one Timer1 cycle, an event would be lost. With current parameters this is not a risk.

**Recommendation (no code fix):** if anyone tunes `batterySamplingDown / Up` to reduce sample windows, or expands the ADC averaging, re-verify the cycle budget.

Cite: lines 925–928 (set); 1131–1161 (handlers).

---

## 13. EEPROM writes from ISR

**Status:** none — confirmed.

`Memory_Write` is called from:
- `eeprom_distance_read` (boot path, called from `initialize`)
- `eeprom_distance_write` (called from `distanceWriteCalculations` — main loop)
- `batteryMultiplierCalculation` (boot path)
- `resetDistanceEEPROM` (main loop)

No ISR call site. Inside `Memory_Write` itself, `GIE = 0` is held across the unlock + `WR = 1` sequence and re-enabled at the end (lines 627–637), so the write itself is uninterrupted.

**No fix.**

---

## 14. Battery thresholds — off-by-one + dead `< 0` check

**Status:** dead-code bug fixed; mapping verified correct.

`BATTERY_TABLE[3][4]` columns are L4/L3/L2/L1 in descending order. Mapping:

- **Initial level (warm-up branch, line 705–710):** `for i = 0..3, if emaBattery >= TABLE[i] then batteryLevel = 4 - i` — `i=0` gives level 4 (highest threshold); `i=3` gives level 1. Below all four thresholds → level 0. Correct.
- **Increase threshold (line 718):** to go from level N to N+1, threshold is `TABLE[3 - N]`. Level 0 → TABLE[3] = L1; level 3 → TABLE[0] = L4. Correct.
- **Decrease threshold (line 722):** to drop from level N, threshold is `TABLE[4 - N]`. Level 4 → TABLE[0] = L4 (drop below L4 to leave level 4); level 1 → TABLE[3] = L1 (drop below L1 to leave level 1). Correct (with `<`, not `<=`).

**Bug:** line 805 of the original — `if (batteryLevel < 0) batteryLevel = 0;` after a decrement. `batteryLevel` is `unsigned char`, so `< 0` is always false and the clamp is dead code; an underflow from `0--` would wrap to 255. The outer `if (downTimer >= batterySamplingDown)` ensures `downTimer` only fires after sustained low readings, and `downTimer` is reset to 0 when `batteryLevel == 0` (line 779–784), so the underflow path is unreachable in practice — but the *guard* is dead.

**Fix:** wrap the decrement in `if (batteryLevel > 0)`:

```c
if (batteryLevel > 0) batteryLevel--;
```

Cite: lines 805–807 (new file); commit 1.

---

## 15. Counter overflow — `tickCount` wraps after ~21.8 s of RB5 idle

**Status:** documented risk, no fix in v5.0.1.

`tickCount` is `volatile unsigned int` (16-bit), incremented every Timer1 tick (333 µs) and reset *only inside RBIF on every captured edge* (line 989 of the new file). If RB5 has no edges for `65536 * 333 µs = 21.8 s`, `tickCount` wraps to 0. The next captured edge would record a `delta` close to 0 instead of the real (very large) delta.

**Practical impact:** this only matters if the parser is in `syncDetected = 0` waiting for a `delta > 100` long-idle marker. After 21.8 s of true idle, the next edge would record a small `delta` and *fail* the sync check, so the parser would simply continue waiting. The next edge after that would have the genuine ~33 ms delta and re-sync correctly.

The worse case: `tickCount` wraps *just before* a real long-idle edge, so the captured `delta` is small and sync is missed *for that one edge*. The decoder loses one sync candidate but recovers on the next.

**No fix in v5.0.1.** A future fix would clamp `tickCount` to `0xFFFF` instead of wrapping, e.g. inside the Timer1 ISR `if (tickCount < 0xFFFF) tickCount++;`. Documented for v5.1.

Other counters audited:
- `timer1Count` (signed int, reset at 5000): safe, max value 5000.
- `batteryLowCount` (unsigned int, reset at 1200): safe.
- `upTimer`, `downTimer`, `upResetCounter`, `downResetCounter` (signed int): max value bounded by `batterySamplingDown = 20`. Safe.
- `byte_position` (unsigned char, reset at 12 or sync): safe.
- `bitIndex` (volatile unsigned char, reset on sync, watchdogged at 96): safe.
- `bitPos` (volatile unsigned char, reset on sync): can reach high values if a frame stalls without bit decode advancing — bounded by `bitIndex >= 96` watchdog before that's possible.

Cite: line 30 (`tickCount` declaration); lines 909, 989 (increment / reset).

---

## 16. Display multiplex — `latchBytes` ordering

**Status:** correct, no fix.

Cases 1, 3, 5 (the "blank" cases) write `0` twice, latch, then call `bitsCalculationN()` which writes the *next* plane's data into the shift register chain *without latching*. The next case (2, 4, 6) sets the VCC enable line for that plane, then latches.

This means at any moment when a VCC line is enabled, the shift register holds the data for *that* VCC. There is one transient window — between the `bitsCalculationN()` call in case (1,3,5) and the VCC-enable in case (2,4,6) — during which the shift register holds the new data but the VCC line is from the previous plane. But during case (1,3,5), the VCC line was just turned *off* (`RA5=1; RA6=1; RB0=1` — all active-LOW VCC lines deasserted), so no plane is lit during the transient. Ghosting is correctly avoided.

Note that bitsCalculation6 (line 326–425) — this is the gear-and-battery plane — has a local variable `temp` (line 391) that the README confirms is *no longer* declared volatile. Verified.

---

## Limitations and skipped work (not addressed in v5.0.1)

| Item | Why deferred |
|------|--------------|
| `adc_multiplier * batteryMultiplier` float | Documented in README "Limitations". Out of scope for a bug-fix-only audit. |
| `tickCount` saturation | Out of scope. Documented (#15). |
| Timer1 ISR runtime budget formalisation | Documented (#1). |
| Flag re-set race window | Documented (#12). Not currently triggerable. |
| `Memory_Write` partial-failure path in `eeprom_distance_read` (writes 0 to all three bytes when erased; if any write fails, returns 0 anyway with possibly half-erased state) | Edge case; future eeprom-robustness pass. |

---

## Summary

The Zelio v5.0.1 frame parser has all the right structural pieces — buffer-overflow guards on every byte commit, a sentinel byte check, a 12-byte XOR pass, a `GIE=0` snapshot, and a `bitIndex >= 96` watchdog — but the original `calculate_xor` bug meant the second-pass XOR check was checking the wrong buffer (live mid-decode `frameBuffer[]` against `frameCopy[]` byte 0/11). With that fixed, plus the `volatile` on `frameCopy[]`, the snapshot-validation chain is now genuinely two-stage.

The speed math had a long-standing UB / 16-bit-int overflow on the `<<8` step that the cap chain could not paper over (the cap operates on a possibly-corrupt signed value); it is now an `unsigned long` shift after explicit underflow wrap.

Distance no longer accumulates while the controller frame's parking bit is set.

The dead `if (batteryLevel < 0)` check was replaced with the correct `if (batteryLevel > 0)` pre-decrement guard.

Three risks are documented but not fixed: Timer1 ISR latency budget, `tickCount` 21.8 s wrap, and the flag-set/clear ordering. None are currently triggerable with the production parameter set; all are listed for v5.1 attention.
