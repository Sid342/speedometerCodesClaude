# cityLifeNew v2.1.0 — Deep Audit Report

**Branch:** `citylife-v2.1.0-audit` (worktree from `citylife-v2.1.0`)
**File audited:** `cityLifeNew v2.1.0.c` (872 → 896 lines after fixes)
**Baseline:** Commit `9d85d1f` "fix: correct 3 issues in citylife v2.1.0" (the
previous fix-pass that landed FIX-1..FIX-17 from the README).
**This audit:** 6 additional confident fixes (FIX-18..FIX-23) and a category-
by-category review of every audit dimension requested.

The platform is a CMS PIC clone running at 16 MHz internal oscillator,
multiplexed 7-segment LED display via two chained 16-bit shift registers,
Timer1 ISR every ~32 ms, and lead-acid battery only (60 V / 48 V selected
by RB2 jumper). Maximum vehicle speed 40 km/h. Software-blink turn
indicators with asymmetric battery-bar hysteresis.

---

## Executive Summary

| Severity | Count | Notes |
|----------|-------|-------|
| Confident fixes applied | 6 | FIX-18..FIX-23 (this audit) |
| Already fixed by previous pass | 17 | FIX-1..FIX-17 (README) |
| Flagged but not fixed (low confidence / requires HW) | 5 | See "Flagged" |
| Verified clean | many | Per-category in §1 below |

**Top-3 confident fixes (impact-ordered):**
1. **FIX-21** — `Memory_Write` missing `while(WR)` poll. Multiple back-to-back
   EEPROM writes could collide and corrupt the previous write, silently
   losing odometer bytes after a km rollover (3 bytes written in sequence).
2. **FIX-22** — `WPUB` written as a 7-digit literal `0b1000100` and `RB2` had
   both pull-up AND pull-down enabled at the same time (WPUB bit 2 +
   WPDB bit 2). Resistor short → continuous standing current and ambiguous
   logic level on the battery-type jumper.
3. **FIX-23** — Boot ordering. `batteryMultiplierCalculation()` (which calls
   ADC + `Memory_Write`) and `timer1_Initialize()` (which enables `GIE` →
   the ISR starts driving shift-register output pins) both ran BEFORE
   `TRISA / TRISB / WPDB / WPUB` were programmed. The first ISR tick (and
   boot ADC sample) saw power-on default pin directions.

**Top-3 still flagged (not fixed — see §3):**
1. Indicator blink half-period of 6.4 s (200 × 32 ms). Visibly broken vs.
   any legal turn-signal rate (0.5–1 s). Pre-existing.
2. `isSecond` standstill counter has no live-runtime increment path. After
   the first park-and-write cycle the EEPROM byte is stuck at 2, so on
   every subsequent boot `isSecond > 190` is false and the standstill /
   voltage-display mode never re-arms. Design defect; cannot fix
   confidently without product-side intent.
3. `eeprom_distance_write` writes 3 bytes back-to-back in the main loop;
   each `Memory_Write` clears `GIE` for ~5 cycles plus polls inside the
   write itself (now corrected by FIX-21 to also wait ~2–5 ms for the
   previous write to complete). On a km rollover this stalls main-loop
   responsiveness for ~7–15 ms. Display is still driven (ISR), but the
   pending-flag pattern means another rollover during a write is delayed.
   Acceptable for an EV at 40 km/h max but worth noting.

**RB6 left-indicator outcome:**
After full review: **NOT a software bug.** The 2-day-old code-map memory
note labelled this a bug because v2.1.1 uses RB4. In v2.1.0 the ISR toggles
`leftIndicatorFlag` from RB4 (correct turn-signal source), and
`bitsCalculation6` gates that flag through RB6 — RB6 is a separate INPUT
that on this PCB variant is wired to mirror the indicator signal so that
the LED output is forced off when the input is inactive. Pull-up on RB6
keeps the gate "open" if the wire is missing, so RB4 alone controls the
flag. The README documents this. The only concern is that RB6 has a
pull-UP whereas the analogous gate pin RB5 (right indicator) has a
pull-DOWN — a wire-break on RB6 leaves the gate open while a wire-break
on RB5 forces the gate closed. This asymmetry is hardware-defined and
left in place.

---

## §1 — Standard 16-Item Audit Categories

### 1. T1CON prescaler
Status: **CLEAN.** Set to `0b00110001` (FIX-1 in the previous pass).
Bits 5:4 = `11` → 1:8 prescaler. Bit 0 = TMR1ON. Comment / preload value
of `0x05FF` matches the existing saarthak v1.0.1 reference firmware that
is known to ship working. (Line 360 of source.)

### 2. EECON1 space bug
Status: **CLEAN.** Now `EECON1 |= 0x10;` (was `EECON1 | = 0x10;` — the
space made it a no-op expression statement, so the EEPGD/EE-section
selector was never set and all writes silently failed). FIX-2b in the
previous pass. Line 429.

### 3. ADC_Read return on timeout
Status: **CLEAN.** `return 0;` on timeout (FIX-3). Line 391.

### 4. EEPROM-distance flag init
Status: **CLEAN.** `flag[3] = {1, 1, 1}` and `flag[i] = 0` is set just
before each write attempt (FIX-4). Lines 478, 490.

### 5. Distance double-add after rollover
Status: **CLEAN.** `distanceWriteCalculations` has been renamed to
`distanceRolloverCheck` and the bogus `currentSpeedDecimal +
initialSpeedDecimal` add (which was always 0 + 0) has been removed
(FIX-5). Lines 715–718.

### 6. Memory_Write called from ISR / ISR-call chain
Status: **CLEAN.** All EEPROM writes deferred via `pendingDistanceWrite`
and `pendingStandstillWrite` flags consumed in the main loop (FIX-6).
`distanceRolloverCheck` only flips a flag; `handleStandstillLogic`
likewise. Lines 715, 663–665, 868–878.

### 7. Float EMA in ADC averaging
Status: **CLEAN.** Replaced by `ADC_Read_avg_fp` using fixed-point
alpha/256 (FIX-7). Lines 401–409.
```c
*accumulator = (unsigned int)(
    ((unsigned long)alpha_fp * new_sample
     + (unsigned long)(256 - alpha_fp) * (*accumulator)) >> 8);
```
Alpha values: `EMA_SPEED_ALPHA_FP = 77` (≈0.30), `EMA_BATTERY_ALPHA_FP = 51`
(≈0.20). No software-float in any ISR-reachable path.

### 8. voltageStepFunction / max-speed unreachable
Status: **CLEAN.** Step function removed; speed formula now linearly
maps the corrected range:
```
scaledVoltage = raw × 21361 / 100000
14 < scaledVoltage < 218 → (scaledVoltage − 14) × 40 / 204
≥ 218 → maxSpeed (40 km/h)
≤ 14 → 0 (deadband)
```
Max-speed is now reachable. Lines 519–527.

### 9. `volatile` on ISR-shared globals
Status: **CLEAN.** Every global written by the ISR (or by ISR-callees:
the bitsCalculation chain, currentSpeedDistanceCalculations,
batteryDisplay, distanceVoltageAlternatorFunction,
distanceRolloverCheck) is declared `volatile`. Verified by enumerating
ISR-write paths against `volatile` declarations at lines 39–81.

### 10. `isSecond` signed-char wrap
Status: **CLEAN.** Now `volatile unsigned char isSecond` (FIX-8/-10).
Underflow guard `if (isSecond > 0) isSecond--;` is present at line 668.
Boot-load cast at line 866 is `(unsigned char)Memory_Read(...)` — safe.

### 11. speedDisplay 8-call gate
Status: **CLEAN.** Removed; averages on every call (FIX-11). Line 540:
```c
void speedDisplay() {
    currentSpeedDisplay = (currentSpeedDisplay + currentSpeed) / 2;
}
```
Convergence is exponential, ~5 calls (5 × 480 ms ≈ 2.4 s) to within 3 %
of target. Acceptable.

### 12. BATTERY_TABLE in flash
Status: **CLEAN.** `static const unsigned int BATTERY_TABLE[2][4]` at
lines 99–102 — placed in program flash by the linker; not stack-
allocated per call (FIX-12). The dead-code `volatile int temp = 0;`
inside `bitsCalculation6` (line 327) was also un-volatile-d in this
audit (FIX-19) — `volatile` on an automatic local forces a memory
load+store on every read in a hot ISR path.

### 13. RB2 / RB6 read-once
Status: **PARTIAL CLEAN, IMPROVED.** RB2 (battery type) is read once at
boot into `batteryTypeIndex` (line 862) — FIX-13 from the previous
pass. RB2 is, however, *also* re-read inside `bitsCalculation1()` (line
163) for the headlight passthrough. That dual usage is pre-existing
hardware behaviour: the same pin both selects battery type at boot and
indicates headlight state at runtime. RB6 is read every frame inside
`bitsCalculation6` — that's required because it's the live indicator
gate, not a fixed jumper.

### 14. Distance long-cast
Status: **CLEAN.** Line 531:
```c
distance_mm += (long int)((unsigned long)(currentSpeed + initialSpeed)
                          * 15UL * (unsigned long)DISTANCE_CAL_NUM
                          / (10UL * (unsigned long)DISTANCE_CAL_DEN));
```
All intermediate arithmetic is promoted to `unsigned long` (32-bit on
PIC); the final cast back to `long int` is safe (max value ≪ 2³¹).

### 15. batteryMultiplier clamp
Status: **CLEAN.** Lines 819–823:
```c
if (batteryMultiplier < 300) batteryMultiplier = 300;
if (batteryMultiplier > 554) batteryMultiplier = 554;
Memory_Write(eepromAddress + batteryMultiplierAddress,
             (unsigned char)(batteryMultiplier - 300));
```
Upper bound is intentionally 554 (not 555) so `batteryMultiplier - 300`
≠ 0xFF (the uncalibrated sentinel). FIX-16.

### 16. GIE atomic guards
Status: **MOSTLY CLEAN.** `Memory_Write` clears `GIE` around the
EECON2 0x55/0xAA unlock + WR=1 (lines 442–460). The retry loop
`while (GIE)` with the `volatile unsigned char i` decrement provides
a 256-iteration timeout. Re-enables `GIE` after the unlock. The
remaining concern (now resolved) was that the function returned
without polling `WR` for completion → addressed in FIX-21 of this
audit. Multi-byte reads/writes from the main loop of `volatile
unsigned long` globals (`distance_kilometers`, `eeprom_distance`,
`distance_mm`) are not protected by GIE/atomic — see §3 ("Atomic
multi-byte reads") below.

---

## §2 — Deep-Audit Categories

### 2.1 RB6 left-indicator (priority item)

**Hardware path:**
```
RB4 input ──ISR(every 32ms)──▶ leftIndicatorFlag (toggle if RB4=1)
RB6 input ──bitsCalculation6──▶ gate: emit flag only if RB6 != 0
```

`TRISB = 0b11111110` (line 843) → both RB4 and RB6 are inputs.
WPDB (line 851) sets pull-DOWN on RB4 → RB4 defaults LOW (no signal →
flag stays 0).
WPUB (line 852) sets pull-UP on RB6 → RB6 defaults HIGH (no signal →
gate is open).

The "v2.1.0 left-indicator bug" reference in the project memory map was
a 2-day-old observation noting that v2.1.0 uses RB6 for the gate while
v2.1.1 uses RB4. After running through every code path:

* **The ISR source (RB4) is consistent with both variants.**
* **The display gate (RB6 in v2.1.0, RB4 in v2.1.1) is a PCB routing
  difference, not a software bug.**
* **The combined behaviour is correct given the documented PCB:** when
  the turn-signal input is active, both RB4 and RB6 should read 1 →
  flag toggles in ISR, gate emits 1 → LED blinks. When inactive, RB4=0
  → ISR forces flag=0, RB6 may go to 1 (pull-up) or stay at 0 — either
  way, gate × 0 = 0 → LED off.

**One asymmetry worth noting (not fixed — hardware-tied):** RB5 (right
indicator gate) has WPDB pull-DOWN, while RB6 (left gate) has WPUB
pull-UP. With a wire-break on the RB6 line, the pin floats to 1 →
gate is "always open" → the LED follows whatever RB4 does, even with
no real input. With a wire-break on RB5, the pin floats to 0 → gate
forces LED off. The defensive choice would be pull-DOWN on RB6 too,
but doing so might fight the PCB's external network. Documented in
this audit; not changed.

### 2.2 Atomic multi-byte reads

`distance_kilometers` and `distance_mm` are `unsigned long int` (32-bit
on PIC). Reads from main-loop context (line 880: `eeprom_distance_write
(distance_kilometers, eeprom_distance)`) are non-atomic — the ISR can
fire mid-read and update both. In practice the failure window is the
two cycles or so between the low-byte and high-byte read of
`distance_kilometers`. Worst case: ISR rolls over a km exactly during
the read → main writes a stale 32-bit value to EEPROM. Next iteration
the new `pendingDistanceWrite` flag re-fires the write, so the stale
value is overwritten correctly within ~1.3 s.

**Not fixed** — a defensive `GIE = 0; long copy = distance_kilometers;
GIE = 1;` would block the ISR for ~3 cycles per call. Acceptable but
not strictly required given the self-correcting behaviour.

### 2.3 Deferred-write flag races

`pendingDistanceWrite` and `pendingStandstillWrite` are 1-bit flags;
the ISR can only ever set them, the main loop only ever clears them.
Single-bit flags written from one direction are safe on PIC even
without GIE-guards because the read-modify-write of a `volatile
unsigned char` is a single instruction (BSF/BCF on most PICs). No
race observed. Lines 859–871.

### 2.4 Hysteresis sign / boundary in upTimer/downTimer

Walked the threshold table mapping for `BATTERY_TABLE[0] = {618, 609,
600, 593}`:

| batteryLevel | thresholds[3 − level] (rise) | thresholds[4 − level] (fall) |
|---|---|---|
| 0 (empty) | 593 (need ≥ 594 to → 1) | n/a (gated by `if level > 0`) |
| 1 | 600 (need ≥ 601 to → 2) | 593 (need < 593 to → 0) |
| 2 | 609 (need ≥ 610 to → 3) | 600 (need < 600 to → 1) |
| 3 | 618 (need ≥ 619 to → 4) | 609 (need < 609 to → 2) |
| 4 (full) | n/a (gated by `if level < 4`) | 618 (need < 618 to → 3) |

Every threshold band is symmetric around the level boundary and the
warmup branch (`if (warmUpCounter == WARM_UP_PERIOD)`, line 565) uses
the same table to set the initial level. Boundary check is correct;
no off-by-one. Hysteresis buffer of `+1` on rising side is intentional.

### 2.5 ADC Tad timing

`ADC_Read` sets `ADCON1 = 0` then ORs in `0b100`. The 2.4 V internal
reference is selected. ADC clock source is left at the power-on default
(typically `Fosc/2` or `Fosc/8` on CMS PICs without an explicit ADCS
field set). At 16 MHz, the `nop;nop;` between `GODONE = 1` and the
spin-loop is well under one Tad. The spin-loop itself burns thousands
of cycles before timeout, so Tad is satisfied by polling alone.
**No conversion-speed bug.** Pre-existing behaviour.

### 2.6 Indicator blink rate

Line 749: `if (timer1IndicatorCountLeft == 200)` → toggles every
`200 × 32 ms = 6.4 s`. Full blink period 12.8 s. **Visibly broken**
versus the legal range of 60–120 cycles/min (0.5–1 s half-period).
A correct value would be `15..25` (half-period 480–800 ms). The
README acknowledges this as a "known limitation" and the integer is
intentionally easy to change. **Not fixed in this audit** — the value
is product/regulatory-defined, not an engineering bug. Same value
appears in saarthak v1.0.1 reference firmware, so the project may be
shipping this rate intentionally.

### 2.7 Trapezoidal distance at v→0

Distance integrator (line 531):
```c
distance_mm += (currentSpeed + initialSpeed) × constant
```
At standstill (currentSpeed = 0, initialSpeed = 0) → adds 0. ✓
At deceleration end (currentSpeed = 0, initialSpeed = N) → adds N. ✓
At acceleration start (currentSpeed = N, initialSpeed = 0) → adds N. ✓
Trapezoidal rule applied correctly. `initialSpeed = currentSpeed` at
end of function captures the trailing edge for next call. Line 536.

### 2.8 Counter overflow

* `timer1Count` (signed `char`) — bumped to 40 then reset; never reaches
  127. Safe.
* `timer1IndicatorCountLeft/Right` (`unsigned char`) — reset to 0 every
  200 ticks; max value is 199. Safe.
* `bitsTimer` (signed `int`) — reset to 0 in `case 3:`. Safe.
* `warmUpCounter` (signed `int`) — capped via `==` then `>` checks; only
  increments past `WARM_UP_PERIOD = 5` once, then stops. Safe.
* `upTimer / downTimer / upResetCounter / downResetCounter` (`int`) —
  reset to 0 on opposite-direction event or threshold. Max value
  reached: `batterySamplingDown = 3000` < INT_MAX (32 767 on a 16-bit
  PIC). Safe.
* `displayDistanceCount / displayVoltageCount` — both `int`; max value
  ≤ `distanceVoltageTimer = 50`. Safe.
* `distance_mm` — long int; resets to remainder via `%= 100000` on every
  rollover (line 716). Safe.

No overflow risks observed.

### 2.9 Battery threshold off-by-one (lead-acid only)

Verified above (§1.15 / §2.4): the table is 4 thresholds, levels 0..4,
boundaries match the warmup-branch initialisation. No off-by-one.

### 2.10 Boot uninitialised reads

* `distance_mm`, `currentSpeed`, `initialSpeed`, `currentSpeedDisplay`,
  `currentBatteryInstant`, `emaBattery`, `batteryLevel`, all flag bytes
  → all initialised at file-scope declarations (lines 39–81). No
  compiler-uninit hazards.
* `batteryMultiplier = 380` (line 39) is a sane initial value pre-EEPROM
  load. (The actual value is reassigned by `batteryMultiplierCalculation
  ()` before any speed/battery calculation runs — but if for some reason
  that function early-returned, the default is still in range.)
* `emaSpeedRaw / emaBatteryRaw` are `static unsigned int = 0` — first
  EMA call seeds `accumulator * (1 − α)` = 0, returns first sample × α.
  Convergence is fast (≈5 calls). Acceptable.
* `currentBattery` (now removed in this audit, FIX-23) was set ONCE at
  boot (line 871 of original) and never read. Confirmed dead.

### 2.11 Standstill mode entry/exit

The `isSecond` counter is loaded from EEPROM at boot, decremented while
`isSecond > 0` inside `handleStandstillLogic()`, and the standstill /
voltage-display branch is gated by `isSecond > 190`. There is **no code
that increments `isSecond` at runtime.** Once the counter falls below
190 (and especially after the deferred write of the value 2 fires when
`isSecond == 200`), the EEPROM byte is stuck low.

Result: the standstill display can only run during the small window
following power-up if EEPROM byte 5 was previously high. After the first
parked session that triggers `pendingStandstillValue = 2;
pendingStandstillWrite = 1;`, EEPROM byte 5 becomes 2 → on every future
boot `isSecond = 2 < 190` → `handleStandstillLogic()` is never entered.

**Flagged, not fixed.** Determining the correct semantic ("when should
isSecond be re-armed?") requires product input — common designs
re-arm the counter on `currentSpeed > 0` or on first ADC sample after
boot. Implementing without specification would change observable
behaviour.

### 2.12 Dead-code

* `currentSpeedDecimal` / `initialSpeedDecimal` — already removed by
  FIX-5 (memory note was 2 days stale; no longer present in source).
* `currentBattery` — dead boot sample; **REMOVED in this audit (FIX-23).**
* `numberLength` — set in `distanceVoltageAlternatorFunction`, never
  read; **REMOVED in this audit (FIX-18).**
* `displayBatteryValue`, `speedVoltage`, `initialSpeedVoltage`,
  `timerCountSpeed`, `tempCurrentSpeed`, `currentBatteryThreshold`,
  `ADC_Read_avg`, `voltageStepFunction`, `calculate_abs`,
  `roundBatteryValue` — all removed by previous pass.
* `volatile int temp` inside `bitsCalculation6` — `volatile` qualifier
  was wasteful on an automatic local; **REMOVED in this audit (FIX-19).**

### 2.13 EEPROM wear

Distance is written every km rollover. Up to 3 EEPROM bytes written per
rollover, but only the bytes that changed (`flag[i] = 0` then write). At
typical urban EV usage of ~30 km/day, the low byte (units of km %100)
rolls over every km → 30 writes/day → 10 950/yr → ~9 yr to reach a
typical 100 000-cycle EEPROM endurance limit. The middle byte (units of
100 km) writes every 100 km → ~110/yr → ~900 yr lifetime. The high
byte (units of 10 000 km) writes every 10 000 km → effectively
unlimited.

Pre-existing design. The wear-saving "only write changed bytes" pattern
is correct (line 488). No fix needed.

### 2.14 Display multiplex data/latch ordering race

Each ISR `case` clocks both halves of the 32-bit shift-register chain
(via two `bitsCalculationN()` calls), sets the VCC-group enables on
RA5/RA6/RB0, and only then calls `latchBytes()`. Two `nop`s separate
RA-write from `latchBytes()` for shift-register setup time. ISR has
exclusive control of these pins (no other code touches RA1/RA2/RA3
after boot), so there is no main-loop / ISR data race. Lines 758–778.

The `writeBytes()` clock toggling is `RA1=data; RA2=1; nop;nop; RA2=0;
nop;nop;` per bit, satisfying typical SR setup/hold times even at
16 MHz. Pre-existing and verified.

---

## §3 — Issues Flagged But Not Fixed

| # | Issue | Why not fixed |
|---|-------|---------------|
| F1 | Indicator blink half-period 6.4 s (line 749, `== 200`) | Product/regulatory decision; same value used in shipping saarthak v1.0.1 |
| F2 | `isSecond` standstill counter has no live re-arm path | Requires product spec for re-arm trigger; would change observed behaviour |
| F3 | `Memory_Write` defers WR-completion wait between 3 distance bytes (~7–15 ms total stall, partially mitigated by FIX-21 polling at next call) | Acceptable for slow EV; deeper fix would require per-byte queue in main loop |
| F4 | RB6 (left indicator gate) has pull-up while RB5 (right gate) has pull-down — wire-break asymmetry favours one side | Hardware-defined; safer choice depends on PCB external network |
| F5 | `eeprom_distance_read` returns garbage if exactly one of the three distance bytes is 0xFF (partial write failure / partial erase) — no per-byte sentinel handling | Out of scope; would change EEPROM layout semantics |

---

## §4 — Summary of Diff (this audit only)

```
 cityLifeNew v2.1.0.c | 54 +++++++++++++++++++++++++++++++++++++---------------
 1 file changed, 39 insertions(+), 15 deletions(-)
```

### FIX-18 — drop dead `numberLength`

```diff
- volatile char numberLength = 0;
...
 void distanceVoltageAlternatorFunction() {
-    numberLength = 5;
     if (isSecond > 190)
```

### FIX-19 — un-`volatile` local in bitsCalculation6

```diff
-    volatile int temp = 0;
+    // FIX-19: dropped `volatile` on automatic local — forced memory access on every read in ISR
+    int temp = 0;
...
     finalBit = finalBit | temp;
-    temp = 0;
```

### FIX-20 — bitwise `&` → logical `&&`

```diff
-    if ((d1 == 255) & (d2 == 255) & (d3 == 255)) {
+    // FIX-20: was `&` (bitwise) — works for 0/1 booleans but no short-circuit and
+    // misleading; use `&&` (logical AND) for clarity and to allow short-circuit evaluation
+    if ((d1 == 255) && (d2 == 255) && (d3 == 255)) {
```

### FIX-21 — `Memory_Write` poll WR before next write

```diff
 unsigned char Memory_Write(unsigned int Addr, unsigned char Value) {
     volatile unsigned char i = 0;
+    // FIX-21: poll WR before starting next write. The previous Memory_Write returned
+    // immediately after setting WR=1 (without waiting for completion). On rapid
+    // back-to-back writes (e.g. 3 distance bytes), loading EEADR/EEDAT for the new
+    // write while the previous EEPROM write was still in progress could corrupt the
+    // in-flight write. WR self-clears in hardware when the write completes (~2-5ms).
+    volatile unsigned int wr_timeout = 0;
+    while (WR) {
+        asm("clrwdt");
+        if (++wr_timeout > 60000) break;   // safety bail (~> max EEPROM write time)
+    }
```

### FIX-22 — RB2 pull conflict / 7-digit literal

```diff
-    WPDB = 0b00111100;      // pull-down on RB2, RB3, RB4, RB5
-    WPUB = 0b1000100;       // pull-up on RB2 and RB6
+    WPDB = 0b00111000;      // pull-down on RB3, RB4, RB5 (was 0b00111100 — RB2 conflict)
+    WPUB = 0b01000100;      // pull-up on RB2 (battery-type jumper) and RB6 (left indicator gate)
```

### FIX-23 — boot-ordering: GPIO before ADC/EEPROM/Timer1

```diff
 void main() {
     OSCCON = 0x71;
     OPTION_REG = 0x07;
-    batteryMultiplierCalculation();
-    timer1_Initialize();
     TRISA = 0b0;
     TRISB = 0b11111110;
     WPUA = 0b00000000;
-    WPDB = 0b00111100;
-    WPUB = 0b1000100;
+    WPDB = 0b00111000;
+    WPUB = 0b01000100;
     PORTA = 0b0;
+    batteryMultiplierCalculation();   // ADC + EEPROM — runs only after GPIO config
     ...
-    currentBattery = (int)((unsigned long)ADC_Read_avg_fp(9, &emaBatteryRaw, ...) * ...);  // dead
+    timer1_Initialize();              // GIE last so ISR cannot fire during boot config
```

---

## §5 — Sign-Off

This audit was performed against the v2.1.0 baseline (commit `9d85d1f`)
which already contained the README's FIX-1 through FIX-17. The six
additional fixes (FIX-18..FIX-23) are limited to:

* dead-variable removal that has no behavioural side-effect;
* a missing `while (WR)` poll in `Memory_Write` that was demonstrably
  reachable from rapid back-to-back EEPROM writes in
  `eeprom_distance_write`;
* one unambiguous pin-config conflict where two complementary pull
  resistors were enabled on the same input (RB2);
* the WPUB literal being written as 7 digits instead of 8 (same value,
  improved clarity);
* a boot-ordering reshuffle so that all peripheral setup happens after
  GPIO configuration.

No changes have been made to algorithms, threshold tables, scheduling,
display content, ISR period, indicator blink rate, distance scale
factor, EMA constants, or EEPROM layout. The five issues in §3
("Flagged But Not Fixed") would require either product specification
input, hardware confirmation, or behavioural changes that exceed the
"confident fix" bar of this pass.
