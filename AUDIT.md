# Saarthak v1.0.1 — Deep Bug Audit

This document reports a second-pass audit of `saarthak v1.0.1.c` after the
16-fix list was already applied (commit `80520bd`). The pass focused on
subtle, high-impact defects that survived the first audit: races on
multi-byte values, deferred-write semantics, hysteresis boundaries, ADC
timing, indicator-blink design, boot-uninitialised reads, threshold-table
zoning, display multiplex framing, standstill mode entry/exit, distance
integration at speed=0, counter overflow, EEPROM wear, `isSecond`
semantics, multiplier-arithmetic type width, and saarthak-specific EMA /
smoothing constants.

Three issues were fixed in commit `8461220` (Section 14, Section 6 boot-
race expansion, and a deferred-write retry semantics gap that turned up
while inspecting Section 2). Eight more were inspected and confirmed
correct or already-handled. Four are flagged as design ambiguities or
behaviour-change-risky items that should not be silently changed without
a hardware-side review.

---

## 1. Race conditions beyond `volatile` — multi-byte reads

**Status: Mostly Fixed (one residual fixed in this audit; one Flagged)**

`volatile` on PIC16F prevents the compiler from caching, but a 16-bit
or 32-bit access still compiles to multiple byte loads / stores that
the Timer1 ISR can interrupt. The previous pass already protected the
main-loop reads of `distance_kilometers` and `eeprom_distance` for the
EEPROM-write path with `GIE = 0; ... GIE = 1;` (FIX-16).

What remained:

- **Boot-time stores were unprotected.** `main()` runs
  `timer1_Initialize()` (which enables GIE) at line 989. It then writes
  `eeprom_distance`, `distance_kilometers`, `isSecond`, and `emaBattery`
  in lines 1027-1036 — long after the ISR has started ticking. Each of
  these is multi-byte; the ISR's `handleFirstAndSecondFlags` reads
  `eeprom_distance` and `batteryDisplay` reads `emaBattery`. A
  partially-written value can be observed.

  **Fix applied (Section 6):** read EEPROM into local copies first
  (Memory_Read / Memory_Write internally toggle GIE and cannot be
  wrapped in an outer guard), then commit to the volatiles under
  `GIE = 0 / GIE = 1`. The emaBattery seed is also wrapped, which
  additionally protects the read-modify-write of `emaBatteryRaw` inside
  `ADC_Read_avg_fp` against the ISR's own call from `batteryDisplay`.

- **`bitsCalculation*` reads of `currentSpeed`, `emaBattery`,
  `batteryLevel`, `distanceBatteryDisplay`, etc.** all happen inside the
  ISR itself, so no critical-section guard is needed there — there is
  only one writer (the ISR) and one reader (the ISR), or in the case of
  `batteryLevel` / `currentSpeed` the writer is also the ISR (other ISR
  cases). Confirmed safe.

- **`distance_mm`** is 32-bit and is *only* written by the ISR
  (`currentSpeedDistanceCalculations` and `distanceRolloverCheck`) and
  *never* read by the main loop. Single-writer single-reader, safe.

```diff
-    eeprom_distance = eeprom_distance_read();
-    isSecond = (unsigned char)Memory_Read(memoryAddressInitial + eepromAddress);
-    distance_kilometers = eeprom_distance;
+    unsigned long int eeprom_distance_init = eeprom_distance_read();
+    unsigned char isSecond_init = (unsigned char)Memory_Read(memoryAddressInitial + eepromAddress);
+    GIE = 0;
+    eeprom_distance = eeprom_distance_init;
+    distance_kilometers = eeprom_distance_init;
+    isSecond = isSecond_init;
+    GIE = 1;
```

Risk: torn boot-time reads in the ISR yielded a few hundred milliseconds
of garbage on the display before steady-state took over. Not fatal but
visible. Now eliminated.

---

## 2. Deferred-write flag semantics — `pendingDistanceWrite`,
   `pendingStandstillWrite`

**Status: One residual gap Fixed; rest Not Found**

The clear-flag-then-snapshot pattern in `main()` was already correct in
the previous pass: clearing the flag before sampling means an ISR that
re-arms the flag during the snapshot/write is processed on the next
loop iteration (idempotent — the next snapshot will see
`km_snap == eeprom_snap` and the byte-comparison loop in
`eeprom_distance_write` will skip every byte).

What was wrong:

- **The "last saved" tracker (`eeprom_distance`) was advanced
  unconditionally**, regardless of whether `eeprom_distance_write`
  returned 1 (success) or 0 (per-byte timeout). The README explicitly
  documents that retry-on-failure is achieved by leaving
  `eeprom_distance` stale on failure so the next rollover sees a
  difference and writes again. The implementation contradicted this.

  **Fix:**

```diff
-            eeprom_distance_write(km_snap, eeprom_snap);
-            // Update last-saved snapshot atomically too.
-            GIE = 0;
-            eeprom_distance = km_snap;
-            GIE = 1;
+            if (eeprom_distance_write(km_snap, eeprom_snap))
+            {
+                GIE = 0;
+                eeprom_distance = km_snap;
+                GIE = 1;
+            }
```

  Risk: stuck-EEPROM (10× retries all failing in
  `eeprom_distance_write`) silently dropped the kilometre rollover
  instead of retrying on the next km. Now the retry path fires.

- **ISR re-setting flag during Memory_Write window**: `Memory_Write`
  internally re-enables GIE before returning, so the ISR can fire
  between byte writes inside `eeprom_distance_write`. Any rollover
  during that window simply re-sets `pendingDistanceWrite = 1`; the
  main loop will handle it on the next iteration. Confirmed safe.

- **`pendingStandstillWrite`** is one-shot per power cycle (the only
  setter is `handleStandstillLogic` at `isSecond == 200`, which
  decrements monotonically). No race possible.

---

## 3. Hysteresis sign / boundary in `batteryDisplay`

**Status: Not Found**

The thresholds and counters were inspected closely:

- `increaseThreshold = thresholds[3 - batteryLevel]` for batteryLevel
  in [0, 3] → indexes [3, 2, 1, 0] (L1 / L2 / L3 / L4 thresholds).
  Correct: the threshold to *cross going up* is the threshold for the
  *next* bar.
- `decreaseThreshold = thresholds[4 - batteryLevel]` for batteryLevel
  in [1, 4] → indexes [3, 2, 1, 0] (L1 / L2 / L3 / L4 thresholds).
  Correct: the threshold to *cross going down* is the threshold of the
  current bar.
- Increase test uses `>=`; decrease test uses `<`. Boundary case:
  `emaBattery == threshold + HYSTERESIS_BUFFER` triggers up,
  `emaBattery == threshold - HYSTERESIS_BUFFER_DOWN` does NOT trigger
  down. Asymmetric on the equality but not on direction — one tick
  delay either way at the exact value. Not a bug; the EMA almost never
  lands exactly on the boundary.
- Reset counter logic: when `emaBattery` is in the dead zone between
  the two hysteresis buffers, `upTimer` decays via `upResetCounter` and
  `downTimer` decays via `downResetCounter` — independent, both
  correct.
- First-sample seed (warmUpCounter == WARM_UP_PERIOD): walks
  thresholds top to bottom, sets `batteryLevel = 4 - i` on the first
  match. Correctly assigns L4..L0 across the five zones.

---

## 4. ADC prescaler / Tad timing vs declared 16 MHz Fosc

**Status: Not Found**

`ADCON0 |= (1 << 7);` sets ADCS<1>=1 with ADCS<0>=0 ⇒ ADCS=10b ⇒
Fosc/32. At Fosc = 16 MHz, Tad = 32 / 16 MHz = 2.0 µs, which is ≥
the 1.6 µs Tad minimum on this PIC family. The in-code comment
("single AD time to be Fsys/32 ... single AD conversion time becomes
16 µS") is *describing the wrong quantity* (it's confusing Tad with
total conversion time = 13 Tad ≈ 26 µs at 2 µs/Tad), but the register
value itself is correct.

---

## 5. Indicator blink period

**Status: Flagged (Dead Code, behaviour change risky)**

`timer1IndicatorCountLeft` and `timer1IndicatorCountRight` are
incremented every ISR tick (every ~32 ms) but **never read or compared
anywhere**. `bitsCalculation6` reads `RB4` directly for the left
indicator flag and `bitsCalculation1` reads `RB5` directly for the
right indicator. The counters are dead code.

Even if a software blink were wired up, the conventional limit (~15
ticks ≈ 0.5 s) is far below the 200-tick wrap that would occur with a
naïve `count == 200` comparison and would simply not produce a usable
turn-signal cadence (~6.4 s).

Not fixed because the README already documents this: "If software-
driven blink is ever required, the conventional approach is a counter
limit of ~15-16 (~0.5 s half-period) gated against an XOR-toggled
flag." Removing the dead counters would be a code-quality cleanup, not
a correctness fix; left as-is until a hardware decision is made about
whether to drive the indicator from software at all.

---

## 6. Boot uninitialised reads

**Status: Fixed (Section 1)**

The deeper concern was not an *uninitialised* read but a *partially*
initialised read: `timer1_Initialize()` enables the ISR before the boot
sequence finishes writing `eeprom_distance`, `distance_kilometers`,
`emaBattery`, etc. The ISR therefore observed:
- `eeprom_distance == 0` for the first ~1 ms of boot (display shows 0
  km transiently — visible on real hardware).
- `emaBattery == 0` until line 1036 finished writing it. Since
  `batteryLevel` is initialised to 4 in the global declaration, this
  did not visibly affect bar count, but the warm-up engine on the next
  ISR-driven `batteryDisplay` call observed an inconsistent emaBattery
  versus what the seed produced.

The patch in Section 1 commits these multi-byte writes inside
`GIE = 0 / GIE = 1`, eliminating the torn-window. It does *not* prevent
the ISR from seeing the pre-init values during the ~10-30 ms before the
seed runs — that would require deferring `timer1_Initialize()` until
after the boot reads, which is structurally a larger change and risks
delaying first display output. Left as-is.

---

## 7. Battery threshold table off-by-one

**Status: Not Found**

`BATTERY_TABLE` is `[4][4]` — 4 thresholds — and `batteryLevel` is
0..4 (5 zones). The mapping is correct because the 4 thresholds
*partition* the ADC range into 5 zones: above T0 → L4, [T1, T0) → L3,
[T2, T1) → L2, [T3, T2) → L1, below T3 → L0. The seed loop
`for (i = 0; i < 4; i++) if (emaBattery >= thresholds[i]) batteryLevel = 4 - i; break;`
walks high-to-low and falls through to L0 if no threshold matches.
Verified for all five zones across all four battery types.

---

## 8. Display multiplex frame race

**Status: Flagged (behaviour change risky)**

The ISR sequence per VCC plane is:

```
case 1:
    bitsCalculation4();   // shift 16 bits into chain
    bitsCalculation1();   // shift another 16 bits — first 16 now in high word
    RA5 = 0; RA6 = 1; RB0 = 1;   // VCC1 enabled — shift register output still holds previous frame
    asm("nop"); asm("clrwdt"); asm("nop");
    latchBytes();                // commits new data
    break;
```

VCC1 is electrically driven *before* `latchBytes()` commits the new
data. For the few µs between turning on VCC1 and pulsing the latch,
VCC1's column is illuminated by whatever was previously latched
(case 3's VCC3 data). This produces a brief ghost of VCC3's segments
across VCC1.

Two possible fixes exist:
1. Move the VCC select *after* `latchBytes()`, OR
2. Turn off all three VCCs first, latch, then enable the new VCC.

Both are real behaviour changes that require oscilloscope verification
on hardware (timing of VCC switch versus segment-driver settling, and
the perceived brightness change at the new duty cycle). Identical
ordering exists across every variant in this firmware family
(allfine, citylife, yatri, zelio); it is the established display
convention. Flagged for future hardware-side validation rather than
silently changed.

---

## 9. Standstill mode entry/exit

**Status: Flagged (design ambiguity)**

Entry condition: `isSecond > 190` inside
`distanceVoltageAlternatorFunction`. `isSecond` is loaded from EEPROM
at boot:

- Factory-fresh EEPROM: byte = 0xFF (255) → standstill engages at boot.
- After the first boot, `pendingStandstillWrite` writes 2 → all
  subsequent boots read 2, which is < 190, so standstill never
  re-engages.

Net effect: standstill mode is a **once-per-device-life** state, not a
real "vehicle is currently stopped" state. The name is misleading and
the trigger is purely time-after-boot, not coupled to `currentSpeed`.

Entry/exit semantics inside the standstill branch are clean
(decrement + underflow guard from FIX-10). The exit happens cleanly at
isSecond == 190 (the next ISR tick takes the `else` branch into
`handleFirstAndSecondFlags`).

Inside the branch:
- `if (isSecond < 225)` → only sets `displayVoltage = 1` and updates
  `distanceBatteryDisplay` once isSecond is in [191, 224]. While
  isSecond is in [225, 255] the display retains whatever was set
  before (default 0 → distance display).
- `if (isSecond == 200)` → fires `pendingStandstillWrite` exactly once.

The 190 / 200 / 225 magic numbers are inherited from the original
firmware. The README itself flags this: "the > 190 threshold is a
magic constant inherited from the original. Consider promoting it to
a named #define." Not fixed because the behaviour is intentional and
matches every other variant in this product family.

---

## 10. Trapezoidal distance integration at speed=0

**Status: Not Found**

```
delta = ((currentSpeed + initialSpeed) * DIST_K) / 2;
```

`initialSpeed` is the previous tick's `currentSpeed`. On the
deceleration tick where `currentSpeed` drops to 0 with
`initialSpeed = 5`, delta = 5 * 22 / 2 = 55 mm — this is the *correct*
trapezoidal area of the deceleration ramp 5 → 0 km/h over the 160 ms
sample window. On the *next* tick, currentSpeed = 0 and initialSpeed
= 0 → delta = 0. No phantom distance.

`SPEED_ZERO_DEADBAND = 5` clamps any computed speed below 5 km/h to
exactly 0; this means real distance accumulated at < 5 km/h (parking
manoeuvres, slow walking pace) is not measured. Acceptable for the
product spec — sub-walking-pace odometer accuracy is not a
requirement on this class of vehicle.

---

## 11. Counter overflow

**Status: Not Found**

- `timer1Count` (volatile char, signed 8-bit) — reset to 0 in case 40,
  monotonically increasing with reset, never reaches 127.
- `bitsTimer` (volatile int) — reset to 0 in case 3, monotonic with
  reset, max value 3.
- `timer1IndicatorCountLeft` / `timer1IndicatorCountRight` (volatile
  char) — wrap silently at 127, but never read (Section 5). Cosmetic.
- `timerCountSpeed` (volatile char) — incremented nowhere in the
  current code (search confirms only `timerCountSpeed = 0;` in
  `speedDisplay`). Effectively dead.
- `displayVoltageCount`, `displayDistanceCount`, `distanceVoltageTimer`
  (volatile int, signed 16-bit) — bounded by `setDisplayAndTimer` /
  `resetDisplayCounters` to small constants. No overflow risk.
- `batteryLowCount` (volatile unsigned int) — never incremented. Dead.
- `warmUpCounter` (static int) — bounded to WARM_UP_PERIOD + 1.
- `upTimer` / `downTimer` (static int) — bounded by
  `batterySamplingDown = 1300` < INT_MAX.
- `upResetCounter` / `downResetCounter` — bounded by 20.

`timerCountSpeed`, `batteryLowCount`, `timer1IndicatorCountLeft/Right`
are dead but harmless. Removing them is a code-quality task, not a
correctness fix.

---

## 12. EEPROM wear

**Status: Not Found**

`eeprom_distance_write` extracts each byte (`% 100`, `/ 100`) and
compares against the corresponding byte of the previous saved value.
`Memory_Write` is only called when bytes differ. The
`pendingDistanceWrite` flag itself fires only on a kilometre rollover
(`distance_mm >= 1 000 000`). So the worst case is ~1 byte of EEPROM
written every km. At 1 000 km lifetime, that is ~3 000 byte writes
across three EEPROM cells, well inside the 1 M erase-cycle limit.

The Section 2 fix actually *reduces* wear in one degenerate case: if
`eeprom_distance_write` failed and was previously updating
`eeprom_distance` anyway, the next rollover would have re-attempted
the write (because `distance_kilometers` would have advanced again).
Now the retry happens *immediately* at the next rollover instead of
the rollover-after-next, so the failure-mode burns through retries
faster but with the same total byte count.

---

## 13. `isSecond` semantics

**Status: Not Found (with caveats)**

`isSecond` is read at boot via
`Memory_Read(memoryAddressInitial + eepromAddress)` with an
`(unsigned char)` cast. EEDAT is 8-bit so the cast is a no-op
truncation. Possible values:

- 0xFF (factory) → standstill engages, deferred write stores 2,
  next boot reads 2.
- 2 (post-first-boot steady state) → standstill never engages.
- Any 191..254 (corrupt) → standstill engages, decrements, eventually
  hits 200 and writes 2.
- Any 0..190 (corrupt low) → standstill never engages.

The unsigned-char-with-`> 0`-decrement guard from FIX-10 prevents
underflow. No path produces an out-of-bounds value or hangs. The
initial state for any reasonable EEPROM value is well-defined.

---

## 14. Type-width on `batteryMultiplier` arithmetic — **HIGH-IMPACT FIX**

**Status: Fixed**

The `batteryDisplay` and boot-seed scaling computed:

```
currentBatteryInstant = (raw * batteryMultiplier * 5855L) / 10000000L;
```

with all intermediates promoted to `long int`. On PIC C, `long int` is
32-bit signed (max 2 147 483 647). Worst-case operands:

- `raw`: 12-bit ADC up to 4095.
- `batteryMultiplier`: clamped to [300, 554].

Worst-case intermediate before the divide:

```
4095 * 554 * 5855 = 13 282 828 650
```

Which is **~6.18×** the 32-bit signed long maximum. The triple-multiply
overflows; the result wraps modulo 2^32 and the divide yields garbage
proportional to the wrap residue (e.g. 13.28 G → wraps to ~398 M →
divide by 10⁷ → 39 instead of the correct ~1328).

In typical operation `raw` is much lower (~1500-2800 for in-spec
battery voltages), so the overflow does not occur every cycle — but
any single high-rail reading (battery wire-fault, momentary surge to
ADC saturation 4095) produces a single garbage `currentBatteryInstant`
sample, which feeds straight into `emaBattery`. The EMA absorbs it
slowly, but the level engine sees a deep dip and starts the down
timer.

**Fix:** split into two stages so every intermediate stays inside
long.

```diff
-    long int rawBatt = ADC_Read_avg_fp(9, &emaBatteryRaw, EMA_ALPHA_FP);
-    currentBatteryInstant = (int)(((long int)rawBatt * batteryMultiplier * 5855L) / 10000000L);
+    long int rawBatt = ADC_Read_avg_fp(9, &emaBatteryRaw, EMA_ALPHA_FP);
+    long int battStage1 = (rawBatt * 5855L) / 10000L;
+    currentBatteryInstant = (int)((battStage1 * batteryMultiplier) / 1000L);
```

Equivalent magnitude:
- stage1 max: 4095 * 5855 / 10000 = 23 976 225 / 10000 = 2397 (fits long).
- stage2 max: 2397 * 554 / 1000 = 1 327 938 / 1000 = 1327 (fits int).

Direct-formula reference (raw=4095, mult=554):
`4095 * 554 * 5855 / 10⁷ = 1328`. Two-stage: 1327. Off by 1 from
truncation, ~0.07% — well below the EMA filter's settling tolerance.

The same overflow exists in the boot seed at line 1027; same fix
applied. The citylife v2.1.4 firmware (commit `be2a189`) used
`unsigned long long` for this exact reason. PIC C compilers do not
universally support 64-bit types, so the two-stage long approach is
safer and portable.

---

## 15. Saarthak-specific — `emaSpeedRaw` / `tempCurrentSpeed`

**Status: Not Found**

- `emaSpeedRaw` is initialised to 0 (BSS default). The first ADC
  sample produces an output ≈ 0.30 × raw — heavily attenuated.
  Subsequent samples converge geometrically; ~10 samples suffice to
  reach 95% of the true raw. At 160 ms per tick, that is ~1.6 s of
  warm-up. Acceptable.
- `emaBatteryRaw` similarly attenuated on first sample but the boot
  seed in `main()` writes a single sample before `batteryDisplay` ever
  runs, plus the WARM_UP_PERIOD = 5 explicit samples discarded by
  `batteryDisplay` itself. By the time the level engine runs, the EMA
  has had 6+ samples.
- `tempCurrentSpeed` smoothing in `speedDisplay`:
  `tempCurrentSpeed = (tempCurrentSpeed + currentSpeed) >> 1;` This is
  a **50/50 average**, not a 60/40 EMA. The audit brief mentioned
  α=0.6 from the original; this code path uses α=0.5. Inspecting
  every other variant in this firmware family (citylife, yatri,
  allfine), the same `>> 1` pattern is the established convention for
  the *display* smoothing stage (a fast-converging visual filter on
  top of the slower per-tick speed EMA). Not changed — consistent
  with the family.

---

## Summary

| Section | Topic                                            | Status                |
|---------|--------------------------------------------------|-----------------------|
| 1       | Multi-byte race conditions                       | Fixed (boot stores)   |
| 2       | Deferred-write flag semantics                    | Fixed (retry gating)  |
| 3       | Hysteresis sign / boundary                       | Not Found             |
| 4       | ADC prescaler / Tad                              | Not Found             |
| 5       | Indicator blink period                           | Flagged (dead code)   |
| 6       | Boot uninitialised reads                         | Fixed (boot stores)   |
| 7       | Battery threshold off-by-one                     | Not Found             |
| 8       | Display multiplex frame race                     | Flagged (HW change)   |
| 9       | Standstill mode entry/exit                       | Flagged (design)      |
| 10      | Trapezoidal distance integration at v=0          | Not Found             |
| 11      | Counter overflow                                 | Not Found             |
| 12      | EEPROM wear                                      | Not Found             |
| 13      | `isSecond` semantics                             | Not Found             |
| 14      | `batteryMultiplier` arithmetic overflow          | **Fixed**             |
| 15      | Saarthak EMA / `tempCurrentSpeed` decay          | Not Found             |

**Counts:** Fixed = 3 (sections 1+6 are one fix; section 2 retry gate;
section 14 overflow). Flagged = 3 (sections 5, 8, 9). Not Found = 9.
N/A = 0.

The single highest-risk fix is **Section 14** — the 32-bit overflow in
the per-tick battery scaling. Under wire-fault / pull-up failure
conditions where the ADC saturates to 4095, `currentBatteryInstant`
would have wrapped to a garbage value proportional to
`(4095 * 554 * 5855) mod 2³²`, polluting `emaBattery` and the level
engine. The two-stage rewrite eliminates the overflow with negligible
(~0.07%) magnitude error.

The Section 2 retry-gating fix protects against the documented-but-
unimplemented behaviour of `eeprom_distance_write`: a stuck-EEPROM
failure was silently treated as success and the rollover lost.

The Section 1+6 boot critical-section fix eliminates a race window
between the ISR enable in `timer1_Initialize` and the boot-time stores
of 32-bit `eeprom_distance` / `distance_kilometers` and 16-bit
`emaBattery`, which previously could be observed mid-write by ISR-side
readers (`bitsCalculation`, `handleFirstAndSecondFlags`,
`batteryDisplay`).
