# Speedometer Codes — Claude Rewrites

This repo holds rewritten and fix-passed versions of the Atovio EV speedometer firmware family. Originals live in `Final Codes/Written/` of the upstream codebase (PIC microcontroller C); this repo carries the cleaned-up versions, one branch per variant, with a per-variant README documenting hardware, architecture, fixes applied, and limitations.

`main` itself only holds the saarthak rewrite plus this index. All variant work lives on its own branch.

---

## Branches

| Branch | Variant | Source File | MCU | Distinguishing Feature |
|--------|---------|-------------|-----|------------------------|
| [`saarthak-v1.0.1`](https://github.com/Sid342/speedometerCodesClaude/tree/saarthak-v1.0.1) | Saarthak EV | `saarthak v1.0.1.c` | PIC16F | 4-type battery (48/60 V × Lead/Lithium); single-bar hysteresis with up/down timers |
| [`allfine-v1.0.5`](https://github.com/Sid342/speedometerCodesClaude/tree/allfine-v1.0.5) | Allfine Basic EV | `allfineBasic v1.0.5.c` | PIC16F | 30 km/hr cap, trip + total odometer, no reverse |
| [`citylife-v2.1.0`](https://github.com/Sid342/speedometerCodesClaude/tree/citylife-v2.1.0) | City Life (Lead Acid) | `cityLifeNew v2.1.0.c` | PIC16F | Lead acid only, 40 km/hr, upTimer/downTimer hysteresis |
| [`citylife-v2.1.1`](https://github.com/Sid342/speedometerCodesClaude/tree/citylife-v2.1.1) | City Life (Lead + Lithium) | `cityLifeNew v2.1.1.c` | PIC16F | 4-type battery, 40 km/hr, RB4 left indicator |
| [`citylife-v2.1.4`](https://github.com/Sid342/speedometerCodesClaude/tree/citylife-v2.1.4) | City Life Lithium | `cityLifeNew Lithium v2.1.4.c` | PIC16F | 4-type incl. 64 V Lithium, 45 km/hr, EEPROM valid flag |
| [`yatri-v1.0.0`](https://github.com/Sid342/speedometerCodesClaude/tree/yatri-v1.0.0) | Yatri EV | `yatri v1.0.0.c` | PIC16F | 40 km/hr, hardware indicator passthrough, distance-only-when-moving |
| [`zelio-v5.0.1`](https://github.com/Sid342/speedometerCodesClaude/tree/zelio-v5.0.1) | Zelio EV (v5) | `zelio_v5.0.1.c` | CMS79F133 | 12-byte serial frame from controller, gear display, parking mode, flag-based scheduler |
| [`zelio-v6.0.4`](https://github.com/Sid342/speedometerCodesClaude/tree/zelio-v6.0.4) | Zelio EV (v6) | `zelio_v6.0.4.c` | CMS79F133 | v5 + 21-entry fault lookup, batteryLevelLimit, maxCurrentSpeed, display prep in main loop |

---

## Architecture Groups

### Group 1 — PIC16F + ADC + Timer1 ISR

Six variants share this template: `saarthak`, `allfine`, both `citylife` lead-acid variants, `citylife-v2.1.4`, and `yatri`.

- 16 MHz internal oscillator
- Timer1 ISR every ~32 ms drives a 3-VCC multiplexed display via shift register chain
- ADC ch9 = battery voltage, ch15 = speed/throttle
- 5-bar EEPROM odometer (3 packed bytes) at addresses 1–3
- Battery type sampled from RB2/RB6 jumpers
- Same fix-pass list (the "16 fixes") applies to all of them
- Speed/distance computed with fixed-point integer arithmetic after the rewrite (no FPU on this MCU)

### Group 2 — CMS79F133 + RBIF + serial frame

Two variants: `zelio-v5.0.1` and `zelio-v6.0.4`.

- 12-byte serial frame from the motor controller, decoded on RBIF (port-B interrupt) with bit-level timing
- All display fields (speed, battery, gear, parking, faults) come from the frame, **not** from local ADC
- Flag-based main-loop scheduler instead of Timer1 dispatch
- Most "16 fixes" don't apply (no float EMA on speed, no `voltageStepFunction`, no `Memory_Write` from ISR). Each Zelio README documents which fixes were skipped and why.
- v6 adds a 21-entry fault lookup (sparse if/else chain), boot-time battery/speed limits from RB2/RB3 + ADC, and moves bit-plane prep out of the ISR with a `flag_displayReady` handshake.

---

## Standard Fix Pass (Group 1)

Every Group 1 branch has been audited against the same checklist. See each branch's README for the per-variant outcome.

| # | Defect | Fix |
|---|--------|-----|
| 1 | `T1CON = 0b00000001` — prescaler 1:1 made Timer1 fire 8× too fast | Set 1:8 (`0b00110001`) |
| 2 | `EECON1 \| = 0x10` — space in compound operator left bit unset; EEPROM writes silently failed | `EECON1 \|= 0x10` |
| 3 | `ADC_Read` returned no value on timeout from a `long int` function | `return 0` on timeout path |
| 4 | `eeprom_distance_write` flag[]={0}; success check failed when bytes unchanged | flag[]={1}; clear before write |
| 5 | Distance rollover re-added the delta after `%=` (double-count one tick per km) | Drop the re-add |
| 6 | `Memory_Write` called inside ISR-dispatched functions; multi-millisecond display stall | Defer to main-loop via `pendingDistanceWrite` / `pendingStandstillWrite` flags |
| 7 | Float EMA in `ADC_Read_avg` on a chip with no FPU | Fixed-point integer EMA: `acc = (26*raw + 230*acc) >> 8` |
| 8 | `voltageStepFunction` 5-count quantisation + float speed multiply | Continuous integer linear formula tuned to per-variant max speed |
| 9 | ISR-shared globals not `volatile` — compiler cached them in registers | `volatile` on every cross-context global |
| 10 | `isSecond--` underflow (signed `char` wraps to 127, retriggers standstill) | `unsigned char` + `if (isSecond > 0)` guard |
| 11 | `speedDisplay` updated only every 8 calls — ~3.8 s display lag | Update every call |
| 12 | Battery thresholds rebuilt on stack each tick | `static const BATTERY_TABLE[N][4]` in flash |
| 13 | RB2/RB6 re-read every battery tick — wire noise could change battery type mid-ride | Sample once at boot into `batteryTypeIndex` |
| 14 | Distance reconstruction `int` multiplication overflowed on 16-bit target | Cast to `(unsigned long) * 10000UL` |
| 15 | `batteryMultiplier` had no bounds clamp — corrupt EEPROM produced wild scale | Clamp to `[300, 554]` after both EEPROM read and live calibration |
| 16 | 32-bit `distance_kilometers` / `eeprom_distance` read non-atomically across ISR/main | Wrap with `GIE=0; ... GIE=1;` guards in main-loop reader/writer |

Group 2 (Zelio) fix lists are different and live in each Zelio README — the Zelio fix pass focuses on `volatile` for ISR-decoded fields, frame buffer overflow guards, frame-complete handshake, dead code, and `static const` for the fault chain.

---

## Layout per Variant Branch

Every variant branch contains:

- The variant `.c` source file (named exactly as in the upstream `Final Codes/Written/` directory)
- `saarthak v1.0.1.c` (carried forward from main; not modified)
- `README.md` — variant-specific documentation following a fixed template:
  - Title + one-paragraph overview
  - Hardware Overview (Pin Assignments + Battery Type Detection tables)
  - Architecture (Timer1 ISR / RBIF task table, EEPROM Layout, Speed/Distance/Battery algorithms)
  - Customer Configuration table
  - Function Reference
  - Bugs Fixed (Critical / Major / Dead Code Removed)
  - Optimisations
  - Known Limitations / Future Work
  - Build instructions

---

## Build

| Parameter | Value |
|-----------|-------|
| Compiler | CMS / PICC-compatible C compiler |
| Target devices | PIC16F-family (Group 1) or CMS79F133 (Group 2) |
| Clock | 16 MHz internal oscillator |
| Float usage | None (all variants are integer-only after the rewrite) |
| Dependencies | `cms.h` vendor header only |

Each branch compiles on its own — open the variant `.c` file as the sole source in the vendor IDE, select the matching device, build.

---

## Workflow Note

Every variant branch is published to origin. `main` is the index. Do not merge variant branches into `main` — each branch is intended to live independently as a maintained variant. When a new variant arrives, branch off `main`, copy the source from `Final Codes/Written/`, apply the relevant fix pass, write the README, push.
