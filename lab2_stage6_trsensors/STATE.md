# lab2_stage6_trsensors — STATE (2026-11-24)

2026-11-24: search upgraded from constant spin to SPIRAL (teacher requirement):
lost on right -> search starting right; lost on left -> search left; rotation
with a GROWING RADIUS (near-spin first, arc widens, then holds the final arc).
Host tests 26/26 PASS; compiled clean; NO HARDWARE verification yet.
Backup of the pre-spiral sketch: lab2_stage6_trsensors.ino.bak_2411.

## Spiral search (what replaced what)
| old (spin search)                          | new (spiral search)                      |
|--------------------------------------------|------------------------------------------|
| applySearchMovement: ±searchSpinSpeed both | applySpiralSearch(side, t): outer wheel  |
| wheels, constant spin in place             | constant searchOuter; inner wheel ramps  |
|                                            | linearly -searchInnerStart ..            |
|                                            | +searchInnerEnd over searchRampMs, holds |
| lastSeenSide from sign of lost error       | searchSide, via LOST_POS_IS_RIGHT const  |
| timeout -> motorsStop, stays SEARCHING     | same + searchStopped latch, 'y' resumes, |
|                                            | "LINE LOST - STOPPED" printed once       |
| foundReadingsNeeded default 3              | SEARCH_CONFIRM_N default 2               |
| 'a' = spin speed                           | 'a' = SEARCH_OUTER; new 'I' 'P' 'U' =    |
|                                            | inner start / inner end / ramp ms        |

## SEARCH_* parameters (defaults, all runtime-settable)
- SEARCH_OUTER      = 90  ('a')  outer wheel PWM; >= PWM_MIN=85 so it always turns
- SEARCH_INNER_START= 90  ('I')  inner starts at -90 (reverse -> spin in place)
- SEARCH_INNER_END  = 40  ('P')  inner ends at +40 (< outer -> final wide arc)
- SEARCH_RAMP_MS    = 1500('U')  inner ramp time -90..+40 (~1.7 PWM/tick)
- SEARCH_TIMEOUT_MS = 3000('T')  after this: stop, searchStopped, 'y' resumes
- SEARCH_CONFIRM_N  = 2   ('n')  consecutive in-range samples to exit (flicker guard)
- LOST_POS_IS_RIGHT = true (compile-time): +2001 = line was on the RIGHT ->
  search right. Bench basis: stage2_test_results.md (4001 = last seen right).
  Flip this ONE constant if the on-robot test disagrees.

## Wheel geometry (sketch applySpiralSearch)
- search RIGHT: left = outer(+90), right = inner(ramp -90..+40)
- search LEFT:  left = inner(ramp -90..+40), right = outer(+90)
- inner passes through exactly 0 once per ramp: 0 = TRUE stop (dead-band
  compensator passes 0 through); requests 1..84 are remapped to 85..255
  (existing deadBandCompensate) so no ineffective command reaches the pins.

## Serial changes
- a<val>  outer PWM (was spin speed)
- I<val>  SEARCH_INNER_START, P<val> SEARCH_INNER_END, U<val> SEARCH_RAMP_MS
- y       resume a timed-out search (fresh timeout window)
- state-change prints (sparse): "SEARCH start side=R/L", "SEARCH found after X ms",
  "SEARCH timeout" + "LINE LOST - STOPPED (send y to resume search)"
- C/Q print the spiral parameters; 'g' and 's' clear searchStopped.

## Verification (2026-11-24)
- Compile: arduino-cli 1.6.0 (IDE-bundled), arduino:avr:uno, --warnings more,
  --library TRSensors: 0 errors, 0 warnings from the sketch (pre-existing
  TRSensors.cpp warnings only). Flash 21704 B (67%) / RAM 1532 B (74%),
  516 B free. Pre-spiral reference: 20854 B / 1523 B.
- Host tests home_prep/spiral_search_state_machine_test.cpp: 26/26 PASS -
  a) -2001 -> side LEFT, wheels correct; b) +2001 mirrored; c) inner speed
  monotonic, spin phase then arc phase, final arc held; d) pin commands only
  0 or |v| in [85,255], inner hits exactly 0; e) N=2 consecutive -> FOLLOWING,
  pidReset entry AND exit, wheels neutralised; f) single sample/flicker does
  not exit; g) timeout -> motors 0, no endless search, 'y' resumes.
- Simulator home_prep/simulator.py: spiral via real differential geometry
  (v=(vL+vR)/2, yaw=(vR-vL)/W, W=120 mm). Scenarios [SIM, 1D model limits
  apply - see measurements_and_conclusions.md §4b]: gap30 L/R recovered
  ~1820 ms; gap100 needs > 3 s (timeout) -> raise timeout or INNER_END for
  wide gaps; gap700 timeout stop; old spin recovers NONE of these.
- NO HARDWARE verification yet. First bring-up: verify LOST_POS_IS_RIGHT with
  'F' on the bench (robot must start turning toward the side the line was on),
  M self-test unchanged, then lift-off tests left/right.

## Sensor layer (what replaced what - 2026-11-22 refactor, unchanged)
| old (stage6_track)                        | new (this sketch)                    |
|-------------------------------------------|--------------------------------------|
| computePosition() + 1000-v inversion loop | trs.readLine(sensorValues, whiteLine)|
| lineDarkFlag / measurePolarity...()       | whiteLine constant (bench 09-11: 0)  |
| sum < lineLostSumMin (250) lost test      | library: no stored value > 300 = lost|
| readError() keeps lastGoodError           | readLine -1 / 4001 sentinels, e=+-2001|
| trs.calibrate() x400                      | unchanged (already library)          |
| trs.AnalogRead ('r'), readCalibrated ('c')| unchanged (already library)          |

## Key facts
- readLine() calls readCalibrated() internally (1 ADC read per tick), writes
  the corrected values (1000-v for our dark line) back into sensorValues[] -
  crossing test + 'p' print reuse that array, no re-read.
- error is SIGNED int; lineLost(e) = abs(e) > 2000. The library example's
  unsigned int is WRONG for us (-1 would wrap to 65535).
- last_seen side is remembered INSIDE readLine (static last_value, initial
  LEFT); our searchSide latches the same sign at search entry (LOST_POS_IS_RIGHT).
- EEPROM layout v5 (magic 0xA8): whiteLine replaces lineDarkFlag,
  lineLostSumMin dropped (library-owned now). Old v4 saves rejected by magic.
- 'w' flips whiteLine (bench override), 'E' saves, boot/W print MIN/MAX arrays
  as polarity sanity (MIN range = dark end = the line on this track).
- t<val> (lost-sum threshold) no longer functional: prints an explanation.
  Bare 't' still toggles trace.

## Verification (2026-11-22, library refactor - unchanged by the spiral work)
- Compile: arduino-cli, arduino:avr:uno, --warnings more, --library
  ../../TRSensors/TRSensors: 0 errors, 0 warnings from the sketch (only
  pre-existing TRSensors.cpp warnings).
  Flash 20854 B (64%) / RAM 1523 B (74%), 525 B free.
  Old sketch for reference: 21396 B (66%) / 1525 B.
- Differential host test home_prep/differential_lib_test.cpp: 19/19 PASS,
  2 EXPECTED-DIFF (library thresholds replace ours):
    A) stored sum 250..max<=300: old visible, new LOST (library stricter)
    B) background residual <=50: library excludes it from the average,
       old included it (e shifts by ~tens)
  All envelope cases identical: centred/edges/straddles (exact), lost + side
  memory, crossings (arrays byte-identical, isCrossing same), recovery,
  white_line=1 mirror of lineDarkFlag=false, PID u-sequence identical.
- NO HARDWARE verification yet. First bring-up: hardware_checklist_2026-11-21
  still applies, EXCEPT: no POLARITY print after calibration (MIN/MAX arrays
  + 'p' instead), EEPROM = v5 (old saves rejected -> expect 10 s calibration
  on first flash), and the lost-line threshold is fixed (no t<val> retune).

## Defaults (unchanged from 21.11 session)
kp=0.25 ki=0.0 kd=0.05 base=90 search=1 smoothing(LPF alpha 0.25)=always-on
spiral: outer=90 innerStart=90 innerEnd=40 rampMs=1500 (24.11)
timeout=3000 confirmN=2 (24.11, was foundNeeded=3) crossing=on(threshold 3, hold 200 ms)
whiteLine=0 (dark line, bench-measured 09-11)

## Robot bring-up checklist (updated 2026-11-29: T1-T6 verified in sim, hardware checks remain)

Sim verification (2026-11-29): `_hostcheck/s6_libtest/bringup_test.cpp` compiles the
REAL sketch + REAL TRSensors.cpp against the TLC1543 pin simulator - 45/45 PASS.
Re-run: `g++ -std=c++17 -O2 -w -I_hostcheck/s6_libtest -ITRSensors/TRSensors -include
_hostcheck/s6_libtest/Arduino.h -x c++ TRSensors/TRSensors/TRSensors.cpp
lab2_stage6_trsensors/lab2_stage6_trsensors.ino _hostcheck/s6_libtest/bringup_test.cpp
-o _hostcheck/s6_libtest/bringup_test.exe && _hostcheck/s6_libtest/bringup_test.exe`
Full-sketch regression sketch_sim_test.cpp: 93/93 PASS (4 stale expectations updated
to the 25.11 calib-fix / 27.11 debounce semantics). Track sim (base=120, thr=3,
hold=200): no SEARCH entry, max |e|=740, completes straight+curve+slalom+crossing.
Re-verified clean 2026-11-29 (evening): T1-T6 45/45 + regression 93/93 re-executed
from source; track sim 5/5 assertions, artifacts home_prep/repro_after2.csv/.png.

1. [SIM-PASS T1 + T3 + T3a] Steering sign and search direction: e>0 -> L slower
   (turns right toward line, pins L=0/R=205 at full correction); lost with left
   memory -> driveWheels(-120,+120) request (opposite wheels = spin), right memory
   -> (+120,-120); lastSeenSide latch verified via 'Q' (side=L / side=R).
   STILL OPEN ON HW: whether the physical H-bridge/wiring makes the REQUESTED
   spin turn toward the line - 'F' + 'M' with wheels up on the real robot.
2. [SIM-PASS T2] 'a'/'T'/'n'/'x'/'C' command sanity (set + clamp + confirm print,
   no collateral state; 'C' shows threshold=3 holdMs=200). NOTE: checklist item
   formerly named 'I'/'P'/'U' - those spiral-era commands were removed by the
   25.11 rollback; the sketch answers '? I/? P/? U' and state is untouched
   (verified). Nothing left to do on HW for this item.
3. [SIM-PASS T3] Off-line search L and R (direction + latch + re-find, N=3).
   STILL OPEN ON HW: real stall/spin behaviour at PWM 165 on the floor.
4. [SIM-PASS T4] Lift-off recovery: 1 s off-line -> SEARCHING within the 2-tick
   debounce; reappears on the opposite side -> FOLLOWING; pidReset on BOTH
   transitions (>=2 prints, count=3 observed); controller clean after resets.
   STILL OPEN ON HW: real lift-off sensor transients (dust/glint flicker).
5. [SIM-PASS T5] Timeout stop: wheels 165 during search -> 0 after ~3 s, message
   printed exactly once, stays stopped while absent, immediate re-find works.
   STILL OPEN ON HW: none of substance (message + 'y' resume need one bench look).
6. [SIM-PASS T6] Boundary flicker (worst legal case LL GG pairs): entry exactly
   on the 2nd consecutive lost tick, exactly 1 entry in 2 s (no chatter), found
   counter never latches (2 < N=3), settles symmetric after 3 good ticks
   (integral clean, D decayed). STILL OPEN ON HW: real flicker is noisy, not
   periodic - watch the found counter once at the strip edge.

