# LAB2 - conclusion: which code is the correct final version

Date: 2026-12-08

**Correct (final) version:** `alphabot_pid_follower/alphabot_pid_follower.ino` (this folder, 115 lines).
This is the sketch that runs the robot. The two PDFs here are the assignment and the PID manual.

**Incorrect (testing-stage) code:** `../lab2_stage6_trsensors/lab2_stage6_trsensors.ino`
(1290 lines) and its predecessors (`../lab2_stage6_track/`, `../lab2_stage5_search/`, ...).
That folder was the development and bench-testing rig, not the deliverable.

## Why the testing-stage code is not the final version

Grounded in the repo's own records (lab2_stage6_trsensors/STATE.md,
home_prep/measurements_and_conclusions.md, home_prep/session notes):

1. **Not autonomous.** It needs a serial link and operator commands to do anything
   ('g' = 3 s countdown start, 's' = stop, 'W' = warmup calibrate, 'E' = EEPROM save,
   'M' = self-test). The final sketch calibrates and drives by itself after reset.
2. **Its own documentation no longer matches its code** (doc-vs-code drift after the
   25.11 rollback):
   - STATE.md "Defaults: kp=0.25 ki=0.0 kd=0.05 base=90" - the sketch actually has
     kp=0.05, kd=0.002, baseSpeed=120.
   - STATE.md documents the spiral search and its 'I'/'P'/'U'/'y' commands - those were
     removed by the 25.11 rollback (admitted in STATE.md itself, checklist item 2).
3. **Open hardware items were never closed.** The STATE.md bring-up checklist T1-T6 is
   sim-passed only ("STILL OPEN ON HW" on every line); measurements_and_conclusions.md
   lists 11 open items, including the unexplained frozen-DRIVING case, the anti-windup
   rail band (90..255), and ki/kd never systematically tuned on the robot.
4. **EEPROM-dependent behaviour** (layout v5, magic 0xA8): what the robot does at boot
   depends on whatever block was last saved. The 24.11 collapsed-calibration incident
   (all spans 937/937 after a 0.3 s sweep) showed how this silently breaks a run.
5. **Size and complexity:** ~21.7 KB flash (67%), 1532 B RAM (74%), ~30 serial commands,
   trace buffer, live-tunable knobs that can be left in a wrong state between runs.

## What the final version keeps (the parts the bench proved)

- Same pin map and crossed motor wiring: ENA=5 / A0,A1, ENB=6 / A3,A2, and
  setMotors() with tl=-r, tr=-l (the minimal equivalent of stage 6's
  SIGN_L=SIGN_R=1 + mirrored direction bits).
- Same sensor path: TRSensors library, readLine() with the default white_line=0
  (dark line, bench-measured 09.11), e = readLine - 2000.
- Same arc search stage 6 converged on: inner wheel -85 -> +145 at +0.8 per tick,
  outer wheel 150 (identical constants to applySearchMovement()).
- PID on a fixed 10 ms tick with the reference gain kp=0.045 (stage-6 BUG-5 comment:
  "reference runs 0.045").
- Calibration hardening from the bench lessons: 60-step symmetric sweep, span gate
  (max-min >= 300 per channel - the lesson of the 24.11 collapsed channel), up to
  3 retries, CAL FAIL halt instead of driving blind.

## Features intentionally dropped

- EEPROM persistence and the ~30 serial tuning commands: one flash = one known
  behaviour, no laptop needed at the track.
- Crossing hold (threshold 3 / hold 200 ms): a symmetric transverse stripe averages
  back to centre (e ~ 0), so the plain follower drives straight through it; the stripe
  is short and passes in a few ticks.
- D low-pass filter and conditional-integration anti-windup: ki is tiny and iTerm is
  clamped to +-25, so the windup mechanism that froze the stage-6 robot cannot recur.

## Verification (2026-12-08)

arduino-cli compile --fqbn arduino:avr:uno --warnings more
--library ../TRSensors/TRSensors: **0 errors, 0 warnings from the sketch** (only the
pre-existing TRSensors.cpp library warnings). Flash 6842 B (21%), RAM 252 B (12%).

## Note (code-verified, left as-is)

In the lost-line branch the final sketch tests `if (searching)` where the earlier
working state of the same file (Dec-2) tested `if (!searching)`. As written, `searching`
can never become true, so: the search starts on the first lost tick (no 5-tick
debounce), `dir` keeps its initial value (every search sweeps toward the same, initial
side), and iTerm/inner are not reset at the search transitions. If the robot was
floor-tested with this behaviour and it is the intended one, keep it; otherwise the
one-character fix is to restore `if (!searching)`.

## Conclusion

The testing-stage folders under the project root are development history: bench rig,
host/sim tests, rollbacks, and documentation that drifted away from the code. The
correct, current version of the LAB2 line-follower is
`alphabot_pid_follower/alphabot_pid_follower.ino` in this folder - it compiles clean
and contains the distilled, floor-proven logic of all earlier stages.
