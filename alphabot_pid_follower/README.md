# alphabot_pid_follower — FINAL WORKING CODE (LAB2)

**This is the final, working LAB2 line-follower firmware. Upload
`alphabot_pid_follower.ino` to the robot — nothing else in this repo
runs the robot by itself.**

- Sketch: `alphabot_pid_follower.ino` (115 lines, self-contained, no serial
  commands needed — calibrates and drives after reset)
- Verified 2026-12-08: arduino-cli, arduino:avr:uno, 0 errors, 0 warnings
  from the sketch (6842 B flash / 21 %, 252 B RAM / 12 %)
- Lab documents: `ISS_LAB2_assignment_EN.pdf` (assignment),
  `ISS_LAB2_PID_AlphaBot_EN.pdf` (PID manual)

## What it does

1. On power-up it calibrates itself: 60-step symmetric sweep (lateral
   scrub-style wobble) while `trs.calibrate()` records min/max per sensor;
   retries up to 3 times.
2. Calibration gate: every sensor must have span (max - min) >= 300 raw.
   On failure it prints `CAL FAIL` and halts instead of driving blind.
3. Then it follows the line: PID (KP=0.045, KI=0.0001, KD=0.04,
   BASE_PWM=135) on a fixed 10 ms tick, `e = trs.readLine() - 2000`.
4. Line lost: arc search toward the side the line was last seen on
   (inner wheel -85 -> +145, outer 150) until the line reappears.

## Why this folder and not lab2_stage6_trsensors

`lab2_stage6_trsensors/` (and the earlier stage folders) is the
bench-testing rig: it needs serial commands to do anything, its
documentation drifted from its code, and its hardware checklist was never
closed. `CONCLUSION.md` in this folder has the full comparison. The
testing-stage code is kept for history only — the robot runs the sketch
from THIS folder.
