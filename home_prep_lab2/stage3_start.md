# Stage 3 Starting Configuration — First Driving Test

Reference: empirical calibration from `stage2_test_results.md` (Attempt 4 —
MIN `286,276,270,223,183` / MAX `878,868,767,720,586`), `white_line=0`,
sign mapping verified (line right → error>0 → side=R), loop period 20 ms.
Starting gains from `school_starting_point.md` (sim-verified): kp=0.3, ki=0,
kd=0 (P-only baseline), baseSpeed=90.

## 1. Pre-flight checklist

- [ ] Bug 1 fix applied to sketch (state machine returns to FOLLOWING regardless of `searchEnabled`) — prompt: `fix_prompts/fix_bug1_state_machine.md`
- [ ] Bug 2 fix applied to sketch (Option A — global defaults set to `kp=0.3, baseSpeed=90, searchEnabled=true`) — prompt: `fix_prompts/fix_bug2_global_defaults.md`
- [ ] EEPROM persistence for calibration applied (`E`/`L`/`X` commands work)
- [ ] Sketch recompiled and re-uploaded
- [ ] Robot on a straight section of the track, line roughly centred
- [ ] `W` warmup calibration completed (rotate robot by hand 10 seconds, every sensor sees line AND background; ranges > 400)
- [ ] All gains verified with `C` (kp=0.300, ki=0, kd=0, baseSpeed=90, searchEnabled=1)
- [ ] `p` confirms sensor sees the line correctly when off-centre (slide robot left → error > 500 side=R; slide right → error < -500 side=L)

## 2. First-drive procedure

1. Place robot on a straight section, line roughly centred.
2. Send `g`. Within 2 seconds, send `y`. Robot starts.
3. Watch the first 5 seconds. Be ready to send `s` immediately if it runs the wrong way.
4. Expected: gentle weave, follows the straight line.
5. If it runs off immediately → sign is wrong. Send `s`, `k-0.3`, retry.
6. If it oscillates strongly → `kp` too high. Send `s`, `k0.2`, retry.
7. If it cuts the curve → `kp` too low. Send `s`, `k0.5`, retry.

## 3. Try 3 kp values

| Run # | kp | baseSpeed | Section | Behaviour | Notes |
|-------|----|-----------|---------|-----------|-------|
| 1 | 0.2 | 90 | straight + gentle curve | | |
| 2 | 0.3 | 90 | straight + gentle curve | | |
| 3 | 0.5 | 90 | straight + gentle curve | | |

Sim guidance for reading the runs: in sim, kp 0.1–0.2 lag curves (|e|>300 for
hundreds of rows) and nothing oscillated up to 2.0 — so on the real robot,
"cuts curves" is the likelier failure at 0.2, "oscillates" the likelier one at
0.5+. Remember the sensor-4 saturation (right-side on-strip range caps around
+1016…+1642): right-hand excursions lose the line earlier than left-hand ones
— that is the hardware, not the gain.

## 4. Pick the Stage 3 reference kp

The value that follows the straight AND the gentle curve cleanly.
Record here after the runs: **kp = ______, baseSpeed = ______**

Note it for Stage 4 — the P→D→P→I tuning starts from this value.

## 5. Emergency fallback

If Stage 6 misbehaves on demo day, upload `lab2_stage3_proportional.ino`
(P-only, same motor layer, same calibration flow) as a fallback to at least
demonstrate line following. It needs its own calibration (`W`) after upload —
the plain stage 3 sketch has no EEPROM support.
