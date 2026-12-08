# LAB 2 — Stage 6 Line Follower: Measurements and Conclusions
Date of bench record: 2026-11-21. Robot: AlphaBot, Arduino UNO, TRSensors 5-channel strip.
Evidence classes used below: [HOST] = host (PC) test run, [SER] = serial-link output, [BENCH] = bench observation of the physical robot, [BUILD] = compiler/build output, [CODE] = value as written in the sketch. No timing or distance instrumentation was used in any session, so no lap times or distances are reported anywhere in this section. No completed track run is claimed.

## 1. Measurements

| # | Parameter | Value | How established | Status |
|---|-----------|-------|-----------------|--------|
| 1 | Sensor input path | AnalogRead()/readCalibrated() only; readLine() not used; position = own weighted average; lost line = sum test | [HOST] position tests 9–15 (centred / far left / far right / lost / inverted polarity / between sensors / realistic background bias), 15/15 pass | confirmed |
| 2 | lineDarkFlag (polarity) | 1 (line reads LOW calibrated values → invert 1000−v) | [SER] POLARITY line after calibration (dark-end avg vs bright-end avg) | confirmed |
| 3 | LINE_LOST_SUM_MIN | 250 | [CODE] / [SER] config print | placeholder (not tuned) |
| 4 | ON_LINE_CAL_MIN (crossing) | 300 | [CODE] | placeholder (not tuned) |
| 5 | kp=0, ki=0, kd=0, base=90 | drives straight forward | [BENCH] | confirmed |
| 6 | kp=0.05, ki=0, kd=0, base=90 | follows the line on straight and gentle curve | [BENCH] | confirmed |
| 7 | kp=0.08, base=90 (pre-clamp build) | spun (pivot) | [BENCH] | confirmed for the pre-clamp build; post-clamp retest pending |
| 8 | base=70, kp=0.05 (pre-clamp build) | spun (pivot) | [BENCH] | confirmed for the pre-clamp build; post-clamp retest pending |
| 9 | Spin root cause | D term: old kd=0.3 per tick = 15 PWM per count of error change at dt=20 ms; calibration residuals of 20–50 counts → hundreds of PWM → output saturation → inner wheel reversed | [BENCH] symptom + calculation + [HOST] D-noise test (new math bounds a 50-count residual alternation to |u| ≤ 40) | confirmed as analysis; effect of the fix retest pending |
| 10 | PID_DT_SCALE | 50 (D expressed per second) | [CODE], [HOST] D-step test | confirmed (applied) |
| 11 | kd default | 0.05 PWM per (count/s) | [CODE] | placeholder (not tuned) |
| 12 | D filter alpha | 0.25 (τ ≈ 60 ms), on the measurement, seeded after reset | [CODE], [HOST] tests 4–5 | placeholder (alpha not tuned) |
| 13 | Negation in applyCorrection() | single point, u = −uIn | [CODE] + [BENCH] (item 6: positive kp steers toward the line) | confirmed |
| 14 | Dead-band compensation | requests 1..255 → 85..255 (PWM_MIN=85); 0 = true stop | [CODE]; drive path verified by items 5–6 | confirmed (in the verified drive path) |
| 15 | Saturation clamp | |u| ≤ ±baseSpeed before L/R split | [CODE], [HOST] tests 16–19 | applied; bench regression retest pending |
| 16 | Anti-windup | conditional integration, rail ±255, iLimit=1000; pidReset clears the integrator | [CODE], [HOST] tests 20–22 (rail recovery, freeze case, reset) | applied; bench retest pending |
| 17 | Host test suite | 22/22 pass | [HOST] | confirmed |
| 18 | Build size | flash 21396 B (66 %), RAM 1525 B (74 %), 0 sketch warnings | [BUILD] arduino-cli 1.6.0, --warnings more | confirmed |
| 19 | 'Q' gate output | prints driving= and dryRun= | [SER] | confirmed (output present); gate diagnosis of item 20 pending |
| 20 | DRIVING, kp=0 ki=0 kd=0, base=90, post-anti-windup build | no motion; cause not established | [BENCH] | unexplained — pending |
| 21 | Pack voltage under load | not measured | — | open |
| 22 | ki comparison on the big curve (0.001 / 0.003 / 0.005) | not measured | — | open |
| 23 | Track run, both directions; reduced-voltage trial | not done | — | open |
| 24 | EEPROM v4 | magic 0xA7; 'E' saves gains and parameters | [SER] ('E' save / reload) | confirmed |
| 25 | trace L/R reconstruction in dumpBuffer() | base ± u WITHOUT the negation (pre-negation values) | [CODE] | caveat — do not compare trace wheel values against actual PWMs |

## 2. Conclusions

**Sensor layer.** The sensor layer follows the library's intended use: AnalogRead() for raw diagnostics and readCalibrated() for the 0..1000 per-sensor values; readLine() is not used. Position is one number — the weighted average over all five polarity-corrected values — and the lost line is a state (corrected-value sum below threshold), never a fake position. Host tests prove the arithmetic: error 0 with the line centred, about ±2000 at the strip ends, visible=false with no position when nothing is on the line, and identical geometry under inverted polarity. Polarity is established by measurement at calibration (lineDarkFlag=1 on this track), not hard-coded. On hardware, item 6 closes the loop end-to-end: the sensor path produces errors of the correct sign, because the robot steers toward the line.

**Motor layer.** Items 5 and 6 prove the motor layer and its signs: with the controller output zero the robot drives straight forward (both wheels balanced, SIGN_L/SIGN_R correct as configured, dead-band compensation active), and with kp=0.05 the steering sign is correct in the applied direction. The search spin deliberately runs on a separate path that bypasses the ±baseSpeed clamp, because a spin requires opposite wheel directions.

**Controller fixes — what each changed.**
1. *D per second + filtered measurement + seed* — removed the noise amplifier: the old per-tick D turned 20–50-count calibration residuals into hundreds of PWM and saturated the output (the observed spin). The new D is bounded by host test (|u| ≤ 40 under a 50-count residual alternation).
2. *Single negation in applyCorrection()* — made positive kp steer toward the line; bench-confirmed by item 6.
3. *Dead-band compensation* — small correction requests now reach the wheels (mapped onto 85..255) while 0 stays a true stop; the drive path is verified by items 5–6.
4. *Clamp of u to ±baseSpeed* — removed the pivot mechanism: at full correction the inner wheel is commanded to stop, never to reverse. The pre-clamp spins (items 7–8) are not expected to recur; the retest is pending.
5. *Conditional-integration anti-windup* — the integrator freezes at the output rail instead of winding to iLimit, so a sign change of the error takes effect on the next tick instead of after hundreds of ticks of unwinding; pidReset() clears the integrator. Bench retest pending.

**FLAG — residual windup band.** The anti-windup rail is ±PWM_MAX = 255, but the drive path additionally saturates the correction at ±baseSpeed (= 90) inside applyCorrection(). A correction requested anywhere in the 90..255 band is clamped by the drive path while the anti-windup still sees the output as "not at the rail", so the integrator can wind up inside that band with no visible effect on the wheels. Recommendation: use min(PWM_MAX, baseSpeed) as the anti-windup rail (listed as open item 8).

**What remains open.** The frozen-DRIVING case of item 20 is unexplained (voltage under load not measured); the clamp and anti-windup fixes have not been re-tested on the robot; kd, LINE_LOST_SUM_MIN, ON_LINE_CAL_MIN and the filter alpha are placeholders; ki has not been systematically compared; the track has not been completed in either direction; no reduced-voltage trial has been made; and the trace dump's wheel values are pre-negation (item 25) and must not be compared against actual PWMs until dumpBuffer() is fixed.

## 3. PID justification (for the demo)

**P — kp = 0.05 (at base = 90), hardware-confirmed.** Evidence: with kp = 0 the robot drives straight forward, so P is the only steering term; with kp = 0.05 it follows straights and the gentle curve (bench, item 6). At too high a gain the robot over-corrects: kp = 0.08 on the pre-clamp build spun — although that build also carried the unfixed D term, so that observation bounds the old design rather than kp alone (post-clamp retest pending; the classic too-high symptom, zigzag about the line, has not yet been measured on the current build). At too low a gain the steering authority is insufficient: the big curve currently loses the line slightly at kp = 0.05, though the split between kp, ki and speed for that loss is not yet established.

**I — ki = 0 in the confirmed configuration.** The line follower crosses zero error continuously, so integral action is used cautiously. ki = 0.001 was loaded once and produced the frozen-DRIVING failure: the integrator wound up against the output clamp and then unwound at only ~1 PWM per tick, keeping the output pinned (bench-observed; root-caused and fixed by conditional integration, host tests 20–22; bench retest pending). At too high a gain: windup against the rail — observed — with the additional caveat that the current rail (±255) sits above the drive-path saturation (±baseSpeed), leaving a 90..255 windup band; the recommended rail is min(PWM_MAX, baseSpeed). At zero (or too low): no compensation of a steady offset on long constant-radius curves; the slight big-curve loss is consistent with this, but attribution waits for the planned ki comparison (0.001 / 0.003 / 0.005 on the same section), which has not been measured.

**D — kd = 0.05 PWM per (error count per second), placeholder value.** The evidence for the unit change is the bench failure it fixed: the old kd = 0.3 acted per tick — 15 PWM per count of error change at dt = 20 ms — so 20–50-count calibration residuals produced hundreds of PWM, saturated the output and reversed the inner wheel (the observed spin). The new D acts on a first-order filtered measurement (alpha 0.25, τ ≈ 60 ms, seeded after reset) and is host-bounded: the same residual pattern now yields |u| ≤ 40. At too high a gain D amplifies sensor noise and saturates the output — observed with the old math. At zero or too low there is no damping of zigzag; that symptom has not yet been measured on the current build.

## 4. Line-search strategy justification

**2026-11-24 update: spiral search (teacher requirement).** The constant spin was replaced by a rotation with a GROWING RADIUS: the outer wheel runs at a constant low PWM (SEARCH_OUTER = 90, above the 85 dead band) while the inner wheel ramps linearly from −SEARCH_INNER_START (−90: reverse, near-spin in place) through 0 to +SEARCH_INNER_END (+40: forward, wide arc) over SEARCH_RAMP_MS (1500 ms), then holds the final arc. Search direction comes from the sign of the lost error through one compile-time constant, LOST_POS_IS_RIGHT = true — bench basis: stage2_test_results.md measured readLine 4001 (error +2001) when the line was last seen on the right — flip that one constant if the on-robot measurement disagrees. Entry latches searchSide from the error sign, calls pidReset, and exit needs SEARCH_CONFIRM_N = 2 consecutive in-range samples (flicker guard) with a second pidReset and motorsStop before the next PID step; after SEARCH_TIMEOUT_MS = 3000 the wheels stop and stay stopped ("LINE LOST - STOPPED", 'y' resumes with a fresh window) so the robot can never spin forever at a genuine end of line. All six parameters are runtime-settable ('a', 'I', 'P', 'U', 'T', 'n').

**Why spiral (3 sentences):** the search starts nearly in place toward the side where the line was last seen, so it does not carry the robot away from the loss point and covers nearby line first; the growing radius then sweeps an ever wider area, reaching a line lost further out (e.g. a bend taken on the outside) that a pure spin can never touch; the direction is derived from the last sensor reading (the library's −1/4001 side memory) and the whole manoeuvre is bounded by the timeout stop. Parameters (outer 90, inner 90→40, ramp 1500 ms, timeout 3000 ms, N=2) are sketch defaults: not tuned on hardware, and the spiral has not yet been exercised on the robot.

**Host/simulator evidence [HOST]/[SIM] — no hardware claims.**
- Host state-machine test home_prep/spiral_search_state_machine_test.cpp: 26/26 PASS — side latch from −2001/+2001 (both mirrored), entry/exit pidReset with cleared integral and previous error, inner speed monotonic through the ramp (spin phase then arc phase, final arc held), pin-level commands only 0 or |v| ∈ [85, 255] (inner hits exactly 0 once = true stop), N=2 confirm with flicker rejection, timeout → motors 0 + no motion afterwards + 'y' resume.
- Build [BUILD]: flash 21704 B (67 %), RAM 1532 B (74 %), 516 B free, 0 sketch warnings (arduino-cli 1.6.0, --warnings more). Pre-spiral reference 20854 B / 1523 B.
- Simulator (extended with the same spiral via real differential geometry, W = 120 mm): gap 30 mm in the line recovered in ~1820 ms [SIM]; gaps 100 mm and 700 mm hit the 3 s timeout with the default arc (forward progress of the final arc is only ~36 mm/s, ~80 mm in 3 s) — raising the timeout or SEARCH_INNER_END widens the recoverable gap; the old constant spin recovers none of these cases in the same model [SIM A/B]. The 1D track model cannot represent a full 2D spiral sweep, so recovery times are lower bounds and the sharp_corner/slalom cases only verify no false SEARCHING and no regression, not real recovery geometry.

## 4b. Simulator model notes (added 2026-11-24)

Two simulator bugs were found and fixed while adding the spiral (documented because they had produced fake results first): (1) the spiral's forward-progress line updated path position without the ms→s conversion, making the robot "teleport" ~1000× too fast and re-find the line instantly — recovery numbers from before the fix are invalid; (2) the gap override was applied only in the FOLLOWING branch, so the strip instantly "re-found" the line it never physically left during the search spin. The heading-aware strip view (offset scaled by 1/cos(theta)) was added; the model remains 1D in path position plus lateral offset, which under-represents the spiral's benefit on straight-ahead gaps beyond the near-spin phase.

## 4c. What must be verified on the robot (nothing below is hardware-verified)

1. LOST_POS_IS_RIGHT: 'F' with wheels up, robot on the line — first turn direction must be toward the side the line was on; flip the constant if not.
2. SEARCH_OUTER ≥ PWM_MIN: outer wheel must actually rotate from standstill (90 vs 85; verify on the floor, the true stall threshold may differ per wheel).
3. Ramp time SEARCH_RAMP_MS: watch 'DRYSPIRAL'/trace or the wheels — spin phase ~0–1 s, transition ~1 s, arc after 1.5 s; retune to taste.
4. Lift-off test left and right: search must start toward the correct side each time, latch after N=2 in-range readings, print "SEARCH found after X ms".
5. End-of-line test: hold off-line > 3 s → wheels stop, "LINE LOST - STOPPED", no motion afterwards; 'y' restarts the search, 's' full stop.
6. Crossing false-trigger check: drive over the transverse stripe at speed — crossing hold (unchanged) must prevent SEARCHING; if it false-fires, raise CROSSING_THRESHOLD first, never touch the spiral.
7. baseSpeed note: the sketch default is currently baseSpeed = 50 < PWM_MIN = 85 (bench leftover), so FOLLOWING holds the motors until 'b90' or EEPROM load — set 'b90' before any driving test.

## 5. Open items — with the exact next test

1. **Frozen DRIVING at kp=0 ki=0 kd=0 base=90 (post-anti-windup build), cause not established.** Next test: from the serial link send 'Q' and record driving= and dryRun=; then measure the pack voltage under load (never measured); if the voltage is sound, run 'M' with the wheels lifted to exercise the dead-band-compensated motor path at PWM 100; only then repeat 'g'.
2. **Clamp regression (items 7–8).** Next test: re-run kp=0.08 at base=90 and kp=0.05 at base=70 on the current build; expected: arc with the inner wheel stopped, no pivot. Record both runs.
3. **Anti-windup freeze case.** Next test: re-run kp=0.05, ki=0.001 (the previously frozen combination) and confirm it drives; capture 'Q' before and after.
4. **Anti-windup rail band (FLAG).** Next step: change the rail in pidStep() to min(PWM_MAX, baseSpeed), re-run the host suite, then repeat open item 3.
5. **ki comparison.** Next test: same big-curve section, same base speed, ki = 0.001 / 0.003 / 0.005 in sequence; record completion of the section per value. Not measured so far.
6. **kd tuning.** Next test: 'd<val>' sweep around 0.05 with trace recording on; stop when zigzag is damped without noise-driven chatter.
7. **LINE_LOST_SUM_MIN tuning.** Next test: 'p' over the line vs over background, record both sums, set the threshold between them, save with 'E'.
8. **ON_LINE_CAL_MIN tuning.** Next test: watch the corrected values ('p') while driving over the crossing stripe; adjust 300 if the crossing is not detected or false-positives appear.
9. **Track completion + reduced-voltage trial.** Next test: full track in both directions at the confirmed settings; then repeat at reduced pack voltage and record the behaviour change. Not started.
10. **dumpBuffer() negation caveat.** Next step: change the L/R reconstruction to base−u / base+u (negation included) before using any trace dump for wheel-PWM comparisons.
11. **Filter alpha placeholder.** Next test: only if D chatter reappears in recorded traces, sweep alpha below 0.25; otherwise leave.
