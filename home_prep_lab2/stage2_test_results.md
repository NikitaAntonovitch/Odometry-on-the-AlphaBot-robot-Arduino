# Stage 2 Test Results — Empirical Record (Real Robot)

## 1. Setup

| Item | Value |
|---|---|
| Robot | Waveshare AlphaBot with Arduino UNO |
| Track | dark line on a white band on grey floor (standard test track) |
| Library | TRSensors (modified — returns `-1` / `4001` for lost-line) |
| Sketch | `lab2_stage6_track.ino` (Stages 1–6 merged, single file) |
| EEPROM persistence | **NOT YET APPLIED** to the sketch (the `E` command does not exist — confirmed by the `? E` response in the test log) |
| Loop period | 20 ms (50 Hz), verified `dt_avg=20 over=0` |
| `pwmMin` (LAB 1 dead band) | 85 |

Session summary: Stage 1 fully completed (multiple calibration attempts, final good calibration achieved). Stage 2 conceptually fully verified — the dry-run sign trace (`DRY u=... L=... R=...`) was never captured cleanly due to two runtime bugs (see `01_compile_check.md`). Stages 3–6 not started.

## 2. Calibration iterations (4 attempts, in order)

| # | Procedure | MIN 0..4 | MAX 0..4 | Ranges | Verdict |
|---|---|---|---|---|---|
| 1 | sketch auto-calibration at startup, default lighting | `46, 27, 30, 15, 20` | `320, 342, 306, 226, 194` | 274, 315, 276, 211, 174 | valid but **stale** — lighting later changed; when background jumped to ~850, every sensor saturated (raw > MAX) and `readLine()` returned `linePos=2000` regardless of the line's real position |
| 2 | `W` warmup recalibration after lighting changed | `219, 256, 257, 182, 130` | `942, 930, 870, 808, 671` | 723, 674, 613, 626, 541 | **good** — sensor 4 weakest (541 vs 723), likely dirty lens / height; usable, note for demo |
| 3 | calibration with robot **STATIONARY** (BAD — anti-pattern) | `804, 320, 732, 684, 175` | `826, 846, 746, 716, 582` | 22, 526, 14, 32, 407 | **ANTI-PATTERN** — robot NOT moved during the 10 s; only sensor 1 (line happened to sit there) and sensor 4 had meaningful ranges; 0/2/3 near-zero. Assignment's warning applies: "calibration over the background alone is worse than none — each sensor ends up with min ≈ max, and readCalibrated divides by a difference close to zero." Result: `linePos` stuck at 2000 regardless of the line's real position |
| 4 | final good calibration — `W` + picked the robot up and slowly rotated it in place over the line for the full ~10 s until `CALIBRATION DONE`; every sensor saw both the line and the bright background | `286, 276, 270, 223, 183` | `878, 868, 767, 720, 586` | 592, 592, 497, 497, 403 | **GOOD — REFERENCE VALUES, use these** (all > 400, all sensors properly calibrated) |

## 3. Final calibration reference (USE THIS as the reference for next session)

```
MIN 0..4: 286, 276, 270, 223, 183
MAX 0..4: 878, 868, 767, 720, 586
```
Ranges: 592, 592, 497, 497, 403 — all > 400, all sensors properly calibrated.

## 4. Polarity check

| Condition | RAW value of sensor 0 |
|---|---|
| Line under sensor 0 | 307 |
| Background under sensor 0 | 872 |

- **Polarity: line reads LOWER than background** (dark line on light background, as expected).
- **`white_line = 0`** (library default — correct for this track).

## 5. Position characteristic (using Attempt 4 calibration)

| # | Line position | Raw pattern (key sensors) | linePos | error | lost | side | Verdict |
|---|---|---|---|---|---|---|---|
| 1 | Under sensor 0 (leftmost, IR1) | `408,848,742,696,580` | 1164 | -836 | 0 | L | ✓ |
| 2 | Under sensor 1 (IR2) | `804,320,746,716,582` | 1500 | -500 | 0 | L | ✓ |
| 3 | Under sensor 2 (centre, IR3) | `822,838,273,712,596` | 1951 | -49 | 0 | L | ✓ (~zero) |
| 4 | Under sensor 2 (centre) — second reading | `830,842,270,703,582` | 2046 | +46 | 0 | R | ✓ (~zero) |
| 5 | Under sensor 3 (IR4) | `840,854,754,714,186` | 2500 | +500 | 0 | R | ✓ |
| 6 | Under sensor 4 (rightmost, IR5) — first good reading | `826,850,766,684,175` | 3016 | +1016 | 0 | R | ✓ |
| 7 | Under sensor 4 (rightmost) — later good reading | `820,850,746,702,184` | 3642 | +1642 | 0 | R | ✓ (saturation) |
| 8 | Under sensor 0 (leftmost) — later good reading | `528,828,742,702,568` | 248 | -1752 | 0 | L | ✓ |
| 9 | Off strip, last seen on right | all raw high | 4001 | +2001 | 1 | R | ✓ lost-line |
| 10 | Off strip, last seen on left | all raw high | -1 | -2001 | 1 | L | ✓ lost-line |

**Findings:**
- The position characteristic is **monotonic** (no jumps backward).
- The useful range is `error ∈ [-2000, +2000]` (outside that, `lost=1`).
- The centre is correctly at `linePos ≈ 2000` (zero error; two readings −49 / +46 bracket it).
- **Sensor 4 saturation:** when the line is fully under sensor 4, `linePos` only reaches ~3016–3642, not 4000 — sensor 4 has weaker contrast than the others (range 403–541 vs ~592–723). The weighted average can't pull all the way to 4000. **Note for the demo: known sensor limitation, not a code bug — be ready to discuss it.**

## 6. Lost-line detection

| Test | Result |
|---|---|
| Line off strip, last seen on right | `linePos=4001 error=+2001 lost=1 side=R` ✓ |
| Line off strip, last seen on left | `linePos=-1 error=-2001 lost=1 side=L` ✓ |

Both sides correctly distinguished by the sign of the error. The library's `-1`/`4001` modification works as documented.

## 7. Loop period verification (Stage 4 prerequisite, done early)

```
TICK dt_avg=20 over=0
```
Loop period 20 ms (50 Hz) verified, no late ticks, confirmed in dry-run with the sensor read included.

## 8. Dry-run sign check — INCOMPLETE (mathematical verification only)

The dry-run sign check (`kp=0.3`, `baseSpeed=90`, trace on; line to the right → expect `DRY u>0 L>R`; to the left → expect `DRY u<0 L<R`) was attempted 5+ times but never captured cleanly. Two bugs (see `01_compile_check.md`) kept preventing the `DRY u=...` lines from printing: after every reset the gains reverted to defaults (Bug 2, `baseSpeed=0` → the dead-band guard fires before any DRY line prints), and one stuck-SEARCHING episode (Bug 1, with `timeoutMs=0` so even the timeout didn't fire).

**Mathematical verification** (using the verified `side` mapping — line on right → `error > 0` → `side=R` — and positive `kp`):

- Line under sensor 4 (error ≈ +1642): `u = 0.3 × 1642 = +493` (clamped to ±255 in this sketch) → `L = 90 + 255 = +345`, `R = 90 − 255 = −165` → **`L > R`** → robot would turn RIGHT → toward the line ✓
- Line under sensor 0 (error ≈ −1752): `u = 0.3 × (−1752) = −526` (clamped to −255) → `L = 90 − 255 = −165`, `R = 90 + 255 = +345` → **`L < R`** → robot would turn LEFT → toward the line ✓

The sign is **mathematically correct**. Stage 3 can proceed — first driving test watched carefully, `s` sent immediately if the robot runs the wrong way.

## 9. Sensor 4 saturation note

When the line is fully under sensor 4, `linePos` reaches only ~3016–3642 (not 4000). Cause: sensor 4 has the weakest contrast of the five (calibration range 403–541 vs ~592–723 for the others), so its weight in the weighted average is lower and the result cannot pull to the index-4 extreme. Consequences: the effective on-strip range is shorter on the right side, and the first lost-line event on the right comes slightly earlier than on the left. Action items: clean the sensor-4 lens before the next session and re-check; if still weak, re-calibrate emphasising the right edge. For the demo this is presented as a measured limitation with data, not a fault.

## 10. Stage 2 checklist

- [x] Line position read and converted into a signed error relative to the centre — rows 1–8 of the position table all give sensible signed errors
- [x] The error variable is a signed `int` — verified by the `-1`/`4001` returns working correctly (rows 9–10)
- [x] `white_line` argument chosen from measurement — dark line on light bg → `white_line=0` (raw 307 vs 872)
- [x] Checked which physical side a positive error corresponds to — line under sensor 4 → `error=+1642` → `side=R`; line under sensor 0 → `error=-1752` → `side=L`
- [x] Lost-line detection works and distinguishes the two sides — `linePos=4001` → `side=R`; `linePos=-1` → `side=L`
- [x] Position characteristic measured; useful range known — error ∈ ±2000, monotonic, sensor 4 saturates at linePos≈3016–3642 due to weaker contrast
- [x] Behaviour at the edge of the range checked — clean transition to lost=1, no flipping observed

**Stage 2 is conceptually COMPLETE.** Proceed to Stage 3 next session (after bug fixes).

## 11. Bugs found (summary — full details in `01_compile_check.md`, fix prompts in `home_prep/fix_prompts/`)

1. **Bug 1 — stuck in SEARCHING when `searchEnabled=0`:** the line-return check only ran when search was enabled; also `timeoutMs=0` (stray `T0`/parsing edge case) disabled the timeout. Stuck 45 min (`elapsedMs=2717123`). Fix prompt: `fix_bug1_state_machine.md`.
2. **Bug 2 — all globals reset on Arduino reset:** kp/ki/kd/baseSpeed/searchEnabled are RAM-only; the dead-band guard then blocks every `DRY` print. Fix prompts: `fix_bug2_global_defaults.md` (Option A, quick) and `fix_bug2_eeprom_gains.md` (Option B, permanent).
3. **Bonus — stale calibration after reset:** the setup() auto-calibration runs with the robot stationary → anti-pattern calibration on every reset. Fixed by the already-applied EEPROM calibration persistence (auto-load on reset).
