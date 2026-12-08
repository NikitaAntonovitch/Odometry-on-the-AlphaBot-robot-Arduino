# 01 — Compile Check Report

Per-sketch compile results (arduino-cli 1.5.1, arduino:avr:uno, TRSensors in the
user sketchbook). All six sketches compiled with ZERO errors and ZERO warnings.

| Sketch | Flash | RAM | Verdict |
|---|---|---|---|
| `lab2_stage1_calibrate.ino` | 4344 B (13%) | 409 B (19%) | PASS |
| `lab2_stage2_position.ino` | 5966 B (18%) | 736 B (35%) | PASS |
| `lab2_stage3_proportional.ino` | 9330 B (28%) | 805 B (39%) | PASS |
| `lab2_stage4_pid.ino` | 11260 B (34%) | 1313 B (64%) | PASS (after RAM rework: F() literals + 7 B packed rows; the first attempt with 150×12 B rows and RAM strings was 2849 B RAM = 139% = build error) |
| `lab2_stage5_search.ino` | 13198 B (40%) | 1496 B (73%) | PASS |
| `lab2_stage6_track.ino` | 15232 B (47%) | 1517 B (74%) | PASS (after merge fix: `lastTick` declared before first use in `warmupCalibrate()`) |

Paper-check items verified across all files:
- All `#include` directives resolve (`TRSensors.h` present in the sketchbook).
- Error variable is signed `int` everywhere it carries `readLine()` output (the −1/4001 lost-line values keep their sign).
- Numeric parsing handles negatives (`k-0.3` works; `b` below PWM_MIN=85 caught by the dead-band guard).
- Trace buffer `BUF_SIZE * sizeof(TraceRow)` = 160 × 7 B = 1120 B < 1800 B (7 B/row measured empirically by a 161-vs-159-row compile diff: 1524 vs 1510 B).
- Dead-man's switch uses `millis()` (2 s window), no `delay()`.
- No `delay()` in `loop()`, `tickController()`, or `stateMachineStep()` (only the stationary warmup calibration blocks, as allowed).
- `d` vs `d<val>` disambiguation correct (digit/`-` after `d` → kd).

No `*_FIXED.ino` copies were needed — the two issues found were fixed in place
at the time they were discovered (stage 4 RAM rework, stage 6 declaration order).

---

## BUGS FOUND DURING STAGE 2 TESTING (not compile errors — runtime behaviour)

*Updated after the full Stage 2 session — this version supersedes the earlier
short entries and adds the `timeoutMs=0` edge case, the two-fix-option split
for Bug 2, and the stale-calibration bonus observation.*

### Bug 1 — State machine stuck in SEARCHING when `searchEnabled=0`

**Symptom:**
```
STATE state=SEARCHING side=L searchEnabled=0 foundCount=0 elapsedMs=2717123 timeoutMs=0
```
The state machine entered SEARCHING when the line was lost (correct), but when `searchEnabled=0` (the default), the state stayed in SEARCHING **even after the line came back**. The robot was stuck for 45 minutes (`elapsedMs=2717123` = 2717 seconds).

Also observed: `timeoutMs=0` (accidentally reset to 0 by a stray `T0` command or parsing edge case), so the timeout stop didn't fire either.

**Root cause:** In the Stage 5 spec, the state machine only checks for line return when `searchEnabled=true`. When search is disabled, the state stays in SEARCHING forever (or until timeout, which itself was 0). The spec is wrong — the line-return check should happen regardless of `searchEnabled`.

**Workaround used during testing:** Send `S` (enable search), then place the line under the strip and wait for `->FOLLOW`.

**Required fix:** Modify `stateMachineStep()` in `lab2_stage6_track.ino`:
```
SEARCHING state:
  if (!lineLost(e)):
    increment searchFoundCount
    if (searchFoundCount >= foundReadingsNeeded):
      state = FOLLOWING
      pidReset()
      LED off
      print "->FOLLOW"
  else:
    reset searchFoundCount = 0
    if (searchEnabled):
      if (millis() - searchStartTime > searchTimeoutMs):
        motorsStop()    // timeout stop
        print "SEARCH TIMEOUT — stopped" (only once)
      else:
        applySearchMovement(lastSeenSide)
    else:
      motorsStop()      // search disabled — just stop and wait, but still check for line return next tick
```

The check for `!lineLost(e)` and return to FOLLOWING must happen **at the top of SEARCHING**, regardless of `searchEnabled`. Search motion only fires when `searchEnabled=true` AND within the timeout window.

Also, the `timeoutMs=0` case should be guarded — if `searchTimeoutMs == 0`, treat it as "use the default 3000" rather than "instant timeout".

**Fix prompt:** `home_prep/fix_prompts/fix_bug1_state_machine.md`

### Bug 2 — All globals reset to defaults on Arduino reset

**Symptom:**
```
GUARD baseSpeed < pwmMin, motors held
GUARD baseSpeed < pwmMin, motors held
... (repeats every tick)
```
After a reset (manual button, USB replug, or auto-reset from a serial command), all live-tunable globals revert to defaults: `kp=0, ki=0, kd=0, baseSpeed=0, searchEnabled=0, white_line=0`. The robot would not drive (`baseSpeed=0 < pwmMin=85`, the guard fires every tick).

**Root cause:** Globals don't survive reset by default — they live in RAM. With `baseSpeed=0`, the guard in `applyCorrection()` fires before any `DRY u=...` line can print, so the trace is unreadable.

This bug was hit at least 3 separate times during the session, each time requiring manual re-entry of `k0.3`, `i0`, `d0`, `b90`, `S` via Serial.

**Required fix — two options:**

**Option A (easy, quick, recommended for next session):** Change the global defaults in the sketch so every reset starts with the correct gains:
```cpp
static float kp = 0.3f;            // was 0.0f
static float ki = 0.0f;            // unchanged
static float kd = 0.0f;            // unchanged
static int   baseSpeed = 90;       // was 0
static bool  searchEnabled = true; // was false
```
Save, recompile, re-upload. From now on, every reset starts with the correct gains.

**Option B (better, permanent, can be done later):** EEPROM persistence for all live-tunable settings (`kp`, `ki`, `kd`, `baseSpeed`, `iLimit`, `smoothError`, `searchEnabled`, `searchSpinSpeed`, `searchTimeoutMs`, `foundReadingsNeeded`, `crossingHandling`), extending the calibration-only EEPROM block.

For next session: **do Option A first** (2 minutes), then add Option B later if time permits.

**Fix prompts:** `home_prep/fix_prompts/fix_bug2_global_defaults.md` (Option A) and `home_prep/fix_prompts/fix_bug2_eeprom_gains.md` (Option B).

### Bonus — Stale calibration after reset (related to Bug 2 + missing EEPROM auto-load)

When the Arduino resets, the auto-calibration in `setup()` runs with the robot stationary (the user has not yet sent `W`). This produces the anti-pattern calibration (Attempt 3 above) where only one sensor has a meaningful range, and `linePos` is then stuck at 2000 regardless of where the line is.

This is partly caused by Bug 2 (the sketch auto-calibrates on every startup), and partly by the absence of EEPROM persistence for the calibration itself.

**Fix:** EEPROM calibration persistence (auto-load on reset, `E`/`L`/`X` commands) — now applied to the sketch. After that, calibration auto-loads from EEPROM on reset, and the anti-pattern never happens (unless EEPROM is empty or explicitly cleared with `X`).
