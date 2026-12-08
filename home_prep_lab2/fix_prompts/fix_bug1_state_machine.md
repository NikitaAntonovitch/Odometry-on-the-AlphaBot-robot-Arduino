# Fix Prompt — Bug 1: State Machine Stuck in SEARCHING when `searchEnabled=0`

> Paste this whole file to the AI agent that has `lab2_stage6_track.ino`.
> Self-contained: all bug context, the required fix, the test procedure, and the
> expected output are below. Only `lab2_stage6_track.ino` is modified.

## ROLE

You are fixing a runtime bug in my Arduino sketch `lab2_stage6_track.ino`
(PID line-following robot, Waveshare AlphaBot + UNO). This is a behavioural bug
found during on-robot testing — the sketch compiles clean; the LOGIC is wrong.
Do not rewrite the sketch: read it, change ONLY the `stateMachineStep()`
SEARCHING branch (+ the timeout guard), recompile, and report.

## THE BUG

**Observed on the real robot (test log):**
```
STATE state=SEARCHING side=L searchEnabled=0 foundCount=0 elapsedMs=2717123 timeoutMs=0
```
The state machine entered SEARCHING when the line was lost (correct), but with
`searchEnabled=0` (the default) it stayed in SEARCHING **even after the line
came back** — stuck for 45 minutes (elapsedMs = 2717 s). Also `timeoutMs=0`
(a stray `T0` command / parsing edge case had zeroed it), so the timeout stop
could not fire either.

**Root cause (two defects):**
1. The SEARCHING branch only runs the line-return check (`!lineLost(e)` → count
   up → return to FOLLOWING) when `searchEnabled == true`. When search is
   disabled, the code just `motorsStop()`s and never re-examines the sensor —
   the state can never leave SEARCHING.
2. `searchTimeoutMs == 0` is treated as "timeout already expired" → instant
   stop, and it also makes the `millis() - searchStartTime > 0` condition true
   immediately. A zero timeout must fall back to the default.

## REQUIRED FIX

### Fix 1 — restructure the SEARCHING branch of `stateMachineStep()`

Target behaviour (pseudocode — implement in the existing style, keep the
existing variable names and trace prints):

```
SEARCHING state:
  if (!lineLost(e)):
    // line-return check happens REGARDLESS of searchEnabled
    increment searchFoundCount
    if (searchFoundCount >= foundReadingsNeeded):
      state = FOLLOWING
      pidReset()
      crossingUntilMs = 0        // keep the existing stale-hold cleanup
      lastGoodU = 0
      LED off
      print "->FOLLOW" (if trace)
  else:
    reset searchFoundCount = 0
    if (searchEnabled):
      if (millis() - searchStartTime > searchTimeoutMs):
        motorsStop()             // timeout stop, print once (existing flag)
        print "SEARCH TIMEOUT - stopped" (only once)
      else:
        applySearchMovement(lastSeenSide)
    else:
      motorsStop()               // search disabled — wait, but the line-return
                                 // check above still runs every tick
```

Key invariant: the `!lineLost(e)` check and the return to FOLLOWING must be at
the TOP of the SEARCHING branch, before any `searchEnabled` test. The
`searchEnabled` flag must gate ONLY the search motion, never the state exit.

### Fix 2 — guard against `searchTimeoutMs == 0`

Make the timeout check treat 0 as "no user override" and use the default:
```cpp
static const unsigned long SEARCH_TIMEOUT_DEFAULT_MS = 3000;
unsigned long effectiveTimeout = (searchTimeoutMs == 0) ? SEARCH_TIMEOUT_DEFAULT_MS : searchTimeoutMs;
if (millis() - searchStartTime > effectiveTimeout) { ... }
```
Additionally, in the `T` command handler (`case 'T':`), reject zero with a
warning instead of silently storing it:
```cpp
if (searchTimeoutMs == 0) { searchTimeoutMs = SEARCH_TIMEOUT_DEFAULT_MS; /* print note */ }
```

## CONSTRAINTS

- Do NOT change the FOLLOWING branch, the PID, the crossing logic, the trace
  buffer, the motor layer, or any Serial command except the `T` zero-guard.
- Keep `pidReset()` on BOTH transitions (entering SEARCHING is already correct;
  the return-to-FOLLOWING path above keeps it).
- Keep the once-only message flags (`searchTimedOut`, `searchDisabledMsgDone`)
  semantics — the "SEARCH TIMEOUT - stopped" and "SEARCH DISABLED - stopped"
  messages print once per episode, not every tick. (The disabled message may
  need to move so it still makes sense with the restructured branch.)
- No `delay()` anywhere. No new global state beyond what exists.

## PROCEDURE FOR YOU (the agent)

1. Read `lab2_stage6_track.ino` in full — locate `stateMachineStep()` and the
   `case 'T':` handler. Understand the existing flags before editing.
2. Make the two fixes above.
3. Produce: (a) a unified diff of the changes, (b) the full modified
   `stateMachineStep()` function, (c) recompile with arduino-cli
   (`arduino-cli compile --fqbn arduino:avr:uno <sketch dir>`) and report the
   new flash/RAM numbers — RAM must stay under 80%.
4. Save the modified sketch to its existing location.

## BENCH TEST PROCEDURE (after upload — 5 steps)

Careful with case: capital `S` = toggle search enable, lowercase `s` = STOP.

1. Upload the modified sketch, open Serial Monitor at 9600.
2. Calibrate with `W` (rotate the robot by hand through the line for the full 10 s).
3. Set gains: `k0.3`, `i0`, `d0`, `b90`, then `S` (search ON), then `s` is NOT
   needed — to test Bug 1 you want search OFF: send `S` again so
   `searchEnabled=0`. Confirm with `Q`: `searchEnabled=0`.
4. Force search with `F` (or briefly lift the robot off the line): state must go
   to SEARCHING (`->SEARCH side=...`, LED on, `Q` confirms `state=SEARCHING`).
   Because search is disabled, expect `SEARCH DISABLED - stopped` once and NO
   motion — that is correct.
5. Bring the line back under the strip (place the robot over the line): state
   must return to FOLLOWING within `foundReadingsNeeded=3` ticks (~60 ms) —
   `->FOLLOW` prints, `Q` confirms `state=FOLLOWING`. THIS is the regression
   test: before the fix the state never returned; after the fix it must.
6. Bonus check (timeout guard): send `T0` — the handler must refuse/replace it
   (print the restored default), then `Q` must show `timeoutMs=3000`.

## EXPECTED OUTPUT

1. The diff + full modified function in chat.
2. Compile numbers (flash/RAM).
3. Confirmation of which branch structure changed and the invariant kept
   ("line-return check is unconditional; `searchEnabled` gates only motion").
