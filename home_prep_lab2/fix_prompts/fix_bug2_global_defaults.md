# Fix Prompt — Bug 2 (Option A): Compile-Time Defaults for the Live-Tunable Globals

> Paste this whole file to the AI agent that has `lab2_stage6_track.ino`.
> Self-contained. This is the QUICK fix for the "globals lost on reset" bug.
> (The permanent EEPROM version is `fix_bug2_eeprom_gains.md` — separate prompt,
> optional, do not do it here.)

## ROLE

You are making a minimal, surgical change to my Arduino sketch
`lab2_stage6_track.ino` (PID line-following robot, Waveshare AlphaBot + UNO).
Change ONLY the initialiser values of five global variables. Nothing else.

## THE BUG

**Observed on the real robot (test log):**
```
GUARD baseSpeed < pwmMin, motors held
GUARD baseSpeed < pwmMin, motors held
... (repeats every tick)
```
After every Arduino reset (manual button, USB replug, or the auto-reset that
follows a serial upload), all live-tunable globals revert to their compile-time
defaults: `kp=0, ki=0, kd=0, baseSpeed=0, searchEnabled=0, white_line=0`.
With `baseSpeed=0 < PWM_MIN=85`, the dead-band guard in `applyCorrection()`
fires every tick and no `DRY u=...` trace line ever prints, so the dry-run sign
check is impossible until the gains are re-entered by hand
(`k0.3`, `i0`, `d0`, `b90`, `S`). This cost ~10 minutes per reset during the
last school session and was hit at least 3 times.

**Root cause:** the globals' initialisers are all "safe zeros". Safe for a
first-ever boot, but wrong for every session after the working values are known.

## REQUIRED FIX

In `lab2_stage6_track.ino`, find the Stage 4/5 tunable declarations and change
EXACTLY these five initialisers:

```cpp
static float kp = 0.3f;            // was 0.0f
static float ki = 0.0f;            // unchanged
static float kd = 0.0f;            // unchanged
static int   baseSpeed = 90;       // was 0
static bool  searchEnabled = true; // was false
```

Rationale for the values: kp=0.3 and baseSpeed=90 are the verified Stage 3
starting point (sim-swept; sign check done at school with exactly these
values); searchEnabled=true because the search procedure is safety-gated anyway
(it only moves when `driving && !dryRun`, and Bug 1's fix makes the state
machine return to FOLLOWING regardless) — leaving it off caused a 45-minute
stuck-SEARCHING confusion at school.

Everything else stays: `ki=0`, `kd=0` (Stage 3 is P-only), `iLimit=1000`,
`smoothError=false`, `searchSpinSpeed=120`, `searchTimeoutMs=3000`,
`foundReadingsNeeded=3`, `crossingHandling=true`, `white_line=false`,
`dryRun=true`, `driving=false` (the dead-man's switch and dry-run defaults are
SAFETY settings — never change them).

## CONSTRAINTS

- Change ONLY the five initialiser values (and update the end-of-line comments).
- Do NOT touch `driving`, `dryRun`, `white_line`, or any logic. The dead-man's
  switch (`g` + `y` within 2 s) must stay exactly as it is — the robot must
  still never move until explicitly told to.
- Do NOT add EEPROM code here (that is the separate Option B prompt).

## PROCEDURE FOR YOU (the agent)

1. Read `lab2_stage6_track.ino`, locate the tunable declarations (they sit in
   the "Stage 4: tunables" block near the top and the "Stage 5" search block).
2. Make the five changes exactly as specified.
3. Recompile with arduino-cli (`arduino-cli compile --fqbn arduino:avr:uno
   <sketch dir>`) and report the new flash/RAM numbers (expect flash +~0–20 B,
   RAM unchanged — only constant initialisers changed).
4. Save the modified sketch to its existing location and show the unified diff
   in chat.

## BENCH TEST PROCEDURE (after upload — 4 steps)

1. Upload the modified sketch, open Serial Monitor at 9600.
2. Confirm the startup output (or send `C`) shows:
   `kp=0.300 ... baseSpeed=90 ... search: enabled=1`. Note: the startup line
   says "all gains 0, base 0" — that print is now stale; if it is a trivial
   one-line F()-string fix, update it to match the new defaults, otherwise
   ignore it and rely on `C`.
3. Press the reset button on the Arduino (or unplug/replug USB).
4. After the banner, send `C` again — confirm the SAME config
   (`kp=0.300 baseSpeed=90 searchEnabled=1`). The gains survived reset because
   they are now compile-time defaults. The dry-run sign check (`t`, `p`, `F`)
   should now work immediately without re-entering any gain.
