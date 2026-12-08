# Next Session Plan — First 30 Minutes + Time Budget

Companion files: `stage3_start.md` (Stage 3 procedure), `fix_prompts/` (three
code-fix prompts), `stage2_test_results.md` (empirical reference), `01_compile_check.md` (bugs).

## 1. At home before next class (estimated 30 minutes)

1. Send `home_prep/fix_prompts/fix_bug1_state_machine.md` to the agent — Bug 1 fix (state machine).
2. Send `home_prep/fix_prompts/fix_bug2_global_defaults.md` — Bug 2 Option A (compile-time defaults kp=0.3, baseSpeed=90, searchEnabled=true).
3. Optional, if time: `home_prep/fix_prompts/fix_bug2_eeprom_gains.md` — Bug 2 Option B (EEPROM gains; the polished version).
4. Recompile (arduino-cli or IDE) — verify zero errors/warnings; note RAM stays under 80%.
5. Read the Stage 3 procedure: `home_prep/stage3_start.md`.
6. Skim the Stage 4 tuning order (P → D → P → I) and the symptom table so the school decisions are pre-loaded.

## 2. First 30 minutes at school

| Step | Action | Time |
|---|---|---|
| 1 | Upload the fixed sketch | 5 min |
| 2 | `W` warmup calibration — rotate robot by hand the full 10 s (every sensor sees line + background, ranges > 400) | 5 min |
| 3 | `E` — save calibration to EEPROM (works now) | 10 sec |
| 4 | Verify gains with `C` — should already be correct from the new compile-time defaults (0 min, vs 10 min wasted last session) | 0 min |
| 5 | Verify side mapping with `p` (line under sensor 4 → `side=R`; line under sensor 0 → `side=L`) | 2 min |
| 6 | Dry-run sign check (works now that the bugs are fixed): place line under sensor 4, send `t`, wait 3 s, send `t` — expect `DRY u>0 L>R`; then under sensor 0 — expect `DRY u<0 L<R` | 2 min |
| 7 | Place robot on straight section, send `g y` — first driving test (hand on `s`) | 10 min |
| 8 | If sign correct: try 3 kp values (0.2 / 0.3 / 0.5, `s` between runs) and pick the Stage 3 reference kp | 10 min |

## 3. Time budget for the rest of the session (~2.5 hours)

| Block | Time |
|---|---|
| Stage 3 baseline (already counted above) | 30 min |
| Stage 4 full PID tuning (P→D→P→I order, 3 error traces) | 45 min |
| Stage 5 search procedure (situations A–D) | 15 min |
| Stage 6 full track (both directions, crossing, settings-change demo) | 30 min |
| Demo prep + buffer | 30 min |

## 4. Gotchas carried over from the Stage 2 session

- Lowercase `s` = STOP, capital `S` = search enable toggle — easy to confuse mid-test.
- `d0` sets kd to 0; bare `d` toggles dry-run. For the P-only baseline use `d0`.
- Never send `T0` — a zero search timeout disables the stop (edge case behind the 45-min stuck SEARCHING; the Bug 1 fix guards it, but don't rely on the guard).
- The line is painted on the floor: for dry-run checks, MOVE THE ROBOT, not the line.
- After every `W`, confirm the MIN/MAX ranges are all > 400 before trusting any position reading (the stationary-calibration anti-pattern produces 14–40 ranges and a linePos pinned at 2000).
- Clean sensor 4's lens before the session — its weak contrast (range 403–541) caps the right-side position at ~3016–3642.
