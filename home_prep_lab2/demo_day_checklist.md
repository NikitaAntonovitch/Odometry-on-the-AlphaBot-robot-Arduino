# LAB2 Demo-Day Checklist — hardware bring-up, in order
# Print this. Tick boxes top to bottom; STOP at any failure and fix before continuing.
# Companion artifacts: home_prep/track_diagram.pdf, home_prep/observation_notebook.pdf,
# lab2_stage6_trsensors/STATE.md (sim-verified T1–T6, hardware residue listed there).

## 0 — BEFORE LEAVING HOME (5 min, no robot needed)
- [ ] HEX exists & is current: arduino-cli compile --fqbn arduino:avr:uno --clean
      (expect 21638 B / 1525 B RAM, 0 sketch warnings). Note the build time.
- [ ] Cable: known-good DATA micro-USB (charge-only cables waste 15 min at the bench).
- [ ] Laptop charged; Arduino IDE or arduino-cli ready; Serial Monitor set to 9600.
- [ ] Paper copies: this checklist + observation_notebook.pdf (fill tables live).

## 1 — FIRST POWER-UP: prove the flash landed (2 min)
- [ ] USB only, wheels UP, battery switch OFF. Open Serial Monitor @ 9600, press RESET.
- [ ] Boot banner "[BOOT] LAB2 firmware ready" + baud=9600 line appears.  ← proves the
      NEW binary is running (a boot-banner change is the cheap "did it land" probe).
- [ ] NO "CALIBRATING..." boot path — must print "EEPROM: calibration loaded" or, on a
      virgin board, you will calibrate in step 3 anyway. PIDRESET spam right after boot
      = stale-firmware signature: re-upload (see Troubleshooting card below).
- [ ] Note the COM port number — it CHANGES between sessions. Never assume.

## 2 — MOTOR DIRECTION (wheels still UP, 3 min)
- [ ] Send `M` (motor self-test). Wheels must roll: LEFT fwd → RIGHT fwd → BOTH fwd →
      BOTH back. PWM 100 (60 is below the dead band and looks like a dead test).
- [ ] A wheel running backward → `j` (left) / `J` (right), re-run `M`.
- [ ] All four steps correct → `E` to save signs to EEPROM. Power-cycle, re-boot:
      boot must still show sign_l=1 (or your flipped value) → persistence proven.
- [ ] "Equal commands but robot rotates in place" later = one motor inverted = redo
      this step, never patch the code to mask it (per-unit constants, not global).

## 3 — CALIBRATION ON THE TRACK (the 10 s that decides the day, 5 min)
- [ ] Battery ON now. Place robot ON the line. Send `W` (10 s window, refuses while driving).
- [ ] During the window: LATERAL SCRUB — translate the robot sideways so the line passes
      under EVERY sensor. Do NOT spin in place (only centre sensors ever see the line →
      collapsed spans, the 27.11 fault). Do NOT lift the robot off the floor.
- [ ] Gate: printed spans ALL ≥ ~400 (MIN 286,276,270,223,183 / MAX 878,868,767,720,586
      were the bench values). Any channel MIN≈MAX → redo the sweep.
- [ ] IMMEDIATELY send `E` (W is not done until E is sent — RAM-only cal dies on reset).
- [ ] Anti-pattern to avoid: stationary boot auto-calibration → SPAN INVALID → instant
      search spin that looks like a software bug.

## 4 — STATIC SENSOR SANITY (robot ON line, wheels UP, 2 min)
- [ ] `p` → expect error ≈ 0, lost=0, side=?, white_line=0.
- [ ] Slide robot ~3 cm LEFT → `p` → e POSITIVE, side=L.
- [ ] Slide ~3 cm RIGHT → `p` → e NEGATIVE, side=R.
- [ ] This fixes the sign convention FOR THIS UNIT in 30 seconds — if it disagrees,
      STOP: every steering expectation downstream is derived from it.

## 5 — STATIC STEERING CHECK (wheels UP, trace on, 2 min)
- [ ] `t` (trace=1). Robot on line. With e forced (line under sensor0): DRY prints
      must show L < R (turn right toward line). Mirror for sensor4: L > R.
- [ ] This is the T1 sim result re-proven on hardware (sketch:461 u=-uIn).
- [ ] `t` again (trace off — trace printing overruns the 20 ms tick at 9600 baud).

## 6 — FORCED SEARCH + DIRECTION (wheels UP, 3 min)
- [ ] `F` (force one lost tick) with the line ABSENT (lift robot) → LED ON, wheels:
      spin toward the side the line was LAST seen on. Sim-proven (T3): e<0 → L back /
      R fwd; e>0 → L fwd / R back.
- [ ] If it turns AWAY: STOP — do not tune; check step 4's slide data first, then
      battery voltage (search PWM = 120 request → 165 at the pins; a sagging battery
      can stall one wheel → wrong-looking direction).
- [ ] Line back under sensors → LED OFF after 3 good ticks (foundReadingsNeeded=3).

## 7 — TIMEOUT STOP (wheels UP, 1 min)
- [ ] `F` again, hold the robot off the line > 3 s → "SEARCH TIMEOUT - stopped",
      wheels 0, message printed ONCE, stays stopped. Resume paths (sketch has NO `y`
      — that was a spiral-era command): put the line back under the sensors → it
      re-finds automatically (3 good ticks, sim T5 proved this); or `g` for a full
      fresh start. `s` = full stop.

## 8 — FIRST FLOOR DRIVE (battery ON, wheels DOWN, 3 min)
- [ ] Robot ON the line, pointing along it. `b120` (baseSpeed 120 = the sim value).
- [ ] `k0.25 i0 d0.05` (defaults should already match — confirm with `C`).
- [ ] `R` (prints record=1 — MUST precede `g`, and it clears the buffer) → `g` → 3 s countdown.
- [ ] Straight section: expect steady tracking, small weaving. `s` to stop.
- [ ] `D` dump → save the rows (t,e,u,L,R,state) into the notebook. t≥0 rows = FOLLOWING,
      t=-1 = lost, t=-2 = crossing. Dump within ~3 s of the symptom (160-row ring = 3.2 s).

## 9 — FULL TRACK RUN (5 min)
- [ ] Track order per track_diagram.pdf: straight → gentle curve → recovery+slalom →
      crossing stripe. Run `R` → `g` → let it run the whole track → `s` → `D`.
- [ ] Sim expectations: no SEARCH entry, max |e| ≈ 740 (slalom), stripe held ~200 ms,
      completes past the stripe. On hardware: LOOSER gate = completes the track with
      at most brief self-recoveries (1–2 spin bursts that re-find are acceptable;
      document how many).
- [ ] If it loses the line at the slalom: note WHERE (sim says the outer peak, e≈-1400
      is the danger point) and dump the trace — that's tuning data, not a failure.

## 10 — CROSSING BEHAVIOUR (1 min)
- [ ] Watch the stripe pass: no spin burst, no weave — the 200 ms hold should carry it
      across. A spin at the stripe = crossing thresholds wrong on real optics →
      `x` toggles handling off for one comparison run, then back on; report both.

## 11 — LIVE TUNING (only if needed, 10 min budget)
- [ ] Slow zigzag → `d0.08` (raise kd). Fast oscillation → `k0.15` (drop kp).
- [ ] Cuts curves → `k0.3`. Changes apply live; re-run step 9 after each change and
      note the values that worked — `E` saves gains + base to EEPROM at the end.

## 12 — WRAP-UP (2 min)
- [ ] Final `E` (save calib + polarity + signs + gains + base). Power-cycle once and
      confirm the boot shows "EEPROM: calibration loaded" → the demo can survive a
      battery pull.
- [ ] `s`, wheels stop, LED off. Battery OFF. Note battery voltage if a logger is handy.
- [ ] Fill the remaining observation_notebook tables from the dumps; tick the
      hardware column of the STATE.md bring-up items you completed.

---
## TROUBLESHOOTING CARD (when a step fails)

- Upload fails / "not in sync" / resp=0x00 → close Serial Monitor (holds the port);
  unplug ALL header wires from D0–D3; retry; if it still fails: Tools → Processor →
  ATmega328P (Old Bootloader). "Access is denied" = the IDE holds COM even with the
  monitor closed → close the whole IDE or let the IDE do the upload itself.
- Garbage text in monitor → check the baud dropdown VISUALLY (9600; the click doesn't
  always apply), then RESET. Structured fragments of real menu text = wrong baud, not
  noise. Board swap = new COM port at 9600 default.
- Robot resets every ~2 s → unmount UNO from the baseboard (bare) and re-test; then
  reseat; then wires one at a time. Upload in the bare configuration.
- Robot ignores the line, position stuck at 2000 → collapsed calibration (MIN≈MAX):
  redo step 3 with a real lateral scrub. If RAW values are frozen ±10: CHECK THE
  PROTECTIVE FILM on the sensor strip (peel it) before anything else.
- Instant spin after start → stale SEARCHING (benign): `g` again; it resets state.
- Spins in place while driving → stationary `p` check: only ONE sensor > 300 is the
  gap-flicker illusion (debounce=2 handles it; verify `C` shows your flashed build).
- "Nothing changed after reflash" → prove transport: verbatim "Done uploading", or
  compare the boot banner. The IDE holding the port silently shows the OLD binary.
- p side=R vs Q side=L → not a bug: p = current last-seen, Q = side latched at loss.
