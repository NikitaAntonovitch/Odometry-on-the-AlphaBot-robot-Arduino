# LAB2 Real-Robot Test Steps (AlphaBot, TRSensors, test track)

Work top to bottom. Every step has a PASS gate observable in under 30 s.
All serial text below is quoted from `lab2_stage6_trsensors.ino` (audited against the parser).
Serial monitor: **9600 baud**, line ending **Newline**.

---

## 1. Pre-flight at home (before the lab)

- Flash this file: `C:\4work\study\ISS\LAB\LAB2_bring_to_TRSensors\lab2_stage6_trsensors\lab2_stage6_trsensors.ino`
- arduino-cli:
      arduino-cli compile --fqbn arduino:avr:uno --warnings more --clean --library TRSensors lab2_stage6_trsensors
      arduino-cli upload -p COMx --fqbn arduino:avr:uno lab2_stage6_trsensors
- Known-good build: **21638 B (67%) flash / 1525 B (74%) RAM**, 0 sketch warnings
  (7 warnings from TRSensors.cpp are pre-existing).
- IDE alternative: Sketch → Upload. If `resp=0x00`: Tools → Processor →
  **ATmega328P (Old Bootloader)**, retry.
- Bring: fresh cells, a known-good **data** micro-USB cable, this printout.
- STALE-FIRMWARE TRAP: "upload finished" means the console said **Done uploading**.
  If the robot later behaves exactly like before, assume the old binary is still
  running — re-upload with the Serial Monitor CLOSED, then verify via step 2.

PASS → compile printed 21638 B / 1525 B and upload said **Done uploading**.
FAIL → "Access is denied" on COMx → close the whole Arduino IDE (it holds the port
even with the monitor closed), or upload from the open IDE instead.

## 2. Power-up check

- Wheels UP, battery OFF, USB in. Open Serial Monitor at **9600**, press RESET.
- See: `[BOOT] LAB2 firmware ready`, then `baud=9600 - send h for the full command list`,
  then either `EEPROM: calibration loaded` + `SPAN 0..4: ... OK`,
  or `EEPROM: no saved calibration (run W, then E to save)` + `CALIBRATING...`.
- Ends with `state=FOLLOWING searchEnabled=1` and `dryRun=1 driving=0`.

PASS → boot banner + one of the two EEPROM lines printed, no repeated reboot.
FAIL → banner repeats every ~2 s = reboot loop (see troubleshooting card).
FAIL → `CALIBRATING...` on a board you thought was saved = EEPROM empty or magic
cleared — fine, calibration happens in step 4.

## 3. Motor direction self-test (wheels UP)

- Battery still OFF. Type **`M`**.
- See four labelled steps, ~1.5 s each:
  `MOTOR TEST 1/4: LEFT fwd`, `MOTOR TEST 2/4: RIGHT fwd`,
  `MOTOR TEST 3/4: BOTH fwd`, `MOTOR TEST 4/4: BOTH back`,
  then `MOTOR TEST DONE - wheels must have rolled fwd,fwd,fwd,back`.
- A wheel turning the wrong way: **`j`** (left) or **`J`** (right) → prints
  `sign_l=-1` / `sign_r=-1` and `re-test with M; keep after reset: send E`.
- Re-run **`M`** until all four steps are correct, then **`E`**
  → `CALIB SAVED TO EEPROM`.
- Power-cycle (unplug USB, battery OFF/ON), reopen monitor: boot must show the
  saved `sign_l=` / `sign_r=` values.

PASS → fwd, fwd, fwd, back on the correct wheels; persists after power-cycle.
FAIL → a wheel dead or both wrong → battery/jumper check; PWM 100 is used because
60 sits below the ~75 dead band (a "dead" M at low PWM was the 20.11 bench mystery).

## 4. Calibration (the 10 seconds that decide the day)

- Battery ON now. Robot ON the line. Type **`W`** — the 10 s window starts
  (`CALIBRATION DONE` + MIN/MAX print at the end).
- During the window: **LATERAL SCRUB** — slide the robot sideways so the line
  passes under EVERY sensor. Do NOT spin in place: spinning keeps the strip over
  one spot, only centre sensors see the line → collapsed spans (MIN 734 on ch1
  was the 27.11 evidence). Do NOT lift it off the floor.
- Verify the print: `MIN 0..4:` and `MAX 0..4:` for all 5 sensors, then
  `SPAN 0..4: <5 numbers>  OK`. Bench reference: MIN 286,276,270,223,183 /
  MAX 878,868,767,720,586 (spans 403–592).
- Gate: every span ≥ 400. Any channel lower → redo the sweep.
- **`E`** immediately → `CALIB SAVED TO EEPROM`. (W is not done until E is sent:
  W tunes RAM only; a reset loses it.)

PASS → `SPAN 0..4:` with all values ≥ 400 and the trailing `OK`, then
`CALIB SAVED TO EEPROM`.
FAIL → `SPAN 0..4: ... INVALID - collapsed channel` or `WARN chN: min >= max`
→ the channel never saw contrast: redo the scrub covering the full strip width.
FAIL → MIN≈MAX everywhere and RAW frozen ±10 → peel the protective film off the
strip first (see troubleshooting card), then recalibrate.

## 5. Static sensor polarity check (wheels UP, robot on the line)

- Type **`p`**. See one line like:
  `POS cal=... sum=... error=... lost=... side=...` then
  `polarity white_line=0 (0 = dark line: sensor LOW on line, library inverts 1000-v)`.
- Centre the robot: expect `error=` near 0, `lost=0`.
- Slide the robot ~3 cm **LEFT**: `error=` goes POSITIVE (bench 27.11: +1039,
  `side=R` — the line is now under the right-hand sensors).
- Slide ~3 cm **RIGHT**: `error=` goes NEGATIVE (bench: −1169, `side=L`).

PASS → left slide gives positive error, right slide gives negative, `lost=0` on line.
FAIL → `polarity white_line=1` on a dark-line track → wrong polarity: **`w`**
flips it (`white_line=1` → `0`), then **`E`** to save and re-check.
FAIL → `error=0` stuck with `cal=` showing one channel ~970 and others 0 → you are
in the single-sensor gap illusion; nudge the robot a millimetre and re-read.

## 6. Static steering check (wheels UP, trace on)

- Type **`t`** → `trace=1`. Type **`d`** if needed → `dryRun=1` (safe, wheels stay put).
- Robot on the line. Slide it so the line sits LEFT of the strip centre
  (`p` confirms positive error): watch the `DRY u=... L=... R=...` lines.
- Sketch line 461: `int u = -uIn;` — for positive error the applied u is negative,
  so **L < R** (turn right, toward the line).
- Slide so the line is RIGHT of centre (negative error): **L > R**.

PASS → line left of centre prints `L < R`; line right of centre prints `L > R`.
FAIL → the pair is inverted → the 27.11 away-steer signature; check battery voltage,
re-run step 5, and only then consider the sign (do not reflash at the bench).
- Type **`t`** again → `trace=0` (trace printing overruns the 20 ms tick at 9600 baud).

## 7. Forced search direction test (wheels UP — the Stage-5 demo)

- Lift the robot OFF the line. Type **`F`** → `FORCED SEARCH`.
- See: LED ON, and with `trace` on, `->SEARCH side=L` or `side=R`, then
  `DRYSPIN side=... L=... R=...` in dry-run.
- The spin direction must be toward the side the line was LAST seen on
  (bench: line left → `e=+1039` → spins left; sim T3/T3a confirmed the latch).
- Put the line back under the strip → after 3 good ticks: `->FOLLOW`, LED OFF.
- Type **`F`** while already searching → `already SEARCHING`.

PASS → LED on, spins toward the last-seen side, re-finds after 3 good ticks.
FAIL → spins away → redo step 5 (slide test) and compare against its result before
touching anything; a sagging battery can stall one wheel at the 165 pin PWM.

## 8. Timeout stop test (wheels UP)

- Hold the robot off the line after a **`F`** for more than 3 s.
- See: `SEARCH TIMEOUT - stopped`, wheels stop, LED stays ON, and the message
  prints ONCE (no spam).
- Real resume paths (the spiral-era **`y`** is NOT in this sketch):
  line back under the sensors → auto re-find after 3 good ticks → `->FOLLOW`;
  or **`g`** for a full fresh start (`STARTING IN 3 s - put robot on line, send s to cancel`).

PASS → message once, motors stop, no infinite spin, auto re-find works.
FAIL → spins forever → timeout setting lost; **`T3000`** → `searchTimeoutMs=3000`
(`T0` is refused: `T0 refused - restored default searchTimeoutMs=3000`).

## 9. First gentle floor drive

- Wheels DOWN, battery ON, robot ON the line pointing along it.
- **`b120`** → `baseSpeed=120`. **`C`** to confirm: `CONFIG kp=0.250 ... base=120 ...`.
- **`R`** → `record=1` (must come BEFORE `g`; it also clears the buffer).
- **`g`** → `STARTING IN 3 s - put robot on line, send s to cancel`, then
  `DRIVING kp=0.250 ki=0.0000 kd=0.050 base=120`.
- Let it drive a short straight (2–3 s), then **`s`** → `STOPPED`.
- **`D`** → dump: header `# t,e,u,L,R,state`, rows, then `# DUMP_DONE rows=N`.
  The ring holds 160 rows = 3.2 s — dump within ~3 s of the run.

PASS → robot tracks the straight, `DUMP_DONE rows=` ≈ 100–150, rows show
state 0 (FOLLOWING) with modest e.
FAIL → `DUMP_DONE rows=0` → `R` was not sent before `g` (or sent after).
FAIL → robot veers immediately → redo step 5/6 static checks before touching gains.

## 10. Full track drive

- Robot on the line at the START mark. **`R`** → **`g`**. Let it run the whole track.
- Track: straight → gentle curve → recovery+slalom → crossing stripe
  (see `home_prep/track_diagram.pdf`).
- Gate is LOOSER than sim: the goal is **completes the track**, not 0 search entries.
  1–2 brief self-recoveries (spin burst that re-finds) are acceptable — count them.
- The slalom is the danger point (sim: outer peak, e≈−1400). If it loses the line
  there: `s`, `D`, note WHERE — that is tuning data for step 12, not a failure.

PASS → robot reaches the END mark, at most brief self-recoveries.
FAIL → stuck spinning at one spot > 3 s → step 8 behaviour; pick the robot up,
`g` restart, and go to step 12 tuning.

## 11. Crossing behaviour check

- Drive through the transverse stripe deliberately (2–3 passes).
- Expected: no spin burst, brief hold of the last correction (~200 ms), continues.
- Optional compare: **`x`** → `crossingHandling=0`, run the stripe again (the robot
  may weave or briefly search), **`x`** again → `crossingHandling=1`.

PASS → stripe crossed without a search entry in ≥ 2 of 3 passes.
FAIL → spin at the stripe → the crossing optics differ from sim; keep
`crossingHandling=1`, note it, and tune in step 12 (do not disable for the demo).

## 12. Live tuning (only if needed)

- Oscillates left-right → lower kp: **`k0.15`** → `kp=0.150`; or raise kd: **`d0.08`**.
- Cuts curves → raise kp (**`k0.3`**) or lower base (**`b100`**).
- Loses the line on the slalom → lower base (**`b90`** or **`b100`**) and retry.
- **`C`** prints the current `CONFIG kp=... ki=... kd=... base=...` at any time.
- After each change: **`R`** → **`g`** → short run → **`s`** → **`D`**, compare dumps.
- When happy: **`E`** → `CALIB SAVED TO EEPROM` (saves gains + base + signs + calib).

PASS → the symptom gone on a repeat run, settings saved with `E`.
FAIL → no setting helps → dump the trace and stop; do not hot-rewrite the sketch.

## 13. Demo run (instructor)

- Full track drive (step 10) with the tuned values.
- Lift-off / push recovery demo: lift the robot and replace it near the line
  (keep the displacement ≤ 3 cm — the sim-verified small-push regime) → it enters
  search, spins toward the last-seen side, re-finds, resumes (steps 7–8 behaviour).
- Live coefficient demo: change one value by serial, e.g. **`k0.15`** vs **`k0.25`**,
  show the behaviour difference on a straight, restore with **`k0.25`**.
- Justification answers (from measurements_and_conclusions.md):
  kp = response vs oscillation trade-off; kd = damping of slalom transients (per-second
  convention, LPF on the measurement); ki = 0 because integral action caused windup
  (anti-windup clamp ±1000 retained); search = spin toward last-seen side with 2-tick
  debounce, 3-tick confirm, 3 s timeout stop; crossing = 3-sensor detection + 200 ms
  hold of the last good correction.

PASS → completes the track, recovers the lift-off/push, live change visibly works.
FAIL → anything else → go to step 12, then re-demo.

## 14. Wrap-up

- Final **`E`** → `CALIB SAVED TO EEPROM`.
- Power-cycle once: boot must show `EEPROM: calibration loaded` + `SPAN ... OK`
  → the demo survives a battery pull.
- **`s`**, LED off, battery OFF, USB out.

PASS → persistence confirmed after the power-cycle.

---

# Troubleshooting card

- **`resp=0x00` / not in sync on upload** → close Serial Monitor; unplug header
  wires from D0–D3 (bootloader shares D0/D1); retry; then Tools → Processor →
  **ATmega328P (Old Bootloader)**.
- **"Access is denied" on COMx** → the IDE holds the port even with the monitor
  closed. Close the whole IDE, or do the upload from that IDE.
- **Garbage text in the monitor** → check the baud dropdown VISUALLY (the click
  doesn't always apply). Structured fragments of real menu text inside the noise =
  wrong baud, not noise. Board swap = new COM port, defaults to 9600.
- **Board reboots every ~2 s** → unmount the UNO from the baseboard (bare), retest;
  reseat; then add wires one at a time. Upload while bare.
- **RAW values frozen ±10, MIN≈MAX after any sweep** → protective film on the
  sensor strip. Peel it, recalibrate.
- **Position stuck at exactly 2000, robot ignores the line** → collapsed
  calibration (MIN≈MAX on a channel): recalibrate with a proper lateral scrub.
- **"Nothing changed" after a fix** → stale binary: confirm **Done uploading**
  verbatim or compare the boot banner; the IDE may be showing the old flash.
- **`p` shows side=R but `Q` shows side=L** → not a bug: `p` = where the line is
  right now; `Q` = the side LATCHED when the run lost the line.
- **`SEARCH TIMEOUT - stopped` + PIDRESET spam while parked** → stale SEARCHING
  after `s`; benign — **`g`** resets it.
- **`D` refuses** → `REFUSED - send s first`: stop the robot before dumping.
- **dt_avg/over looks bad in `C`** → printing artifact of trace at 9600 baud;
  judge timing only from untraced runs (record with `R`/`D` instead).
