#!/usr/bin/env python3
"""
simulator.py - pure-Python line-follower sim using the EXACT pidStep() math from
lab2_stage6_track.ino (same code in stage 4/5). Tuning done here carries over.

Run one config:      python3 simulator.py
Run a tuning sweep (paste at the bottom or import):
    import simulator
    for kp in [0.2, 0.5, 1.0, 2.0]:
        simulator.run_sim(kp=kp, track="slalom")
Then compare the produced CSVs side by side:
    python3 plot_trace.py sim_slalom_0.2_0.0_1.0.csv sim_slalom_0.5_0.0_1.0.csv ...
Pure stdlib - no numpy, no scipy. Loop period 20 ms like the real 50 Hz loop.
"""
import math
import os

# ================= configuration (edit here or pass run_sim overrides) =================
KP = 0.5
KI = 0.0
KD = 1.0
BASE_SPEED = 80          # PWM units on the real robot (>= PWM_MIN 85 at school!)
I_LIMIT = 1000.0
SMOOTH_ERROR = False
SEARCH_SPIN_SPEED = 120
SEARCH_TIMEOUT_MS = 3000
FOUND_NEEDED = 3
CROSSING_THRESHOLD = 3
CROSSING_HOLD_MS = 200
TRACK = "slalom"   # one of: straight, gentle_curve, sharp_corner, slalom, with_crossing
RUN_SECONDS = 60

# ---- spiral search (2026-11-24, matches lab2_stage6_trsensors.ino) ----
SEARCH_MODE = "spiral"      # "spiral" (teacher requirement) or "spin" (old behaviour, A/B)
SEARCH_OUTER = 90           # outer wheel PWM, constant (sketch: searchOuter)
SEARCH_INNER_START = 90     # inner wheel starts at -90 (reverse -> spin in place)
SEARCH_INNER_END = 40       # inner wheel ends at +40 (forward -> wide arc)
SEARCH_RAMP_MS = 1500       # inner ramp -START..+END over this time

DT_MS = 20                      # 50 Hz, same as LOOP_PERIOD_MS in the sketch
PWM_MAX = 255                   # same constants as the sketch
PWM_MIN = 85
SETPOINT = 2000
LOST_LIMIT = 2000
SPIN_SCALE = 0.55               # sim: PWM 120 spin ~ 66 u/s lateral sweep rate


# ================= PID: EXACT copy of the sketch's pidStep =================
class PID:
    """int pidStep(int error) from lab2_stage6_track.ino, verbatim math."""

    def __init__(self, kp, ki, kd, i_limit, smooth_error):
        self.kp, self.ki, self.kd = kp, ki, kd
        self.i_limit = i_limit
        self.smooth_error = smooth_error
        self.integral = 0.0
        self.prev_error = 0
        self.smoothed_error = 0

    def step(self, error):
        p = self.kp * float(error)

        # I: accumulate, then clamp - a lost-line stall would otherwise wind it up
        self.integral += self.ki * float(error)
        if self.integral > self.i_limit:
            self.integral = self.i_limit
        if self.integral < -self.i_limit:
            self.integral = -self.i_limit

        # D: raw by default; IIR 3/4 old + 1/4 new (integer division!) when on
        err_for_d = error
        if self.smooth_error:
            self.smoothed_error = (3 * self.smoothed_error + error) // 4
            err_for_d = self.smoothed_error
        d = self.kd * float(err_for_d - self.prev_error)

        # prevError stores the RAW error (stage-4 decision, test 5 depends on it)
        self.prev_error = error

        u = int(p + self.integral + d)
        if u > PWM_MAX:
            u = PWM_MAX
        if u < -PWM_MAX:
            u = -PWM_MAX
        return u

    def reset(self):
        self.integral = 0.0
        self.prev_error = 0
        self.smoothed_error = 0


# ================= track model =================
def track_offset(track, s_mm):
    """Signed lateral line offset (mm, + = line to the robot's right) at path length s."""
    if track == "straight":
        return 0.0
    if track == "gentle_curve":
        # gentle S: two arcs of radius 600 mm over 1.2 m each, then a straight tail.
        # Built from smooth cos ramps; consecutive branches meet with value+slope 0.
        def ramp(x, amp, r=600.0):
            x = max(0.0, min(x, r * 2.0))
            return amp * (1 - math.cos(x / r)) / 2
        s1 = ramp(s_mm, 150.0)                    # right bend, peaks +150
        s2 = ramp(max(0.0, s_mm - 1200.0), 300.0) # left bend back, -300 depth
        return s1 - s2                            # ends at 0 with zero slope
    if track == "sharp_corner":
        # 90-degree corners: offset ramps hard (bend over 1/3 of the 500 mm seg)
        # then holds. Peak 350 mm. Sweep rate: 350mm over ~167ms*... the corner
        # is intentionally marginal - expects the search procedure to engage.
        seg = int(s_mm // 500) % 4
        amp = [0, 350, 0, -350][seg]
        frac = (s_mm % 500) / 500.0
        prev = [0, 350, 0, -350][(seg + 3) % 4]
        return prev + (amp - prev) * min(1.0, frac * 3.0)   # fast bend over 1/3 of seg
    if track == "slalom":
        # tight slalom: sinusoid, amplitude/period chosen so the line's lateral
        # sweep rate (amp * 2pi/period * v = 139 mm/s) sits just below the
        # robot's max correction authority (255 * 0.6 = 153 mm/s) - hard but
        # followable, like the real track's slalom section
        return 60.0 * math.sin(2 * math.pi * s_mm / 600.0)
    if track == "with_crossing":
        # gentle meander + one transverse stripe every 2.5 m (handled as an event
        # by the sim loop, not an offset - the offset logic stays a real line)
        return 120.0 * math.sin(2 * math.pi * s_mm / 1500.0)
    raise ValueError(f"unknown track {track}")


def crossing_at(track, s_mm):
    """True when the robot is over the transverse stripe (with_crossing only)."""
    return track == "with_crossing" and 0 <= (s_mm % 2500) < 60


# ================= fake readLine =================
SENSOR_SPACING_MM = 30.0     # 5 sensors over ~120 mm span


def read_line_mm(offset_mm):
    """Fake readLine() output (0..4000, or -1/4001 lost) for a lateral offset.
    Mirrors the real weighted average: line under sensor i pulls toward i*1000."""
    if abs(offset_mm) > 75.0:
        # line outside the strip: lost, side = last seen (sim knows the truth;
        # the real library remembers the last in-range average - approximate by sign)
        return -1 if offset_mm < 0 else 4001
    # parabolic bump around the closest sensor: weight peaks at the centre sensor
    center_idx = offset_mm / SENSOR_SPACING_MM + 2.0     # 0..4 float index
    weights = []
    for i in range(5):
        dist = abs(i - center_idx)
        w = max(0.0, 1000.0 * (1.0 - (dist / 1.6) ** 2))  # smooth bump, 2-sensor width
        weights.append(w)
    total = sum(weights)
    if total < 1.0:
        return -1 if offset_mm < 0 else 4001
    pos = sum(i * 1000.0 * w for i, w in enumerate(weights)) / total
    # library on_line test equivalent: any processed value > 300
    if max(weights) <= 300.0:
        return -1 if offset_mm < 0 else 4001
    return int(pos)


# ================= one simulation =================
def spiral_wheels(t_ms):
    """(left, right) PWM for the spiral search, sketch-verbatim geometry.
    Caller decides which wheel is inner via searchSide."""
    tt = min(t_ms, SEARCH_RAMP_MS)
    inner = -SEARCH_INNER_START + (SEARCH_INNER_START + SEARCH_INNER_END) * tt / SEARCH_RAMP_MS
    return inner, SEARCH_OUTER          # (inner, outer); mirror per side


def run_sim(kp=KP, ki=KI, kd=KD, base_speed=BASE_SPEED, i_limit=I_LIMIT,
            smooth_error=SMOOTH_ERROR, search_spin=SEARCH_SPIN_SPEED,
            search_timeout_ms=SEARCH_TIMEOUT_MS, found_needed=FOUND_NEEDED,
            crossing_threshold=CROSSING_THRESHOLD, crossing_hold_ms=CROSSING_HOLD_MS,
            track=TRACK, run_seconds=RUN_SECONDS, csv_dir=".", quiet=False,
            search_mode=SEARCH_MODE, gap_windows=None, label=None):
    # gap_windows: list of (s0_mm, s1_mm, side) - a stretch of track where the
    # line is ABSENT (real gap, not a one-tick flicker). side: "L"/"R" forces
    # the lost sentinel side (as if the line curved away that way), "auto"
    # applies the library rule: last valid position < 2000 -> -1 (L) else 4001 (R).
    pid = PID(kp, ki, kd, i_limit, smooth_error)

    # robot state: lateral offset of the robot from the track's centre reference
    y = 0.0             # start centred on the line (school start condition)
    v = 220.0 / 1000.0  # mm per ms forward speed (~220 mm/s, PWM ~90-130 range)
    theta_rate = 0.0
    s = 0.0             # path length along the track, mm

    state = "FOLLOWING"          # FOLLOWING / SEARCHING
    last_seen_side = 0
    search_start_ms = 0
    search_found = 0
    search_timed_out = False
    crossing_until_ms = -1
    last_good_u = 0
    last_u = 0
    recovery_ms = None          # recovery of the FIRST search event (this run)
    search_events = 0           # how many times FOLLOWING -> SEARCHING happened
    lost_ticks_total = 0        # ticks spent genuinely lost (sentinel OR in-gap)
    theta = 0.0                 # robot heading (rad) - spiral needs real geometry
    last_valid_pos = SETPOINT   # library last_value stand-in (for "auto" gap side)
    in_gap = False              # recomputed each tick before the sensor read

    rows = []
    total_ticks = run_seconds * 1000 // DT_MS
    for tick in range(int(total_ticks)):
        t = tick * DT_MS
        # gap override FIRST: while searching, s/y freeze in the spin phase, so
        # without it the strip would instantly "re-find" the line it never
        # physically left - the gap must stay lost until the spiral carries the
        # strip back over line (or the gap ends)
        in_gap = False
        if gap_windows:
            for (g0, g1, gside) in gap_windows:
                if g0 <= s < g1:
                    in_gap = True
                    if gside == "auto":
                        pos = -1 if (last_valid_pos < SETPOINT) else 4001
                    elif gside == "L":
                        pos = -1
                    else:
                        pos = 4001
                    break
        # strip model with heading: rotating the robot changes where the line
        # sits in the strip's frame; small-angle approx of the cross-track view
        view = (track_offset(track, s) - y) / max(0.2, math.cos(theta)) if abs(theta) < 1.2 else 1e6
        pos = read_line_mm(view)
        if pos >= 0 and not in_gap:
            last_valid_pos = pos
        if in_gap:
            pos = -1 if (gap_windows and gap_windows[0][2] == "L") else (4001 if (gap_windows and gap_windows[0][2] == "R") else (-1 if last_valid_pos < SETPOINT else 4001))
        line_pos = pos
        e = pos - SETPOINT
        lost = abs(e) > LOST_LIMIT
        if lost:
            lost_ticks_total += 1   # genuine lost tick (sentinel or in-gap)
        crossing_event = False

        if state == "FOLLOWING":
            if lost:
                pid.reset()
                last_seen_side = -1 if e < 0 else 1
                state = "SEARCHING"
                search_events += 1
                search_start_ms = t
                search_found = 0
                search_timed_out = False
                rows.append((-1, e, 0, 0, 0, 1))
                continue
            if crossing_at(track, s):
                # fake isCrossing: stripe under 3+ sensors -> wide bump
                weights_on_line = 4   # stripe is wide, real detection threshold met
                if weights_on_line >= crossing_threshold:
                    crossing_event = True
                    crossing_until_ms = t + crossing_hold_ms
                    rows.append((-2, e, 0, 0, 0, 0))
                    last_u = last_good_u
                    # hold: no PID, apply last_good_u, keep moving on current arc
                    y += SPIN_SCALE * 0.0   # hold keeps the arc: tiny drift only
                    s += v * DT_MS
                    continue
            if t < crossing_until_ms:
                last_u = last_good_u
                y += SPIN_SCALE * 0.0
                s += v * DT_MS
                continue
            u = pid.step(e)
            last_u = u
            last_good_u = u
            # differential drive: right wheel +u/2, left -u/2 -> yaw rate
            # wheel_diff in mm/s; u=255 -> 153 mm/s difference -> on a 120 mm track
            # width that is a full pivot-capable turn rate, matching the real robot
            wheel_diff = u * 0.6      # mm/s per PWM unit of correction (sim gain)
            # plant sign: e>0 = line to the robot's RIGHT -> u>0 -> robot steers
            # right -> its lateral coordinate moves TOWARD the line, so dy = +corr
            # (same convention on both sides of the minus: error shrinks)
            y += wheel_diff * DT_MS / 1000.0  # heading integrates to lateral motion
            s += v * DT_MS
        else:  # SEARCHING
            if not lost:
                search_found += 1
                if search_found >= found_needed:
                    pid.reset()
                    state = "FOLLOWING"
                    if search_events == 1:
                        recovery_ms = t - search_start_ms
                    crossing_until_ms = -1
                    last_good_u = 0
                    rows.append((t, e, 0, 0, 0, 0))
                    continue
                # found (in-range) readings while still SEARCHING: the strip is
                # sweeping across the line - keep closing in the same direction
                if search_mode == "spiral":
                    theta += last_seen_side * 1.2 * DT_MS / 1000.0   # gentle closing arc
                else:
                    y += last_seen_side * search_spin * SPIN_SCALE * DT_MS / 1000.0 * 0.5
                rows.append((t, e, 0, 0, 0, 1))
                continue
            else:
                search_found = 0
                if t - search_start_ms > search_timeout_ms:
                    rows.append((t, e, 0, 0, 0, 1))
                    break   # stopped and waited - sim ends here
                if search_mode == "spiral":
                    # real differential geometry: v = (vL+vR)/2, yaw = (vR-vL)/W
                    inner, outer = spiral_wheels(t - search_start_ms)
                    W = 120.0                      # wheel track, mm (AlphaBot ~120)
                    K_PWM = 0.55                   # SPIN_SCALE: mm/s per PWM
                    vL = (outer if last_seen_side > 0 else inner) * K_PWM   # mm/s
                    vR = (inner if last_seen_side > 0 else outer) * K_PWM
                    v_mid = (vL + vR) / 2.0
                    yaw = (vR - vL) / W            # rad/s, + = turn right (side>0)
                    theta += last_seen_side * abs(yaw) * DT_MS / 1000.0
                    y += math.sin(theta) * v_mid * DT_MS / 1000.0
                    s += max(0.0, math.cos(theta)) * v_mid * DT_MS / 1000.0
                else:
                    spin = last_seen_side * search_spin * SPIN_SCALE * DT_MS / 1000.0
                    y += spin
                rows.append((t, e, 0, 0, 0, 1))
                continue
            rows.append((t, e, 0, 0, 0, 1))
            continue

        rows.append((t, e, u, base_speed + u, base_speed - u, 0))

    # summary
    data_rows = [r for r in rows if r[0] >= 0]
    lost_ticks = sum(1 for r in rows if r[0] == -1)
    crossing_ticks = sum(1 for r in rows if r[0] == -2)
    max_error = max((abs(r[1]) for r in data_rows), default=0)
    final_offset = track_offset(track, s) - (data_rows[-1][1] + SETPOINT if data_rows else 0)
    completed = all(abs(r[1]) <= LOST_LIMIT for r in data_rows) and lost_ticks == 0

    name = f"sim_{track}_{kp}_{ki}_{kd}".replace(".", "p")
    if label:
        name += "_" + label
    path = os.path.join(csv_dir, name + ".csv")
    with open(path, "w") as f:
        f.write("# t,e,u,L,R,state\n")
        for r in rows:
            f.write(",".join(str(x) for x in r) + "\n")
    if not quiet:
        print(f"track={track} kp={kp} ki={ki} kd={kd} base={base_speed}")
        print(f"  total_lost_ticks={lost_ticks} total_crossing_ticks={crossing_ticks}")
        print(f"  max_error={max_error} final_offset={final_offset:.0f} completed={completed}")
        print(f"  saved {path}")
    return {
        "track": track, "kp": kp, "ki": ki, "kd": kd, "base": base_speed,
        "lost_ticks": lost_ticks, "crossing_ticks": crossing_ticks,
        "max_error": max_error, "completed": completed, "csv": path,
        "final_offset": final_offset,
        "recovery_ms": recovery_ms,
        "search_events": search_events,
        "lost_ms": lost_ticks_total * DT_MS,
    }


def run_scenarios():
    """Teacher-scenario runs: gap in the line, sharp_corner, slalom, forced
    lost left / lost right. Saves CSVs in the trace format, prints a
    recovery-time table. [SIM] only."""
    cases = [
        # short gap 100 mm: recoverable - the spiral arc carries the strip
        # across it within the timeout (forward progress ~80 mm in 3 s)
        ("gap30_L",      dict(track="straight", gap_windows=[(500.0, 530.0, "L")])),
        ("gap30_R",      dict(track="straight", gap_windows=[(500.0, 530.0, "R")])),
        ("gap100_L_t6s", dict(track="straight", gap_windows=[(500.0, 600.0, "L")], search_timeout_ms=6000)),  # longer window
        ("gap100_L",     dict(track="straight", gap_windows=[(500.0, 600.0, "L")])),  # marginal: > 3 s reach
        # long gap 700 mm: NOT recoverable in 3 s -> timeout stop (safe fallback)
        ("gap700_auto",  dict(track="straight", gap_windows=[(900.0, 1600.0, "auto")], search_timeout_ms=6000)),
        ("sharp_corner", dict(track="sharp_corner")),
        ("slalom_kp0p1", dict(track="slalom", kp=0.1)),
    ]
    print(f"== spiral search sim scenarios (mode={SEARCH_MODE}, outer={SEARCH_OUTER} "
          f"inner {SEARCH_INNER_START}->{SEARCH_INNER_END} ramp {SEARCH_RAMP_MS} ms) ==")
    results = []
    for label, kw in cases:
        r = run_sim(csv_dir=".", quiet=True, label=label, **kw)
        results.append((label, r))
        rec = f"{r['recovery_ms']:6.0f}" if r["recovery_ms"] is not None else "  n/a"
        print(f"  {label:14s} events={r['search_events']} lost_ms={r['lost_ms']:5d} "
              f"recovery={rec} ms  csv={os.path.basename(r['csv'])}")
    return results


if __name__ == "__main__":
    run_sim()
