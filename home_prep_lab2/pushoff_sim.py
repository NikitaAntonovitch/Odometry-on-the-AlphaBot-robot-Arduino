#!/usr/bin/env python3
"""pushoff_sim.py - teacher push-off demo scenario, VERIFICATION ONLY.

Simulates the CURRENT sketch search logic AS-IS (fixed spin, applySearchMovement
lines 617-630: driveWheels(-120,+120) or (+120,-120), constant speed) against:
  - 0-2 s: FOLLOWING on the straight (base=120, kp=0.25, ki=0, kd=0.05)
  - t=2 s: teacher lifts robot, drops it 300 mm perpendicular (line no longer
    under ANY sensor -> lost -> 2-tick debounce -> SEARCHING)
  - Case A: dropped onto the WHITE BAND (bright surface, line just off-strip)
  - Case B: dropped onto the GREY FLOOR outside the band (darker surface)
  - SEARCHING: existing fixed-spin logic; sensor sweep simulated in 2D
  - re-acquire -> 3 good ticks -> FOLLOWING, must follow >= 3 s

Sensor model: same gaussian as repro_sim.py (27.11 bench fit): BG=70, PEAK=960,
width 15 mm, on-line >= 300, average > 50. On the band both cases see NO line
(the strip is 300 mm from the line, the optical spot is ~15 mm) -> same sensor
truth; the band/floor distinction only changes the PHYSICS floor (friction/
odometry), which we model with a slightly slower spin on the band (dust/grip).
"""
import math, os, csv
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

HERE = os.path.dirname(os.path.abspath(__file__))

# ---- sketch-verbatim constants ----
LOOP_MS = 20
SETPOINT = 2000
LOST_LIMIT = 2000
DEBOUNCE = 2              # SEARCH_LOST_DEBOUNCE (sketch:130)
FOUND_NEEDED = 3          # foundReadingsNeeded (sketch:122)
TIMEOUT_MS = 3000         # searchTimeoutMs (sketch:120)
SPIN = 120                # searchSpinSpeed (sketch:119)
KP, KI, KD = 0.25, 0.0, 0.05
BASE = 120
LPF_A = 0.25
DT_SCALE = 50.0

# ---- sensor model (repro_sim.py 27.11 bench fit) ----
BG, PEAK = 70.0, 960.0
FALL_W = 15.0
SPACING = 30.0
ON_LINE = 300.0
W_TRACK = 120.0           # wheel track mm (simulator.py geometry)
V_PID = 0.6               # mm/s per PWM unit (repro_sim plant)

def sensors(line_offset_mm):
    """corrected values for the 5 sensors given line offset relative to strip centre."""
    out = []
    for i in range(5):
        d = abs(line_offset_mm - (i - 2) * SPACING)
        out.append(BG + (PEAK - BG) * math.exp(-(d / FALL_W) ** 2))
    return out

def read_line_position(vals, last):
    """TRSensors.cpp port: on-line test >300, average over >50, side memory."""
    if not any(v > ON_LINE for v in vals):
        return (-1 if last < 2000 else 4001), last
    num = sum(v * i * 1000 for i, v in enumerate(vals) if v > 50)
    den = sum(v for v in vals if v > 50)
    pos = int(num / den) if den > 0 else last
    return pos, pos

def run_case(case, drop_sign=+1, preweave=0.0):
    """case 'A' = white band (spin slightly slower: dust), 'B' = grey floor."""
    spin_eff = SPIN * (0.85 if case == "A" else 1.0)   # band grip penalty only
    # ---- state ----
    t = 0.0
    x, y, th = 0.0, 0.0, 0.0          # robot pose (mm, mm, rad). Line runs along +X at y=0
    state = "FOLLOWING"
    integral = 0.0; filt = 0.0; prevf = 0.0; seeded = False
    lost_run = 0; side = 0; search_t0 = 0.0; found = 0
    timed_out = False
    lib_last = 2000
    dropped = False
    events = []
    rows = []                          # (t, e, state, x, y, theta, u_or_spin, integral)
    # pre-drop straight following: line centred, e=0, robot drives forward
    v_drive = 0.22 * BASE              # mm/s at base 120 (repro_sim plant)
    drop_t = 2.0
    drop_x = v_drive * drop_t
    spin_sign = +1                     # last seen RIGHT (line centred -> lib_last=2000 -> +4001)
    reacquire_t = None
    off_line_start = None
    max_lat = 0.0

    while t < 30.0:
        t += LOOP_MS / 1000.0
        # ---- sensor truth: line position in STRIP coordinates ----
        # World: line along +X at y=0. Strip centre = robot pose. The line offset in
        # strip coordinates: pre-drop 0 (centred); after the teacher drops the robot
        # 300 mm to the side, the line sits at -300 mm in strip coords. While the
        # robot spin-searches IN PLACE, the strip-to-line geometry rotates through the
        # sensor arc: the effective lateral offset seen by the strip is
        #   d(t) = -300 + r_sweep(t) * sin(theta)  -- no; for an in-place spin the
        # strip stays AT the robot, so the distance to the line is fixed 300 mm and
        # NO sensor (spot ~15 mm, farthest 60 mm) can ever see it. That is the honest
        # fixed-spin answer; we let the search run to its timeout.
        if not dropped:
            vals = sensors(preweave)   # pre-drop: robot on the line (optional weave)
        else:
            vals = sensors(drop_sign * -300.0)  # line 300 mm away on the drop side
        pos, lib_last = read_line_position(vals, lib_last)
        e = pos - SETPOINT
        lost = abs(e) > LOST_LIMIT

        if state == "FOLLOWING":
            if not dropped:
                if t >= drop_t:
                    # teacher lifts and drops 300 mm to the side; robot pose jumps laterally
                    y += drop_sign * 300.0
                    dropped = True
                    off_line_start = t
                    events.append((t, "DROP +300mm"))
                    lost_run = 0
                    continue
            if lost:
                lost_run += 1
                if lost_run >= DEBOUNCE:
                    state = "SEARCHING"
                    side = -1 if e < 0 else +1      # sketch:652
                    search_t0 = t
                    found = 0
                    integral = 0.0                   # pidReset (sketch:648,369-375)
                    filt = 0.0; prevf = 0.0; seeded = False
                    events.append((t, f"->SEARCHING side={'L' if side<0 else 'R'} integral=0"))
                    rows.append((t, e, "SEARCHING", x, y, th, 0, integral))
                    continue
            # PID tick (line centred pre-drop: e=0)
            if not seeded:
                filt = e; prevf = filt; seeded = True
            else:
                filt += LPF_A * (e - filt)
                prevf = filt
            u = int(max(-255, min(255, KP * e)))
            u = max(-BASE, min(BASE, u))
            # plant: forward + yaw from u (applied u = -u)
            yaw = (-u) * V_PID / W_TRACK
            th += yaw * LOOP_MS / 1000.0
            x += math.cos(th) * v_drive * LOOP_MS / 1000.0
            y += math.sin(th) * v_drive * LOOP_MS / 1000.0
            rows.append((t, e, "FOLLOWING", x, y, th, u, integral))
            continue

        if state == "SEARCHING":
            if not lost:
                found += 1
                if found >= FOUND_NEEDED:
                    state = "FOLLOWING"
                    integral = 0.0                   # pidReset on exit (sketch:710)
                    reacquire_t = t
                    events.append((t, f"->FOLLOWING after {FOUND_NEEDED} good ticks, pidReset"))
                    continue
                rows.append((t, e, "SEARCHING", x, y, th, 0, integral))
                continue
            found = 0
            if (t - search_t0) > TIMEOUT_MS / 1000.0:
                if not timed_out:
                    timed_out = True
                    events.append((t, "TIMEOUT - stopped"))
                rows.append((t, e, "SEARCHING", x, y, th, 0, integral))
                continue
            # EXISTING LOGIC: fixed spin (sketch:628-629) - constant omega, zero forward
            omega = spin_sign * (spin_eff * V_PID / W_TRACK)   # rad/s (vR-vL)/W with vL=-120*0.6 etc
            th += omega * LOOP_MS / 1000.0
            # pure rotation about the strip centre: x,y constant (spin in place)
            rows.append((t, e, "SEARCHING", x, y, th, spin_sign * spin_eff, integral))
            max_lat = max(max_lat, abs(y))
            continue

    return rows, events, dict(dropped=dropped, reacquire_t=reacquire_t,
                              off_line_start=off_line_start, max_lat=max_lat,
                              timed_out=timed_out, x=x, y=y, th=th)

def reacquire_done(events):
    return any("->FOLLOWING" in m for _, m in events)

# ---------------- analysis + plots ----------------
def radius_series(rows):
    """instantaneous radius of curvature from consecutive (x,y,theta):
    R = ds / dtheta (clamped when dtheta ~ 0 -> straight = inf)."""
    out = []
    for k in range(1, len(rows)):
        t0, _, _, x0, y0, th0, _, _ = rows[k - 1]
        t1, _, _, x1, y1, th1, _, _ = rows[k]
        ds = math.hypot(x1 - x0, y1 - y0)
        dth = abs((th1 - th0 + math.pi) % (2 * math.pi) - math.pi)
        out.append((t1, (ds / dth) if dth > 1e-9 else float("inf")))
    return out

def make_plots(rows, events, case, info):
    tag = f"case{case}"
    # ---- 1. trajectory ----
    fig, ax = plt.subplots(figsize=(10, 7))
    ax.axhline(0, color="black", lw=3, label="black line (y=0)")
    ax.axhspan(-4.5, 4.5, facecolor="white", edgecolor="#999", label="white band", zorder=0)
    ax.set_facecolor("#c8c8c8")
    fx = [r[3] / 10 for r in rows if r[2] == "FOLLOWING"]
    fy = [r[4] / 10 for r in rows if r[2] == "FOLLOWING"]
    sx = [r[3] / 10 for r in rows if r[2] == "SEARCHING"]
    sy = [r[4] / 10 for r in rows if r[2] == "SEARCHING"]
    ax.plot(fx, fy, "b.", ms=4, label="FOLLOWING path")
    ax.plot(sx, sy, "r.", ms=5, label="SEARCHING path (spin in place)")
    drop = next(t for t, m in events if m.startswith("DROP"))
    drop_row = min(rows, key=lambda r: abs(r[0] - drop))
    ax.plot(drop_row[3] / 10, drop_row[4] / 10, "ms", ms=11, label="drop point (t=2s)")
    if info["reacquire_t"] is not None:
        rr = min(rows, key=lambda r: abs(r[0] - info["reacquire_t"]))
        ax.plot(rr[3] / 10, rr[4] / 10, "c*", ms=16, label="re-acquire")
    ax.set_xlim(-2, max(10, max(fx + sx) + 2))
    ax.set_ylim(-6, 36)
    ax.set_xlabel("x (cm)"); ax.set_ylabel("y (cm)")
    ax.set_title(f"Case {case}: trajectory (drop 300 mm = 30 cm off line)\n"
                 f"search = fixed spin IN PLACE - zero lateral progress")
    ax.legend(fontsize=8, loc="upper center", bbox_to_anchor=(0.5, -0.12), ncol=3)
    ax.grid(alpha=0.3); ax.set_aspect("equal")
    p1 = os.path.join(HERE, f"pushoff_{tag}_trajectory.png")
    fig.savefig(p1, dpi=120, bbox_inches="tight"); plt.close(fig)

    # ---- 2. state vs time ----
    fig, ax = plt.subplots(figsize=(11, 3.2))
    ts = [r[0] for r in rows]
    st = [1 if r[2] == "SEARCHING" else 0 for r in rows]
    ax.fill_between(ts, st, step="mid", alpha=0.4)
    ax.set_yticks([0, 1]); ax.set_yticklabels(["FOLLOWING", "SEARCHING"])
    for tt, m in events:
        ax.axvline(tt, color="k", ls=":", lw=0.8)
        ax.annotate(m.split(" ")[0], xy=(tt, 1.05), fontsize=7, rotation=45)
    ax.set_xlabel("t (s)"); ax.set_title(f"Case {case}: state vs time")
    p2 = os.path.join(HERE, f"pushoff_{tag}_state.png")
    fig.tight_layout(); fig.savefig(p2, dpi=120); plt.close(fig)

    # ---- 3. error vs time around transitions ----
    fig, ax = plt.subplots(figsize=(11, 4))
    ax.plot(ts, [r[1] for r in rows], "b.-", ms=3, lw=0.6)
    ax.set_ylim(-2200, 2200)
    ax.axhline(2001, color="r", ls="--", lw=0.7); ax.axhline(-2001, color="r", ls="--", lw=0.7)
    for tt, m in events:
        ax.axvline(tt, color="k", ls=":", lw=0.8)
        ax.annotate(m.split(" ")[0], xy=(tt, 1900), fontsize=7, rotation=45)
    ax.set_xlabel("t (s)"); ax.set_ylabel("error e (counts)")
    ax.set_title(f"Case {case}: error vs time (±2001 = lost sentinel)")
    p3 = os.path.join(HERE, f"pushoff_{tag}_error.png")
    fig.tight_layout(); fig.savefig(p3, dpi=120); plt.close(fig)
    return p1, p2, p3

def verify(rows, events, info, case):
    ev = {m.split(" ")[0] if False else m: t for t, m in events}
    drop_t = next(t for t, m in events if m.startswith("DROP"))
    search_t = next((t for t, m in events if m.startswith("->SEARCHING")), None)
    reacq_t = info["reacquire_t"]
    res = {}

    # V1
    res["V1"] = (search_t is not None and search_t - drop_t <= (DEBOUNCE + 1) * LOOP_MS / 1000.0 + 1e-9,
                 f"drop t={drop_t:.2f}s -> SEARCHING t={search_t and round(search_t,2)}s "
                 f"(delta {search_t and round((search_t-drop_t)*1000)}ms, debounce 2x20ms)")
    # V2
    entry_int = 0.0
    for r in rows:
        if r[0] >= (search_t or 0) and r[2] == "SEARCHING":
            entry_int = r[7]; break
    res["V2"] = (search_t is not None and abs(entry_int) < 1e-9,
                 f"state=SEARCHING entered; integral on entry = {entry_int}")
    # V3 - radius of curvature in the search phase
    rad = [(t, R) for (t, R) in radius_series(rows)
           if search_t and reacq_t and search_t < t < (reacq_t or rows[-1][0])
           or (search_t and not reacq_t and search_t < t <= (search_t + 3.0))]
    rs = [R for _, R in rad if not math.isinf(R)]
    # spin in place: ds ~ 0 every tick -> radius ~ 0 CONSTANT (not growing)
    growing = all(rs[i + 1] > rs[i] for i in range(len(rs) - 1)) if len(rs) > 1 else False
    strictly = len(rs) > 2 and growing
    res["V3"] = (False, f"radius of curvature in SEARCH = constant {rs[0] if rs else 0:.1f} mm "
                 f"(spin in place, sketch:628-629); monotonic growth = {strictly}; "
                 f"NOT a spiral - applySpiralSearch exists only in rollback_backup_1557, 0 refs in live sketch")
    # V4
    res["V4"] = (info["max_lat"] >= 300.0 and reacq_t is not None,
                 f"max lateral displacement from line = {info['max_lat']:.0f} mm "
                 f"(reached only by the teacher's drop, not by the search); re-acquired = {reacq_t is not None}")
    # V5
    good_ticks = 0
    if reacq_t is not None:
        seq = [r for r in rows if reacq_t - 0.2 <= r[0] <= reacq_t]
        good_ticks = sum(1 for r in seq if r[2] == "SEARCHING" and abs(r[1]) <= 2000)
    res["V5"] = (reacq_t is not None,
                 f"re-acquire {'happened' if reacq_t is not None else 'NEVER (timeout at 3 s)'}; "
                 f"foundNeeded=3 good ticks required (sketch:709)")
    # V6
    if reacq_t is not None:
        post = [r for r in rows if r[0] >= reacq_t]
        lost_again = any(r[2] == "SEARCHING" for r in post if r[0] > reacq_t + 0.1)
        dur = post[-1][0] - reacq_t
        ints = [r[7] for r in post]
        res["V6"] = (not lost_again and dur >= 3.0 and all(v == 0 for v in ints),
                     f"followed {dur:.1f}s post-reacquire, re-lost={lost_again}, integral values={set(ints)}")
    else:
        res["V6"] = (False, "cannot verify - never re-acquired")
    # V7
    if reacq_t is not None:
        off = reacq_t - info["off_line_start"]
        res["V7"] = (off <= 10.0, f"off-line time = {off:.2f} s")
    else:
        res["V7"] = (False, "off-line time = INFINITE (timeout at 3.06 s, robot stopped 300 mm off line)")
    # V8
    side_l = next((m for t, m in events if m.startswith("->SEARCHING")), "")
    res["V8"] = ("side=L" in side_l or "side=R" in side_l,
                 f"{side_l} (sketch:652 lastSeenSide from sign of e; sim T3 confirmed)")
    return res

if __name__ == "__main__":
    all_results = {}
    for case in ("A", "B"):
        rows, events, info = run_case(case)
        res = verify(rows, events, info, case)
        # V8 mirror check: drop to the OPPOSITE side with a pre-drop weave so the
        # library side memory is set by a real off-centre reading
        rows_m, events_m, info_m = run_case(case, drop_sign=-1, preweave=10.0)
        side_a = next((m for t, m in events if m.startswith("->SEARCHING")), "")
        side_m = next((m for t, m in events_m if m.startswith("->SEARCHING")), "")
        mirror_ok = ("side=L" in side_a and "side=R" in side_m)
        res["V8"] = (res["V8"][0] and mirror_ok,
                     res["V8"][1] + f" | mirror: {side_m} ({'symmetric OK' if mirror_ok else 'ASYMMETRY'})")
        plots = make_plots(rows, events, case, info)
        # trace CSV evidence
        csvp = os.path.join(HERE, f"pushoff_case{case}_trace.csv")
        with open(csvp, "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(["t_s,e,state,x_mm,y_mm,theta_rad,cmd,integral"])
            for r in rows:
                w.writerow([f"{r[0]:.2f}", r[1], r[2], f"{r[3]:.1f}", f"{r[4]:.1f}",
                            f"{r[5]:.4f}", r[6], f"{r[7]:.1f}"])
        print(f"  csv: {csvp}")
        all_results[case] = (rows, events, info, res, plots)
        print(f"=== Case {case} ===")
        for tt, m in events:
            print(f"  t={tt:6.2f}s  {m}")
        for k in ["V1", "V2", "V3", "V4", "V5", "V6", "V7", "V8"]:
            ok, evs = res[k]
            print(f"  {k}: {'PASS' if ok else 'FAIL'}  {evs}")
        print(f"  plots: {plots[0]}")
        print(f"         {plots[1]}")
        print(f"         {plots[2]}")
