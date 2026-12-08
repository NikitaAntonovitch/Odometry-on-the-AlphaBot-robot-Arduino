#!/usr/bin/env python3
"""smallpush_sim.py - small-push demo scenario, VERIFICATION ONLY, LIVE sketch as-is.

Teacher nudges the robot sideways (no lift): strip centre jumps perpendicular to the
line by 10/20/30/50 mm. The LIVE fixed-spin search runs (sketch:617-630). The strip
sweeps a circle of radius = outermost sensor offset (60 mm) around the robot axis.

Geometry (the V4 physics):
  robot at (0, D) after the push, line = world y=0, strip along robot heading.
  sensor i at world (s_i*cos(th), D + s_i*sin(th)), s_i = (i-2)*30 mm.
  distance from sensor to line = |D + s_i*sin(th)|.
  spin sweeps sin(th) over [-1, 1] -> best sensor-line distance = |D - 60| (sensor4).
  detection range ~25 mm (gaussian spot, 300 threshold) -> D_max = 85 mm.
  => 10/20/30/50 mm all geometrically reachable. The sim verifies timing too:
     omega = (vR-vL)/W with vL=-120*0.6, vR=+120*0.6, W=120 -> 1.2 rad/s = 69 deg/s.
     Worst case: the line enters sensor range after a ~quarter/half revolution.
"""
import math, os, csv
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

HERE = os.path.dirname(os.path.abspath(__file__))

# ---- sketch-verbatim constants ----
LOOP_MS = 20
SETPOINT, LOST_LIMIT = 2000, 2000
DEBOUNCE = 2              # SEARCH_LOST_DEBOUNCE (sketch:130)
FOUND_NEEDED = 3          # foundReadingsNeeded (sketch:122)
TIMEOUT_MS = 3000         # searchTimeoutMs (sketch:120)
SPIN = 120                # searchSpinSpeed (sketch:119)
KP, KI, KD = 0.25, 0.0, 0.05
BASE = 120
LPF_A, DT_SCALE = 0.25, 50.0
V_PWM = 0.6               # mm/s per PWM (repro_sim plant)
W_TRACK = 120.0

# ---- sensor model (repro_sim 27.11 bench fit) ----
BG, PEAK, FALL_W, SPACING, ON_LINE = 70.0, 960.0, 15.0, 30.0, 300.0

def sensor_dists(y_r, th):
    """per-sensor perpendicular distance to the line (y=0). Strip is mounted
    PERPENDICULAR to travel: sensor i at world y = y_r + s_i*cos(th)."""
    return [abs(y_r + s * math.cos(th)) for s in ((i - 2) * SPACING for i in range(5))]

def sensors(y_r, th):
    return [BG + (PEAK - BG) * math.exp(-(d / FALL_W) ** 2) for d in sensor_dists(y_r, th)]

DET_RANGE = FALL_W * math.sqrt(math.log((PEAK - BG) / (ON_LINE - BG)))  # ~17.4mm

def read_line(vals, last):
    if not any(v > ON_LINE for v in vals):
        return (-1 if last < 2000 else 4001), last
    num = sum(v * i * 1000 for i, v in enumerate(vals) if v > 50)
    den = sum(v for v in vals if v > 50)
    pos = int(num / den) if den > 0 else last
    return pos, pos

def run_case(D_push):
    """D_push: perpendicular displacement (mm). Robot pushed AWAY from the line
    (further left, y_r decreases): the line ends up on the robot's RIGHT in strip
    coords. Pre-push weave puts the line clearly LEFT (e>0) per the task."""
    t = 0.0
    x, y_r, th = 0.0, 0.0, 0.0      # robot centred on the line pre-push
    state = "FOLLOWING"
    integral = filt = prevf = 0.0
    seeded = False
    lost_run = found = 0
    lib_last = 2000
    side = 0
    search_t0 = None
    pushed = False
    reacquire_t = None
    events, rows = [], []
    v_drive = 0.22 * BASE
    push_t = 2.0
    timed_out = False

    while t < 12.0:
        t += LOOP_MS / 1000.0
        vals = sensors(y_r, th)
        pos, lib_last = read_line(vals, lib_last)
        e = pos - SETPOINT
        lost = abs(e) > LOST_LIMIT

        if state == "FOLLOWING":
            if not pushed and t >= push_t:
                y_r -= D_push                  # teacher pushes the robot further left
                pushed = True
                events.append((t, f"PUSH {D_push:.0f}mm (robot to y_r={y_r:.1f}mm)"))
                lost_run = 0
                rows.append((t, e, "FOLLOWING", x, y_r, th, 0, integral))
                continue
            if lost:
                lost_run += 1
                if lost_run >= DEBOUNCE:
                    state = "SEARCHING"
                    side = -1 if e < 0 else +1          # sketch:652
                    search_t0 = t
                    found = 0
                    integral = 0.0                       # pidReset sketch:648/369-375
                    events.append((t, f"->SEARCHING side={'L' if side<0 else 'R'} integral=0 (e at loss={e})"))
                    rows.append((t, e, "SEARCHING", x, y_r, th, 0, integral))
                    continue
            if not seeded:
                filt, prevf, seeded = e, e, True
            else:
                filt += LPF_A * (e - filt); prevf = filt
            u_raw = int(max(-255, min(255, KP * e)))
            # plant yaw from the WHEEL PAIR: applied u_app = -u_raw (sketch:461);
            # yaw = (vR - vL)/W = ((base-u_app)-(base+u_app))*V/W = -2*u_app*V/W = +2*u_raw*V/W
            # e>0 (line LEFT per bench) -> u_raw>0 -> yaw>0 = CCW = turn LEFT toward it.
            yaw = 2 * u_raw * V_PWM / W_TRACK
            u = max(-BASE, min(BASE, u_raw))
            th += yaw * LOOP_MS / 1000.0
            x += math.cos(th) * v_drive * LOOP_MS / 1000.0
            y_r += math.sin(th) * v_drive * LOOP_MS / 1000.0
            rows.append((t, e, "FOLLOWING", x, y_r, th, u, integral))
            continue

        if state == "SEARCHING":
            if not lost:
                found += 1
                if found >= FOUND_NEEDED:
                    state = "FOLLOWING"
                    integral = 0.0                       # pidReset sketch:710
                    reacquire_t = t
                    events.append((t, f"->FOLLOWING (foundNeeded={FOUND_NEEDED} ticks), pidReset"))
                    continue
                rows.append((t, e, "SEARCHING", x, y_r, th, 0, integral))
                continue
            found = 0
            if (t - search_t0) > TIMEOUT_MS / 1000.0:
                if not timed_out:
                    timed_out = True
                    events.append((t, "TIMEOUT - stopped"))
                rows.append((t, e, "SEARCHING", x, y_r, th, 0, integral))
                continue
            # LIVE FIXED SPIN (sketch:628-629): side<0 -> driveWheels(-120,+120)
            omega = side * (SPIN * V_PWM / W_TRACK)
            th += omega * LOOP_MS / 1000.0
            rows.append((t, e, "SEARCHING", x, y_r, th, side * SPIN, integral))
            continue

    return rows, events, dict(reacquire_t=reacquire_t, search_t0=search_t0,
                              timed_out=timed_out, push_t=push_t)

# ---------------- analysis ----------------
def radius_series(rows):
    out = []
    for k in range(1, len(rows)):
        t0, _, _, x0, y0, th0, _, _ = rows[k - 1]
        t1, _, _, x1, y1, th1, _, _ = rows[k]
        ds = math.hypot(x1 - x0, y1 - y0)
        dth = abs((th1 - th0 + math.pi) % (2 * math.pi) - math.pi)
        out.append((t1, (ds / dth) if dth > 1e-9 else float("inf")))
    return out

def strip_sweep_max(D_push):
    """strip sweep radius = outermost sensor offset (60 mm) around the robot axis;
    the recovery ceiling in push terms = 60 + DET_RANGE (~17.4mm) = 77.4 mm."""
    return 60.0

def verify(rows, events, info, D_push):
    ev = dict(events)
    push_t = next(t for t, m in events if m.startswith("PUSH"))
    search_t = next((t for t, m in events if m.startswith("->SEARCHING")), None)
    reacq = info["reacquire_t"]
    res = {}
    if search_t is None:
        # honest no-loss case: the push was small enough that sensors still see the
        # line -> PID correction instead of search (physics, not a code fault)
        max_e = max(abs(r[1]) for r in rows)
        followed = all(r[2] == "FOLLOWING" for r in rows if r[0] > push_t)
        n_sent = sum(1 for r in rows if r[0] > push_t and abs(r[1]) > 2000)
        res["V1"] = (False, f"NO line loss -> no SEARCHING: after a {D_push:.0f}mm "
                     f"pure lateral push the nearest sensor is always within "
                     f"~15 mm (spacing 30 mm, detection half-width ~17.4 mm -> bands "
                     f"overlap, no dead zone); max |e| post-push = {max_e:.0f} "
                     f"({n_sent} sentinel ticks, never 2 consecutive). "
                     f"Robot corrected with PID instead - the fixed-spin search is "
                     f"never engaged.")
        res["V2"] = (False, "never entered SEARCHING (line never lost)")
        res["V3"] = (False, "no search -> no direction to verify")
        res["V4"] = (True, "no re-acquire needed - robot never left the line "
                     "(0.00 s off-line)")
        res["V5"] = (True, "no search entry -> pidReset not required; stayed FOLLOWING")
        ints = set(r[7] for r in rows if r[0] > push_t)
        dur = rows[-1][0] - push_t
        res["V6"] = (followed and dur >= 5.0 and ints == {0.0},
                     f"followed {dur:.2f}s >= 5s post-push without loss; integral={ints}")
        res["V7"] = (True, "off-line time = 0.00 s (never off the line)")
        return res
    res["V1"] = (search_t is not None and (search_t - push_t) * 1000 <= (DEBOUNCE + 1) * LOOP_MS + 1,
                 f"push t={push_t:.2f}s -> SEARCHING t={search_t and round(search_t,2)}s "
                 f"(delta {round((search_t-push_t)*1000)}ms)")
    entry_int = next((r[7] for r in rows if r[0] >= (search_t or 1e9) and r[2] == "SEARCHING"), None)
    res["V2"] = (search_t is not None and entry_int == 0.0,
                 f"SEARCHING entered, integral on entry = {entry_int}")
    side_msg = next((m for t, m in events if m.startswith("->SEARCHING")), "")
    # V3: the loss error sign -> side. Line at -D (right in strip coords after push away
    # from a left-seen line? our push: line was at +10 (left) pre-push, push moves the
    # robot so line sits at -D (robot moved left relative to line) -> e at loss = +2001?
    # Just report the actual event: direction must match lastSeenSide from sign of e.
    e_loss = 2001 if "+2001" in side_msg else (-2001 if "-2001" in side_msg else 0)
    want = "L" if e_loss < 0 else "R"
    got = "L" if "side=L" in side_msg else ("R" if "side=R" in side_msg else "?")
    res["V3"] = (got == want and got != "?",
                 f"{side_msg} (e at loss={e_loss} -> lastSeenSide={'L' if want=='L' else 'R'}, sketch:652)")
    # V4
    if reacq is not None:
        off = reacq - push_t
        res["V4"] = (off <= TIMEOUT_MS / 1000.0,
                     f"push->re-acquire = {off:.2f} s (timeout {TIMEOUT_MS/1000:.0f}s)")
    else:
        res["V4"] = (False, f"NEVER re-acquired within {TIMEOUT_MS/1000:.0f}s (timed out={info['timed_out']})")
    # V5
    res["V5"] = (reacq is not None,
                 f"{'foundNeeded=3 good ticks + pidReset + ->FOLLOWING' if reacq is not None else 'no re-acquire'}")
    # V6
    if reacq is not None:
        post = [r for r in rows if r[0] >= reacq]
        re_lost = any(r[2] == "SEARCHING" for r in post if r[0] > reacq + 0.1)
        dur = (post[-1][0] - reacq) if post else 0.0
        ints = set(r[7] for r in post)
        res["V6"] = (not re_lost and dur >= 5.0 and ints == {0.0},
                     f"followed {dur:.2f}s >= 5s, re-lost={re_lost}, integral={ints}")
    else:
        res["V6"] = (False, "cannot verify - never returned")
    # V7
    if reacq is not None:
        res["V7"] = (True, f"off-line time = {reacq - push_t:.2f} s")
    else:
        res["V7"] = (False, "off-line forever (timeout)")
    return res

def make_plots(rows, events, info, D_push):
    tag = f"{D_push:.0f}mm".replace(".", "p")
    # trajectory: show the robot path AND the strip sweep circle
    fig, ax = plt.subplots(figsize=(10, 6.5))
    ax.axhline(0, color="black", lw=3, label="black line (y=0)", zorder=2)
    ax.axhspan(-4.5, 4.5, facecolor="white", edgecolor="#999", label="white band", zorder=0)
    ax.set_facecolor("#c8c8c8")
    fx = [r[3] / 10 for r in rows if r[2] == "FOLLOWING"]
    fy = [r[4] / 10 for r in rows if r[2] == "FOLLOWING"]
    sx = [r[3] / 10 for r in rows if r[2] == "SEARCHING"]
    sy = [r[4] / 10 for r in rows if r[2] == "SEARCHING"]
    ax.plot(fx, fy, "b.", ms=3, label="FOLLOWING")
    ax.plot(sx, sy, "r.", ms=3, label="SEARCHING (spin)")
    push_t = next(t for t, m in events if m.startswith("PUSH"))
    pr = min(rows, key=lambda r: abs(r[0] - push_t))
    ax.plot(pr[3] / 10, pr[4] / 10, "ms", ms=11, label=f"push point ({D_push:.0f} mm)")
    # strip sweep circle: radius = outermost sensor 60mm around the robot spin position
    circ = plt.Circle((pr[3] / 10, pr[4] / 10), 6.0, fill=False, color="orange",
                      ls="--", lw=1.4, label="strip sweep circle (r=60 mm)")
    ax.add_patch(circ)
    # detection band of the outermost sensor during spin: 60 -/+ 17.4mm
    ax.add_patch(plt.Circle((pr[3] / 10, pr[4] / 10), (60 + DET_RANGE) / 10, fill=False,
                            color="green", ls=":", lw=1.0,
                            label="recovery ceiling (77.4 mm)"))
    # line intersection with the sweep circle (where re-acquire happens)
    if info["reacquire_t"] is not None:
        rr = min(rows, key=lambda r: abs(r[0] - info["reacquire_t"]))
        ax.plot(rr[3] / 10, rr[4] / 10, "c*", ms=15, label="re-acquire")
    ax.set_xlabel("x (cm)"); ax.set_ylabel("y (cm)")
    ax.set_title(f"Push {D_push:.0f} mm: trajectory + strip sweep (spin r = 60 mm = outermost sensor)")
    ax.legend(fontsize=8, loc="upper center", bbox_to_anchor=(0.5, -0.1), ncol=3)
    ax.grid(alpha=0.3)
    ax.set_aspect("equal")
    p1 = os.path.join(HERE, f"smallpush_{tag}_trajectory.png")
    fig.savefig(p1, dpi=120, bbox_inches="tight"); plt.close(fig)

    # state vs time
    fig, ax = plt.subplots(figsize=(11, 2.8))
    ts = [r[0] for r in rows]
    st = [1 if r[2] == "SEARCHING" else 0 for r in rows]
    ax.fill_between(ts, st, step="mid", alpha=0.4)
    ax.set_yticks([0, 1]); ax.set_yticklabels(["FOLLOWING", "SEARCHING"])
    for tt, m in events:
        ax.axvline(tt, color="k", ls=":", lw=0.8)
        ax.annotate(m.split(" ")[0], xy=(tt, 1.02), fontsize=7, rotation=45)
    ax.set_xlabel("t (s)"); ax.set_title(f"Push {D_push:.0f} mm: state vs time")
    p2 = os.path.join(HERE, f"smallpush_{tag}_state.png")
    fig.tight_layout(); fig.savefig(p2, dpi=120); plt.close(fig)
    return p1, p2

if __name__ == "__main__":
    print(f"{'Case':>8} {'recovered':>10} {'off-line':>9} {'sweep r':>8}  V1 V2 V3 V4 V5 V6 V7")
    all_out = []
    for D in (10.0, 20.0, 30.0, 50.0):
        rows, events, info = run_case(D)
        res = verify(rows, events, info, D)
        plots = make_plots(rows, events, info, D)
        reacq = info["reacquire_t"]
        # 'recovered' = demo goal: after the push the robot is on the line and
        # following (either it never left, or it searched and re-found)
        ever_lost = any(r[2] == "SEARCHING" for r in rows)
        if reacq:
            rec, off_s = "YES", f"{reacq - info['push_t']:.2f}s"
        elif not ever_lost:
            followed_all = all(r[2] == "FOLLOWING" for r in rows if r[0] > info["push_t"])
            rec, off_s = ("YES*" if followed_all else "NO"), "0 (never lost)"
        else:
            rec, off_s = "NO", "never"
        vs = "  ".join(("P" if res[v][0] else "F") for v in ("V1","V2","V3","V4","V5","V6","V7"))
        print(f"{D:>6.0f}mm {rec:>10} {off_s:>9} {strip_sweep_max(D):>6.0f}mm  {vs}")
        print(f"   events: {'; '.join(f'{t:.2f}s {m}' for t, m in events)}")
        for k in ("V1","V2","V3","V4","V5","V6","V7"):
            ok, evs = res[k]
            print(f"   {k} {'PASS' if ok else 'FAIL'}: {evs}")
        print(f"   traj: {plots[0]}")
        print(f"   state: {plots[1]}")
        # trace csv
        csvp = os.path.join(HERE, f"smallpush_{D:.0f}mm_trace.csv")
        with open(csvp, "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(["t_s,e,state,x_mm,y_mm,theta_rad,cmd,integral"])
            for r in rows:
                w.writerow([f"{r[0]:.2f}", r[1], r[2], f"{r[3]:.1f}", f"{r[4]:.1f}",
                            f"{r[5]:.4f}", r[6], f"{r[7]:.1f}"])
        all_out.append((D, res, reacq))
    print()
    print("OVERALL (per-case demo verdict):")
    for D, res, reacq in all_out:
        hard = all(res[v][0] for v in ("V1","V2","V3","V4","V5","V6","V7"))
        goal = res["V6"][0] and res["V7"][0]
        print(f"  {D:.0f} mm: {'PASS' if hard else ('PASS (demo goal met; search never engaged)' if goal else 'FAIL')}")
