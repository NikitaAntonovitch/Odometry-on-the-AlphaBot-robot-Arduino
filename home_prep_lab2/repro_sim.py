#!/usr/bin/env python3
"""
repro_sim.py - simulates lab2_stage6_trsensors.ino (current firmware, spin search)
on the lab test track (straight -> gentle curve -> tight slalom -> crossing stripe).
2026-11-28. All controller math ported line-by-line from the sketch; sensor model
calibrated from the real bench data (stage2_test_results.md rows 1-8).

Usage: python repro_sim.py [base] [kp] [kd] [threshold] [hold_ms]
       defaults: 120 0.25 0.05 2 400   (the recorded failing configuration)
"""
import math, os, sys, csv

DT_MS = 20                      # sketch:100 LOOP_PERIOD_MS
SETPOINT = 2000                 # sketch:84
LOST_LIMIT = 2000               # sketch:85
PWM_MAX = 255                   # sketch:98
PWM_MIN = 85                    # sketch:99
DEBOUNCE = 2                    # sketch:130 SEARCH_LOST_DEBOUNCE
ON_LINE_CAL_MIN = 300           # sketch:590
FOUND_NEEDED = 3                # sketch:122 foundReadingsNeeded
SEARCH_TIMEOUT_MS = 3000        # sketch:120
SEARCH_SPIN = 120               # sketch:119
LPF_ALPHA = 0.25                # sketch:157
DT_SCALE = 1000.0 / DT_MS       # sketch:158
SPIN_SCALE = 0.55               # home_prep/simulator.py:45 (mm/s per PWM)

KP, KI, KD = 0.25, 0.0, 0.05    # sketch:135-137 defaults = live values 27.11
BASE = 120                      # user raised 90 -> 120 on the track
CROSS_THRESHOLD = 2             # sketch:35 (ACTIVE on-site value; design was 3)
CROSS_HOLD_MS = 400             # sketch:36 (design was 200)

# ---- bench calibration ----
# slide-test 27.11 (real 'p' output, session 20261127): centre
# cal=162,203,970,151,12 -> e=-254 ; ~15mm off: 713,299,35,164,59 -> e=-1169 ;
# near ch4: 162,203,35,151,950 -> e=+1039 ; background: 143,181,17,166,54.
# Fit: corrected v(d) = BG + (PEAK-BG)*exp(-(d/22mm)^2); a sensor stays >=300
# out to d=25mm -> a line BETWEEN two sensors flags TWO sensors on-line.
BG = 70.0
PEAK = 960.0
SPACING = 30.0
FALL_W = 15.0     # mm, gaussian spot: bench shows strong neighbour bleed-through

def corrected_v(offset_mm):
    """Per-channel corrected value (post 1000-v inversion, white_line=0) for a
    line at offset_mm, calibrated to the real bench numbers above."""
    out = []
    for i in range(5):
        d = abs(offset_mm - (i - 2) * SPACING)
        v = BG + (PEAK - BG) * math.exp(-(d / FALL_W) ** 2)
        out.append(v)
    return out

last_pos = [2000]   # library static last_value (TRSensors.cpp:197)

def read_line(offset_mm):
    """TRSensors.cpp:191-237 port (white_line=0): on_line test >300, average
    over >50, weighted 0..4000, lost = -1/4001 with side memory."""
    vals = corrected_v(offset_mm)
    on_line = any(v > ON_LINE_CAL_MIN for v in vals)
    if not on_line:
        return -1 if last_pos[0] < 2000 else 4001
    avg = sum(v * i * 1000 for i, v in enumerate(vals) if v > 50.0)
    s = sum(v for v in vals if v > 50.0)
    pos = int(avg / s) if s > 0 else last_pos[0]
    last_pos[0] = pos
    return pos

def is_crossing(vals):
    """sketch:591-597 - count corrected values >= 300, compare to threshold."""
    return sum(1 for v in vals if v >= ON_LINE_CAL_MIN) >= CROSS_THRESHOLD

# ---- track: 0-500 straight | 500-1500 gentle S | 1500-2600 slalom |
#           2600-2900 straight | 2900-2955 crossing stripe ----
def track_offset(s):
    """Lab test track, continuous by construction (value AND slope match at
    every boundary). Layout (mm): 0-500 straight | 500-2300 gentle S (ends
    -106) | 2300-3200 recovery ramp -106 -> 0 (cos, slope 0 both ends) |
    3200-4300 tight slalom +-110 (sin, starts at 0 with slope, ends at 0) |
    4300+ straight. Transverse stripe (crossing_at) sits at 4500 on the
    final straight."""
    if s < 500.0:
        return 0.0
    if s < 2300.0:
        x = s - 500.0
        a1 = 150.0 * (1 - math.cos(min(x, 1200.0) / 600.0)) / 2          # right bend
        a2 = 300.0 * (1 - math.cos(max(0.0, min(x - 600.0, 1200.0)) / 600.0)) / 2  # left bend
        return a1 - a2
    if s < 3200.0:
        x = s - 2300.0                       # 900 mm recovery: -106 -> 0
        return -106.0 * (1 + math.cos(math.pi * min(x, 900.0) / 900.0)) / 2
    if s < 4300.0:
        x = s - 3200.0                       # 1100 mm slalom, one period
        return 110.0 * math.sin(2 * math.pi * x / 1100.0)
    return 0.0

def crossing_at(s):
    return 4500.0 <= s < 4555.0   # transverse stripe: 3+ sensors see it

# ---- controller (sketch-verbatim) ----
class Ctrl:
    def __init__(self): self.integral = 0.0; self.filt = 0.0; self.prevf = 0.0; self.seeded = False
    def reset(self): self.integral = 0.0; self.filt = 0.0; self.prevf = 0.0; self.seeded = False
    def step(self, error):
        p = KP * float(error)
        d = 0.0
        if not self.seeded:
            self.filt = float(error); self.prevf = self.filt; self.seeded = True
        else:
            self.filt += LPF_ALPHA * (float(error) - self.filt)
            d = KD * (self.filt - self.prevf) * DT_SCALE
            self.prevf = self.filt
        upre = p + self.integral + d
        if not ((upre >= PWM_MAX and KI * error > 0) or (upre <= -PWM_MAX and KI * error < 0)):
            self.integral += KI * float(error)
            self.integral = max(-1000.0, min(1000.0, self.integral))   # iLimit
        u = int(p + self.integral + d)
        return max(-PWM_MAX, min(PWM_MAX, u))

def apply_correction(u_in, dbg):
    """sketch:440-483 + motor layer 493-514 (current file: long-math dead band)."""
    u = -u_in                                   # sketch:461 SIGN
    u = max(-BASE, min(BASE, u))                # sketch:462-463 saturation clamp
    left, right = BASE + u, BASE - u            # sketch:464-465
    left = max(-PWM_MAX, min(PWM_MAX, left))    # sketch:467-470
    right = max(-PWM_MAX, min(PWM_MAX, right))
    def pin(pwm):                               # deadBandCompensate, (long) math
        if pwm == 0: return 0
        mag = min(abs(pwm), PWM_MAX)
        mapped = PWM_MIN + ((PWM_MAX - PWM_MIN) * mag) // PWM_MAX   # long: no wrap
        return min(mapped, PWM_MAX)
    dbg.update(u=u, L=left, R=right, Lpin=pin(left), Rpin=pin(right))
    return left, right

def run(base=BASE, seconds=5.0, csv_path=None, label=""):
    global BASE
    BASE = base
    ctrl = Ctrl()
    y = 0.0          # lateral offset line-vs-robot (mm, + = line right)
    theta = 0.0      # heading (rad, + = right)
    v = 0.22         # mm/ms forward = 220 mm/s (documented AlphaBot floor speed
                     # at PWM 90-130, simulator.py:185; the losing run is at the
                     # high end of that range)
    s = 0.0
    state = "FOLLOWING"
    lost_run = 0; side = 0; search_t0 = 0; found = 0
    cross_until = -1; last_good_u = 0
    rows = []; false_cross = 0; real_cross = 0
    dbg = {}
    theta_log = []   # (t, theta_deg) for failure analysis

    pin_factor = 165.0 / 255.0   # real pin PWM at base 120 (dead-band map) vs request

    def plant_arc(left_pwm, right_pwm):
        """CROSSING-HOLD plant step: the hold freezes the last wheel pair, so
        integrate the same (L,R) differential the robot was driving. Uses the
        APPLIED differential (vR-vL = 2*u_applied) matching the PID plant's
        yaw(u) - geometry per simulator.py:304-315, W = 120 mm."""
        nonlocal y, theta, s
        u_app = (right_pwm - left_pwm) / 2.0     # applied differential (sketch 464-465)
        yaw = u_app * 0.6 / 120.0                # same rad/s per PWM as PID path
        theta += yaw * DT_MS / 1000.0
        # lateral drift and forward progress identical to the PID plant's structure
        y += math.sin(theta) * v * DT_MS + u_app * 0.15 * DT_MS / 1000.0
        s += math.cos(theta) * v * DT_MS

    for tick in range(int(seconds * 1000 / DT_MS)):
        t = tick * DT_MS
        view = (track_offset(s) - y) / max(0.2, math.cos(theta)) if abs(theta) < 1.2 else 1e6
        pos = read_line(view)
        vals = corrected_v(view)
        e = pos - SETPOINT
        lost = abs(e) > LOST_LIMIT

        if crossing_at(s):
            # transverse stripe: 3 sensors see line simultaneously (sketch 583-589)
            vals = [900.0, 900.0, 900.0, 900.0, 900.0]
        if state == "FOLLOWING":
            lost_run = lost_run + 1 if lost else 0        # sketch:641-642
            if lost_run >= DEBOUNCE:                      # sketch:644
                ctrl.reset(); side = -1 if e < 0 else 1   # sketch:648,652
                state = "SEARCHING"; search_t0 = t; found = 0; lost_run = 0
                rows.append([t, e, 1, ctrl.integral, 0, 0, 0, 0, 0, "SEARCHING", s, "lost"])
                continue
            stripe = crossing_at(s)
            if is_crossing(vals):                         # sketch:669
                fresh = t >= cross_until
                cross_until = t + CROSS_HOLD_MS
                tag = "stripe" if stripe else "FALSE(2-on)"
                if fresh:
                    if stripe: real_cross += 1
                    else: false_cross += 1
                # hold: apply lastGoodU (sketch:681). driveWheels gets the held
                # L/R pair, so the wheel DIFFERENTIAL is frozen -> integrate the
                # same arc the robot was on (plant_arc), NOT a fresh straight step.
                left, right = apply_correction(last_good_u, dbg)
                plant_arc(left, right)
                rows.append([t, e, 0, ctrl.integral, last_good_u, dbg.get('L', 0), dbg.get('R', 0),
                             dbg.get('Lpin', 0), dbg.get('Rpin', 0), "FOLLOWING", s, tag])
                continue
            if t < cross_until:                           # sketch:684 hold window
                left, right = apply_correction(last_good_u, dbg)
                plant_arc(left, right)
                rows.append([t, e, 0, ctrl.integral, last_good_u, dbg.get('L', 0), dbg.get('R', 0),
                             dbg.get('Lpin', 0), dbg.get('Rpin', 0), "FOLLOWING", s, "hold"])
                continue
            u = ctrl.step(e)                              # sketch:694
            last_good_u = u                               # sketch:696
            apply_correction(u, dbg)
            rows.append([t, e, 0, ctrl.integral, u, dbg['L'], dbg['R'], dbg['Lpin'], dbg['Rpin'],
                         "FOLLOWING", s, "pid"])
            theta_log.append((t, math.degrees(theta)))
            # plant (simulator.py:273-278): correction authority 0.6 mm/s per PWM.
            # NOTE this is the yaw-integrating plant: u rotates theta AND drifts y.
            yaw = u * 0.6 / 120.0                    # rad/s per PWM (W=120 mm)
            theta += yaw * DT_MS / 1000.0
            y += math.sin(theta) * v * DT_MS + u * 0.15 * DT_MS / 1000.0
            s += math.cos(theta) * v * DT_MS
        else:  # SEARCHING, spin variant (sketch:700-753 + 628-629)
            if not lost:
                found += 1
                if found >= FOUND_NEEDED:                 # sketch:709
                    ctrl.reset(); state = "FOLLOWING"
                    cross_until = -1; last_good_u = 0
                    rows.append([t, e, 0, ctrl.integral, 0, 0, 0, 0, 0, "FOLLOWING", s, "refound"])
                    continue
                rows.append([t, e, 0, ctrl.integral, 0, 0, 0, 0, 0, "SEARCHING", s, "found++"])
                continue
            found = 0
            if t - search_t0 > SEARCH_TIMEOUT_MS:         # sketch:735
                rows.append([t, e, 0, ctrl.integral, 0, 0, 0, 0, 0, "SEARCHING", s, "TIMEOUT"])
                continue
            # spin: side>0 -> L=+120 R=-120 ; side<0 -> L=-120 R=+120 (sketch:628-629)
            left = SEARCH_SPIN if side > 0 else -SEARCH_SPIN
            right = -SEARCH_SPIN if side > 0 else SEARCH_SPIN
            rows.append([t, e, 0, ctrl.integral, 0, left, right, 0, 0, "SEARCHING", s, "spin"])
            # spin plant (simulator.py:296,317): rotate + slight lateral drift
            theta += side * (SEARCH_SPIN * SPIN_SCALE / 60.0) * DT_MS / 1000.0
            y += side * SEARCH_SPIN * SPIN_SCALE * DT_MS / 1000.0 * 0.5
        if s > 6000.0: break

    if csv_path:
        with open(csv_path, "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(["t_ms,e,lost,integral,u,L_req,R_req,L_pin,R_pin,state,s_mm,tag"])
            for r in rows: w.writerow(",".join(str(x) for x in r))
    return rows, false_cross, real_cross, theta_log

def failure_report(rows, label):
    """First entry into SEARCHING + 20 samples around it."""
    fi = next((i for i, r in enumerate(rows) if r[9] == "SEARCHING"), None)
    print(f"\n--- {label}: first SEARCHING entry ---")
    if fi is None:
        print("never lost the line in the run")
        return None
    r = rows[fi]
    print(f"t={r[0]} ms  s={r[10]:.0f} mm  e={r[1]}  ({r[11]})")
    lo = max(0, fi - 20); hi = min(len(rows), fi + 21)
    print(f"{'t':>6} {'e':>6} {'int':>6} {'u':>5} {'L':>5} {'R':>5} {'Lpin':>5} {'Rpin':>5} {'state':>10} {'s':>6}  tag")
    for r in rows[lo:hi]:
        print(f"{r[0]:>6} {r[1]:>6} {r[3]:>6.0f} {r[4]:>5} {r[5]:>5} {r[6]:>5} {r[7]:>5} {r[8]:>5} {r[9]:>10} {r[10]:>6.0f}  {r[11]}")
    return fi

if __name__ == "__main__":
    a = sys.argv[1:]
    base = int(a[0]) if len(a) > 0 else 120
    if len(a) > 2: globals()["KD"] = float(a[2])
    if len(a) > 3: globals()["CROSS_THRESHOLD"] = int(a[3])
    if len(a) > 4: globals()["CROSS_HOLD_MS"] = int(a[4])
    rows, fc, rc, thlog = run(base=base, seconds=5.0,
                       csv_path=os.path.join(os.path.dirname(__file__), "repro_before.csv"))
    print(f"RUN base={base} kp={KP} kd={KD} crossThr={CROSS_THRESHOLD} crossHold={CROSS_HOLD_MS}")
    print(f"false crossings (2 sensors on, no stripe): {fc}   real stripe crossings: {rc}")
    print(f"rows={len(rows)}  final s={rows[-1][10]:.0f} mm")
    failure_report(rows, "BEFORE fix")
