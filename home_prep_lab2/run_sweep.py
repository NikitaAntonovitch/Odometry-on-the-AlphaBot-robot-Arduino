#!/usr/bin/env python3
"""run_sweep.py - the 26-run verification sweep (Phases A-E) per the verification
prompt. Writes results to stdout in markdown table form and saves sim CSVs.

Behaviour classification note (learned from the first sweep): on a curving track a
LOW kp robot LAGS with a large one-sided error (|e| up to 900, zero sign flips),
while oscillation = the error SIGN flipping side to side. So oscillation is
detected via significant sign flips (|e|>50 on both sides), lag via |e|>300 rows.
"""
import simulator as S

OUT = "."


def run(**kw):
    return S.run_sim(csv_dir=OUT, quiet=True, **kw)


def classify(path, completed):
    """Behaviour class from the error series."""
    es = [int(l.split(',')[1]) for l in open(path)
          if not l.startswith('#') and int(l.split(',')[0]) >= 0]
    flips = sum(1 for a, b in zip(es, es[1:])
                if (a > 0) != (b > 0) and abs(a) > 50 and abs(b) > 50)
    lag_rows = sum(1 for e in es if abs(e) > 300)
    if not completed:
        return "LOST"
    if flips >= 3:
        return "follows, OSCILLATES (sign flips=%d)" % flips
    if lag_rows > 100:
        return "follows, lags the curve (|e|>300 for %d rows)" % lag_rows
    return "follows cleanly (flips=%d)" % flips


def sign_flips(path):
    es = [int(l.split(',')[1]) for l in open(path)
          if not l.startswith('#') and int(l.split(',')[0]) >= 0]
    return sum(1 for a, b in zip(es, es[1:])
               if (a > 0) != (b > 0) and abs(a) > 50 and abs(b) > 50)


# ============ Phase A - P alone, gentle_curve (8 runs) ============
print("## Phase A - P alone, gentle_curve (8 runs)")
print("| kp | max_error | completed | lost_ticks | Behaviour |")
print("|----|-----------|-----------|------------|-----------|")
A = {}
for kp in [0.1, 0.2, 0.3, 0.5, 0.7, 1.0, 1.5, 2.0]:
    r = run(kp=kp, ki=0.0, kd=0.0, track="gentle_curve")
    A[kp] = r
    beh = classify(r["csv"], r["completed"])
    print(f"| {kp} | {r['max_error']} | {r['completed']} | {r['lost_ticks']} | {beh} |")

osc_kp = None
for kp in sorted(A):
    if "OSCILLATES" in classify(A[kp]["csv"], A[kp]["completed"]):
        osc_kp = kp
        break
fail_kp = None
for kp in sorted(A):
    if not A[kp]["completed"]:
        fail_kp = kp
        break
print(f"\nP oscillation threshold: kp = {osc_kp}")
print(f"P failure threshold: kp = {fail_kp}")
if osc_kp:
    kp_backoff = round(osc_kp * 0.7, 2)
else:
    # nothing oscillates in-grid (sim plant gentler than the real robot):
    # take the smallest kp that follows without sustained lag
    lag_free = [kp for kp in sorted(A)
                if "lags" not in classify(A[kp]["csv"], A[kp]["completed"])]
    kp_backoff = min(lag_free) if lag_free else 0.5
print(f"Backed-off starting kp: {kp_backoff}")

# ============ Phase B - D added, slalom (5 runs) ============
print("\n## Phase B - D added, slalom (5 runs)")
print("| kd | max_error | lost_ticks | completed |")
print("|----|-----------|------------|-----------|")
B = {}
for kd in [0.0, 0.5, 1.0, 2.0, 5.0]:
    r = run(kp=kp_backoff, ki=0.0, kd=kd, track="slalom")
    B[kd] = r
    print(f"| {kd} | {r['max_error']} | {r['lost_ticks']} | {r['completed']} |")
kd_noise = None
prev = None
for kd in sorted(B):
    if prev is not None and B[kd]["max_error"] > prev:
        kd_noise = kd
        break
    prev = B[kd]["max_error"]
kd_chosen = kd_noise if kd_noise else max(B)
print(f"\nD noise limit: kd = {kd_noise}")
print(f"Chosen kd: {kd_chosen}")

# ============ Phase C - P re-tuned with chosen D (8 runs) ============
print("\n## Phase C - P re-tuned with chosen D, gentle_curve (8 runs)")
print("| kp | max_error | completed |")
print("|----|-----------|-----------|")
C = {}
for kp in [0.1, 0.2, 0.3, 0.5, 0.7, 1.0, 1.5, 2.0]:
    r = run(kp=kp, ki=0.0, kd=kd_chosen, track="gentle_curve")
    C[kp] = r
    print(f"| {kp} | {r['max_error']} | {r['completed']} |")
osc_kp2 = None
for kp in sorted(C):
    if sign_flips(C[kp]["csv"]) >= 3:
        osc_kp2 = kp
        break
if osc_kp2:
    kp_final = round(osc_kp2 * 0.7, 2)
else:
    kp_final = max(kp for kp in sorted(C) if C[kp]["completed"])
print(f"\nNew P oscillation threshold: kp = {osc_kp2}")
print(f"Final kp: {kp_final}")

# ============ Phase D - I tried (4 runs) ============
print("\n## Phase D - I tried, with_crossing (4 runs)")
print("| ki | max_error | completed | lost_ticks | Notes |")
print("|----|-----------|-----------|------------|-------|")
D = {}
for ki in [0.0, 0.001, 0.005, 0.01]:
    r = run(kp=kp_final, ki=ki, kd=kd_chosen, track="with_crossing")
    D[ki] = r
    note = "baseline" if ki == 0.0 else ("improves" if r["max_error"] < D[0.0]["max_error"] else "no improvement")
    print(f"| {ki} | {r['max_error']} | {r['completed']} | {r['lost_ticks']} | {note} |")
ki_improves = any(D[k]["max_error"] < D[0.0]["max_error"] for k in D if k > 0)
ki_final = min((k for k in D if k > 0 and D[k]["max_error"] < D[0.0]["max_error"]), default=0.0)
print(f"\nki improves long-curve behaviour: {'yes' if ki_improves else 'no'}")
print(f"Final ki: {ki_final}")

# ============ Phase E - crossing track, final settings (1 run) ============
print("\n## Phase E - crossing track, final settings (1 run)")
rE = run(kp=kp_final, ki=ki_final, kd=kd_chosen, track="with_crossing")
print(f"completed: {rE['completed']}")
print(f"crossing_ticks: {rE['crossing_ticks']}")
print(f"Conclusion: {'crossing handled' if rE['completed'] and rE['crossing_ticks'] > 0 else 'NOT handled'}")

print(f"\nFinal config: kp={kp_final} ki={ki_final} kd={kd_chosen}")
print(f"E-run csv (final PID): {rE['csv']}")
print(f"B-run csv (final PD on slalom): {B[kd_chosen]['csv']}")
if osc_kp:
    rA = run(kp=osc_kp, ki=0.0, kd=0.0, track="gentle_curve")
    print(f"A-run csv (P at oscillation): {rA['csv']}")
else:
    print(f"A-run csv (P, low-kp lag reference): {A[0.1]['csv']}")
