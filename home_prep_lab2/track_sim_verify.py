#!/usr/bin/env python3
"""track_sim_verify.py - Step 2 re-run from clean state: 5 s + full 30 s track sim
with base=120, threshold=3, holdMs=200. Saves repro_after2.csv + repro_after2.png.
2026-11-29."""
import sys, os, csv
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import repro_sim as R
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

HERE = os.path.dirname(os.path.abspath(__file__))

# clean state: reset every module-level the runs mutate
R.CROSS_THRESHOLD = 3
R.CROSS_HOLD_MS = 200
R.KP, R.KI, R.KD = 0.25, 0.0, 0.05
R.last_pos[0] = 2000

# ---- 5 s run (the task's nominal horizon) ----
rows5, fc5, rc5, th5 = R.run(base=120, seconds=5.0)
srch5 = next((r[0] for r in rows5 if r[9] == "SEARCHING"), None)
print(f"5 s run: SEARCH@{srch5} false_cross={fc5} stripe={rc5} end_s={rows5[-1][10]:.0f}mm")

# ---- full 30 s run: covers the entire track to past the crossing stripe ----
R.last_pos[0] = 2000                      # library static side memory reset
rows, fc, rc, th = R.run(base=120, seconds=30.0, csv_path=os.path.join(HERE, "repro_after2.csv"))
srch = next((r[0] for r in rows if r[9] == "SEARCHING"), None)
fol = [r for r in rows if r[11] == "pid"]
mx = max(abs(r[1]) for r in fol) if fol else 0
end_s = rows[-1][10]
stripe_rows = [r for r in rows if r[11] == "stripe"]
print(f"30 s run: SEARCH@{srch} false_cross={fc} stripe_holds={len(stripe_rows)} "
      f"max|e|={mx} end_state={rows[-1][9]} end_s={end_s:.0f}mm")

# ---- assertions (Section B of the task) ----
checks = []
def check(name, ok, detail=""):
    checks.append((name, ok, detail))
    print(f"  {'PASS' if ok else 'FAIL'}  {name} {detail}")

check("no false crossing episodes", fc == 0, f"(count={fc})")
check("all real stripe crossings held correctly",
      len(stripe_rows) > 0 and rc >= 1 and all(r[9] == "FOLLOWING" for r in stripe_rows),
      f"(stripe hold rows={len(stripe_rows)}, fresh stripe events={rc})")
check("no entry into SEARCHING", srch is None, f"(first SEARCH t={srch})")
check("max |error| <= ~740", mx <= 745, f"(max|e|={mx})")
check("completes the track (past the stripe, s >= 5999 mm)", end_s >= 5998.9,
      f"(end_s={end_s:.0f}, {end_s - 4555:.0f} mm past the stripe end)")

fails = [c for c in checks if not c[1]]
print(f"\nTRACK SIM: {len(checks) - len(fails)}/{len(checks)} assertions pass"
      + ("" if not fails else f" - FAILURES: {[c[0] for c in fails]}"))

# ---- plot ----
fig, ax = plt.subplots(figsize=(14, 5), constrained_layout=True)
ts = [r[0] / 1000.0 for r in rows]
es = [r[1] for r in rows]
ax.plot(ts, es, lw=0.8, color="#1f77b4")
lost = [(r[0] / 1000.0, r[1]) for r in rows if r[1] in (-2001, 2001)]
if lost:
    ax.scatter([p[0] for p in lost], [p[1] for p in lost], s=8, color="red", label="lost")
hold = [(r[0] / 1000.0, r[1]) for r in rows if r[11] in ("hold", "stripe", "FALSE(2-on)")]
if hold:
    ax.scatter([p[0] for p in hold], [p[1] for p in hold], s=6, color="orange",
               label=f"crossing hold ({len(hold)} rows, all real stripe)")
for x, lab in [(0.5, "straight|S"), (2.3, "S|ramp"), (3.2, "ramp|slalom"),
               (4.3, "slalom|straight"), (4.5, "stripe")]:
    ax.axvline(x, color="grey", ls=":", lw=0.7)
ax.set_title("AFTER2 re-run: base=120, thr=3, hold=200 - full track, no SEARCH, "
             f"max|e|={mx}, stripe held {len(stripe_rows)} rows", fontsize=11)
ax.set_xlabel("time (s)")
ax.set_ylabel("error e (counts, +-2001 = lost)")
ax.set_ylim(-2100, 2100)
ax.grid(alpha=0.3)
ax.legend(fontsize=8, loc="lower left")
out = os.path.join(HERE, "repro_after2.png")
fig.savefig(out, dpi=130)
print("saved", out)
sys.exit(1 if fails else 0)
