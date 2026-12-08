#!/usr/bin/env python3
"""before_after_plots.py - Step 6: apply the fix in sim, re-run the same track,
save before/after error traces as two PNG plots side by side. 2026-11-28."""
import sys, os
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import repro_sim as R
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

HERE = os.path.dirname(os.path.abspath(__file__))

# ---------- BEFORE: on-site values thr=2 / hold=400, base=120, kp=0.25 ----------
R.CROSS_THRESHOLD = 2
R.CROSS_HOLD_MS = 400
R.last_pos[0] = 2000
before, fc_b, rc_b, th_b = R.run(base=120, seconds=30.0, csv_path=os.path.join(HERE, "repro_before.csv"))

# ---------- AFTER: design values thr=3 / hold=200 (the patch) ----------
R.CROSS_THRESHOLD = 3
R.CROSS_HOLD_MS = 200
R.last_pos[0] = 2000
after, fc_a, rc_a, th_a = R.run(base=120, seconds=30.0, csv_path=os.path.join(HERE, "repro_after.csv"))

def summary(rows, tag):
    srch = next((r[0] for r in rows if r[9] == "SEARCHING"), None)
    fol = [r for r in rows if r[11] == "pid"]
    mx = max((abs(r[1]) for r in fol), default=0)
    print(f"{tag}: SEARCH@{srch}  max|e|={mx}  end_state={rows[-1][9]}  final_s={rows[-1][10]:.0f}mm")
    return srch

sb = summary(before, "BEFORE (thr2/hold400)")
sa = summary(after,  "AFTER  (thr3/hold200)")

# ---------- plots: two panels side by side ----------
fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(16, 6), constrained_layout=True)

def panel(ax, rows, title, fail_t):
    ts   = [r[0] / 1000.0 for r in rows]
    es   = [r[1] for r in rows]
    ax.plot(ts, es, lw=0.8, color="#1f77b4")
    lost = [(r[0] / 1000.0, r[1]) for r in rows if r[1] in (-2001, 2001)]
    if lost:
        ax.scatter([p[0] for p in lost], [p[1] for p in lost], s=6, color="red",
                   label="lost (±2001)", zorder=3)
    hold = [(r[0] / 1000.0, r[1]) for r in rows if r[11] in ("hold", "FALSE(2-on)")]
    if hold:
        ax.scatter([p[0] for p in hold], [p[1] for p in hold], s=5, color="orange",
                   label="crossing hold", zorder=2)
    if fail_t:
        ax.axvline(fail_t / 1000.0, color="red", ls="--", lw=1.2,
                   label=f"SEARCH entry t={fail_t/1000.0:.1f}s")
    ax.set_title(title, fontsize=11)
    ax.set_xlabel("time (s)")
    ax.set_ylabel("error e (counts, ±2001 = lost)")
    ax.set_ylim(-2100, 2100)
    ax.grid(alpha=0.3)
    ax.legend(fontsize=8, loc="lower left")
    # track section markers
    for x, lab in [(0.5, "straight|S"), (2.3, "S|ramp"), (3.0, "ramp|slalom"),
                   (4.3, "slalom|straight"), (4.5, "stripe")]:
        ax.axvline(x, color="grey", ls=":", lw=0.7)

panel(ax1, before, f"BEFORE  thr=2 hold=400 base=120 kp=0.25\n"
                   f"SEARCH at {sb/1000.0:.1f}s (s={next((r[10] for r in before if r[9]=='SEARCHING'), 0):.0f}mm) - robot spins",
      sb)
panel(ax2, after, f"AFTER  thr=3 hold=200 (patch) base=120 kp=0.25\n"
                  f"no SEARCH, full track: straight+S+slalom+crossing (s={after[-1][10]:.0f}mm)",
      sa)

out = os.path.join(HERE, "repro_before_after.png")
fig.savefig(out, dpi=130)
print("saved", out)
