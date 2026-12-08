#!/usr/bin/env python3
"""
plot_trace.py - plot trace CSVs from the robot's D dump or simulator.py.
Rows: t,e,u,L,R[,state]; header starts with '#'. Sentinels t=-1 (lost line),
t=-2 (crossing) are marked as vertical lines, not data points.

Usage:
    python3 plot_trace.py trace_p_oscillate.csv trace_pd.csv trace_pid_final.csv
    python3 plot_trace.py sim_slalom_0p5_0p0_1p0.csv
Stats per file: rows, lost_count, crossing_count, max_abs_e, mean_abs_e,
oscillation_amplitude (max-min over last 50 data rows), decay_time (rows until |e|<200).
Only stdlib + matplotlib. Saves home_prep/plot_<basename>.png per file (multi-file
input produces one combined overlay PNG too).
"""
import os
import sys
import csv
import matplotlib
matplotlib.use("Agg")  # headless-safe; plt.show() still opens a window if GUI exists
import matplotlib.pyplot as plt


def load(path):
    """Return (rows, ncols) where rows = list of dicts; sentinels flagged."""
    rows = []
    with open(path) as f:
        for ln in f:
            ln = ln.strip()
            if not ln or ln.startswith("#"):
                continue
            parts = ln.split(",")
            if len(parts) >= 5:
                t, e, u = int(parts[0]), int(parts[1]), int(parts[2])
                st = int(parts[5]) if len(parts) >= 6 else 0
                rows.append({"t": t, "e": e, "u": u, "state": st})
    return rows


def stats(rows):
    data = [r for r in rows if r["t"] >= 0]
    lost = sum(1 for r in rows if r["t"] == -1)
    cross = sum(1 for r in rows if r["t"] == -2)
    es = [abs(r["e"]) for r in data]
    tail = [r["e"] for r in data[-50:]]
    osc_amp = (max(tail) - min(tail)) if tail else 0
    decay = None
    for i in range(len(data)):
        if all(abs(r["e"]) < 200 for r in data[i:]):
            decay = i
            break
    return {
        "rows": len(rows), "data": len(data), "lost": lost, "cross": cross,
        "max_abs_e": max(es) if es else 0,
        "mean_abs_e": (sum(es) / len(es)) if es else 0,
        "osc_amp": osc_amp, "decay": decay,
    }


def plot_file(ax_e, ax_u, rows, label, color=None, state_colors=True):
    data = [r for r in rows if r["t"] >= 0]
    x = range(len(data))
    if state_colors and data and "state" in data[0]:
        seg_x, seg_y, seg_s = [], [], []
        for r in data:
            seg_x.append(len(seg_y)); seg_y.append(r["e"]); seg_s.append(r["state"])
        # split into contiguous state runs, colour each
        start = 0
        for i in range(1, len(seg_s) + 1):
            if i == len(seg_s) or seg_s[i] != seg_s[start]:
                c = "#2ca02c" if seg_s[start] == 0 else "#ff7f0e"
                ax_e.plot(range(start, i), seg_y[start:i], color=c, linewidth=0.9,
                          label=label if start == 0 else None)
                start = i
    else:
        ax_e.plot(x, [r["e"] for r in data], color=color or "tab:blue",
                  linewidth=0.9, label=label)
    ax_u.plot(x, [r["u"] for r in data], color=color or "tab:purple",
              linewidth=0.7, alpha=0.8)
    # sentinels
    lost_x = [i for i, r in enumerate(rows) if r["t"] == -1]
    cross_x = [i for i, r in enumerate(rows) if r["t"] == -2]
    for xi in lost_x:
        ax_e.axvline(xi, color="red", ls="--", lw=0.8, alpha=0.7)
    for xi in cross_x:
        ax_e.axvline(xi, color="blue", ls=":", lw=1.0, alpha=0.8)
    return lost_x, cross_x


def main(files):
    if not files:
        print(__doc__); return
    multi = len(files) > 1
    palette = ["tab:blue", "tab:green", "tab:red", "tab:purple", "tab:brown"]

    # per-file figures
    for path in files:
        rows = load(path)
        st = stats(rows)
        fig, (ax_e, ax_u) = plt.subplots(2, 1, figsize=(10, 6), sharex=True,
                                         constrained_layout=True)
        lost_x, cross_x = plot_file(ax_e, ax_u, rows, os.path.basename(path))
        ax_e.axhline(200, color="g", ls="--", lw=0.7, label="|e|=200 decay bar")
        ax_e.axhline(-200, color="g", ls="--", lw=0.7)
        ax_e.set_ylabel("error e")
        ax_e.legend(loc="upper right", fontsize=8)
        if lost_x:
            ax_e.axvline(0, color="red", ls="--", lw=0, label="red dashed = lost line")
        if cross_x:
            ax_e.axvline(0, color="blue", ls=":", lw=0, label="blue dotted = crossing")
        ax_e.legend(loc="upper right", fontsize=8)
        ax_u.set_ylabel("correction u")
        ax_u.set_xlabel("tick (20 ms)")
        ax_e.set_title(os.path.basename(path))
        out = os.path.join(os.path.dirname(os.path.abspath(path)),
                           "plot_" + os.path.splitext(os.path.basename(path))[0] + ".png")
        fig.savefig(out, dpi=130)
        print(f"{path}: rows={st['rows']} data={st['data']} lost={st['lost']} "
              f"crossing={st['cross']} max|e|={st['max_abs_e']} mean|e|={st['mean_abs_e']:.0f} "
              f"osc_amp(last50)={st['osc_amp']} decay_rows={st['decay']} -> {out}")

    # combined overlay when multiple files
    if multi:
        fig, (ax_e, ax_u) = plt.subplots(2, 1, figsize=(11, 6.5), sharex=True,
                                         constrained_layout=True)
        for i, path in enumerate(files):
            rows = load(path)
            plot_file(ax_e, ax_u, rows, os.path.basename(path),
                      color=palette[i % len(palette)], state_colors=False)
        ax_e.axhline(200, color="g", ls="--", lw=0.7)
        ax_e.axhline(-200, color="g", ls="--", lw=0.7)
        ax_e.set_ylabel("error e"); ax_e.legend(fontsize=8)
        ax_u.set_ylabel("correction u"); ax_u.set_xlabel("tick (20 ms)")
        ax_e.set_title("trace comparison")
        out = os.path.join(os.path.dirname(os.path.abspath(files[0])),
                           "plot_comparison.png")
        fig.savefig(out, dpi=130)
        print(f"combined overlay -> {out}")

    plt.show()


if __name__ == "__main__":
    main(sys.argv[1:])
