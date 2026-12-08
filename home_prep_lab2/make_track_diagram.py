#!/usr/bin/env python3
"""make_track_diagram.py — File 1 (D9): one-page A4-landscape top-down schematic of the
LAB2 test track. Vector PDF via matplotlib (Agg). Earthy/technical muted palette.

Track layout (mirrors repro_sim.py, the sim-verified geometry):
  straight (0-0.5 m) -> gentle curve (0.5-2.3 m) -> recovery+slalom (2.3-4.3 m)
  -> final straight with transverse stripe at 4.5 m.
"""
import os, math
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import matplotlib.patches as mpatches
from matplotlib.backends.backend_pdf import PdfPages

HERE = os.path.dirname(os.path.abspath(__file__))

# ---------- palette (earthy / technical muted) ----------
C_FLOOR   = "#c9c4ba"   # warm grey floor
C_BAND    = "#f4f1e8"   # off-white band
C_LINE    = "#26241f"   # near-black line
C_STRIPE  = "#26241f"   # stripe = short black bar
C_ACCENT  = "#5b6d5b"   # muted sage green (markers/leaders)
C_TEXTBG  = "#efe9dc"   # label card
C_TEXTED  = "#8a8271"
C_START   = "#7a5c3e"   # earthy brown
C_END     = "#3e5c7a"   # muted slate blue

plt.rcParams["font.family"] = "DejaVu Sans"
plt.rcParams["font.size"] = 9

# ---------- track geometry (schematic per task spec) ----------
# straight -> gentle curve (wide arc bowing up, returns to centre) ->
# tight slalom (sine, 2 full oscillations, y in +/-3 cm) -> straight + stripe
x_l = np.linspace(0, 60, 2400)                     # cm along track
y_l = np.zeros_like(x_l)
m_curve = (x_l >= 5) & (x_l < 20)                  # gentle curve: wide arc bowing up
f = (x_l[m_curve] - 5) / 15.0
y_l[m_curve] = 3.2 * np.sin(np.pi * f)             # 0 -> +3.2 -> 0, slope 0 at both ends
m_sal = (x_l >= 20) & (x_l < 38)                   # tight slalom: 2 full oscillations
y_l[m_sal] = 3.0 * np.sin(2 * 2 * np.pi * (x_l[m_sal] - 20) / 18.0)
# 0 -> 0 over 2 periods, slope max at entry (matches "where the line is most often lost")
BAND_HALF = 0.45                                   # cm (9 cm band)

STRIPE_X = 45.0                                    # cm (4500 mm)
STRIPE_W = 0.18                                    # cm bar width

fig, ax = plt.subplots(figsize=(11.69, 7.5), constrained_layout=True)
ax.set_facecolor(C_FLOOR)

# white band
ax.fill_between(x_l, y_l - BAND_HALF, y_l + BAND_HALF, color=C_BAND, zorder=1)
# black line
ax.plot(x_l, y_l, color=C_LINE, lw=2.0, zorder=3)
# transverse stripe: short black bar across the band
ax.plot([STRIPE_X, STRIPE_X], [-BAND_HALF, BAND_HALF], color=C_STRIPE, lw=5.5,
        solid_capstyle="butt", zorder=4)

# start / end markers (circles)
ax.plot(0.0, 0.0, "o", ms=10, mfc="white", mec=C_START, mew=2.0, zorder=6)
ax.plot(x_l[-1], y_l[-1], "o", ms=10, mfc="white", mec=C_END, mew=2.0, zorder=6)
ax.annotate("START", xy=(0.0, 0.0), xytext=(-1.4, -2.6), fontsize=10, fontweight="bold",
            color=C_START, ha="left",
            arrowprops=dict(arrowstyle="-|>", color=C_START, lw=1.1))
ax.annotate("END", xy=(x_l[-1], y_l[-1]), xytext=(x_l[-1] - 1.0, 2.6), fontsize=10,
            fontweight="bold", color=C_END, ha="right",
            arrowprops=dict(arrowstyle="-|>", color=C_END, lw=1.1))

# direction arrow under the straight
ax.annotate("", xy=(4.6, -1.9), xytext=(2.6, -1.9),
            arrowprops=dict(arrowstyle="-|>", color=C_ACCENT, lw=1.8), zorder=5)
ax.text(3.6, -2.55, "direction of travel", fontsize=7.5, color=C_ACCENT, ha="center")

# section labels with thin leader lines
def label(x_y, xy_track, title, sub):
    ax.annotate(
        title + "\n" + sub, xy=xy_track, xytext=x_y, fontsize=8.2,
        ha="center", va="center", color="#3a372f", linespacing=1.45,
        bbox=dict(boxstyle="round,pad=0.45", fc=C_TEXTBG, ec=C_TEXTED, lw=0.7),
        arrowprops=dict(arrowstyle="-", color=C_TEXTED, lw=0.7,
                        shrinkA=2, shrinkB=2), zorder=6)

label((2.6, 3.6),  (2.6, 0.0),
      "1. Straight",
      "steady-state weaving check\nat intended base speed")
label((12.5, 6.6), (12.5, 2.6),
      "2. Gentle curve",
      "basic P tuning from Stage 3")
label((29.0, -6.8), (29.0, -2.4),
      "3. Tight slalom",
      "where the line is most often lost;\nbase speed vs. gain limit")
label((51.0, 6.9), (STRIPE_X, BAND_HALF),
      "4. Transverse stripe (line crossing)",
      "weighted-average over several sensors;\nanticipated crossing behaviour")

# legend (muted card, outside the band)
leg = [
    mpatches.Patch(facecolor=C_LINE, label="black line"),
    mpatches.Patch(facecolor=C_BAND, edgecolor="#b5ad9c", label="white band"),
    mpatches.Patch(facecolor=C_FLOOR, label="grey floor (outside the band)"),
    plt.Line2D([0], [0], color=C_LINE, lw=4, label="transverse stripe"),
    plt.Line2D([0], [0], marker="o", color="w", mfc="white", mec=C_START, mew=1.8,
               ms=9, label="START / END"),
]
ax.legend(handles=leg, loc="lower right", fontsize=8, framealpha=0.96,
          edgecolor=C_TEXTED, facecolor="#faf7ef")

# section dividers (thin dotted)
for xd in (5.0, 20.0, 38.0, 43.0):
    ax.axvline(xd, color="#9a9284", ls=(0, (2, 3)), lw=0.7, zorder=0)

ax.set_xlim(-2.5, 63)
ax.set_ylim(-11, 11)
ax.set_aspect("equal", adjustable="box")
ax.set_xlabel("distance along track (cm)")
ax.set_title("ISS LAB2 — Test track diagram (top-down schematic)", fontsize=12,
             fontweight="bold", color="#3a372f", pad=10)
for sp in ax.spines.values():
    sp.set_color("#9a9284")
ax.tick_params(colors="#6e685c")

out = os.path.join(HERE, "track_diagram.pdf")
with PdfPages(out) as pdf:
    pdf.savefig(fig)
    d = pdf.infodict()
    d["Title"] = "ISS LAB2 - Test track diagram (top-down schematic)"
    d["Subject"] = "D9 deliverable: straight / gentle curve / tight slalom / transverse stripe"
plt.close(fig)
print("saved", out)
