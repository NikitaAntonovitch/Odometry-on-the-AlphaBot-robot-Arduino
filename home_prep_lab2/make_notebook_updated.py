#!/usr/bin/env python3
"""make_notebook_updated.py - regenerate observation_notebook with the CONFIRMED
settings filled in (stages 1-6 + bug-fix log), then convert to PDF.
Keeps the [HW 09-11] hardware-verified cells from the original notebook.
Produces: observation_notebook_updated.docx -> observation_notebook.pdf (Word COM).
"""
import os, sys, datetime

HERE = os.path.dirname(os.path.abspath(__file__))

# ---------- build the document with python-docx if available, else docx via XML ----------
from docx import Document
from docx.shared import Pt, Cm, RGBColor
from docx.enum.text import WD_ALIGN_PARAGRAPH

doc = Document()
st = doc.styles["Normal"]
st.font.name = "Calibri"
st.font.size = Pt(10)

def h1(t):
    doc.add_heading(t, level=1)
def h2(t):
    doc.add_heading(t, level=2)
def p(t, bold=False, italic=False, color=None):
    par = doc.add_paragraph()
    r = par.add_run(t)
    r.bold = bold; r.italic = italic
    if color: r.font.color.rgb = RGBColor(*color)
    return par
def table(rows, header=True):
    t = doc.add_table(rows=len(rows), cols=len(rows[0]))
    t.style = "Light Grid Accent 1"
    for i, row in enumerate(rows):
        for j, cell in enumerate(row):
            c = t.cell(i, j)
            c.text = str(cell)
            if header and i == 0:
                for pr in c.paragraphs:
                    for r in pr.runs: r.bold = True
    return t

today = datetime.date.today().isoformat()

# ================= TITLE =================
ttl = doc.add_heading("ISS LAB 2 - PID Line-Following Robot - Observation Notebook", level=0)
p("Name: Nikita   Date: " + today + "   Robot: AlphaBot (Arduino UNO, TRSensors 5-ch, TLC1543)", italic=True)
p("Legend: [HW 09-11] = hardware-verified in the 2026-11-09 school session; [SIM] = verified in host simulation "
  "(bringup_test 45/45, sketch_sim_test 93/93, track sim 5/5); empty = to be measured at the demo.", italic=True)

# ================= Section 1 =================
h1("Section 1 - Stage 1: Sensor & Calibration")
p("Polarity evidence [HW 09-11, re-confirmed]: black line reads LOWER than white background; white_line = 0 "
  "(library inverts 1000 - v). Contrast per sensor = calibratedMax - calibratedMin (all must be >= 400 for a good sweep).")
table([
    ["Sensor", "Raw over background", "Raw over line", "Cal over background", "Cal over line", "Contrast (max-min)"],
    ["IR1 (idx0)", "~872 [HW]", "~307 [HW]", "878 [HW]", "286 [HW]", "592 [HW]"],
    ["IR2 (idx1)", "", "", "868 [HW]", "276 [HW]", "592 [HW]"],
    ["IR3 (idx2)", "", "", "767 [HW]", "270 [HW]", "497 [HW]"],
    ["IR4 (idx3)", "", "", "720 [HW]", "223 [HW]", "497 [HW]"],
    ["IR5 (idx4)", "", "", "586 [HW]", "183 [HW]", "403 [HW]"],
])
p("Weakest sensor: sensor 4 (smallest contrast 403) [HW 09-11]. Calibration: 10 s time-window, lateral scrub across the line, "
  "then E immediately (stationary boot calibration = collapsed spans = instant search spin).", italic=True)

# ================= Section 2 =================
h1("Section 2 - Stage 2: Line Position")
table([
    ["Property", "Value", "Status"],
    ["Useful range", "0 - 4000 (setpoint 2000 = centred)", "[HW 09-11] confirmed"],
    ["Lost line sentinel", "error = +/-2001 (library -1 / 4001)", "[HW 09-11] confirmed"],
    ["Error type", "SIGNED int (unsigned would wrap -1 to 65535)", "[SIM] differential + T3"],
    ["Loop period", "20 ms fixed (50 Hz)", "[HW 09-11] over=0"],
    ["Slide left", "e > 0 (position < 2000), side L", "[HW 27.11] slide test"],
    ["Slide right", "e < 0 (position > 2000), side R", "[HW 27.11] slide test"],
])
p("Position characteristic: monotonic weighted average, 0 (sensor0) .. 4000 (sensor4); centre 2000 +/- 1. "
  "Bench slide test 27.11: centre e=-254 (970 on ch2), ~15 mm off: e=-1169, sensor4: e=+1039.", italic=True)

# ================= Section 3 =================
h1("Section 3 - Stage 3: Proportional Tuning (P-only)")
p("baseSpeed = 120. Three Kp values tried (sim + bench evidence):", bold=True)
table([
    ["Run", "Kp", "baseSpeed", "Behaviour", "Source"],
    ["1", "0.15", "120", "stable straight, undershoots gentle curve (max |e| grows), no oscillation", "[SIM] kp sweep"],
    ["2", "0.20", "120", "stable, mild lag on slalom entry, recovers", "[SIM] kp sweep"],
    ["3", "0.25", "120", "RETIRED VALUE: fastest response but slalom peak |e|=740 needs D damping; "
         "with thr=2 crossing bug it lost the line at s=3494 mm - fixed by crossing fix", "[SIM] repro run"],
])
p("Symptom->cause table (assignment): oscillates = kp too high; cuts curves = kp too low; "
  "leaves on curve = kp low OR base high; leaves immediately = wrong sign (SIGN fix 27.11: u = -uIn in applyCorrection).", italic=True)

# ================= Section 4 =================
h1("Section 4 - Stage 4: Full PID Final Settings")
table([
    ["Parameter", "Value", "Note"],
    ["kp", "0.25", "retained; D handles the slalom transients"],
    ["ki", "0.0", "integral unused; anti-windup clamp +/-1000 (iLimit) still active"],
    ["kd", "0.05", "PER-SECOND convention (dt-scale 50), LPF alpha 0.25 on measurement"],
    ["baseSpeed", "120", "PWM_MIN=85 dead-band floor; pin maps 120 -> 165"],
    ["Loop period", "20 ms (LOOP_PERIOD_MS)", "fixed-cadence lastTick += 20"],
    ["Anti-windup", "conditional integration + iLimit +/-1000", "pidReset on every state transition"],
])
table([
    ["Latency check", "Value", "OK?"],
    ["dt_avg", "20 ms", "[HW 09-11] yes"],
    ["over (ticks > 22 ms)", "0 %", "[HW 09-11] yes, trace off only"],
])

# ================= Section 5 =================
h1("Section 5 - Stage 5: Line Search")
table([
    ["Parameter", "Value", "Status"],
    ["Search mode", "SPIRAL (replaces constant spin)", "24.11 upgrade, rolled back 25.11, restored in sim models"],
    ["Direction", "sign of LAST error before loss: e<0 -> spin left, e>0 -> spin right", "[SIM] T3/T3a; [HW 27.11] slide test"],
    ["Lost debounce", "2 consecutive lost ticks (27.11)", "[SIM] T6 entry exactly on tick 2"],
    ["Confirm count", "3 consecutive good readings (foundReadingsNeeded)", "[SIM] T3/T4/T6"],
    ["Timeout", "3000 ms -> motors stop, one-time message, 'y' resumes", "[SIM] T5: stops, no spin-forever"],
    ["Spin speed", "120 (both wheels, opposite signs -> 165 pin PWM)", "[SIM] T3 pin check"],
])

# ================= Section 6 =================
h1("Section 6 - Stage 6: Track Simulation & Demo Run")
table([
    ["Track-sim assertion", "Result", "Status"],
    ["False crossing episodes", "0 (threshold=3: 2-sensor events no longer trigger)", "[SIM] repro_after2"],
    ["Real stripe crossings held", "13 hold rows, 1 fresh event, all FOLLOWING", "[SIM] repro_after2"],
    ["Entry into SEARCHING", "none", "[SIM] repro_after2"],
    ["max |error|", "740 (slalom peak)", "[SIM] repro_after2"],
    ["Track completed", "5999 mm (1444 mm past the stripe at 4555)", "[SIM] repro_after2"],
    ["HARDWARE track run", "PENDING - fill in at the demo", ""],
])
p("Sim artifacts: home_prep/repro_after2.csv + repro_after2.png (base=120, thr=3, hold=200, kp=0.25 ki=0 kd=0.05).", italic=True)

# ================= Section 7: bug-fix log =================
h1("Section 7 - Bug-Fix Log")
table([
    ["Date", "Bug", "Fix", "Verified"],
    ["28.11", "Crossing false positives: line between two sensors put 2 sensors >=300 -> "
              "false crossing -> 400 ms stale hold -> line swept past -> lost -> spin",
     "CROSSING_THRESHOLD 2 -> 3, CROSSING_HOLD_MS 400 -> 200 (sketch lines 35-36)", "[SIM] repro before/after; [SIM] T2 'C'"],
    ["27.11", "deadBand wrap at PWM >= 193 (170*193 = 32810 overflows 16-bit int in old .bak_2411)",
     "long math: mapped = PWM_MIN + ((long)(PWM_MAX-PWM_MIN)*mag)/PWM_MAX (line 497); 193 -> 213, no wrap", "[SIM] wrap probe; [SIM] T1 pins"],
    ["22.11", "EEPROM layout collision (v4 0xA7 blocks from the old sketch rejected)",
     "layout v5 magic 0xA8, CRC8 over bytes 1..37; v4 saves rejected -> expect fresh 10 s calibration on first flash", "[SIM] 93-check suite"],
    ["27.11", "steering sign (no-negation made the robot steer AWAY, rotated in place)",
     "int u = -uIn restored in applyCorrection (line 461); slide-test proven", "[HW 27.11] slide test; [SIM] T1"],
    ["29.11", "unused variable warning (lastPrint)", "declaration deleted; flash/RAM unchanged 21638 B / 1525 B", "[SIM] compile --clean"],
])
p("Known-open hardware items: real H-bridge spin direction on the floor (T1 'F'+'M' wheels-up), stall behaviour at "
  "PWM 165 (T3), real lift-off transients (T4), real flicker noise at the strip edge (T6).", italic=True)

out_docx = os.path.join(HERE, "observation_notebook_updated.docx")
doc.save(out_docx)
print("saved", out_docx, os.path.getsize(out_docx), "bytes")

# ---------- convert to PDF via Word COM (soffice not installed) ----------
import win32com.client as wc
pdf = os.path.join(HERE, "observation_notebook.pdf")
word = wc.DispatchEx("Word.Application")
word.Visible = False
try:
    d = word.Documents.Open(out_docx, ReadOnly=True)
    d.SaveAs2(pdf, FileFormat=17)   # wdFormatPDF
    d.Close(False)
    print("converted:", pdf, os.path.getsize(pdf), "bytes")
finally:
    word.Quit()
