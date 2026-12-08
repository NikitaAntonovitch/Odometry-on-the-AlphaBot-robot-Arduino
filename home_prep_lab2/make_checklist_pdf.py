#!/usr/bin/env python3
"""make_checklist_pdf.py — Files 3 & 4: convert the two markdown checklists to
print-ready A4 PDFs with ReportLab (pandoc/xelatex/soffice not installed).
- 9pt body, 7pt troubleshooting card, 12 mm margins.
- Preserves numbered steps, bold commands, PASS/FAIL lines, checkboxes.
"""
import os, re, sys
from reportlab.lib.pagesizes import A4
from reportlab.lib.units import mm
from reportlab.lib.styles import ParagraphStyle
from reportlab.lib.enums import TA_LEFT
from reportlab.platypus import (BaseDocTemplate, PageTemplate, Frame, Paragraph,
                                Spacer, KeepTogether, HRFlowable, PageBreak)
from reportlab.pdfbase import pdfmetrics
from reportlab.pdfbase.ttfonts import TTFont
from reportlab.lib.colors import Color
import colorsys

FDIR = r"C:\Windows\Fonts"
pdfmetrics.registerFont(TTFont("Segui", os.path.join(FDIR, "segoeui.ttf")))
pdfmetrics.registerFont(TTFont("Segui-B", os.path.join(FDIR, "segoeuib.ttf")))
pdfmetrics.registerFont(TTFont("Segui-I", os.path.join(FDIR, "segoeuii.ttf")))
pdfmetrics.registerFont(TTFont("Consola", os.path.join(FDIR, "consola.ttf")))

HUE = 210 / 360.0
def C(l, s=.18):
    r, g, b = colorsys.hls_to_rgb(HUE, l, s)
    return Color(r, g, b)

def styles(card_mode=False):
    body_sz = 7 if card_mode else 9
    lead = body_sz * 1.32
    return {
        "title": ParagraphStyle("t", fontName="Segui-B", fontSize=body_sz + 3.5,
                                leading=lead + 4, textColor=C(.14, .26), spaceAfter=4),
        "h2": ParagraphStyle("h", fontName="Segui-B", fontSize=body_sz + 1,
                             leading=lead + 1.5, textColor=C(.30, .30),
                             spaceBefore=5, spaceAfter=2),
        "body": ParagraphStyle("b", fontName="Segui", fontSize=body_sz, leading=lead,
                               textColor=C(.30), spaceAfter=1.6),
        "mono": ParagraphStyle("m", fontName="Consola", fontSize=body_sz - 0.4,
                               leading=lead - 0.4, textColor=C(.28), leftIndent=14,
                               spaceAfter=1.2),
    }

def md_inline(s):
    s = s.replace("&", "&amp;").replace("<", "&lt;").replace(">", "&gt;")
    s = re.sub(r"\*\*(.+?)\*\*", r"<b>\1</b>", s)
    s = re.sub(r"`([^`]+)`", r'<font face="Consola" color="#1f4e79">\1</font>', s)
    s = s.replace("→", "-&gt;").replace("≥", "&gt;=").replace("≤", "&lt;=")
    s = s.replace("±", "+/-").replace("—", "-").replace("–", "-")
    return s

def convert(md_path, pdf_path):
    lines = open(md_path, encoding="utf-8").read().splitlines()
    # split body vs troubleshooting card
    ci = next((i for i, l in enumerate(lines) if l.startswith("# Troubleshooting")), None)
    if ci is None:
        ci = next((i for i, l in enumerate(lines) if "troubleshooting" in l.lower()
                   and l.startswith("#")), None)
    body, card = lines, []
    if ci is not None:
        body, card = lines[:ci], lines[ci:]

    doc = BaseDocTemplate(pdf_path, pagesize=A4,
                          title=os.path.basename(pdf_path))
    M = 12 * mm
    frame_b = Frame(M, 14 * mm, A4[0] - 2 * M, A4[1] - 26 * mm, id="b")
    doc.addPageTemplates([PageTemplate(id="body", frames=[frame_b])])
    S = styles(False)

    story = []
    in_code = False
    code_buf = []
    for raw in body:
        if raw.startswith("```"):
            if in_code:
                for cl in code_buf:
                    story.append(Paragraph(md_inline(cl) or "&nbsp;", S["mono"]))
                code_buf = []
            in_code = not in_code
            continue
        if in_code:
            code_buf.append(raw); continue
        if not raw.strip():
            story.append(Spacer(1, 2.2)); continue
        if raw.startswith("# "):
            story += [Paragraph(md_inline(raw[2:]), S["title"]),
                      HRFlowable(width="100%", thickness=0.8, color=C(.55, .14)),
                      Spacer(1, 3)]
        elif raw.startswith("## "):
            story.append(Paragraph(md_inline(raw[3:]), S["h2"]))
        elif raw.startswith("- [ ]") or raw.startswith("- [x]"):
            mark = "[ ]" if raw.startswith("- [ ]") else "[x]"
            story.append(Paragraph(f"<b>{mark}</b> " + md_inline(raw[5:].strip()), S["body"]))
        elif raw.startswith("- "):
            story.append(Paragraph("&bull; " + md_inline(raw[2:]), S["body"]))
        else:
            story.append(Paragraph(md_inline(raw), S["body"]))

    # troubleshooting card: new page, 7pt, bordered frame look via title rule
    if card:
        S2 = styles(True)
        story.append(PageBreak()) if False else None
        from reportlab.platypus import NextPageTemplate
        # simpler: same frame, smaller font; add page break
        story.append(Spacer(1, 1))
        card_story = [Paragraph(md_inline(card[0][2:]), S2["title"]),
                      HRFlowable(width="100%", thickness=0.8, color=C(.55, .14)),
                      Spacer(1, 2)]
        for raw in card[1:]:
            if not raw.strip():
                card_story.append(Spacer(1, 1.6)); continue
            if raw.startswith("- "):
                card_story.append(Paragraph("&bull; " + md_inline(raw[2:]), S2["body"]))
            elif raw.startswith("#"):
                continue
            else:
                card_story.append(Paragraph(md_inline(raw), S2["body"]))
        # keep the card on its own page(s)
        story.append(PageBreak())
        story += card_story

    def furniture(canvas, docu):
        canvas.saveState()
        canvas.setFont("Segui", 6.8); canvas.setFillColor(C(.58, .12))
        canvas.drawString(M, A4[1] - 9 * mm, os.path.basename(md_path))
        canvas.drawRightString(A4[0] - M, A4[1] - 9 * mm, "ISS LAB2")
        canvas.drawCentredString(A4[0] / 2, 8 * mm, f"page {docu.page}")
        canvas.restoreState()

    doc.pageTemplates[0].onPage = furniture
    doc.build(story)
    print("saved", pdf_path)

if __name__ == "__main__":
    HERE = os.path.dirname(os.path.abspath(__file__))
    convert(os.path.join(HERE, "demo_day_checklist.md"),
            os.path.join(HERE, "demo_day_checklist.pdf"))
    convert(os.path.join(HERE, "real_robot_test_steps.md"),
            os.path.join(HERE, "real_robot_test_steps.pdf"))
