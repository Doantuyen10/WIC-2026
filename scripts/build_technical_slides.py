#!/usr/bin/env python3
"""
Generate WIC-2026 15-slide Minimalist Monochrome technical deck:
  - Quiet, understated aesthetic: ~90% white (#FFFFFF) / charcoal (#111827) + neutral grays
  - Single restrained accent color: #1D4ED8 (light slides) / #60A5FA (dark cover & closing)
  - Rule of 6x6, Action Titles, >= 14 pt main body & tables, generous whitespace
  - Zero pastel rainbow cards, zero multi-colored borders

Outputs:
  1. /home/doantuyen/WIC-2026/comparison_results/split_ue_benchmark_chart.png
  2. /home/doantuyen/WIC-2026/WIC_2026_Slide_Ky_Thuat.pdf
  3. /home/doantuyen/WIC-2026/WIC_2026_Slide_Ky_Thuat.html
"""

import json
import math
import os
from pathlib import Path

os.environ.setdefault("MPLCONFIGDIR", "/tmp/mpl_cache")

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from PIL import Image as PILImage

from reportlab.lib import colors
from reportlab.lib.enums import TA_CENTER, TA_LEFT, TA_RIGHT
from reportlab.lib.styles import ParagraphStyle
from reportlab.pdfbase import pdfmetrics
from reportlab.pdfbase.ttfonts import TTFont
from reportlab.pdfgen import canvas
from reportlab.platypus import Paragraph, Table, TableStyle

# ---------------------------------------------------------------------------
# Paths & Fonts
# ---------------------------------------------------------------------------
PROJECT_DIR = Path(os.environ.get("WIC_PROJECT_DIR", str(Path(__file__).resolve().parent.parent)))
OUT_PDF = PROJECT_DIR / "WIC_2026_Slide_Ky_Thuat.pdf"
OUT_HTML = PROJECT_DIR / "WIC_2026_Slide_Ky_Thuat.html"
SPLIT_CHART_PATH = PROJECT_DIR / "comparison_results" / "split_ue_benchmark_chart.png"
TMP_DIR = Path("/tmp/wic_slide_v3")
TMP_DIR.mkdir(parents=True, exist_ok=True)
VALLEY_THUMB_PATH = TMP_DIR / "valley_thumb.jpg"

FONT_REG = "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf"
FONT_BOLD = "/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf"
FONT_MONO = "/usr/share/fonts/truetype/dejavu/DejaVuSansMono.ttf"

pdfmetrics.registerFont(TTFont("DV", FONT_REG))
pdfmetrics.registerFont(TTFont("DVB", FONT_BOLD))
pdfmetrics.registerFont(TTFont("DVM", FONT_MONO))
pdfmetrics.registerFontFamily("DV", normal="DV", bold="DVB", italic="DV", boldItalic="DVB")

# ---------------------------------------------------------------------------
# Minimalist Monochrome Palette (16:9 widescreen = 960 x 540 pt)
# ---------------------------------------------------------------------------
W, H = 960.0, 540.0
TOTAL_SLIDES = 15
M = 40.0
TOP_Y = 442.0
BOT_Y = 44.0
GAP = 18.0

# Neutral Surfaces & Text
C_WHITE     = colors.HexColor("#FFFFFF")
C_SURFACE   = colors.HexColor("#F3F4F6")  # Soft neutral fill
C_SOFT      = colors.HexColor("#F9FAFB")  # Very subtle card/zebra fill
C_BORDER    = colors.HexColor("#E5E7EB")  # Hairline border
C_BORDER_MD = colors.HexColor("#D1D5DB")
C_INK       = colors.HexColor("#111827")  # Primary heading & dark slide bg
C_DARK_CARD = colors.HexColor("#1F2937")  # Dark surface
C_DARK_LINE = colors.HexColor("#374151")
C_BODY      = colors.HexColor("#374151")  # Main body text
C_SUB       = colors.HexColor("#4B5563")
C_MUTED     = colors.HexColor("#6B7280")  # Secondary / captions
C_DARK_TXT  = colors.HexColor("#E5E7EB")
C_DARK_SUB  = colors.HexColor("#9CA3AF")

# Single Restrained Accent
C_ACC       = colors.HexColor("#1D4ED8")  # Academic royal blue (light slides)
C_ACC_DK    = colors.HexColor("#60A5FA")  # Soft blue (dark cover & closing)


# ---------------------------------------------------------------------------
# Assets
# ---------------------------------------------------------------------------
def prepare_assets():
    src = PROJECT_DIR / "web_dashboard" / "valley_aerial.png"
    im = PILImage.open(src).convert("RGB")
    im.thumbnail((1024, 1024), PILImage.LANCZOS)
    im.save(VALLEY_THUMB_PATH, format="JPEG", quality=88)

    data = json.loads((PROJECT_DIR / "comparison_results" / "split_ue_benchmark.json").read_text(encoding="utf-8"))
    results = {r["name"]: r for r in data["results"]}
    speedups = data["speedups"]

    j_labels = ["J = 30", "J = 60", "J = 80"]
    j_keys = ["J=30", "J=60", "J=80"]
    mono_ms = [results[f"Monolithic {k} (UAV)"]["compute_ms_mean"] for k in j_keys]
    split_ms = [results[f"Split-UE   {k} (UAV)"]["compute_ms_mean"] for k in j_keys]
    step_sp = [speedups[k]["step_speedup_x"] for k in j_keys]
    warm_sp = [speedups[k]["warmup_speedup_x"] for k in j_keys]

    plt.rcParams["font.family"] = "DejaVu Sans"
    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(11.2, 3.65), dpi=200)
    fig.patch.set_facecolor("#FFFFFF")

    x = np.arange(len(j_labels))
    bw = 0.34

    # Panel A: Monochrome gray vs single accent blue
    b1 = ax1.bar(x - bw/2, mono_ms, bw, label="Monolithic", color="#9CA3AF", edgecolor="#6B7280", linewidth=0.5)
    b2 = ax1.bar(x + bw/2, split_ms, bw, label="Split-UE (FG=8)", color="#1D4ED8", edgecolor="#1E40AF", linewidth=0.5)
    ax1.axhline(150, color="#374151", linestyle="--", linewidth=1.6, label="Ngưỡng ROS 2 (150 ms)")
    ax1.set_xticks(x)
    ax1.set_xticklabels(j_labels, fontsize=11, fontweight="bold", color="#111827")
    ax1.set_ylabel("Thời gian / bước (ms)", fontsize=10.5, fontweight="bold", color="#111827")
    ax1.set_title("Thời gian xử lý mỗi cửa sổ 20 ms", fontsize=11.8, fontweight="bold", color="#111827", pad=12)
    ax1.set_ylim(0, 990)
    ax1.tick_params(axis="y", labelsize=9.8, colors="#4B5563")
    ax1.grid(axis="y", linestyle=":", alpha=0.55, color="#D1D5DB")
    ax1.set_axisbelow(True)
    ax1.legend(loc="upper right", fontsize=9.0, frameon=True, facecolor="#FFFFFF", edgecolor="#E5E7EB")
    for rect in b1:
        ax1.text(rect.get_x() + rect.get_width()/2, rect.get_height() + 18, f"{rect.get_height():.0f} ms",
                 ha="center", va="bottom", fontsize=9.2, fontweight="bold", color="#4B5563")
    for rect in b2:
        ax1.text(rect.get_x() + rect.get_width()/2, rect.get_height() + 18, f"{rect.get_height():.0f} ms",
                 ha="center", va="bottom", fontsize=9.2, fontweight="bold", color="#1D4ED8")

    # Panel B: Single accent blue vs charcoal
    b3 = ax2.bar(x - bw/2, step_sp, bw, label="Tăng tốc mỗi bước", color="#1D4ED8", edgecolor="#1E40AF", linewidth=0.5)
    b4 = ax2.bar(x + bw/2, warm_sp, bw, label="Giảm Warm-up", color="#374151", edgecolor="#1F2937", linewidth=0.5)
    ax2.set_xticks(x)
    ax2.set_xticklabels(j_labels, fontsize=11, fontweight="bold", color="#111827")
    ax2.set_ylabel("Hệ số cải thiện (×)", fontsize=10.5, fontweight="bold", color="#111827")
    ax2.set_title("Hệ số tăng tốc so với Monolithic", fontsize=11.8, fontweight="bold", color="#111827", pad=12)
    ax2.set_ylim(0, 46)
    ax2.tick_params(axis="y", labelsize=9.8, colors="#4B5563")
    ax2.grid(axis="y", linestyle=":", alpha=0.55, color="#D1D5DB")
    ax2.set_axisbelow(True)
    ax2.legend(loc="upper left", fontsize=9.0, frameon=True, facecolor="#FFFFFF", edgecolor="#E5E7EB")
    for rect in b3:
        ax2.text(rect.get_x() + rect.get_width()/2, rect.get_height() + 1.0, f"{rect.get_height():.1f}×",
                 ha="center", va="bottom", fontsize=9.2, fontweight="bold", color="#1D4ED8")
    for rect in b4:
        ax2.text(rect.get_x() + rect.get_width()/2, rect.get_height() + 1.0, f"{rect.get_height():.1f}×",
                 ha="center", va="bottom", fontsize=9.2, fontweight="bold", color="#374151")

    for ax in (ax1, ax2):
        ax.spines["top"].set_visible(False)
        ax.spines["right"].set_visible(False)
        ax.spines["left"].set_color("#D1D5DB")
        ax.spines["bottom"].set_color("#D1D5DB")

    plt.tight_layout(pad=1.6, w_pad=2.8)
    fig.savefig(SPLIT_CHART_PATH, dpi=200, facecolor="#FFFFFF")
    plt.close(fig)


# ---------------------------------------------------------------------------
# PDF Drawing Helpers
# ---------------------------------------------------------------------------
def st(name, font="DV", size=14.5, leading=20.0, color=C_BODY, align=TA_LEFT):
    return ParagraphStyle(name=name, fontName=font, fontSize=size, leading=leading, textColor=color, alignment=align)


S_BODY      = st("body", "DV", 15.0, 21.5, C_BODY)
S_BODY_14   = st("body14", "DV", 14.0, 19.8, C_BODY)
S_BODY_DARK = st("bodydk", "DV", 14.5, 20.5, C_DARK_TXT)
S_CARD_H    = st("cardh", "DVB", 15.5, 20.0, C_INK)
S_FOOT_C    = st("footc", "DV", 9.0, 12.2, C_MUTED, TA_CENTER)
S_TH        = st("th", "DVB", 13.5, 17.0, C_WHITE, TA_CENTER)
S_TD        = st("td", "DV", 14.0, 18.0, C_INK, TA_CENTER)
S_TD_B      = st("tdb", "DVB", 14.0, 18.0, C_INK, TA_CENTER)
S_TD_ACC    = st("tdacc", "DVB", 14.0, 18.0, C_ACC, TA_CENTER)


def draw_p(c, text, x, y_top, w, style=S_BODY):
    p = Paragraph(text, style)
    _, ph = p.wrap(w, 1000)
    p.drawOn(c, x, y_top - ph)
    return ph


def draw_list(c, items, x, y_top, w, style=S_BODY, gap=13.0, dot_color=C_MUTED):
    cy = y_top
    for item in items:
        c.saveState()
        c.setFillColor(dot_color)
        c.circle(x + 3.5, cy - style.leading * 0.44, 2.4, stroke=0, fill=1)
        c.restoreState()
        ph = draw_p(c, item, x + 14.0, cy, w - 14.0, style)
        cy -= (ph + gap)
    return y_top - cy


def draw_box(c, x, y, w, h, fill=C_SOFT, stroke=C_BORDER, radius=6, lw=0.75, top_line=None, left_line=None):
    c.saveState()
    c.setFillColor(fill)
    if stroke is not None:
        c.setStrokeColor(stroke)
        c.setLineWidth(lw)
    c.roundRect(x, y, w, h, radius, stroke=1 if stroke is not None else 0, fill=1)
    if top_line is not None:
        c.setFillColor(top_line)
        c.rect(x + 1, y + h - 2.6, w - 2, 2.6, stroke=0, fill=1)
    if left_line is not None:
        c.setFillColor(left_line)
        c.rect(x, y + 6, 3.0, h - 12, stroke=0, fill=1)
    c.restoreState()


def draw_label(c, text, x, y, bg=C_SURFACE, fg=C_SUB, pad_x=9, h=19, size=9.0, font="DVB"):
    tw = pdfmetrics.stringWidth(text, font, size)
    bw = tw + pad_x * 2
    c.saveState()
    c.setFillColor(bg)
    c.roundRect(x, y, bw, h, 4, stroke=0, fill=1)
    c.setFillColor(fg)
    c.setFont(font, size)
    c.drawString(x + pad_x, y + (h - size) / 2.0 + 1.1, text)
    c.restoreState()
    return bw


def draw_arrow(c, x1, y1, x2, y2, color=C_MUTED, lw=1.5, head=5.5, both=False):
    c.saveState()
    c.setStrokeColor(color)
    c.setFillColor(color)
    c.setLineWidth(lw)
    c.line(x1, y1, x2, y2)

    def _tri(ax, ay, bx, by):
        ang = math.atan2(by - ay, bx - ax)
        p = c.beginPath()
        p.moveTo(bx, by)
        p.lineTo(bx - head * math.cos(ang - 0.45), by - head * math.sin(ang - 0.45))
        p.lineTo(bx - head * math.cos(ang + 0.45), by - head * math.sin(ang + 0.45))
        p.close()
        c.drawPath(p, stroke=0, fill=1)

    _tri(x1, y1, x2, y2)
    if both:
        _tri(x2, y2, x1, y1)
    c.restoreState()


def draw_img(c, path, x, y, bw, bh, border=False):
    im = PILImage.open(path)
    iw, ih = im.size
    sc = min(bw / iw, bh / ih)
    dw, dh = iw * sc, ih * sc
    dx = x + (bw - dw) / 2.0
    dy = y + (bh - dh) / 2.0
    c.drawImage(str(path), dx, dy, width=dw, height=dh, preserveAspectRatio=True, mask="auto")
    if border:
        c.saveState()
        c.setStrokeColor(C_BORDER)
        c.setLineWidth(0.75)
        c.rect(dx, dy, dw, dh, stroke=1, fill=0)
        c.restoreState()
    return dx, dy, dw, dh


def draw_chrome(c, num, kicker="", title="", dark=False):
    if dark:
        c.setFillColor(C_INK)
        c.rect(0, 0, W, H, stroke=0, fill=1)
        # Single thin restrained accent hairline at top
        c.setFillColor(C_ACC_DK)
        c.rect(0, H - 3.0, W, 3.0, stroke=0, fill=1)
        return

    # Pure white quiet background
    c.setFillColor(C_WHITE)
    c.rect(0, 0, W, H, stroke=0, fill=1)

    # Subtle kicker (text only + tiny tick)
    c.setFillColor(C_ACC)
    c.rect(M, H - 37.5, 16, 2.2, stroke=0, fill=1)
    c.setFont("DVB", 9.2)
    c.setFillColor(C_ACC)
    c.drawString(M + 23, H - 40, kicker)

    # Action Title
    draw_p(c, title, M, H - 50, W - 2 * M, st("at", "DVB", 22.0, 27.5, C_INK))

    # Crisp hairline divider
    c.setStrokeColor(C_BORDER)
    c.setLineWidth(0.75)
    c.line(M, H - 86, W - M, H - 86)

    # Minimal footer
    c.line(M, 30, W - M, 30)
    c.setFont("DV", 8.6)
    c.setFillColor(C_MUTED)
    c.drawString(M, 12, "WIC-2026  •  UAV-gNB 5G NR Co-Simulation")
    c.setFont("DVB", 8.8)
    c.drawRightString(W - M, 12, f"{num} / {TOTAL_SLIDES}")


# ===========================================================================
# 15 MINIMALIST MONOCHROME SLIDES (PDF)
# ===========================================================================

def s01_cover(c):
    draw_chrome(c, 1, dark=True)

    c.setFont("DVB", 9.8)
    c.setFillColor(C_ACC_DK)
    c.drawString(54, H - 86, "BÁO CÁO KỸ THUẬT  •  WIC-2026")

    draw_p(c, "Mạng 5G NR Khẩn cấp\ntrên UAV-gNB", 54, H - 118, 520,
           st("covt", "DVB", 37.0, 45.0, C_WHITE))
    draw_p(c, "Đồng mô phỏng vòng kín Gazebo Sim 8 • ROS 2 Humble\n5G-LENA v5.3 (Split-UE) • AI SPOR",
           54, H - 234, 520, st("covsub", "DV", 15.5, 23.5, C_DARK_SUB))

    # 3 quiet anchor metrics separated by thin hairlines
    anchors = [
        ("n78 / 3.5 GHz", "Băng tần 5G NR"),
        ("~24–25 Hz", "Tốc độ Split-UE"),
        ("80 UE", "Quy mô tối ưu AI"),
    ]
    ax = 54
    for i, (big, lbl) in enumerate(anchors):
        if i > 0:
            c.setStrokeColor(C_DARK_LINE)
            c.setLineWidth(0.8)
            c.line(ax - 16, 152, ax - 16, 192)
        draw_p(c, big, ax, 193, 155, st("ab", "DVB", 17.5, 21.0, C_WHITE if i != 1 else C_ACC_DK))
        draw_p(c, lbl, ax, 168, 155, st("al", "DV", 10.5, 14.0, C_DARK_SUB))
        ax += 172

    # Minimal footer
    c.setStrokeColor(C_DARK_LINE)
    c.setLineWidth(0.75)
    c.line(54, 62, W - 54, 62)
    c.setFont("DV", 10.5)
    c.setFillColor(C_DARK_SUB)
    c.drawString(54, 34, "Nhóm dự án WIC-2026   •   12/2026")
    c.setFont("DVB", 10.5)
    c.setFillColor(C_WHITE)
    c.drawRightString(W - 54, 34, "01 / 15")

    # Right clean framed map
    fx, fy, fw, fh = 594, 108, 312, 344
    draw_box(c, fx, fy, fw, fh, fill=C_DARK_CARD, stroke=C_DARK_LINE, radius=6, lw=0.8)
    draw_img(c, VALLEY_THUMB_PATH, fx + 12, fy + 40, fw - 24, fh - 52, border=False)
    draw_p(c, "Đô thị thảm họa 2000 × 2000 m (1:10)", fx + 10, fy + 28, fw - 20,
           st("cap1", "DV", 9.5, 12.5, C_DARK_SUB, TA_CENTER))


def s02_before_after(c):
    draw_chrome(c, 2, "01  •  BÀI TOÁN KỸ THUẬT", "Xe phát sóng mặt đất bị che khuất nặng trong đô thị")

    hw = (W - 2 * M - 26) / 2.0
    bh = 330
    by = TOP_Y - bh - 12

    # Left: Before (quiet neutral)
    draw_box(c, M, by, hw, bh, fill=C_SOFT, stroke=C_BORDER, radius=6)
    draw_label(c, "TRƯỚC  •  XE PHÁT TRỰC TIẾP", M + 24, by + bh - 44, C_SURFACE, C_MUTED)
    draw_p(c, "Cột ăng-ten 25 m (mặt đất)", M + 24, by + bh - 64, hw - 48, st("h2a", "DVB", 18.0, 23.0, C_INK))
    draw_list(c, [
        "Đỗ ngoài rìa an toàn tại (240, 240 m).",
        "Nhà cao 25–34 m chặn tầm nhìn thẳng.",
        "Suy hao NLoS đô thị và tán cây dày.",
        "Không tiến sâu vào vùng ngập, sạt lở.",
    ], M + 24, by + bh - 106, hw - 48, S_BODY, gap=14.0, dot_color=C_MUTED)
    draw_box(c, M + 24, by + 22, hw - 48, 48, fill=C_WHITE, stroke=C_BORDER, radius=5)
    draw_p(c, "Tỷ lệ phục vụ (J=80):  <b>4.8%</b>   •   Trễ <b>103.8 ms</b>",
           M + 34, by + 54, hw - 68, st("s2a", "DV", 14.0, 18.0, C_BODY, TA_CENTER))

    # Right: After (subtle single-accent hairline)
    rx = M + hw + 26
    draw_box(c, rx, by, hw, bh, fill=C_WHITE, stroke=C_BORDER_MD, radius=6, lw=0.9, top_line=C_ACC)
    draw_label(c, "SAU  •  UAV-gNB + XE 6×6 (IAB)", rx + 24, by + bh - 44, C_SURFACE, C_ACC)
    draw_p(c, "Trạm 5G bay 50–100 m", rx + 24, by + bh - 64, hw - 48, st("h2b", "DVB", 18.0, 23.0, C_INK))
    draw_list(c, [
        "Cất cánh từ Helipad (350, 350 m).",
        "Vượt vật cản, tăng mạnh xác suất LoS.",
        "AI SPOR bám cụm 20–80 user di động.",
        "Backhaul 5G IAB 40 MHz nối về xe.",
    ], rx + 24, by + bh - 106, hw - 48, S_BODY, gap=14.0, dot_color=C_ACC)
    draw_box(c, rx + 24, by + 22, hw - 48, 48, fill=C_SURFACE, stroke=None, radius=5)
    draw_p(c, "Tỷ lệ phục vụ (J=80):  <font color='#1D4ED8'><b>57.3%</b></font>   •   Trễ <font color='#1D4ED8'><b>11.2 ms</b></font>",
           rx + 34, by + 54, hw - 68, st("s2b", "DV", 14.0, 18.0, C_INK, TA_CENTER))

    draw_p(c, "Nguồn đối chứng: comparison_results/split_ue_benchmark.json (3GPP TR 38.901 UMa, P_i = 0.5).",
           M, 52, W - 2 * M, S_FOOT_C)


def s03_architecture(c):
    draw_chrome(c, 3, "02  •  KIẾN TRÚC TỔNG THỂ", "Hệ thống đồng mô phỏng vòng kín 4 lớp thời gian thực")

    bw = W - 2 * M
    # Top: Layer 4
    l4_y, l4_h = TOP_Y - 70, 64
    draw_box(c, M, l4_y, bw, l4_h, fill=C_SOFT, stroke=C_BORDER, radius=6)
    draw_p(c, "<b>Lớp 4 — Web Live Dashboard</b>   <font color='#6B7280'>(HTTP :8080)</font>",
           M + 20, l4_y + 42, 400, st("a4t", "DVB", 15.5, 19.0, C_INK))
    draw_p(c, "Chuyển kịch bản  •  So Sánh Live &amp; CSV  •  Manual override",
           M + 410, l4_y + 40, bw - 426, st("a4r", "DV", 12.8, 16.5, C_MUTED, TA_RIGHT))

    draw_arrow(c, W / 2, l4_y, W / 2, l4_y - 34, C_MUTED, 1.5, both=True)
    draw_p(c, "HTTP / JSON", W / 2 + 12, l4_y - 10, 140, st("ah", "DVB", 10.0, 13.0, C_MUTED))

    # Middle: Layer 2 (only accented layer)
    l2_y, l2_h = l4_y - 34 - 118, 118
    draw_box(c, M, l2_y, bw, l2_h, fill=C_SURFACE, stroke=C_BORDER_MD, radius=6, lw=0.9, top_line=C_ACC)
    draw_p(c, "<b>Lớp 2 — Điều phối ROS 2 Humble</b>   <font color='#1D4ED8'>(5 node phân tán)</font>",
           M + 20, l2_y + l2_h - 16, bw - 40, st("a2t", "DVB", 15.0, 19.0, C_INK))

    nodes = [
        ("User / IoT", "10 Hz"),
        ("AI SPOR", "2 Hz"),
        ("Bay 3D", "20 Hz"),
        ("UDP Bridge", "6.7 Hz"),
        ("Web API", ":8080"),
    ]
    nw = (bw - 40 - 4 * 12) / 5.0
    nh = 58
    for i, (nm, rt) in enumerate(nodes):
        nx = M + 20 + i * (nw + 12)
        draw_box(c, nx, l2_y + 16, nw, nh, fill=C_WHITE, stroke=C_BORDER_MD, radius=5, lw=0.7)
        draw_p(c, nm, nx + 6, l2_y + 62, nw - 12, st("nm3", "DVB", 14.0, 17.5, C_INK, TA_CENTER))
        draw_p(c, rt, nx + 6, l2_y + 40, nw - 12, st("rt3", "DVB", 11.8, 15.0, C_ACC if i in (1, 3) else C_MUTED, TA_CENTER))
        if i < 4:
            draw_arrow(c, nx + nw, l2_y + 45, nx + nw + 12, l2_y + 45, C_MUTED, 1.2, head=4.5)

    # Bottom: Layer 1 & Layer 3
    bot_h = 104
    bot_y = l2_y - 38 - bot_h
    hw = (bw - 26) / 2.0

    draw_arrow(c, M + hw / 2, l2_y, M + hw / 2, bot_y + bot_h, C_MUTED, 1.5, both=True)
    draw_p(c, "ros_gz_bridge", M + hw / 2 + 12, l2_y - 12, 160, st("agz", "DVM", 10.6, 13.0, C_SUB))

    draw_arrow(c, M + hw + 26 + hw / 2, l2_y, M + hw + 26 + hw / 2, bot_y + bot_h, C_ACC, 1.5, both=True)
    draw_p(c, "UDP :9998 (LAN)", M + hw + 38 + hw / 2, l2_y - 12, 180, st("aud", "DVM", 10.6, 13.0, C_ACC))

    draw_box(c, M, bot_y, hw, bot_h, fill=C_SOFT, stroke=C_BORDER, radius=6)
    draw_p(c, "<b>Lớp 1 — Gazebo Sim 8</b>", M + 20, bot_y + bot_h - 18, hw - 36, st("l1h", "DVB", 15.8, 20.0, C_INK))
    draw_p(c, "Vật lý 3D, đô thị NLoS 1:10, UAV &amp; Xe 6×6", M + 20, bot_y + bot_h - 46, hw - 36, S_BODY_14)

    lx3 = M + hw + 26
    draw_box(c, lx3, bot_y, hw, bot_h, fill=C_SOFT, stroke=C_BORDER_MD, radius=6, left_line=C_ACC)
    draw_p(c, "<b>Lớp 3 — 5G-LENA v5.3 Split-UE</b>", lx3 + 20, bot_y + bot_h - 18, hw - 36, st("l3h", "DVB", 15.8, 20.0, C_INK))
    draw_p(c, "C++ full-stack 3GPP  •  ~40 ms / bước (~25 Hz)", lx3 + 20, bot_y + bot_h - 46, hw - 36, S_BODY_14)

    draw_p(c, "Nhịp đồng bộ:  Bay <b>20 Hz</b>  ›  User <b>10 Hz</b>  ›  5G-LENA <b>6.7 Hz</b> (cửa sổ 20 ms)  ›  AI SPOR <b>2 Hz</b>",
           M, 56, bw, st("tm3", "DV", 12.2, 16.0, C_MUTED, TA_CENTER))


def s04_gazebo(c):
    draw_chrome(c, 4, "03  •  LỚP 1 — VẬT LÝ 3D", "Gazebo Sim 8 tái hiện đô thị NLoS tỷ lệ 1:10")

    lw = 358
    lh = 358
    ly = TOP_Y - lh - 12
    draw_box(c, M, ly, lw, lh, fill=C_WHITE, stroke=C_BORDER, radius=6)
    draw_img(c, VALLEY_THUMB_PATH, M + 8, ly + 8, lw - 16, lh - 16, border=False)

    rx = M + lw + 38
    rw = W - M - rx

    draw_p(c, "Môi trường 3D &amp; cầu nối cảm biến", rx, TOP_Y - 18, rw, st("h4r", "DVB", 17.5, 22.0, C_INK))

    draw_list(c, [
        "<b>Nhà cao 25–34 m</b> và <b>96 cây xanh</b> tạo NLoS.",
        "<b>UAV x500_base</b> cất cánh tại Helipad (-65, -65).",
        "<b>Xe 6×6</b> mang cột 25 m và chảo 5G NTN.",
        "<b>ros_gz_bridge</b> nối <code>cmd_vel</code>, <code>enable</code>, <code>odom</code>.",
        "Hỗ trợ cả GUI 3D và <b>Headless</b> trong Docker.",
    ], rx, TOP_Y - 62, rw, S_BODY, gap=16.0, dot_color=C_MUTED)

    draw_box(c, rx, ly + 4, rw, 84, fill=C_SURFACE, stroke=C_BORDER, radius=6, left_line=C_ACC)
    draw_p(c, "<b>Ánh xạ tọa độ (1:10)</b>", rx + 18, ly + 72, rw - 32, st("mp4", "DVB", 14.0, 18.0, C_INK))
    draw_p(c, "wx = (gz_x + 100) × 10   |   h = gz_z × 5", rx + 18, ly + 45, rw - 32,
           st("mc4", "DVM", 12.8, 17.0, C_ACC))


def s05_ros2(c):
    draw_chrome(c, 5, "04  •  LỚP 2 — ROS 2 HUMBLE", "5 Node ROS 2 điều phối phân tán và bảo đảm an toàn bay")

    bw = W - 2 * M
    cw = (bw - 2 * GAP) / 3.0
    ch = 248
    cy = TOP_Y - ch - 12

    cards = [
        ("Tầng Mạng &amp; Cầu nối", "10 Hz  •  6.7 Hz", [
            "<b>iot_network_node</b><br/>Maxwell–Boltzmann &amp; Poisson.",
            "<b>ns3_co_sim_bridge</b><br/>UDP :9998 (150 ms).",
            "Đổi IP worker LAN nóng.",
        ]),
        ("Tầng AI &amp; Dashboard", "2.0 Hz  •  HTTP", [
            "<b>ppo_policy_node</b><br/>Suy luận SPOR (SHA-256).",
            "<b>live_dashboard_node</b><br/>Phục vụ Web UI :8080.",
            "Chạy benchmark đa tập.",
        ]),
        ("Điều khiển Bay &amp; HITL", "20 Hz", [
            "<b>uav_fleet_controller</b><br/>Bám quỹ đạo world↔body.",
            "8 chế độ nóng: <code>spor</code>, <code>manual</code>…",
            "Con người toàn quyền ghi đè.",
        ]),
    ]

    for i, (title, rate, bullets) in enumerate(cards):
        cx = M + i * (cw + GAP)
        draw_box(c, cx, cy, cw, ch, fill=C_SOFT, stroke=C_BORDER, radius=6, top_line=C_ACC if i == 2 else None)
        draw_p(c, title, cx + 18, cy + ch - 20, cw - 36, S_CARD_H)
        draw_label(c, rate, cx + 18, cy + ch - 64, C_WHITE, C_ACC if i == 2 else C_MUTED)
        draw_list(c, bullets, cx + 18, cy + ch - 84, cw - 36, S_BODY_14, gap=13.0, dot_color=C_MUTED)

    # Bottom safety highlight bar (clean charcoal)
    sy = BOT_Y + 14
    sh = 86
    draw_box(c, M, sy, bw, sh, fill=C_INK, stroke=None, radius=6, left_line=C_ACC_DK)
    draw_p(c, "<font color='#60A5FA'><b>QUY TRÌNH HẠ CÁNH AN TOÀN</b></font>   <font color='#9CA3AF'>(uav_fleet_controller.py)</font>",
           M + 22, sy + sh - 18, bw - 44, st("sfh", "DVB", 14.2, 18.0, C_WHITE))
    draw_p(c, "Về Helipad ở <b>z ≥ 12 m</b>  →  Hãm <b>vz ∈ [-0.85, 0.5] m/s</b> khi z &lt; 2.5 m  →  Tắt motor khi <b>z ≤ 0.50 m</b> &amp; sai số <b>≤ 2.0 m</b>",
           M + 22, sy + sh - 46, bw - 44, st("sfb", "DV", 13.8, 18.5, C_DARK_TXT))


def s06_channel(c):
    draw_chrome(c, 6, "05  •  KÊNH TRUYỀN 3GPP", "Kênh 3GPP TR 38.901 UMa giải thích lợi thế độ cao UAV")

    bw = W - 2 * M
    lw = 368
    rw = bw - lw - 26
    ch = 266
    cy = TOP_Y - ch - 10

    # Left: Key RF parameters (neutral charcoal)
    draw_box(c, M, cy, lw, ch, fill=C_INK, stroke=None, radius=6)
    draw_p(c, "Tham số 5G NR n78 (3.5 GHz)", M + 22, cy + ch - 22, lw - 44,
           st("ch6h", "DVB", 15.8, 20.0, C_WHITE))
    draw_list(c, [
        "Access: <b>20 MHz</b>, EIRP <b>41.02 dBm</b>",
        "Ngưỡng giải mã: <b>SNR ≥ 5.0 dB</b>",
        "LoS / NLoS: <b>β = 22.0 / 39.08</b>",
        "Tán cây đô thị: <b>+4.0 dB clutter</b>",
        "Shadowing: <b>4.0 dB / 6.0 dB</b>",
    ], M + 22, cy + ch - 60, lw - 44, S_BODY_DARK, gap=13.5, dot_color=C_DARK_SUB)

    # Right: Clean monochrome Link Budget table
    rx = M + lw + 26
    draw_box(c, rx, cy, rw, ch, fill=C_WHITE, stroke=C_BORDER, radius=6)
    draw_p(c, "Quỹ đường truyền tất định (Link Budget)", rx + 20, cy + ch - 20, rw - 40, S_CARD_H)

    rows = [
        [Paragraph("Cự ly", S_TH), Paragraph("UAV (95 m)", S_TH), Paragraph("Xe (25 m)", S_TH), Paragraph("Đạt", S_TH)],
        [Paragraph("<b>100 m</b>", S_TD_B), Paragraph("+48.9 dB<br/><font size='10' color='#6B7280'>LoS 72.5%</font>", S_TD),
         Paragraph("+37.2 dB<br/><font size='10' color='#6B7280'>LoS 9.3%</font>", S_TD), Paragraph("CQI 15", S_TD_ACC)],
        [Paragraph("<b>300 m</b>", S_TD_B), Paragraph("+20.2 dB<br/><font size='10' color='#6B7280'>LoS 13.2%</font>", S_TD),
         Paragraph("+17.9 dB<br/><font size='10' color='#6B7280'>LoS 3.6%</font>", S_TD), Paragraph("CQI 11", S_TD_ACC)],
        [Paragraph("<b>500 m</b>", S_TD_B), Paragraph("+10.2 dB<br/><font size='10' color='#6B7280'>LoS 6.7%</font>", S_TD),
         Paragraph("+9.1 dB<br/><font size='10' color='#6B7280'>LoS 2.9%</font>", S_TD), Paragraph("CQI 7", S_TD_ACC)],
    ]
    cw_list = [90, 146, 138, rw - 40 - 374]
    t = Table(rows, colWidths=cw_list)
    t.setStyle(TableStyle([
        ("BACKGROUND", (0, 0), (-1, 0), C_DARK_CARD),
        ("VALIGN", (0, 0), (-1, -1), "MIDDLE"),
        ("TOPPADDING", (0, 0), (-1, -1), 10),
        ("BOTTOMPADDING", (0, 0), (-1, -1), 10),
        ("GRID", (0, 0), (-1, -1), 0.6, C_BORDER),
        ("BACKGROUND", (0, 2), (-1, 2), C_SOFT),
        ("LINEBELOW", (0, 0), (-1, 0), 1.4, C_ACC),
    ]))
    _, th = t.wrap(sum(cw_list), 300)
    t.drawOn(c, rx + 20, cy + ch - 56 - th)

    # Bottom Backhaul strip
    sy = BOT_Y + 14
    sh = 76
    draw_box(c, M, sy, bw, sh, fill=C_SURFACE, stroke=C_BORDER, radius=6, left_line=C_ACC)
    draw_p(c, "<b>5G IAB Backhaul (TR 36.777 UMa-AV)</b>  —  40 MHz, MIMO +12 dBi, d_3D = 1077 m",
           M + 22, sy + sh - 16, bw - 44, st("bh6a", "DVB", 14.0, 18.0, C_INK))
    draw_p(c, "LoS <b>83.6%</b>   •   SNR <b>+33.6 dB</b>   •   Dung lượng <font color='#1D4ED8'><b>446.9 Mbps</b></font>",
           M + 22, sy + sh - 44, bw - 44, st("bh6b", "DV", 14.8, 19.0, C_BODY))


def s07_5glena_slicing(c):
    draw_chrome(c, 7, "06  •  LỚP 3 — 5G-LENA V5.3", "5G-LENA v5.3 chạy full-stack 3GPP với 2 lát mạng ưu tiên")

    bw = W - 2 * M
    lw = 446
    rw = bw - lw - 28

    # Left: Quiet monochrome 5-layer stack
    layers = [
        ("UDP &amp; EPC", "OnDemandUdpSender  •  NrPointToPointEpcHelper"),
        ("QoS &amp; Slicing", "NrQosFlow  •  GnbBwpManagerAlgorithm"),
        ("PDCP / RLC / HARQ", "Đo Delay &amp; PDR thực  •  RLF tắt an toàn"),
        ("MAC Scheduler", "NrMacSchedulerOfdmaPF (106 RBG, μ = 0)"),
        ("PHY &amp; UMa Channel", "ThreeGpp UMa  •  DlDataSinr &amp; CQI Trace"),
    ]
    lh = 58
    lgap = 12
    for i, (lt, ld) in enumerate(layers):
        ly = TOP_Y - 12 - (i + 1) * lh - i * lgap
        is_hl = i in (1, 3)
        draw_box(c, M, ly, lw, lh, fill=C_SOFT if not is_hl else C_WHITE,
                 stroke=C_BORDER_MD if is_hl else C_BORDER, radius=6,
                 left_line=C_ACC if is_hl else None)
        draw_p(c, lt, M + 18, ly + lh - 11, lw - 32, st("l7t", "DVB", 15.0, 18.5, C_INK))
        draw_p(c, ld, M + 18, ly + lh - 32, lw - 32, st("l7d", "DV", 12.6, 15.5, C_MUTED))
        if i < len(layers) - 1:
            draw_arrow(c, M + lw / 2, ly, M + lw / 2, ly - lgap, C_MUTED, 1.2, head=4.5)

    # Right: 2 clean Slicing cards
    rx = M + lw + 28
    ch = 160
    c1y = TOP_Y - 12 - ch
    draw_box(c, rx, c1y, rw, ch, fill=C_WHITE, stroke=C_BORDER_MD, radius=6, lw=0.9, top_line=C_ACC)
    draw_label(c, "URLLC  •  CỨU HỘ & Y TẾ", rx + 22, c1y + ch - 42, C_SURFACE, C_ACC)
    draw_p(c, "Ưu tiên ×1.35", rx + 22, c1y + ch - 60, rw - 44, st("sl7u", "DVB", 22.0, 26.0, C_ACC))
    draw_list(c, [
        "Gói <b>256 B / 2 ms</b> (~20% UE).",
        "Luôn ưu tiên vào tầng <b>FG</b> full-stack.",
    ], rx + 22, c1y + ch - 96, rw - 44, S_BODY_14, gap=8.0, dot_color=C_ACC)

    c2y = c1y - 18 - ch
    draw_box(c, rx, c2y, rw, ch, fill=C_SOFT, stroke=C_BORDER, radius=6)
    draw_label(c, "eMBB  •  NGƯỜI DÂN", rx + 22, c2y + ch - 42, C_WHITE, C_MUTED)
    draw_p(c, "Trọng số ×1.00", rx + 22, c2y + ch - 60, rw - 44, st("sl7e", "DVB", 22.0, 26.0, C_INK))
    draw_list(c, [
        "Gói <b>768 B / 2 ms</b> (~80% UE).",
        "Chia sẻ động OFDMA Proportional Fair.",
    ], rx + 22, c2y + ch - 96, rw - 44, S_BODY_14, gap=8.0, dot_color=C_MUTED)

    draw_p(c, "Biên dịch: ns-3-dev + cttc-lena/nr (5g-lena-v5.3.y), C++23 -O3, Eigen3, UDP JSON :9998.",
           M, 52, bw, S_FOOT_C)


def s08_split_ue_arch(c):
    draw_chrome(c, 8, "07  •  ĐỘT PHÁ KỸ THUẬT", "Split-UE tách 8 UE trọng tâm và tiêm tải nền vào lõi 5G")

    bw = W - 2 * M
    draw_box(c, M, TOP_Y - 56, bw, 46, fill=C_SURFACE, stroke=C_BORDER, radius=6)
    draw_p(c, "<b>Nghẽn gốc (Monolithic):</b>  Chạy 60–80 UE full-stack chỉ đạt <b>1.4–2.0 Hz</b> (489–740 ms/bước) — vỡ nhịp ROS 2.",
           M + 20, TOP_Y - 22, bw - 40, st("p8", "DV", 14.0, 18.0, C_INK, TA_CENTER))

    dy = 128
    dh = 224
    w1, w2, w3 = 212, 310, 262
    gap_d = (bw - w1 - w2 - w3) / 2.0

    # Step 1
    x1 = M
    draw_box(c, x1, dy, w1, dh, fill=C_SOFT, stroke=C_BORDER, radius=6)
    draw_p(c, "<b>1. Đầu vào</b>", x1 + 18, dy + dh - 20, w1 - 36, S_CARD_H)
    draw_p(c, "J ≤ 80 UE", x1 + 18, dy + dh - 56, w1 - 36, st("d81", "DVB", 26.0, 30.0, C_INK, TA_CENTER))
    draw_list(c, [
        "Ưu tiên URLLC trước.",
        "Rồi tới eMBB gần trạm.",
    ], x1 + 18, dy + 94, w1 - 36, S_BODY_14, gap=10.0, dot_color=C_MUTED)

    # Step 2: FG & BG (neutral gray vs clean white with accent line)
    x2 = x1 + w1 + gap_d
    th_box = 104
    draw_box(c, x2, dy + dh - th_box, w2, th_box, fill=C_WHITE, stroke=C_BORDER_MD, radius=6, left_line=C_ACC)
    draw_p(c, "<b>FG = 8 UE trọng tâm</b>", x2 + 18, dy + dh - 18, w2 - 36, S_CARD_H)
    draw_p(c, "Full-stack 3GPP UMa • HARQ • RLC • UDP", x2 + 18, dy + dh - 48, w2 - 36, S_BODY_14)

    draw_box(c, x2, dy, w2, th_box, fill=C_SURFACE, stroke=C_BORDER, radius=6)
    draw_p(c, "<b>BG = N − 8 UE nền</b>  (~40–74 µs)", x2 + 18, dy + th_box - 18, w2 - 36, S_CARD_H)
    draw_p(c, "Tính tải RBG chiếm &amp; nhiễu nền IoT", x2 + 18, dy + th_box - 48, w2 - 36, S_BODY_14)

    draw_arrow(c, x1 + w1, dy + dh * 0.65, x2, dy + dh - th_box / 2, C_ACC, 1.8)
    draw_arrow(c, x1 + w1, dy + dh * 0.35, x2, dy + th_box / 2, C_MUTED, 1.8)

    # Step 3: Native Cell (charcoal)
    x3 = x2 + w2 + gap_d
    draw_box(c, x3, dy, w3, dh, fill=C_INK, stroke=None, radius=6)
    draw_p(c, "<b>3. Cell 5G-LENA thực</b>", x3 + 18, dy + dh - 20, w3 - 36,
           st("d83h", "DVB", 15.5, 19.5, C_WHITE))

    draw_box(c, x3 + 16, dy + 114, w3 - 32, 54, fill=C_DARK_CARD, stroke=C_DARK_LINE, radius=5)
    draw_p(c, "SetDlNotchedRbgMask()", x3 + 22, dy + 154, w3 - 44, st("c8a", "DVM", 11.2, 14.0, C_ACC_DK, TA_CENTER))
    draw_p(c, "Chiếm dụng RBG nền thật", x3 + 22, dy + 134, w3 - 44, st("c8a2", "DV", 10.8, 14.0, C_DARK_TXT, TA_CENTER))

    draw_box(c, x3 + 16, dy + 44, w3 - 32, 54, fill=C_DARK_CARD, stroke=C_DARK_LINE, radius=5)
    draw_p(c, "SetNoiseFigure()", x3 + 22, dy + 84, w3 - 44, st("c8b", "DVM", 11.2, 14.0, C_ACC_DK, TA_CENTER))
    draw_p(c, "Tiêm nhiễu nền IoT vào PHY", x3 + 22, dy + 64, w3 - 44, st("c8b2", "DV", 10.8, 14.0, C_DARK_TXT, TA_CENTER))

    draw_p(c, "<b>~40 ms / bước (O(1))</b>", x3 + 16, dy + 28, w3 - 32,
           st("r8b", "DVB", 13.0, 16.0, C_ACC_DK, TA_CENTER))

    draw_arrow(c, x2 + w2, dy + dh - th_box / 2, x3, dy + 150, C_ACC, 1.8)
    draw_arrow(c, x2 + w2, dy + th_box / 2, x3, dy + 72, C_MUTED, 1.8)

    draw_p(c, "Luôn chừa ≥ 2 RBG trống để tuân thủ NS_ASSERT(!remainingRbgSet.empty()) của OFDMA scheduler.",
           M, 78, bw, S_FOOT_C)


def s09_split_ue_bench(c):
    draw_chrome(c, 9, "08  •  HIỆU NĂNG THỰC NGHIỆM", "Split-UE tăng tốc 5G-LENA tới 18.65×, giữ ~24–25 Hz ở 80 UE")

    bw = W - 2 * M
    kw = (bw - 2 * GAP) / 3.0
    kh = 86
    ky = TOP_Y - kh - 8
    bigs = [
        ("18.65×", "Tăng tốc bước tại J = 60", C_ACC),
        ("~40 ms", "Độ trễ mô phỏng (O(1))", C_INK),
        ("36.63×", "Giảm Warm-up (2.27 → 0.06 s)", C_INK),
    ]
    for i, (val, lbl, col) in enumerate(bigs):
        kx = M + i * (kw + GAP)
        draw_box(c, kx, ky, kw, kh, fill=C_SOFT, stroke=C_BORDER, radius=6, top_line=C_ACC if i == 0 else None)
        draw_p(c, val, kx + 16, ky + kh - 16, kw - 32, st("bn9", "DVB", 29.0, 34.0, col, TA_CENTER))
        draw_p(c, lbl, kx + 16, ky + 28, kw - 32, st("bl9", "DV", 12.2, 16.0, C_MUTED, TA_CENTER))

    cy = 62
    ch = ky - cy - 16
    draw_box(c, M, cy, bw, ch, fill=C_WHITE, stroke=C_BORDER, radius=6)
    draw_img(c, SPLIT_CHART_PATH, M + 12, cy + 8, bw - 24, ch - 16, border=False)

    draw_p(c, "Nguồn: comparison_results/split_ue_benchmark.json  •  20 MHz, μ=0, 106 RBG, window=20 ms, optimized (-O3).",
           M, 48, bw, S_FOOT_C)


def s10_ai_spor(c):
    draw_chrome(c, 10, "09  •  AI & TỐI ƯU HÓA", "AI SPOR tối ưu đồng thời quỹ đạo 3D và phân bổ OFDMA")

    bw = W - 2 * M
    cw = (bw - 2 * GAP) / 3.0
    ch = 330
    cy = TOP_Y - ch - 12

    draw_box(c, M, cy, cw, ch, fill=C_SOFT, stroke=C_BORDER, radius=6)
    draw_p(c, "1. Bài toán MDP (80-UE)", M + 20, cy + ch - 22, cw - 40, S_CARD_H)
    draw_list(c, [
        "State: UAV &amp; J user.",
        "Action: (Δx,Δy,Δh) + bw.",
        "Năng lượng <b>Zeng 2019</b>.",
        "Bước quyết định: <b>2.0 s</b>.",
    ], M + 20, cy + ch - 60, cw - 40, S_BODY_14, gap=14.0, dot_color=C_MUTED)
    draw_box(c, M + 16, cy + 20, cw - 32, 60, fill=C_WHITE, stroke=C_BORDER, radius=5)
    draw_p(c, "<b>r = 0.4·r_dtr + 0.4·r_ser − 0.2·r_dis</b>",
           M + 20, cy + 58, cw - 40, st("rw10", "DVB", 11.4, 15.0, C_INK, TA_CENTER))

    x2 = M + cw + GAP
    draw_box(c, x2, cy, cw, ch, fill=C_SOFT, stroke=C_BORDER, radius=6)
    draw_p(c, "2. Kiến trúc SFE-PPO", x2 + 20, cy + ch - 22, cw - 40, S_CARD_H)
    draw_list(c, [
        "Backbone <b>256 → 256 ReLU</b>.",
        "Actor/Critic: <b>256 → 128</b>.",
        "Lịch cosine <b>SGDR</b>.",
        "<b>300k bước</b> (3,000 tập).",
    ], x2 + 20, cy + ch - 60, cw - 40, S_BODY_14, gap=14.0, dot_color=C_MUTED)
    draw_box(c, x2 + 16, cy + 20, cw - 32, 60, fill=C_WHITE, stroke=C_BORDER, radius=5)
    draw_p(c, "Suy luận CPU nhẹ ở <b>2.0 Hz</b>",
           x2 + 20, cy + 58, cw - 40, st("in10", "DVB", 13.2, 17.0, C_INK, TA_CENTER))

    x3 = x2 + cw + GAP
    draw_box(c, x3, cy, cw, ch, fill=C_WHITE, stroke=C_BORDER_MD, radius=6, top_line=C_ACC)
    draw_p(c, "3. Toàn vẹn SHA-256", x3 + 20, cy + ch - 22, cw - 40, S_CARD_H)
    draw_list(c, [
        "Hợp đồng <code>sb3_v2</code> bắt buộc.",
        "Kiểm tra <code>spor_uav.zip</code>.",
        "Khớp <code>vecnorm</code> &amp; 3 file mã.",
        "Từ chối nạp nếu sai 1 bit.",
    ], x3 + 20, cy + ch - 60, cw - 40, S_BODY_14, gap=14.0, dot_color=C_ACC)
    draw_box(c, x3 + 16, cy + 20, cw - 32, 60, fill=C_SURFACE, stroke=None, radius=5)
    draw_p(c, "<font color='#1D4ED8'><b>5 mã băm SHA-256 Verified</b></font>",
           x3 + 20, cy + 58, cw - 40, st("sh10", "DVB", 12.6, 16.5, C_ACC, TA_CENTER))


def s11_ai_results(c):
    draw_chrome(c, 11, "10  •  ĐỐI CHỨNG AI", "SPOR vượt +62.2% tỷ lệ phục vụ so với PPO và DDPG")

    bw = W - 2 * M
    lw = 562
    ch = 354
    cy = TOP_Y - ch - 12

    draw_box(c, M, cy, lw, ch, fill=C_WHITE, stroke=C_BORDER, radius=6)
    draw_img(c, PROJECT_DIR / "ppo" / "results" / "convergence_curves.png",
             M + 10, cy + 10, lw - 20, ch - 20, border=False)

    rx = M + lw + 24
    rw = bw - lw - 24
    kpis = [
        ("64.94%", "Service Ratio R_s (SPOR)", C_ACC, True),
        ("+62.19%", "Cao hơn PPO (40.04%)", C_INK, False),
        ("−29.02%", "Giảm cự ly vs DDPG", C_INK, False),
    ]
    kh = 82
    for i, (val, lbl, col, hl) in enumerate(kpis):
        ky = TOP_Y - 12 - (i + 1) * kh - i * 14
        draw_box(c, rx, ky, rw, kh, fill=C_SOFT, stroke=C_BORDER, radius=6, left_line=C_ACC if hl else None)
        draw_p(c, val, rx + 20, ky + kh - 14, rw - 32, st("kv11", "DVB", 27.0, 31.0, col))
        draw_p(c, lbl, rx + 20, ky + 30, rw - 32, st("kl11", "DV", 12.6, 16.5, C_MUTED))

    ny = cy
    nh = 74
    draw_box(c, rx, ny, rw, nh, fill=C_INK, stroke=None, radius=6)
    draw_p(c, "<font color='#60A5FA'><b>Model triển khai 80-UE (UMa)</b></font>",
           rx + 18, ny + nh - 14, rw - 32, st("n11a", "DVB", 12.2, 16.0, C_WHITE))
    draw_p(c, "73.3 Mbps  •  R_s 42.3%  •  EE 0.47 Mbit/J",
           rx + 18, ny + nh - 38, rw - 32, st("n11b", "DV", 12.2, 16.0, C_DARK_TXT))

    draw_p(c, "Nguồn: ppo/results/evaluation.json (30 tập held-out, J=30, P_i=0.5) &amp; ppo/models/ppo_model_meta.json.",
           M, 52, bw, S_FOOT_C)


def s12_traj_scale(c):
    draw_chrome(c, 12, "11  •  QUỸ ĐẠO & MỞ RỘNG", "Quỹ đạo 3D bám cụm di động, ổn định tới 80 người dùng")

    bw = W - 2 * M
    lw = 352
    ch = 352
    cy = TOP_Y - ch - 12

    draw_box(c, M, cy, lw, ch, fill=C_WHITE, stroke=C_BORDER, radius=6)
    draw_img(c, PROJECT_DIR / "ppo" / "results" / "ppo_trajectories.png",
             M + 8, cy + 8, lw - 16, ch - 16, border=False)

    rx = M + lw + 24
    rw = bw - lw - 24
    sh = 212
    draw_box(c, rx, TOP_Y - 12 - sh, rw, sh, fill=C_WHITE, stroke=C_BORDER, radius=6)
    draw_img(c, PROJECT_DIR / "ppo" / "results" / "scalability_and_demand.png",
             rx + 8, TOP_Y - 12 - sh + 8, rw - 16, sh - 16, border=False)

    ty = cy
    th = ch - sh - 16
    draw_box(c, rx, ty, rw, th, fill=C_SOFT, stroke=C_BORDER, radius=6, left_line=C_ACC)
    draw_list(c, [
        "<b>J = 20 → 80:</b> vẫn giữ R_s <b>50.8%</b> ở tải cao.",
        "<b>P_i = 0.2 → 0.8:</b> R_s ổn định <b>63.9%–67.7%</b>.",
        "Hiệu suất năng lượng tăng đạt <b>1.10 Mbit/J</b>.",
    ], rx + 20, ty + th - 20, rw - 36, S_BODY_14, gap=12.0, dot_color=C_MUTED)

    draw_p(c, "Nguồn: ppo/results/ppo_trajectories.png  •  scalability_and_demand.png  •  evaluation.json.",
           M, 52, bw, S_FOOT_C)


def s13_vehicle_vs_uav(c):
    draw_chrome(c, 13, "12  •  ĐỐI CHỨNG THỰC NGHIỆM", "UAV-gNB phục vụ gấp 11.9× và giảm trễ 9.2× so với Xe trực tiếp")

    bw = W - 2 * M
    lw = 540
    ch = 356
    cy = TOP_Y - ch - 12

    draw_box(c, M, cy, lw, ch, fill=C_WHITE, stroke=C_BORDER, radius=6)
    draw_img(c, PROJECT_DIR / "comparison_results" / "comparison_vehicle_vs_uav.png",
             M + 8, cy + 8, lw - 16, ch - 16, border=False)

    rx = M + lw + 24
    rw = bw - lw - 24
    cards = [
        ("57.3%", "4.8%  →  57.3%  (~11.9×)", "Service Ratio R_s (J=80)", C_ACC, True),
        ("11.2 ms", "103.8 ms  →  11.2 ms  (↓9.2×)", "Độ trễ gói RLC/HARQ", C_INK, False),
        ("95.0%", "14.7%  →  95.0%  (+80.3 đ%)", "Tỷ lệ nhận gói PDR", C_INK, False),
    ]
    kh = 92
    for i, (big, sub, lbl, col, hl) in enumerate(cards):
        ky = TOP_Y - 12 - (i + 1) * kh - i * 14
        draw_box(c, rx, ky, rw, kh, fill=C_SOFT, stroke=C_BORDER, radius=6, left_line=C_ACC if hl else None)
        draw_p(c, big, rx + 20, ky + kh - 12, rw - 32, st("v13", "DVB", 28.0, 32.0, col))
        draw_p(c, f"<b>{lbl}</b>", rx + 20, ky + 40, rw - 32, st("l13", "DVB", 12.0, 15.0, C_INK))
        draw_p(c, sub, rx + 20, ky + 22, rw - 32, st("s13", "DV", 11.0, 14.0, C_MUTED))

    draw_box(c, rx, cy, rw, 52, fill=C_INK, stroke=None, radius=6)
    draw_p(c, "Rate:  <b>1.26 → 48.91 Mbps</b>  (~38.8×)",
           rx + 12, cy + 33, rw - 24, st("r13", "DVB", 12.2, 15.5, C_WHITE, TA_CENTER))

    draw_p(c, "Nguồn: comparison_results/split_ue_benchmark.json (5G-LENA J=80, P_i=0.5) &amp; comparison_vehicle_vs_uav.png.",
           M, 52, bw, S_FOOT_C)


def s14_dashboard_devops(c):
    draw_chrome(c, 14, "13  •  DEMO & TRIỂN KHAI", "Sẵn sàng demo với Dashboard :8080, LAN Worker và Docker")

    bw = W - 2 * M
    cw = (bw - 24) / 2.0
    ch = 158

    grid = [
        ("1. Web Live Dashboard", ":8080", [
            "So Sánh Live (30 / 60 / 120 s / pha).",
            "Xuất CSV trực tiếp và biểu đồ R_s(t).",
            "Hiển thị FG/BG, CQI, Delay, PDR, Backhaul.",
        ]),
        ("2. Chạy Phân tán LAN", "2 máy", [
            "Tách 5G-LENA sang máy thứ 2.",
            "Chạy <code>start_5glena_worker.sh</code> (:9998).",
            "Đổi nóng <code>LENA_HOST</code> trên Web UI.",
        ]),
        ("3. Đóng gói Docker", "Compose", [
            "Tích hợp ROS 2 + Gazebo + 5G-LENA -O3.",
            "Headless đa nền tảng: <code>docker compose up</code>.",
            "Linux GUI X11: kèm <code>docker-compose.gui.yml</code>.",
        ]),
        ("4. Kiểm thử Tự động", "CLI", [
            "<code>verify_system.py</code>: SDF + SHA-256 + UDP.",
            "<code>benchmark_5glena_split_ue.py</code>: đo tốc độ.",
            "<code>compare_vehicle_vs_uav.py</code>: đa tập cùng seed.",
        ]),
    ]

    for i, (title, pill, bullets) in enumerate(grid):
        col_i, row_i = i % 2, i // 2
        cx = M + col_i * (cw + 24)
        cy = TOP_Y - 12 - (row_i + 1) * ch - row_i * 22
        draw_box(c, cx, cy, cw, ch, fill=C_SOFT, stroke=C_BORDER, radius=6)
        draw_p(c, title, cx + 22, cy + ch - 20, cw - 110, st("g14", "DVB", 16.2, 20.5, C_INK))
        draw_label(c, pill, cx + cw - 88, cy + ch - 41, C_WHITE, C_MUTED)
        draw_list(c, bullets, cx + 22, cy + ch - 58, cw - 40, S_BODY_14, gap=11.0, dot_color=C_MUTED)

    draw_p(c, "Khởi chạy nhanh trên host:  bash scripts/start_live.sh   |   Dừng:  bash scripts/stop_live.sh",
           M, 52, bw, S_FOOT_C)


def s15_closing(c):
    draw_chrome(c, 15, dark=True)

    c.setFont("DVB", 9.5)
    c.setFillColor(C_ACC_DK)
    c.drawString(54, H - 64, "14  •  TỔNG KẾT & LỘ TRÌNH")
    draw_p(c, "Hoàn tất Digital Twin 5G-LENA real-time<br/>Hướng tới Đa kịch bản &amp; HITL",
           54, H - 86, W - 108, st("t15", "DVB", 26.0, 33.0, C_WHITE))

    hw = (W - 108 - 28) / 2.0
    ch = 216
    cy = 112

    draw_box(c, 54, cy, hw, ch, fill=C_DARK_CARD, stroke=C_DARK_LINE, radius=6, top_line=C_ACC_DK)
    draw_p(c, "ĐÃ ĐẠT  (Giai đoạn 1–3)", 76, cy + ch - 22, hw - 44, st("l15h", "DVB", 15.0, 19.0, C_WHITE))
    draw_list(c, [
        "Lõi 5G-LENA v5.3 Split-UE (~24–25 Hz).",
        "Đồng mô phỏng vòng kín 4 lớp hoàn chỉnh.",
        "AI SPOR 80-UE xác thực 5 mã SHA-256.",
        "UAV vượt trội 11.9× R_s so với Xe trực tiếp.",
    ], 76, cy + ch - 58, hw - 44, S_BODY_DARK, gap=13.5, dot_color=C_ACC_DK)

    rx = 54 + hw + 28
    draw_box(c, rx, cy, hw, ch, fill=C_DARK_CARD, stroke=C_DARK_LINE, radius=6)
    draw_p(c, "MỞ RỘNG TIẾP THEO  (GĐ 4–6)", rx + 22, cy + ch - 22, hw - 44, st("r15h", "DVB", 15.0, 19.0, C_DARK_TXT))
    draw_list(c, [
        "Đa kịch bản: rural_flood, severe_storm, sos_surge.",
        "Bản tin SOS 2 chặng &amp; Multi-hop uav_2.",
        "Đối chứng 4G LTE / Wi-Fi trong NS-3.",
        "Thử nghiệm bán thực tế PX4 + SDR (USRP).",
    ], rx + 22, cy + ch - 58, hw - 44, S_BODY_DARK, gap=13.5, dot_color=C_DARK_SUB)

    c.setStrokeColor(C_DARK_LINE)
    c.setLineWidth(0.75)
    c.line(54, 66, W - 54, 66)
    c.setFont("DVB", 12.5)
    c.setFillColor(C_WHITE)
    c.drawString(54, 34, "Cảm ơn đã lắng nghe  •  Sẵn sàng Demo Live & Q&A")
    c.setFont("DV", 10.2)
    c.setFillColor(C_DARK_SUB)
    c.drawRightString(W - 54, 34, "github.com/Doantuyen10/uav_relay_ros2_ns3   |   15 / 15")


# ---------------------------------------------------------------------------
# INTERACTIVE HTML5 SLIDES (Synced Minimalist Monochrome CSS)
# ---------------------------------------------------------------------------
def build_html():
    html_doc = """<!DOCTYPE html>
<html lang="vi">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width, initial-scale=1.0">
<title>WIC-2026 — Slide Kỹ thuật Tối giản (15 trang)</title>
<style>
  :root {
    --bg: #FFFFFF;
    --soft: #F9FAFB;
    --surface: #F3F4F6;
    --border: #E5E7EB;
    --border-md: #D1D5DB;
    --ink: #111827;
    --body: #374151;
    --muted: #6B7280;
    --dark-card: #1F2937;
    --dark-line: #374151;
    --acc: #1D4ED8;
    --acc-dk: #60A5FA;
    --radius: 6px;
  }
  * { box-sizing: border-box; margin: 0; padding: 0; }
  html, body {
    height: 100%; width: 100%;
    background: #111827;
    font-family: "DejaVu Sans", system-ui, -apple-system, sans-serif;
    color: var(--body);
    overflow: hidden;
  }
  code {
    font-family: "DejaVu Sans Mono", ui-monospace, monospace;
    background: var(--surface); color: var(--ink);
    padding: 1px 5px; border-radius: 3px; font-size: 0.9em;
  }
  .stage { width: 100vw; height: 100vh; display: flex; align-items: center; justify-content: center; }
  .deck {
    position: relative;
    width: min(100vw, 177.78vh);
    height: min(56.25vw, 100vh);
    aspect-ratio: 16 / 9;
    overflow: hidden;
    box-shadow: 0 20px 50px rgba(0,0,0,0.45);
  }
  .slide {
    position: absolute; inset: 0; background: var(--bg);
    padding: 4.4% 4.4% 3.6%;
    display: none; flex-direction: column; justify-content: space-between;
  }
  .slide.active { display: flex; }
  .slide.dark { background: var(--ink); color: #E5E7EB; border-top: 3px solid var(--acc-dk); }
  .kicker {
    display: inline-flex; align-items: center; gap: 8px;
    font-size: clamp(9px, 0.88vw, 13px); font-weight: 700; color: var(--acc); letter-spacing: 0.04em;
  }
  .kicker::before { content: ""; width: 16px; height: 2px; background: var(--acc); }
  h1.title {
    font-size: clamp(20px, 2.3vw, 34px); color: var(--ink); line-height: 1.22;
    margin-top: 6px; padding-bottom: 12px; border-bottom: 1px solid var(--border);
  }
  .body { flex: 1; display: flex; flex-direction: column; justify-content: center; padding: 18px 0 12px; gap: 18px; min-height: 0; }
  .footer {
    border-top: 1px solid var(--border); padding-top: 8px;
    display: flex; justify-content: space-between; font-size: clamp(9px, 0.78vw, 12px); color: var(--muted);
  }
  .slide.dark .footer { border-top-color: var(--dark-line); color: #9CA3AF; }
  .grid-2 { display: grid; grid-template-columns: 1fr 1fr; gap: 22px; align-items: stretch; }
  .grid-3 { display: grid; grid-template-columns: repeat(3, 1fr); gap: 18px; align-items: stretch; }
  .grid-5 { display: grid; grid-template-columns: repeat(5, 1fr); gap: 12px; }
  .split-left { display: grid; grid-template-columns: 1.35fr 0.85fr; gap: 22px; align-items: center; min-height: 0; }
  .split-map { display: grid; grid-template-columns: 0.9fr 1.1fr; gap: 28px; align-items: center; min-height: 0; }
  .card {
    background: var(--soft); border: 1px solid var(--border); border-radius: var(--radius);
    padding: 18px 20px; display: flex; flex-direction: column; gap: 10px;
  }
  .card.white { background: #FFFFFF; border-color: var(--border-md); }
  .card.dark { background: var(--dark-card); border-color: var(--dark-line); color: #E5E7EB; }
  .card.acc-top { border-top: 3px solid var(--acc); }
  .card.acc-left { border-left: 3px solid var(--acc); }
  .card h3 { font-size: clamp(14px, 1.3vw, 20px); color: var(--ink); }
  .card.dark h3 { color: #FFFFFF; }
  ul.clean { list-style: none; display: flex; flex-direction: column; gap: 10px; font-size: clamp(12px, 1.16vw, 18px); line-height: 1.42; }
  ul.clean li { position: relative; padding-left: 15px; }
  ul.clean li::before {
    content: ""; position: absolute; left: 0; top: 0.56em;
    width: 5px; height: 5px; border-radius: 50%; background: var(--muted);
  }
  ul.clean.acc li::before { background: var(--acc); }
  .slide.dark ul.clean li::before { background: #9CA3AF; }
  .slide.dark ul.clean.acc li::before { background: var(--acc-dk); }
  .tag {
    display: inline-block; align-self: flex-start; padding: 3px 9px; border-radius: 4px;
    font-size: clamp(9px, 0.76vw, 11.5px); font-weight: 700; background: var(--surface); color: var(--muted);
  }
  .tag.acc { color: var(--acc); }
  .kpi-num { font-size: clamp(22px, 2.7vw, 40px); font-weight: 800; line-height: 1.1; color: var(--ink); }
  .kpi-num.acc { color: var(--acc); }
  .kpi-lbl { font-size: clamp(11px, 0.96vw, 14.5px); color: var(--muted); font-weight: 600; }
  .img-wrap {
    background: #FFFFFF; border: 1px solid var(--border); border-radius: var(--radius);
    padding: 8px; display: flex; align-items: center; justify-content: center; overflow: hidden; min-height: 0;
  }
  .img-wrap img { max-width: 100%; max-height: 100%; object-fit: contain; }
  table.clean { width: 100%; border-collapse: collapse; font-size: clamp(11px, 1.08vw, 16px); }
  table.clean th { background: var(--dark-card); color: #FFF; padding: 10px; text-align: center; border-bottom: 2px solid var(--acc); }
  table.clean td { padding: 10px; text-align: center; border: 1px solid var(--border); color: var(--ink); }
  table.clean tr:nth-child(even) td { background: var(--soft); }
  .note-bar {
    background: var(--ink); color: #E5E7EB; border-radius: var(--radius);
    padding: 13px 18px; border-left: 3px solid var(--acc-dk); font-size: clamp(12px, 1.08vw, 16px);
  }
  .source { font-size: clamp(9px, 0.76vw, 11.5px); color: var(--muted); text-align: center; }
  .hud { position: fixed; bottom: 14px; right: 18px; z-index: 50; display: flex; gap: 6px; opacity: 0.22; transition: opacity .2s; }
  .hud:hover { opacity: 1; }
  .hud button { background: var(--dark-card); color: #FFF; border: 1px solid var(--dark-line); border-radius: 5px; padding: 6px 10px; cursor: pointer; font-size: 12px; }
  .progress { position: fixed; bottom: 0; left: 0; height: 2px; background: var(--acc-dk); transition: width .25s ease; z-index: 60; }
  .overview { position: fixed; inset: 0; background: rgba(17,24,39,0.94); z-index: 90; display: none; padding: 28px; overflow-y: auto; grid-template-columns: repeat(auto-fill, minmax(210px, 1fr)); gap: 14px; }
  .overview.open { display: grid; }
  .ov-item { background: var(--dark-card); color: #E5E7EB; border: 1px solid var(--dark-line); border-radius: 6px; padding: 14px; cursor: pointer; font-size: 13px; }
  .ov-item:hover { border-color: var(--acc-dk); }
  @media print {
    body { overflow: visible; background: #FFF; }
    .hud, .progress, .overview { display: none !important; }
    .deck { width: 100%; height: auto; box-shadow: none; }
    .slide { position: relative; display: flex !important; page-break-after: always; aspect-ratio: 16 / 9; }
  }
</style>
</head>
<body>
<div class="stage"><div class="deck" id="deck">

  <section class="slide dark active">
    <div style="display:grid;grid-template-columns:1.25fr 0.75fr;gap:34px;align-items:center;flex:1;">
      <div style="display:flex;flex-direction:column;gap:20px;">
        <div style="font-size:13px;font-weight:700;color:var(--acc-dk);letter-spacing:0.05em;">BÁO CÁO KỸ THUẬT  •  WIC-2026</div>
        <div style="font-size:clamp(28px,3.6vw,52px);font-weight:800;color:#FFF;line-height:1.15;">Mạng 5G NR Khẩn cấp<br>trên UAV-gNB</div>
        <div style="font-size:clamp(14px,1.4vw,20px);color:#9CA3AF;line-height:1.5;">Đồng mô phỏng vòng kín Gazebo Sim 8 • ROS 2 Humble<br>5G-LENA v5.3 (Split-UE) • AI SPOR</div>
        <div style="display:flex;gap:26px;margin-top:8px;">
          <div><div style="font-weight:800;color:#FFF;font-size:clamp(14px,1.5vw,22px);">n78 / 3.5 GHz</div><div style="color:#9CA3AF;font-size:12px;">Băng tần 5G NR</div></div>
          <div style="border-left:1px solid var(--dark-line);padding-left:22px;"><div style="font-weight:800;color:var(--acc-dk);font-size:clamp(14px,1.5vw,22px);">~24–25 Hz</div><div style="color:#9CA3AF;font-size:12px;">Tốc độ Split-UE</div></div>
          <div style="border-left:1px solid var(--dark-line);padding-left:22px;"><div style="font-weight:800;color:#FFF;font-size:clamp(14px,1.5vw,22px);">80 UE</div><div style="color:#9CA3AF;font-size:12px;">Quy mô tối ưu AI</div></div>
        </div>
      </div>
      <div class="card dark" style="padding:12px;align-items:center;">
        <img src="web_dashboard/valley_aerial.png" alt="Bản đồ đô thị 3D" style="width:100%;border-radius:4px;">
        <div style="font-size:12px;color:#9CA3AF;text-align:center;">Đô thị thảm họa 2000 × 2000 m (1:10)</div>
      </div>
    </div>
    <div class="footer"><span>Nhóm dự án WIC-2026  •  12/2026</span><span style="color:#FFF;font-weight:700;">01 / 15</span></div>
  </section>

  <section class="slide">
    <div><div class="kicker">01 • BÀI TOÁN KỸ THUẬT</div><h1 class="title">Xe phát sóng mặt đất bị che khuất nặng trong đô thị</h1></div>
    <div class="body">
      <div class="grid-2" style="flex:1;">
        <div class="card" style="justify-content:space-between;">
          <div style="display:flex;flex-direction:column;gap:14px;">
            <span class="tag">TRƯỚC • XE PHÁT TRỰC TIẾP</span>
            <h3>Cột ăng-ten 25 m (mặt đất)</h3>
            <ul class="clean">
              <li>Đỗ ngoài rìa an toàn tại (240, 240 m).</li>
              <li>Nhà cao 25–34 m chặn tầm nhìn thẳng.</li>
              <li>Suy hao NLoS đô thị và tán cây dày.</li>
              <li>Không tiến sâu vào vùng ngập, sạt lở.</li>
            </ul>
          </div>
          <div style="background:#FFF;border:1px solid var(--border);padding:12px;border-radius:5px;text-align:center;color:var(--ink);">Tỷ lệ phục vụ (J=80): <b>4.8%</b> • Trễ <b>103.8 ms</b></div>
        </div>
        <div class="card white acc-top" style="justify-content:space-between;">
          <div style="display:flex;flex-direction:column;gap:14px;">
            <span class="tag acc">SAU • UAV-gNB + XE 6×6 (IAB)</span>
            <h3>Trạm 5G bay 50–100 m</h3>
            <ul class="clean acc">
              <li>Cất cánh từ Helipad (350, 350 m).</li>
              <li>Vượt vật cản, tăng mạnh xác suất LoS.</li>
              <li>AI SPOR bám cụm 20–80 user di động.</li>
              <li>Backhaul 5G IAB 40 MHz nối về xe.</li>
            </ul>
          </div>
          <div style="background:var(--surface);padding:12px;border-radius:5px;text-align:center;color:var(--ink);">Tỷ lệ phục vụ (J=80): <b style="color:var(--acc);">57.3%</b> • Trễ <b style="color:var(--acc);">11.2 ms</b></div>
        </div>
      </div>
      <div class="source">Nguồn: comparison_results/split_ue_benchmark.json (3GPP TR 38.901 UMa, P_i = 0.5)</div>
    </div>
    <div class="footer"><span>WIC-2026 • UAV-gNB 5G NR Co-Simulation</span><span>2 / 15</span></div>
  </section>

  <section class="slide">
    <div><div class="kicker">02 • KIẾN TRÚC TỔNG THỂ</div><h1 class="title">Hệ thống đồng mô phỏng vòng kín 4 lớp thời gian thực</h1></div>
    <div class="body" style="gap:14px;">
      <div class="card" style="flex-direction:row;justify-content:space-between;align-items:center;padding:14px 20px;">
        <h3>Lớp 4 — Web Live Dashboard <span style="color:var(--muted);font-weight:400;">(HTTP :8080)</span></h3>
        <span style="font-size:13.5px;color:var(--muted);">Chuyển kịch bản • So Sánh Live &amp; CSV • Manual override</span>
      </div>
      <div style="text-align:center;color:var(--muted);font-weight:700;font-size:12px;">▲ ▼  HTTP / JSON</div>
      <div class="card acc-top" style="background:var(--surface);border-color:var(--border-md);padding:14px 18px;">
        <div style="font-weight:700;color:var(--ink);">Lớp 2 — Điều phối ROS 2 Humble <span style="color:var(--acc);">(5 node phân tán)</span></div>
        <div class="grid-5">
          <div class="card white" style="padding:10px;text-align:center;gap:4px;"><b>User / IoT</b><span style="color:var(--muted);font-weight:700;font-size:12px;">10 Hz</span></div>
          <div class="card white" style="padding:10px;text-align:center;gap:4px;"><b>AI SPOR</b><span style="color:var(--acc);font-weight:700;font-size:12px;">2 Hz</span></div>
          <div class="card white" style="padding:10px;text-align:center;gap:4px;"><b>Bay 3D</b><span style="color:var(--muted);font-weight:700;font-size:12px;">20 Hz</span></div>
          <div class="card white" style="padding:10px;text-align:center;gap:4px;"><b>UDP Bridge</b><span style="color:var(--acc);font-weight:700;font-size:12px;">6.7 Hz</span></div>
          <div class="card white" style="padding:10px;text-align:center;gap:4px;"><b>Web API</b><span style="color:var(--muted);font-weight:700;font-size:12px;">:8080</span></div>
        </div>
      </div>
      <div class="grid-2">
        <div style="text-align:center;color:var(--muted);font-weight:700;font-size:12px;">▲ ▼  ros_gz_bridge</div>
        <div style="text-align:center;color:var(--acc);font-weight:700;font-size:12px;">▲ ▼  UDP :9998 (LAN)</div>
      </div>
      <div class="grid-2">
        <div class="card"><h3>Lớp 1 — Gazebo Sim 8</h3><div>Vật lý 3D, đô thị NLoS 1:10, UAV &amp; Xe 6×6</div></div>
        <div class="card acc-left"><h3>Lớp 3 — 5G-LENA v5.3 Split-UE</h3><div>C++ full-stack 3GPP • ~40 ms / bước (~25 Hz)</div></div>
      </div>
    </div>
    <div class="footer"><span>WIC-2026 • UAV-gNB 5G NR Co-Simulation</span><span>3 / 15</span></div>
  </section>

  <section class="slide">
    <div><div class="kicker">03 • LỚP 1 — VẬT LÝ 3D</div><h1 class="title">Gazebo Sim 8 tái hiện đô thị NLoS tỷ lệ 1:10</h1></div>
    <div class="body">
      <div class="split-map" style="flex:1;">
        <div class="img-wrap" style="height:100%;"><img src="web_dashboard/valley_aerial.png" alt="valley_aerial"></div>
        <div style="display:flex;flex-direction:column;gap:20px;">
          <h3 style="color:var(--ink);">Môi trường 3D &amp; cầu nối cảm biến</h3>
          <ul class="clean">
            <li><b>Nhà cao 25–34 m</b> và <b>96 cây xanh</b> tạo NLoS.</li>
            <li><b>UAV x500_base</b> cất cánh tại Helipad (-65, -65).</li>
            <li><b>Xe 6×6</b> mang cột 25 m và chảo 5G NTN.</li>
            <li><b>ros_gz_bridge</b> nối <code>cmd_vel</code>, <code>enable</code>, <code>odom</code>.</li>
            <li>Hỗ trợ cả GUI 3D và <b>Headless</b> trong Docker.</li>
          </ul>
          <div class="card acc-left" style="background:var(--surface);padding:14px 18px;">
            <b>Ánh xạ tọa độ (1:10)</b>
            <code style="background:transparent;color:var(--acc);padding:0;font-size:15px;">wx = (gz_x + 100) × 10  |  h = gz_z × 5</code>
          </div>
        </div>
      </div>
    </div>
    <div class="footer"><span>WIC-2026 • UAV-gNB 5G NR Co-Simulation</span><span>4 / 15</span></div>
  </section>

  <section class="slide">
    <div><div class="kicker">04 • LỚP 2 — ROS 2 HUMBLE</div><h1 class="title">5 Node ROS 2 điều phối phân tán và bảo đảm an toàn bay</h1></div>
    <div class="body">
      <div class="grid-3">
        <div class="card"><h3>Tầng Mạng &amp; Cầu nối</h3><span class="tag">10 Hz • 6.7 Hz</span>
          <ul class="clean"><li><b>iot_network_node</b><br>Maxwell–Boltzmann &amp; Poisson.</li><li><b>ns3_co_sim_bridge</b><br>UDP :9998 (150 ms).</li><li>Đổi IP worker LAN nóng.</li></ul>
        </div>
        <div class="card"><h3>Tầng AI &amp; Dashboard</h3><span class="tag">2.0 Hz • HTTP</span>
          <ul class="clean"><li><b>ppo_policy_node</b><br>Suy luận SPOR (SHA-256).</li><li><b>live_dashboard_node</b><br>Phục vụ Web UI :8080.</li><li>Chạy benchmark đa tập.</li></ul>
        </div>
        <div class="card acc-top"><h3>Điều khiển Bay &amp; HITL</h3><span class="tag acc">20 Hz</span>
          <ul class="clean"><li><b>uav_fleet_controller</b><br>Bám quỹ đạo world↔body.</li><li>8 chế độ nóng: <code>spor</code>, <code>manual</code>…</li><li>Con người toàn quyền ghi đè.</li></ul>
        </div>
      </div>
      <div class="note-bar"><b style="color:var(--acc-dk);">QUY TRÌNH HẠ CÁNH AN TOÀN:</b> Về Helipad ở <b>z ≥ 12 m</b> → Hãm <b>vz ∈ [-0.85, 0.5] m/s</b> khi z &lt; 2.5 m → Tắt motor khi <b>z ≤ 0.50 m</b> &amp; sai số <b>≤ 2.0 m</b></div>
    </div>
    <div class="footer"><span>WIC-2026 • UAV-gNB 5G NR Co-Simulation</span><span>5 / 15</span></div>
  </section>

  <section class="slide">
    <div><div class="kicker">05 • KÊNH TRUYỀN 3GPP</div><h1 class="title">Kênh 3GPP TR 38.901 UMa giải thích lợi thế độ cao UAV</h1></div>
    <div class="body">
      <div style="display:grid;grid-template-columns:0.8fr 1.2fr;gap:24px;">
        <div class="card dark"><h3>Tham số 5G NR n78 (3.5 GHz)</h3>
          <ul class="clean">
            <li>Access: <b>20 MHz</b>, EIRP <b>41.02 dBm</b></li>
            <li>Ngưỡng giải mã: <b>SNR ≥ 5.0 dB</b></li>
            <li>LoS / NLoS: <b>β = 22.0 / 39.08</b></li>
            <li>Tán cây đô thị: <b>+4.0 dB clutter</b></li>
            <li>Shadowing: <b>4.0 dB / 6.0 dB</b></li>
          </ul>
        </div>
        <div class="card white"><h3>Quỹ đường truyền tất định (Link Budget)</h3>
          <table class="clean">
            <tr><th>Cự ly</th><th>UAV (95 m)</th><th>Xe (25 m)</th><th>Đạt</th></tr>
            <tr><td><b>100 m</b></td><td>+48.9 dB<br><small style="color:var(--muted);">LoS 72.5%</small></td><td>+37.2 dB<br><small style="color:var(--muted);">LoS 9.3%</small></td><td style="color:var(--acc);font-weight:700;">CQI 15</td></tr>
            <tr><td><b>300 m</b></td><td>+20.2 dB<br><small style="color:var(--muted);">LoS 13.2%</small></td><td>+17.9 dB<br><small style="color:var(--muted);">LoS 3.6%</small></td><td style="color:var(--acc);font-weight:700;">CQI 11</td></tr>
            <tr><td><b>500 m</b></td><td>+10.2 dB<br><small style="color:var(--muted);">LoS 6.7%</small></td><td>+9.1 dB<br><small style="color:var(--muted);">LoS 2.9%</small></td><td style="color:var(--acc);font-weight:700;">CQI 7</td></tr>
          </table>
        </div>
      </div>
      <div class="card acc-left" style="background:var(--surface);flex-direction:row;justify-content:space-between;align-items:center;padding:14px 20px;">
        <b style="color:var(--ink);">5G IAB Backhaul (TR 36.777 UMa-AV) — 40 MHz, MIMO +12 dBi, d_3D = 1077 m</b>
        <span>LoS <b>83.6%</b> • +33.6 dB • <b style="color:var(--acc);">446.9 Mbps</b></span>
      </div>
    </div>
    <div class="footer"><span>WIC-2026 • UAV-gNB 5G NR Co-Simulation</span><span>6 / 15</span></div>
  </section>

  <section class="slide">
    <div><div class="kicker">06 • LỚP 3 — 5G-LENA V5.3</div><h1 class="title">5G-LENA v5.3 chạy full-stack 3GPP với 2 lát mạng ưu tiên</h1></div>
    <div class="body">
      <div class="grid-2">
        <div style="display:flex;flex-direction:column;gap:10px;">
          <div class="card" style="padding:12px 16px;"><b>UDP &amp; EPC</b><small style="color:var(--muted);">OnDemandUdpSender • NrPointToPointEpcHelper</small></div>
          <div class="card white acc-left" style="padding:12px 16px;"><b>QoS &amp; Slicing</b><small style="color:var(--muted);">NrQosFlow • GnbBwpManagerAlgorithm</small></div>
          <div class="card" style="padding:12px 16px;"><b>PDCP / RLC / HARQ</b><small style="color:var(--muted);">Đo Delay &amp; PDR thực • RLF tắt an toàn</small></div>
          <div class="card white acc-left" style="padding:12px 16px;"><b>MAC Scheduler</b><small style="color:var(--muted);">NrMacSchedulerOfdmaPF (106 RBG, μ = 0)</small></div>
          <div class="card" style="padding:12px 16px;"><b>PHY &amp; UMa Channel</b><small style="color:var(--muted);">ThreeGpp UMa • DlDataSinr &amp; CQI Trace</small></div>
        </div>
        <div style="display:flex;flex-direction:column;gap:18px;justify-content:center;">
          <div class="card white acc-top">
            <span class="tag acc">URLLC • CỨU HỘ &amp; Y TẾ</span>
            <div class="kpi-num acc">Ưu tiên ×1.35</div>
            <ul class="clean acc"><li>Gói <b>256 B / 2 ms</b> (~20% UE).</li><li>Luôn ưu tiên vào tầng <b>FG</b> full-stack.</li></ul>
          </div>
          <div class="card">
            <span class="tag">eMBB • NGƯỜI DÂN</span>
            <div class="kpi-num">Trọng số ×1.00</div>
            <ul class="clean"><li>Gói <b>768 B / 2 ms</b> (~80% UE).</li><li>Chia sẻ động OFDMA Proportional Fair.</li></ul>
          </div>
        </div>
      </div>
      <div class="source">Biên dịch: ns-3-dev + cttc-lena/nr (5g-lena-v5.3.y), C++23 -O3, Eigen3, UDP JSON :9998</div>
    </div>
    <div class="footer"><span>WIC-2026 • UAV-gNB 5G NR Co-Simulation</span><span>7 / 15</span></div>
  </section>

  <section class="slide">
    <div><div class="kicker">07 • ĐỘT PHÁ KỸ THUẬT</div><h1 class="title">Split-UE tách 8 UE trọng tâm và tiêm tải nền vào lõi 5G</h1></div>
    <div class="body">
      <div style="background:var(--surface);border:1px solid var(--border);border-radius:6px;padding:12px 18px;text-align:center;color:var(--ink);font-size:15px;">
        <b>Nghẽn gốc (Monolithic):</b> 60–80 UE full-stack chỉ đạt <b>1.4–2.0 Hz</b> (489–740 ms/bước) — vỡ nhịp ROS 2.
      </div>
      <div style="display:grid;grid-template-columns:0.85fr 1.2fr 1.05fr;gap:22px;align-items:stretch;">
        <div class="card" style="justify-content:center;text-align:center;">
          <h3>1. Đầu vào</h3><div class="kpi-num">J ≤ 80 UE</div>
          <ul class="clean" style="text-align:left;margin-top:8px;"><li>Ưu tiên URLLC trước.</li><li>Rồi tới eMBB gần trạm.</li></ul>
        </div>
        <div style="display:flex;flex-direction:column;gap:14px;">
          <div class="card white acc-left" style="flex:1;justify-content:center;"><h3>FG = 8 UE trọng tâm</h3><div>Full-stack 3GPP UMa • HARQ • RLC • UDP</div></div>
          <div class="card" style="background:var(--surface);flex:1;justify-content:center;"><h3>BG = N − 8 UE nền (~40–74 µs)</h3><div>Tính tải RBG chiếm &amp; nhiễu nền IoT</div></div>
        </div>
        <div class="card dark" style="justify-content:space-between;">
          <h3>3. Cell 5G-LENA thực</h3>
          <div style="border:1px solid var(--dark-line);border-radius:5px;padding:10px;text-align:center;">
            <code style="color:var(--acc-dk);background:transparent;">SetDlNotchedRbgMask()</code><br><small>Chiếm dụng RBG nền thật</small>
          </div>
          <div style="border:1px solid var(--dark-line);border-radius:5px;padding:10px;text-align:center;">
            <code style="color:var(--acc-dk);background:transparent;">SetNoiseFigure()</code><br><small>Tiêm nhiễu nền IoT vào PHY</small>
          </div>
          <div style="text-align:center;font-weight:700;color:var(--acc-dk);">~40 ms / bước (O(1))</div>
        </div>
      </div>
      <div class="source">Luôn chừa ≥ 2 RBG trống để tuân thủ NS_ASSERT(!remainingRbgSet.empty()) của OFDMA scheduler.</div>
    </div>
    <div class="footer"><span>WIC-2026 • UAV-gNB 5G NR Co-Simulation</span><span>8 / 15</span></div>
  </section>

  <section class="slide">
    <div><div class="kicker">08 • HIỆU NĂNG THỰC NGHIỆM</div><h1 class="title">Split-UE tăng tốc 5G-LENA tới 18.65×, giữ ~24–25 Hz ở 80 UE</h1></div>
    <div class="body">
      <div class="grid-3">
        <div class="card acc-top" style="text-align:center;padding:14px;"><div class="kpi-num acc">18.65×</div><div class="kpi-lbl">Tăng tốc bước tại J = 60</div></div>
        <div class="card" style="text-align:center;padding:14px;"><div class="kpi-num">~40 ms</div><div class="kpi-lbl">Độ trễ mô phỏng (O(1))</div></div>
        <div class="card" style="text-align:center;padding:14px;"><div class="kpi-num">36.63×</div><div class="kpi-lbl">Giảm Warm-up (2.27 → 0.06 s)</div></div>
      </div>
      <div class="img-wrap" style="flex:1;"><img src="comparison_results/split_ue_benchmark_chart.png" alt="Split-UE Benchmark"></div>
      <div class="source">Nguồn: comparison_results/split_ue_benchmark.json • 20 MHz, μ=0, 106 RBG, window=20 ms, optimized (-O3)</div>
    </div>
    <div class="footer"><span>WIC-2026 • UAV-gNB 5G NR Co-Simulation</span><span>9 / 15</span></div>
  </section>

  <section class="slide">
    <div><div class="kicker">09 • AI &amp; TỐI ƯU HÓA</div><h1 class="title">AI SPOR tối ưu đồng thời quỹ đạo 3D và phân bổ OFDMA</h1></div>
    <div class="body">
      <div class="grid-3" style="flex:1;">
        <div class="card" style="justify-content:space-between;">
          <div style="display:flex;flex-direction:column;gap:12px;"><h3>1. Bài toán MDP (80-UE)</h3>
            <ul class="clean"><li>State: UAV &amp; J user.</li><li>Action: (Δx,Δy,Δh) + bw.</li><li>Năng lượng <b>Zeng 2019</b>.</li><li>Bước quyết định: <b>2.0 s</b>.</li></ul>
          </div>
          <div style="background:#FFF;border:1px solid var(--border);padding:12px;border-radius:5px;text-align:center;font-weight:700;color:var(--ink);font-size:13px;">r = 0.4·r_dtr + 0.4·r_ser − 0.2·r_dis</div>
        </div>
        <div class="card" style="justify-content:space-between;">
          <div style="display:flex;flex-direction:column;gap:12px;"><h3>2. Kiến trúc SFE-PPO</h3>
            <ul class="clean"><li>Backbone <b>256→256 ReLU</b>.</li><li>Actor/Critic: <b>256→128</b>.</li><li>Lịch cosine <b>SGDR</b>.</li><li><b>300k bước</b> (3,000 tập).</li></ul>
          </div>
          <div style="background:#FFF;border:1px solid var(--border);padding:12px;border-radius:5px;text-align:center;font-weight:700;color:var(--ink);font-size:13px;">Suy luận CPU nhẹ ở 2.0 Hz</div>
        </div>
        <div class="card white acc-top" style="justify-content:space-between;">
          <div style="display:flex;flex-direction:column;gap:12px;"><h3>3. Toàn vẹn SHA-256</h3>
            <ul class="clean acc"><li>Hợp đồng <code>sb3_v2</code> bắt buộc.</li><li>Kiểm tra <code>spor_uav.zip</code>.</li><li>Khớp <code>vecnorm</code> &amp; 3 file mã.</li><li>Từ chối nạp nếu sai 1 bit.</li></ul>
          </div>
          <div style="background:var(--surface);padding:12px;border-radius:5px;text-align:center;font-weight:700;color:var(--acc);font-size:13px;">5 mã băm SHA-256 Verified</div>
        </div>
      </div>
    </div>
    <div class="footer"><span>WIC-2026 • UAV-gNB 5G NR Co-Simulation</span><span>10 / 15</span></div>
  </section>

  <section class="slide">
    <div><div class="kicker">10 • ĐỐI CHỨNG AI</div><h1 class="title">SPOR vượt +62.2% tỷ lệ phục vụ so với PPO và DDPG</h1></div>
    <div class="body">
      <div class="split-left" style="flex:1;">
        <div class="img-wrap" style="height:100%;"><img src="ppo/results/convergence_curves.png" alt="Convergence curves"></div>
        <div style="display:flex;flex-direction:column;gap:14px;">
          <div class="card acc-left"><div class="kpi-num acc">64.94%</div><div class="kpi-lbl">Service Ratio R_s (SPOR)</div></div>
          <div class="card"><div class="kpi-num">+62.19%</div><div class="kpi-lbl">Cao hơn PPO (40.04%)</div></div>
          <div class="card"><div class="kpi-num">−29.02%</div><div class="kpi-lbl">Giảm cự ly vs DDPG</div></div>
          <div class="card dark"><b style="color:var(--acc-dk);font-size:13px;">Model triển khai 80-UE (UMa)</b><span style="font-size:13px;">73.3 Mbps • R_s 42.3% • EE 0.47 Mbit/J</span></div>
        </div>
      </div>
      <div class="source">Nguồn: ppo/results/evaluation.json (30 tập held-out, J=30, P_i=0.5) &amp; ppo_model_meta.json</div>
    </div>
    <div class="footer"><span>WIC-2026 • UAV-gNB 5G NR Co-Simulation</span><span>11 / 15</span></div>
  </section>

  <section class="slide">
    <div><div class="kicker">11 • QUỸ ĐẠO &amp; MỞ RỘNG</div><h1 class="title">Quỹ đạo 3D bám cụm di động, ổn định tới 80 người dùng</h1></div>
    <div class="body">
      <div style="display:grid;grid-template-columns:0.86fr 1.14fr;gap:22px;flex:1;min-height:0;">
        <div class="img-wrap" style="height:100%;"><img src="ppo/results/ppo_trajectories.png" alt="Trajectories"></div>
        <div style="display:flex;flex-direction:column;gap:16px;min-height:0;">
          <div class="img-wrap" style="flex:1.25;"><img src="ppo/results/scalability_and_demand.png" alt="Scalability"></div>
          <div class="card acc-left">
            <ul class="clean">
              <li><b>J = 20 → 80:</b> vẫn giữ R_s <b>50.8%</b> ở tải cao.</li>
              <li><b>P_i = 0.2 → 0.8:</b> R_s ổn định <b>63.9%–67.7%</b>.</li>
              <li>Hiệu suất năng lượng tăng đạt <b>1.10 Mbit/J</b>.</li>
            </ul>
          </div>
        </div>
      </div>
    </div>
    <div class="footer"><span>WIC-2026 • UAV-gNB 5G NR Co-Simulation</span><span>12 / 15</span></div>
  </section>

  <section class="slide">
    <div><div class="kicker">12 • ĐỐI CHỨNG THỰC NGHIỆM</div><h1 class="title">UAV-gNB phục vụ gấp 11.9× và giảm trễ 9.2× so với Xe trực tiếp</h1></div>
    <div class="body">
      <div class="split-left" style="flex:1;">
        <div class="img-wrap" style="height:100%;"><img src="comparison_results/comparison_vehicle_vs_uav.png" alt="Vehicle vs UAV"></div>
        <div style="display:flex;flex-direction:column;gap:14px;">
          <div class="card acc-left"><div class="kpi-num acc">57.3%</div><div class="kpi-lbl">R_s: 4.8% → 57.3% (~11.9×)</div></div>
          <div class="card"><div class="kpi-num">11.2 ms</div><div class="kpi-lbl">Độ trễ: 103.8 → 11.2 ms (↓9.2×)</div></div>
          <div class="card"><div class="kpi-num">95.0%</div><div class="kpi-lbl">PDR: 14.7% → 95.0% (+80.3 đ%)</div></div>
          <div class="card dark" style="text-align:center;"><b>Rate: 1.26 → 48.91 Mbps (~38.8×)</b></div>
        </div>
      </div>
      <div class="source">Nguồn: comparison_results/split_ue_benchmark.json (5G-LENA J=80, P_i=0.5) &amp; comparison_vehicle_vs_uav.png</div>
    </div>
    <div class="footer"><span>WIC-2026 • UAV-gNB 5G NR Co-Simulation</span><span>13 / 15</span></div>
  </section>

  <section class="slide">
    <div><div class="kicker">13 • DEMO &amp; TRIỂN KHAI</div><h1 class="title">Sẵn sàng demo với Dashboard :8080, LAN Worker và Docker</h1></div>
    <div class="body">
      <div class="grid-2" style="flex:1;">
        <div class="card"><h3>1. Web Live Dashboard <span class="tag">:8080</span></h3>
          <ul class="clean"><li>So Sánh Live (30 / 60 / 120 s / pha).</li><li>Xuất CSV trực tiếp và đồ thị R_s(t).</li><li>Hiển thị FG/BG, CQI, Delay, PDR, Backhaul.</li></ul>
        </div>
        <div class="card"><h3>2. Chạy Phân tán LAN <span class="tag">2 máy</span></h3>
          <ul class="clean"><li>Tách 5G-LENA sang máy thứ 2.</li><li>Chạy <code>start_5glena_worker.sh</code> (:9998).</li><li>Đổi nóng <code>LENA_HOST</code> trên Web UI.</li></ul>
        </div>
        <div class="card"><h3>3. Đóng gói Docker <span class="tag">Compose</span></h3>
          <ul class="clean"><li>ROS 2 + Gazebo + 5G-LENA -O3 sẵn.</li><li>Headless: <code>docker compose up</code>.</li><li>Linux GUI: <code>docker-compose.gui.yml</code>.</li></ul>
        </div>
        <div class="card"><h3>4. Kiểm thử Tự động <span class="tag">CLI</span></h3>
          <ul class="clean"><li><code>verify_system.py</code>: SDF + SHA-256 + UDP.</li><li><code>benchmark_5glena_split_ue.py</code>: tốc độ.</li><li><code>compare_vehicle_vs_uav.py</code>: đa tập.</li></ul>
        </div>
      </div>
      <div class="source">Host: bash scripts/start_live.sh   |   Dừng: bash scripts/stop_live.sh</div>
    </div>
    <div class="footer"><span>WIC-2026 • UAV-gNB 5G NR Co-Simulation</span><span>14 / 15</span></div>
  </section>

  <section class="slide dark">
    <div style="display:flex;flex-direction:column;gap:14px;">
      <div style="font-size:13px;font-weight:700;color:var(--acc-dk);letter-spacing:0.05em;">14 • TỔNG KẾT &amp; LỘ TRÌNH</div>
      <div style="font-size:clamp(22px,2.5vw,38px);font-weight:800;color:#FFF;line-height:1.2;">Hoàn tất Digital Twin 5G-LENA real-time<br>Hướng tới Đa kịch bản &amp; HITL</div>
    </div>
    <div class="body">
      <div class="grid-2">
        <div class="card dark" style="border-top:3px solid var(--acc-dk);">
          <h3>ĐÃ ĐẠT (Giai đoạn 1–3)</h3>
          <ul class="clean acc">
            <li>Lõi 5G-LENA v5.3 Split-UE (~24–25 Hz).</li>
            <li>Đồng mô phỏng vòng kín 4 lớp hoàn chỉnh.</li>
            <li>AI SPOR 80-UE xác thực 5 mã SHA-256.</li>
            <li>UAV vượt trội 11.9× R_s so với Xe trực tiếp.</li>
          </ul>
        </div>
        <div class="card dark">
          <h3 style="color:#E5E7EB;">MỞ RỘNG TIẾP THEO (GĐ 4–6)</h3>
          <ul class="clean">
            <li>Đa kịch bản: rural_flood, severe_storm, sos_surge.</li>
            <li>Bản tin SOS 2 chặng &amp; Multi-hop uav_2.</li>
            <li>Đối chứng 4G LTE / Wi-Fi trong NS-3.</li>
            <li>Thử nghiệm bán thực tế PX4 + SDR (USRP).</li>
          </ul>
        </div>
      </div>
    </div>
    <div class="footer"><span style="color:#FFF;font-weight:700;">Cảm ơn đã lắng nghe  •  Sẵn sàng Demo Live &amp; Q&amp;A</span><span>github.com/Doantuyen10/uav_relay_ros2_ns3  |  15 / 15</span></div>
  </section>

</div></div>

<div class="progress" id="progress"></div>
<div class="hud">
  <button onclick="prev()">◀</button>
  <button onclick="toggleOverview()">▦</button>
  <button onclick="toggleFS()">⛶</button>
  <button onclick="next()">▶</button>
</div>
<div class="overview" id="overview"></div>

<script>
  const slides = Array.from(document.querySelectorAll('.slide'));
  const progress = document.getElementById('progress');
  const overview = document.getElementById('overview');
  let idx = 0;

  function show(i) {
    idx = (i + slides.length) % slides.length;
    slides.forEach((s, k) => s.classList.toggle('active', k === idx));
    progress.style.width = (((idx + 1) / slides.length) * 100) + '%';
    location.hash = '#' + (idx + 1);
  }
  function next() { show(idx + 1); }
  function prev() { show(idx - 1); }
  function toggleFS() {
    if (!document.fullscreenElement) document.documentElement.requestFullscreen?.();
    else document.exitFullscreen?.();
  }
  function toggleOverview() { overview.classList.toggle('open'); }

  slides.forEach((s, k) => {
    const h = s.querySelector('h1.title')?.textContent || (k === 0 ? 'Bìa: WIC-2026' : 'Tổng kết & Lộ trình');
    const div = document.createElement('div');
    div.className = 'ov-item';
    div.innerHTML = '<b style="color:#60A5FA">#' + (k + 1) + '</b><div style="margin-top:6px">' + h + '</div>';
    div.onclick = () => { show(k); overview.classList.remove('open'); };
    overview.appendChild(div);
  });

  document.addEventListener('keydown', (e) => {
    if (e.key === 'ArrowRight' || e.key === ' ' || e.key === 'PageDown') { e.preventDefault(); next(); }
    else if (e.key === 'ArrowLeft' || e.key === 'PageUp') { e.preventDefault(); prev(); }
    else if (e.key === 'f' || e.key === 'F') toggleFS();
    else if (e.key === 'g' || e.key === 'G') toggleOverview();
    else if (e.key === 'Escape') overview.classList.remove('open');
  });

  const init = parseInt((location.hash || '').slice(1), 10);
  show(!isNaN(init) && init >= 1 && init <= slides.length ? init - 1 : 0);
</script>
</body>
</html>
"""
    OUT_HTML.write_text(html_doc, encoding="utf-8")
    print(f"[OK] Generated minimalist HTML5 deck: {OUT_HTML} ({OUT_HTML.stat().st_size / 1024:.1f} KB)")


def main():
    prepare_assets()

    c = canvas.Canvas(str(OUT_PDF), pagesize=(W, H))
    c.setTitle("WIC-2026 - Slide Kỹ thuật Tối giản (15 trang)")
    c.setAuthor("WIC-2026 Team")
    c.setSubject("UAV-gNB 5G NR Emergency Communication Network Co-Simulation")

    funcs = [
        s01_cover,
        s02_before_after,
        s03_architecture,
        s04_gazebo,
        s05_ros2,
        s06_channel,
        s07_5glena_slicing,
        s08_split_ue_arch,
        s09_split_ue_bench,
        s10_ai_spor,
        s11_ai_results,
        s12_traj_scale,
        s13_vehicle_vs_uav,
        s14_dashboard_devops,
        s15_closing,
    ]
    assert len(funcs) == TOTAL_SLIDES

    for fn in funcs:
        fn(c)
        c.showPage()

    c.save()
    print(f"[OK] Generated {len(funcs)}-slide minimalist PDF: {OUT_PDF} ({OUT_PDF.stat().st_size / 1024:.1f} KB)")
    build_html()


if __name__ == "__main__":
    main()
