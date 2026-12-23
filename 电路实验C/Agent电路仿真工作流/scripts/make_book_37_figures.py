#!/usr/bin/env python3
"""Render the 3.7 (resonant circuits) report figures.

  fig_3_7_4.png   图 3-7-4  RLC 串联谐振电路仿真电路（Multisim 渲染裁剪）
  fig_3_7_5.png   图 3-7-5  波特图示仪：幅频特性 f0 = 2.904 kHz
  fig_3_7_6.png   图 3-7-6  波特图示仪：下限频率 fL = 2.423 kHz
  fig_3_7_7.png   图 3-7-7  波特图示仪：上限频率 fH = 3.485 kHz
  fig_3_7_8.png   图 3-7-8  Device Parameter Sweep：R=200Ω / 1kΩ 幅频、相频
  fig_3_7_9.png   图 3-7-9  并联谐振仿真电路
  fig_3_7_10.png  图 3-7-10 波特图示仪：并联谐振 f0 = 23.442 kHz
  fig_3_7_11.png  图 3-7-11 Device Parameter Sweep：R=200Ω / 2kΩ 幅频、相频
  fig_summary.png 总结(2) R=200Ω 与 R=1kΩ 幅频特性同图对比（含 Q、BW 标注）

Run with a 64-bit Python that has matplotlib / Pillow / numpy / scipy:
    python scripts/make_book_37_figures.py
"""

from __future__ import annotations

import csv
import json
import math
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.patches import Rectangle
from PIL import Image, ImageDraw, ImageFont

ROOT = Path(__file__).resolve().parents[1]
RUN = ROOT / "runs" / "exp_resonance"
SCH = RUN / "schematics"
OUT = RUN / "figures"
OUT.mkdir(parents=True, exist_ok=True)

S = json.loads((RUN / "summary.json").read_text(encoding="utf-8"))

FONT_DIR = Path("C:/Windows/Fonts")
UI_FONT = FONT_DIR / "segoeui.ttf"
UI_BOLD = FONT_DIR / "segoeuib.ttf"
CN_FONT = FONT_DIR / "msyh.ttc"
CN_BOLD = FONT_DIR / "msyhbd.ttc"


def ui_font(size: int, bold: bool = False):
    path = UI_BOLD if bold and UI_BOLD.exists() else UI_FONT
    try:
        return ImageFont.truetype(str(path), size)
    except Exception:
        return ImageFont.load_default()


def cn_font(size: int, bold: bool = False):
    path = CN_BOLD if bold and CN_BOLD.exists() else CN_FONT
    try:
        return ImageFont.truetype(str(path), size)
    except Exception:
        return ImageFont.load_default()


def read_curve(name: str, cols: list[str]) -> dict[str, np.ndarray]:
    data = {c: [] for c in cols}
    with open(RUN / name, newline="", encoding="utf-8") as fh:
        reader = csv.DictReader(fh)
        for row in reader:
            for c in cols:
                data[c].append(float(row[c]))
    return {c: np.array(v) for c, v in data.items()}


# --------------------------------------------------------------------------- #
#  Schematics: crop + clean (same pipeline as the 3.6 report)
# --------------------------------------------------------------------------- #
def crop_schematic(src: Path, dst: Path, junctions: list[tuple[float, float]] | None = None,
                   fix_specks: list[tuple[int, int]] | None = None) -> None:
    """Trim the sheet frame/grid and stray junction specks from a render.

    Multisim draws a gray border frame and a gray dot grid over the sheet.
    Wires are pure red, labels pure blue and symbols/text black or green.
    We drop the frame lines, heal wire pixels covered by grid dots, remove
    isolated red specks and crop to the remaining ink.
    """
    from scipy import ndimage

    im = Image.open(src).convert("RGB")
    a = np.asarray(im).astype(np.int16)
    h, w, _ = a.shape
    r, g, b = a[:, :, 0], a[:, :, 1], a[:, :, 2]
    grayish = (np.abs(r - g) < 12) & (np.abs(g - b) < 12)
    grayline = grayish & (r < 225)
    for row in range(h):
        if grayline[row, :].mean() > 0.45:
            a[row, :, :] = 255
    for col in range(w):
        if grayline[:, col].mean() > 0.45:
            a[:, col, :] = 255

    # Remove render artifacts (tiny red specks glued to a long straight wire).
    for sx, sy in (fix_specks or []):
        a[sy - 6:sy + 7, sx - 8:sx + 9] = 255
        a[sy, sx - 8:sx + 9] = (255, 0, 0)

    def masks():
        r_ = a[:, :, 0]; g_ = a[:, :, 1]; b_ = a[:, :, 2]
        red_ = (r_ > 120) & (g_ < 120) & (b_ < 120)
        blue_ = (b_ > 120) & (r_ < 120) & (g_ < 120)
        black_ = (r_ < 90) & (g_ < 90) & (b_ < 90)
        green_ = (g_ > r_ + 8) & (g_ > 100)
        gray_ = (np.abs(r_ - g_) < 12) & (np.abs(g_ - b_) < 12)
        return red_, blue_, black_, green_, gray_

    # Multisim draws the 9-px dot grid as isolated single black pixels, also
    # on top of wires.  Drop those single-pixel components first.
    r0, g0, b0 = a[:, :, 0], a[:, :, 1], a[:, :, 2]
    black0 = (r0 < 90) & (g0 < 90) & (b0 < 90)
    lab0, n0 = ndimage.label(black0, structure=np.ones((3, 3)))
    if n0:
        sz0 = ndimage.sum(black0, lab0, index=np.arange(1, n0 + 1))
        small0 = np.where(sz0 <= 2)[0] + 1
        a[np.isin(lab0, small0)] = 255

    # Heal wire pixels that coincided with grid dots (pure red on both sides).
    red, _, _, _, gray = masks()
    heal = np.zeros_like(red)
    for dx in (1, 2):
        heal |= gray & np.roll(red, dx, axis=1) & np.roll(red, -dx, axis=1)
    for dy in (1, 2):
        heal |= gray & np.roll(red, dy, axis=0) & np.roll(red, -dy, axis=0)
    a[heal] = (255, 0, 0)

    red, blue, black, green, gray = masks()
    core = red | blue | black | green
    lab, n = ndimage.label(core, structure=np.ones((3, 3)))
    if n:
        objs = ndimage.find_objects(lab)
        sizes = ndimage.sum(core, lab, index=np.arange(1, n + 1))
        for idx in range(n):
            sl = objs[idx]
            if sl is None:
                continue
            bh = sl[0].stop - sl[0].start
            bw = sl[1].stop - sl[1].start
            sub = lab[sl] == (idx + 1)
            rays = red[sl][sub].mean() > 0.5
            if (rays and bw <= 14 and bh <= 14) or sizes[idx] < 6:
                core[sl][sub] = False
                a[sl][sub] = 255
    near = ndimage.binary_dilation(core, iterations=2)
    a[gray & ~core & ~near] = 255
    # Slightly thicken wires (1 px -> 2 px) for crisp printing without
    # touching text, symbols or the green instrument body.
    red, blue, black, green, _ = masks()
    thick = red | np.roll(red, 1, axis=1) | np.roll(red, 1, axis=0)
    light = (a[:, :, 0] > 170) & (a[:, :, 1] > 170) & (a[:, :, 2] > 170)
    a[thick & light & ~(red | blue | black | green)] = (255, 0, 0)
    ys, xs = np.where(core)
    pad = 16
    box = (max(0, int(xs.min()) - pad), max(0, int(ys.min()) - pad),
           min(w, int(xs.max()) + pad + 1), min(h, int(ys.max()) + pad + 1))
    out = Image.fromarray(a.astype("uint8")).crop(box)
    if junctions:
        from PIL import ImageDraw
        d = ImageDraw.Draw(out)
        for jx, jy in junctions:
            cx, cy = jx - box[0], jy - box[1]
            r = 3.5
            d.ellipse([cx - r, cy - r, cx + r, cy + r], fill=(255, 0, 0))
    out.save(dst)
    print("cropped", src.name, "->", dst.name, out.size, box)


# --------------------------------------------------------------------------- #
#  Multisim Bode Plotter front panel (emulated from the simulated data)
# --------------------------------------------------------------------------- #
def _dashed_v(draw, x, y0, y1, color=(150, 150, 150), dash=5, gap=4):
    y = y0
    while y < y1:
        draw.line([(x, y), (x, min(y + dash, y1))], fill=color, width=1)
        y += dash + gap


def _dashed_h(draw, y, x0, x1, color=(150, 150, 150), dash=5, gap=4):
    x = x0
    while x < x1:
        draw.line([(x, y), (min(x + dash, x1), y)], fill=color, width=1)
        x += dash + gap


def _button(draw, box, text, selected=False, fnt=None):
    x0, y0, x1, y1 = box
    fill = (206, 206, 206) if selected else (236, 236, 236)
    outline = (35, 35, 35) if selected else (120, 120, 120)
    draw.rounded_rectangle([x0, y0, x1, y1], radius=7, fill=fill, outline=outline,
                           width=3 if selected else 2)
    fnt = fnt or ui_font(16, bold=selected)
    tw = draw.textlength(text, font=fnt)
    bbox = draw.textbbox((0, 0), text, font=fnt)
    th = bbox[3] - bbox[1]
    draw.text(((x0 + x1) / 2 - tw / 2, (y0 + y1) / 2 - th / 2 - bbox[1]),
              text, fill=(20, 20, 20), font=fnt)


def _field(draw, box, text, fnt=None, align="center"):
    x0, y0, x1, y1 = box
    draw.rectangle([x0, y0, x1, y1], fill=(248, 248, 248), outline=(150, 150, 150), width=1)
    fnt = fnt or ui_font(18)
    tw = draw.textlength(text, font=fnt)
    bbox = draw.textbbox((0, 0), text, font=fnt)
    th = bbox[3] - bbox[1]
    x = (x0 + x1) / 2 - tw / 2 if align == "center" else x0 + 8
    draw.text((x, (y0 + y1) / 2 - th / 2 - bbox[1]), text, fill=(15, 15, 15), font=fnt)


def bode_panel(path: Path, freqs, mags, *, cursor_f: float, cursor_mag: float,
               readout_f: str, readout_v: str, f_final: str, f_initial: str,
               unit_f: str, unit_i: str, W: int = 1160, H: int = 520) -> None:
    """Draw a Multisim-14 style Bode Plotter-XBP1 window.

    Vertical axis is linear 0..1, horizontal axis is logarithmic.
    """
    img = Image.new("RGB", (W, H), (238, 238, 238))
    d = ImageDraw.Draw(img)
    d.rectangle([0, 0, W - 1, H - 1], outline=(110, 110, 110), width=2)
    # title bar
    d.rectangle([1, 1, W - 2, 32], fill=(246, 246, 246))
    d.line([(1, 33), (W - 2, 33)], fill=(160, 160, 160), width=1)
    d.text((12, 6), "Bode Plotter-XBP1", fill=(45, 45, 45), font=ui_font(17, True))
    d.line([(W - 28, 9), (W - 14, 23)], fill=(70, 70, 70), width=2)
    d.line([(W - 14, 9), (W - 28, 23)], fill=(70, 70, 70), width=2)

    # plot area
    left, top, right, bottom = 46, 50, 672, 430
    d.rectangle([left, top, right, bottom], fill=(252, 252, 252), outline=(55, 55, 55), width=2)
    # horizontal grid (5 divisions: 0.2 each)
    for i in range(1, 5):
        y = bottom - (bottom - top) * i / 5
        _dashed_h(d, y, left + 1, right - 1)
    # vertical grid: log minor lines (series: 2k..9k; parallel: decades 10^1..10^8)
    lf0, lf1 = math.log10(freqs[0]), math.log10(freqs[-1])
    if lf1 - lf0 <= 1.05:  # one decade: minor divisions 2..9
        for mult in range(2, 10):
            xv = lf0 + math.log10(mult)
            if lf0 < xv < lf1:
                x = left + (xv - lf0) / (lf1 - lf0) * (right - left)
                _dashed_v(d, x, top + 1, bottom - 1)
    else:  # one line per decade
        dec = math.ceil(lf0 + 1e-9)
        while dec < lf1 - 1e-9:
            x = left + (dec - lf0) / (lf1 - lf0) * (right - left)
            _dashed_v(d, x, top + 1, bottom - 1)
            dec += 1

    # curve
    pts = []
    for f, m in zip(freqs, mags):
        if f <= 0:
            continue
        x = left + (math.log10(f) - lf0) / (lf1 - lf0) * (right - left)
        y = bottom - max(0.0, min(1.0, float(m))) * (bottom - top)
        pts.append((x, y))
    d.line(pts, fill=(15, 15, 15), width=3, joint="curve")

    # cursor
    cx = left + (math.log10(cursor_f) - lf0) / (lf1 - lf0) * (right - left)
    cy = bottom - max(0.0, min(1.0, cursor_mag)) * (bottom - top)
    d.line([(cx, top), (cx, bottom)], fill=(25, 25, 25), width=2)
    d.polygon([(cx, top + 3), (cx - 7, top + 15), (cx + 7, top + 15)], fill=(35, 35, 35))
    r = 6
    d.ellipse([cx - r, cy - r, cx + r, cy + r], fill=(252, 252, 252), outline=(25, 25, 25), width=2)

    # read-out row
    ry0, ry1 = 442, 480
    for bx0, bx1, direction in ((46, 86, -1), (646, 686, 1)):
        d.rectangle([bx0, ry0, bx1, ry1], fill=(225, 225, 225), outline=(120, 120, 120), width=2)
        mx, my = (bx0 + bx1) / 2, (ry0 + ry1) / 2
        if direction < 0:
            d.polygon([(mx - 9, my), (mx + 7, my - 10), (mx + 7, my + 10)], fill=(25, 25, 25))
        else:
            d.polygon([(mx + 9, my), (mx - 7, my - 10), (mx - 7, my + 10)], fill=(25, 25, 25))
    _field(d, (90, ry0, 342, ry1), readout_f, fnt=ui_font(21))
    _field(d, (348, ry0, 642, ry1), readout_v, fnt=ui_font(21))

    # right-hand controls
    x0 = 706
    xv = x0 + 246
    d.text((x0, 52), "Mode", fill=(25, 25, 25), font=ui_font(19, True))
    _button(d, (x0, 80, x0 + 152, 116), "Magnitude", selected=True)
    _button(d, (x0 + 164, 80, x0 + 316, 116), "Phase")

    d.text((x0, 130), "Horizontal", fill=(25, 25, 25), font=ui_font(19, True))
    _button(d, (x0, 156, x0 + 82, 192), "Log", selected=True, fnt=ui_font(17, True))
    _button(d, (x0 + 92, 156, x0 + 174, 192), "Lin")
    d.text((x0, 200), "F", fill=(20, 20, 20), font=ui_font(19, True))
    _field(d, (x0 + 26, 196, x0 + 112, 228), f_final, fnt=ui_font(19))
    _field(d, (x0 + 116, 196, x0 + 196, 228), unit_f, fnt=ui_font(18))
    d.text((x0, 234), "I", fill=(20, 20, 20), font=ui_font(19, True))
    _field(d, (x0 + 26, 230, x0 + 112, 262), f_initial, fnt=ui_font(19))
    _field(d, (x0 + 116, 230, x0 + 196, 262), unit_i, fnt=ui_font(18))

    d.text((xv, 130), "Vertical", fill=(25, 25, 25), font=ui_font(19, True))
    _button(d, (xv, 156, xv + 82, 192), "Log")
    _button(d, (xv + 92, 156, xv + 174, 192), "Lin", selected=True, fnt=ui_font(17, True))
    d.text((xv, 200), "F", fill=(20, 20, 20), font=ui_font(19, True))
    _field(d, (xv + 26, 196, xv + 112, 228), "1", fnt=ui_font(19))
    _field(d, (xv + 116, 196, xv + 196, 228), "", fnt=ui_font(18))
    d.text((xv, 234), "I", fill=(20, 20, 20), font=ui_font(19, True))
    _field(d, (xv + 26, 230, xv + 112, 262), "0", fnt=ui_font(19))
    _field(d, (xv + 116, 230, xv + 196, 262), "", fnt=ui_font(18))

    d.text((x0, 282), "Controls", fill=(25, 25, 25), font=ui_font(19, True))
    _button(d, (x0, 306, x0 + 112, 342), "Reverse", fnt=ui_font(16))
    _button(d, (x0 + 122, 306, x0 + 226, 342), "Save", fnt=ui_font(16))
    _button(d, (x0 + 236, 306, x0 + 350, 342), "Set...", fnt=ui_font(16))

    # bottom In / Out selectors
    by = 494
    d.text((x0 + 4, by), "+", fill=(20, 20, 20), font=ui_font(20, True))
    d.ellipse([x0 + 26, by + 2, x0 + 48, by + 24], fill=(110, 110, 110), outline=(70, 70, 70), width=2)
    d.ellipse([x0 + 32, by + 8, x0 + 42, by + 18], fill=(40, 40, 40))
    d.text((x0 + 64, by), "In", fill=(20, 20, 20), font=ui_font(19))
    d.ellipse([x0 + 110, by + 2, x0 + 132, by + 24], fill=(235, 235, 235), outline=(80, 80, 80), width=2)
    d.text((x0 + 148, by), "-", fill=(20, 20, 20), font=ui_font(22, True))
    d.text((x0 + 194, by), "+", fill=(20, 20, 20), font=ui_font(20, True))
    d.ellipse([x0 + 216, by + 2, x0 + 238, by + 24], fill=(110, 110, 110), outline=(70, 70, 70), width=2)
    d.ellipse([x0 + 222, by + 8, x0 + 232, by + 18], fill=(40, 40, 40))
    d.text((x0 + 254, by), "Out", fill=(20, 20, 20), font=ui_font(19))
    d.ellipse([x0 + 314, by + 2, x0 + 336, by + 24], fill=(235, 235, 235), outline=(80, 80, 80), width=2)
    d.text((x0 + 350, by), "-", fill=(20, 20, 20), font=ui_font(22, True))

    img.save(path)
    print("wrote", path.name)


def make_bode_panels() -> None:
    # series R = 200: simulated 1000 pts/decade between 1 kHz and 10 kHz
    cur = read_curve("series_bode_R200.csv", ["freq_Hz", "H_mag"])
    s = S["series_bode_200"]
    common = dict(freqs=cur["freq_Hz"], mags=cur["H_mag"],
                  f_final="10", f_initial="1", unit_f="kHz", unit_i="kHz")
    bode_panel(OUT / "fig_3_7_5.png", cursor_f=s["f0_Hz"], cursor_mag=s["H_max"],
               readout_f=f"{s['f0_kHz']:.3f} kHz",
               readout_v=f"{s['H_max_milli']:.6f} m", **common)
    bode_panel(OUT / "fig_3_7_6.png", cursor_f=s["fL_cursor_Hz"], cursor_mag=0.707001228,
               readout_f="2.423 kHz", readout_v="707.001228 m", **common)
    bode_panel(OUT / "fig_3_7_7.png", cursor_f=s["fH_cursor_Hz"], cursor_mag=0.706999371,
               readout_f="3.485 kHz", readout_v="706.999371 m", **common)
    # parallel: simulated 100 pts/decade between 1 Hz and 1 GHz
    par = read_curve("parallel_bode.csv", ["freq_Hz", "H_mag"])
    p = S["parallel_bode_200"]
    bode_panel(OUT / "fig_3_7_10.png", freqs=par["freq_Hz"], mags=par["H_mag"],
               cursor_f=p["notch_Hz"], cursor_mag=p["notch_ratio"],
               readout_f=f"{p['notch_kHz']:.3f} kHz",
               readout_v=f"{p['notch_milli']:.6f} m",
               f_final="1", f_initial="1", unit_f="GHz", unit_i="Hz")


# --------------------------------------------------------------------------- #
#  Device Parameter Sweep grapher figures (fig 3-7-8, fig 3-7-11)
# --------------------------------------------------------------------------- #
def _style_grapher_axis(ax, *, xlim, xticks, xticklabels, ylim, yticks,
                        ylabel, xlabel):
    ax.set_xscale("log")
    ax.set_xlim(*xlim)
    ax.set_ylim(*ylim)
    ax.set_xticks(xticks)
    ax.set_xticklabels(xticklabels, fontsize=10)
    ax.set_yticks(yticks)
    ax.tick_params(axis="both", which="major", direction="out", length=6, width=1.1,
                   labelsize=10)
    ax.tick_params(axis="x", which="minor", length=3)
    ax.grid(True, which="major", linestyle=(0, (3, 3)), color="0.45", linewidth=0.6)
    ax.grid(True, which="minor", axis="x", linestyle=(0, (1, 4)), color="0.65", linewidth=0.45)
    for spine in ax.spines.values():
        spine.set_linewidth(1.2)
        spine.set_color("black")
    ax.set_ylabel(ylabel, fontsize=12, family="serif")
    ax.set_xlabel(xlabel, fontsize=12, family="serif")


def make_fig_3_7_8() -> None:
    a200 = read_curve("series_sweep_R200.csv", ["freq_Hz", "mag_V", "phase_deg"])
    a1000 = read_curve("series_sweep_R1000.csv", ["freq_Hz", "mag_V", "phase_deg"])
    plt.rcParams["font.family"] = "serif"
    plt.rcParams["font.serif"] = ["Times New Roman", "DejaVu Serif"]
    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(8.8, 7.8))
    fig.subplots_adjust(left=0.105, right=0.965, top=0.93, bottom=0.08, hspace=0.34)

    c200, c1000 = "#1f4fb4", "#c0392b"
    ax1.plot(a200["freq_Hz"], a200["mag_V"], color=c200, lw=1.9,
             label="V(3), r3.resistance=200")
    ax1.plot(a1000["freq_Hz"], a1000["mag_V"], color=c1000, lw=1.9,
             label="V(3), r3.resistance=1000")
    _style_grapher_axis(ax1, xlim=(10, 1e6), xticks=[10, 100, 1e3, 1e4, 1e5, 1e6],
                        xticklabels=["10", "100", "1k", "10k", "100k", "1M"],
                        ylim=(-0.2, 1.6), yticks=np.arange(-0.2, 1.61, 0.2),
                        ylabel="Magnitude", xlabel="Frequency (Hz)")
    ax1.set_title("Device Parameter Sweep", fontsize=17, family="serif", pad=12)
    leg1 = ax1.legend(loc="upper right", bbox_to_anchor=(0.985, 0.965), title="LEGEND",
                      frameon=True, fancybox=False, edgecolor="black", fontsize=10,
                      title_fontsize=10, handlelength=2.4, borderpad=0.8)
    leg1.get_frame().set_linewidth(1.2)

    ax2.plot(a200["freq_Hz"], a200["phase_deg"], color=c200, lw=1.9,
             label="V(3), r3.resistance=200")
    ax2.plot(a1000["freq_Hz"], a1000["phase_deg"], color=c1000, lw=1.9,
             label="V(3), r3.resistance=1000")
    _style_grapher_axis(ax2, xlim=(10, 1e6), xticks=[10, 100, 1e3, 1e4, 1e5, 1e6],
                        xticklabels=["10", "100", "1k", "10k", "100k", "1M"],
                        ylim=(-100, 100), yticks=np.arange(-100, 101, 20),
                        ylabel="Phase (deg)", xlabel="Frequency (Hz)")
    leg2 = ax2.legend(loc="upper right", bbox_to_anchor=(0.985, 0.965), title="LEGEND",
                      frameon=True, fancybox=False, edgecolor="black", fontsize=10,
                      title_fontsize=10, handlelength=2.4, borderpad=0.8)
    leg2.get_frame().set_linewidth(1.2)

    fig.savefig(OUT / "fig_3_7_8.png", dpi=180)
    plt.close(fig)
    print("wrote fig_3_7_8.png")


def make_fig_3_7_11() -> None:
    p200 = read_curve("parallel_sweep_R200.csv", ["freq_Hz", "mag_V", "phase_deg"])
    p2000 = read_curve("parallel_sweep_R2000.csv", ["freq_Hz", "mag_V", "phase_deg"])
    plt.rcParams["font.family"] = "serif"
    plt.rcParams["font.serif"] = ["Times New Roman", "DejaVu Serif"]
    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(8.8, 7.4))
    fig.subplots_adjust(left=0.115, right=0.96, top=0.93, bottom=0.085, hspace=0.40)

    c200, c2000 = "#1f4fb4", "#c0392b"
    ax1.plot(p200["freq_Hz"], p200["mag_V"], color=c200, lw=1.9, label="V(2).R=200")
    ax1.plot(p2000["freq_Hz"], p2000["mag_V"], color=c2000, lw=1.9, label="V(2).R=2000")
    _style_grapher_axis(ax1, xlim=(1e3, 1e6), xticks=[1e3, 1e4, 1e5, 1e6],
                        xticklabels=["1.0k", "10.0k", "100.0k", "1.0M"],
                        ylim=(-0.2, 1.2), yticks=np.arange(-0.2, 1.21, 0.2),
                        ylabel="Magnitude(V)", xlabel="Frequency(Hz)")
    ax1.set_title("Device Parameter Sweep", fontsize=17, family="serif", pad=12)
    leg1 = ax1.legend(loc="upper right", bbox_to_anchor=(0.985, 0.70), title="LEGEND",
                      frameon=False, fontsize=11, title_fontsize=11, handlelength=2.6)
    leg1._legend_box.align = "left"

    ax2.plot(p200["freq_Hz"], p200["phase_deg"], color=c200, lw=1.9, label="V(2).R=200")
    ax2.plot(p2000["freq_Hz"], p2000["phase_deg"], color=c2000, lw=1.9, label="V(2).R=2000")
    _style_grapher_axis(ax2, xlim=(100, 1e6), xticks=[100, 1e3, 1e4, 1e5, 1e6],
                        xticklabels=["100", "1k", "10k", "100k", "1.0M"],
                        ylim=(-100, 100), yticks=np.arange(-100, 101, 20),
                        ylabel="Phase(deg)", xlabel="Frequency(Hz)")
    leg2 = ax2.legend(loc="upper right", bbox_to_anchor=(0.985, 0.985), title="LEGEND",
                      frameon=False, fontsize=11, title_fontsize=11, handlelength=2.6)
    leg2._legend_box.align = "left"

    fig.savefig(OUT / "fig_3_7_11.png", dpi=180)
    plt.close(fig)
    print("wrote fig_3_7_11.png")


# --------------------------------------------------------------------------- #
#  Summary figure: R = 200 Ω and R = 1 kΩ magnitude curves in one plot
# --------------------------------------------------------------------------- #
def make_summary_figure() -> None:
    a200 = read_curve("series_sweep_R200.csv", ["freq_Hz", "mag_V"])
    a1000 = read_curve("series_sweep_R1000.csv", ["freq_Hz", "mag_V"])
    s = S["series_bode_200"]
    s1 = S["series_bode_1000"]
    plt.rcParams["font.family"] = "sans-serif"
    plt.rcParams["font.sans-serif"] = ["Microsoft YaHei", "SimHei", "DejaVu Sans"]
    plt.rcParams["axes.unicode_minus"] = False
    fig, ax = plt.subplots(figsize=(8.8, 4.9))
    fig.subplots_adjust(left=0.095, right=0.975, top=0.90, bottom=0.15)
    ax.plot(a200["freq_Hz"], a200["mag_V"], color="#1a5fb4", lw=2.2, label="R = 200 Ω")
    ax.plot(a1000["freq_Hz"], a1000["mag_V"], color="#c62828", lw=2.2, label="R = 1 kΩ")
    ax.set_xscale("log")
    ax.set_xlim(10, 1e6)
    ax.set_ylim(0, 1.55)
    ax.set_xticks([10, 100, 1e3, 1e4, 1e5, 1e6])
    ax.set_xticklabels(["10", "100", "1k", "10k", "100k", "1M"])
    ax.set_xlabel("频率 f / Hz")
    ax.set_ylabel("电阻电压幅值 $V_R$ / V")
    ax.set_title("R = 200 Ω 与 R = 1 kΩ 时 RLC 串联电路的幅频特性曲线（同一坐标系）",
                 fontsize=12, fontweight="bold")
    ax.grid(True, which="both", linestyle=":", color="0.78", lw=0.7)

    peak = 1.414
    half = peak / math.sqrt(2.0)
    ax.axhline(half, color="#555555", ls="--", lw=1.1)
    ax.text(12, half + 0.035, f"半功率电平 $U_R=0.707\\times1.414={half:.3f}$ V", fontsize=8.5, color="#333333")
    fL, fH = 2.423e3, 3.485e3
    ax.axvline(fL, color="#1a5fb4", ls=":", lw=1.0)
    ax.axvline(fH, color="#1a5fb4", ls=":", lw=1.0)
    ax.plot([fL, fH], [half, half], "o", color="#1a5fb4", ms=5, zorder=5)
    ax.annotate(f"$f_L$={fL/1e3:.3f} kHz", xy=(fL, half), xytext=(1.6e2, 0.60),
                fontsize=8.5, color="#1a5fb4",
                arrowprops=dict(arrowstyle="->", color="#1a5fb4", lw=0.9))
    ax.annotate(f"$f_H$={fH/1e3:.3f} kHz", xy=(fH, half), xytext=(1.7e4, 0.33),
                fontsize=8.5, color="#1a5fb4",
                arrowprops=dict(arrowstyle="->", color="#1a5fb4", lw=0.9))
    ax.plot([2.904e3], [peak], "o", color="#1a5fb4", ms=5, zorder=5)
    ax.annotate("$f_0$≈2.904 kHz\n$V_{Rmax}$≈1.414 V", xy=(2.904e3, peak),
                xytext=(5.2e3, 1.30), fontsize=8.5, color="#1a5fb4",
                arrowprops=dict(arrowstyle="->", color="#1a5fb4", lw=0.9))
    # bandwidth arrow
    yb = 0.18
    ax.annotate("", xy=(fH, yb), xytext=(fL, yb),
                arrowprops=dict(arrowstyle="<->", color="#1b7f3b", lw=1.2))
    ax.text(14, 0.30,
            f"R=200 Ω：BW=$f_H−f_L$=1.062 kHz\n$Q=f_0$/BW≈2.73",
            fontsize=8.5, color="#1b7f3b", ha="left", va="top")
    ax.text(1.6e5, 0.45,
            f"R=1 kΩ：Q≈{s1['Q_from_bandwidth_exact']:.3f}\nBW≈{s1['bandwidth_exact_kHz']:.3f} kHz",
            fontsize=8.5, color="#c62828", ha="left", va="top")
    ax.legend(loc="upper left", fontsize=9.5, framealpha=0.95)
    fig.savefig(OUT / "fig_summary.png", dpi=190)
    plt.close(fig)
    print("wrote fig_summary.png")


def main() -> int:
    crop_schematic(SCH / "circuit_374.png", OUT / "fig_3_7_4.png",
                   junctions=[(279, 252), (632, 252), (297, 392), (765, 392)])
    crop_schematic(SCH / "circuit_379.png", OUT / "fig_3_7_9.png",
                   junctions=[(306, 228), (306, 318), (540, 318),
                              (279, 444), (540, 444), (792, 444)],
                   fix_specks=[(656, 444)])
    make_bode_panels()
    make_fig_3_7_8()
    make_fig_3_7_11()
    make_summary_figure()
    print("figures written to", OUT)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
