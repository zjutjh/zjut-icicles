#!/usr/bin/env python3
"""Render the 3.4 report figures: schematics (cropped) + grapher-style curves.

Produces, in runs/exp_thevenin/figures/:
  fig_3_4_1.png  电路 + 万用表读数（Uoc / Isc）
  fig_3_4_3.png  有源一端口电路伏安特性
  fig_3_4_4.png  戴维南等效电路
  fig_3_4_5.png  两条伏安特性曲线叠合
  fig_3_4_6.png  验证最大功率传输定理的仿真电路
  fig_3_4_9.png  功率随负载电阻变化的曲线

Run with any 64-bit Python that has Pillow, after build_book_34_schematics.py:
    python scripts/make_book_34_figures.py
"""

from __future__ import annotations

import json
import math
from pathlib import Path

from PIL import Image, ImageDraw, ImageFont

ROOT = Path(__file__).resolve().parents[1]
RUN = ROOT / "runs" / "exp_thevenin"
SCH = RUN / "schematics"
OUT = RUN / "figures"
OUT.mkdir(parents=True, exist_ok=True)

FONT_PATH = "C:/Windows/Fonts/msyh.ttc"
BOLD_PATH = "C:/Windows/Fonts/msyhbd.ttc"


def font(size: int, bold: bool = False):
    path = BOLD_PATH if bold and Path(BOLD_PATH).exists() else FONT_PATH
    try:
        return ImageFont.truetype(path, size)
    except Exception:
        return ImageFont.load_default()


# --------------------------------------------------------------- cropping ---
def crop_schematic(src: Path, dst: Path, pad: int = 30) -> None:
    """Trim the A4 frame, border ruler and empty grid around the drawing.

    Only connected blobs of real ink (wires + symbol/text strokes) are kept, so
    the sheet's stray crop marks and the ruler band are ignored.
    """
    im = Image.open(src).convert("RGB")
    w, h = im.size
    px = im.load()
    inset = 60                      # skip the frame / ruler band
    ink = bytearray(w * h)
    for y in range(inset, h - inset):
        row = y * w
        for x in range(inset, w - inset):
            r, g, b = px[x, y]
            if (r < 150 and g < 150 and b < 150) or (r > 140 and g < 110 and b < 110):
                ink[row + x] = 1
    seen = bytearray(w * h)
    keep_minx, keep_miny, keep_maxx, keep_maxy = w, h, 0, 0
    for y in range(inset, h - inset):
        for x in range(inset, w - inset):
            idx = y * w + x
            if not ink[idx] or seen[idx]:
                continue
            stack = [(x, y)]
            seen[idx] = 1
            size = 0
            cx0 = cx1 = x
            cy0 = cy1 = y
            while stack:
                cx, cy = stack.pop()
                size += 1
                cx0 = min(cx0, cx); cx1 = max(cx1, cx)
                cy0 = min(cy0, cy); cy1 = max(cy1, cy)
                for nx, ny in ((cx + 1, cy), (cx - 1, cy), (cx, cy + 1), (cx, cy - 1)):
                    if inset <= nx < w - inset and inset <= ny < h - inset:
                        nidx = ny * w + nx
                        if ink[nidx] and not seen[nidx]:
                            seen[nidx] = 1
                            stack.append((nx, ny))
            if size >= 40:
                keep_minx = min(keep_minx, cx0); keep_maxx = max(keep_maxx, cx1)
                keep_miny = min(keep_miny, cy0); keep_maxy = max(keep_maxy, cy1)
    if keep_maxx <= keep_minx:
        keep_minx, keep_miny, keep_maxx, keep_maxy = 0, 0, w, h
    box = (max(0, keep_minx - pad), max(0, keep_miny - pad),
           min(w, keep_maxx + pad), min(h, keep_maxy + pad))
    im.crop(box).save(dst)
    print("cropped", dst.name, box)


# --------------------------------------------------------------- grapher ----
BG = (255, 255, 255)
FRAME = (70, 70, 70)
GRID = (215, 215, 215)
CURVE = (200, 40, 40)
CURVE2 = (30, 90, 190)


def si(value: float, digits: int = 1) -> str:
    v = abs(value)
    if v >= 1e3:
        return f"{value / 1e3:.{digits}f}k"
    if v >= 1:
        return f"{value:.{digits}f}"
    if v >= 1e-3:
        return f"{value * 1e3:.{digits}f}m"
    return f"{value:.{digits}f}"


def grapher(path: Path, title_cn: str, title_en: str, xlabel: str, ylabel: str,
            x_range, y_range, series, x_ticks=10, y_ticks=7,
            size=(980, 620), mark_every=None, crosshair=None) -> None:
    img = Image.new("RGB", size, BG)
    d = ImageDraw.Draw(img)
    left, top, right, bottom = 110, 74, size[0] - 42, size[1] - 78
    d.text((left, 14), title_cn, fill=(0, 0, 0), font=font(22, True))
    d.text((left, 42), title_en, fill=(30, 30, 30), font=font(17))

    # grid + ticks
    x0, x1 = x_range
    y0, y1 = y_range
    for i in range(x_ticks + 1):
        x = left + (right - left) * i / x_ticks
        d.line([(x, top), (x, bottom)], fill=GRID)
        val = x0 + (x1 - x0) * i / x_ticks
        txt = si(val, 2) if abs(x1 - x0) < 10 else si(val, 1)
        tw = d.textlength(txt, font=font(13))
        d.text((x - tw / 2, bottom + 8), txt, fill=(40, 40, 40), font=font(13))
    for i in range(y_ticks + 1):
        y = top + (bottom - top) * i / y_ticks
        d.line([(left, y), (right, y)], fill=GRID)
        val = y1 - (y1 - y0) * i / y_ticks
        txt = si(val, 1)
        tw = d.textlength(txt, font=font(13))
        d.text((left - 12 - tw, y - 8), txt, fill=(40, 40, 40), font=font(13))

    d.rectangle([left, top, right, bottom], outline=FRAME, width=2)

    def to_px(xv, yv):
        px = left + (xv - x0) / (x1 - x0) * (right - left)
        py = bottom - (yv - y0) / (y1 - y0) * (bottom - top)
        return px, py

    if 0 in range(int(y0), int(y1) + 1) or y0 <= 0 <= y1:
        _, yz = to_px(x0, 0)
        d.line([(left, yz), (right, yz)], fill=(120, 120, 120), width=1)

    for entry in series:
        pts, color, label = entry[0], entry[1], entry[2]
        dashed = len(entry) > 3 and entry[3]
        coords = [to_px(xv, yv) for xv, yv in pts]
        if dashed:
            for a, b in zip(coords, coords[1:]):
                steps = max(1, int(math.hypot(b[0] - a[0], b[1] - a[1]) // 12))
                for k in range(steps):
                    if k % 2:
                        continue
                    t0, t1 = k / steps, min(1.0, (k + 0.8) / steps)
                    d.line([(a[0] + (b[0] - a[0]) * t0, a[1] + (b[1] - a[1]) * t0),
                            (a[0] + (b[0] - a[0]) * t1, a[1] + (b[1] - a[1]) * t1)],
                           fill=color, width=2)
        else:
            d.line(coords, fill=color, width=2)
        if mark_every:
            for i, p in enumerate(coords):
                if i % mark_every == 0:
                    d.ellipse([p[0] - 3, p[1] - 3, p[0] + 3, p[1] + 3],
                              fill=color)

    d.text(((left + right) / 2 - d.textlength(xlabel, font=font(17)) / 2,
            bottom + 40), xlabel, fill=(0, 0, 0), font=font(17))

    lab = Image.new("RGBA", (330, 34), (0, 0, 0, 0))
    ld = ImageDraw.Draw(lab)
    ld.text((0, 0), ylabel, fill=(0, 0, 0), font=font(17))
    lab = lab.rotate(90, expand=True)
    img.paste(lab, (left - 78, int((top + bottom) / 2 - lab.size[1] / 2)), lab)

    # legend
    lx, ly = left + 18, top + 14
    for entry in series:
        color, label = entry[1], entry[2]
        if not label:
            continue
        if len(entry) > 3 and entry[3]:
            d.line([(lx, ly + 8), (lx + 34, ly + 8)], fill=color, width=3)
            for k in range(0, 30, 6):
                d.rectangle([lx + k, ly + 5, lx + k + 3, ly + 11], fill=(255, 255, 255))
        else:
            d.line([(lx, ly + 8), (lx + 34, ly + 8)], fill=color, width=3)
        d.text((lx + 42, ly - 2), label, fill=(20, 20, 20), font=font(14))
        ly += 26

    if crosshair:
        cx, cy, note = crosshair
        px, py = to_px(cx, cy)
        d.line([(px, top), (px, bottom)], fill=(120, 120, 120), width=1)
        d.line([(left, py), (right, py)], fill=(120, 120, 120), width=1)
        d.ellipse([px - 5, py - 5, px + 5, py + 5], outline=(180, 30, 30), width=2)
        box = (right - 244, top + 14)
        d.rectangle([box[0], box[1], box[0] + 210, box[1] + 44],
                    fill=(255, 255, 235), outline=(150, 150, 150))
        for i, line in enumerate(note):
            d.text((box[0] + 10, box[1] + 6 + i * 19), line,
                   fill=(20, 20, 20), font=font(13))

    img.save(path)
    print("wrote", path.name)


# ------------------------------------------------------------ multimeter ----
def multimeter_panel(mode: str, reading: str) -> Image.Image:
    w, h = 300, 190
    img = Image.new("RGB", (w, h), (238, 238, 238))
    d = ImageDraw.Draw(img)
    d.rectangle([0, 0, w - 1, h - 1], outline=(120, 120, 120), width=2)
    d.rectangle([0, 0, w - 1, 26], fill=(225, 225, 225), outline=(120, 120, 120))
    d.text((8, 5), "Multimeter-XMM1", fill=(30, 30, 30), font=font(13))
    d.line([(w - 22, 7), (w - 10, 19)], fill=(90, 90, 90), width=2)
    d.line([(w - 10, 7), (w - 22, 19)], fill=(90, 90, 90), width=2)
    # LCD
    d.rectangle([12, 36, w - 12, 86], fill=(40, 44, 40), outline=(60, 60, 60))
    d.text((w / 2 - d.textlength(reading, font=font(26, True)) / 2, 44), reading,
           fill=(190, 235, 190), font=font(26, True))
    # mode buttons
    for i, name in enumerate(("A", "V", "Ω", "dB")):
        bx = 14 + i * 52
        on = name == mode
        d.rectangle([bx, 100, bx + 44, 130], fill=(90, 140, 90) if on else (215, 215, 215),
                    outline=(110, 110, 110), width=2)
        d.text((bx + 22 - d.textlength(name, font=font(15, True)) / 2, 105), name,
               fill=(255, 255, 255) if on else (40, 40, 40), font=font(15, True))
    # waveform buttons
    d.rectangle([44, 142, 118, 166], fill=(215, 215, 215), outline=(110, 110, 110))
    d.line([(52, 154), (60, 154), (66, 146), (74, 162), (82, 154), (110, 154)],
           fill=(40, 40, 40), width=2)
    d.rectangle([140, 142, 214, 166], fill=(170, 200, 170), outline=(110, 110, 110))
    d.line([(148, 154), (206, 154)], fill=(20, 20, 20), width=2)
    d.text((44, 172), "Set...", fill=(40, 40, 40), font=font(12))
    return img


def compose_341(sch_png: Path, dst: Path) -> None:
    """(a) the schematic on the left, (b) the two multimeter readouts on the right."""
    sch = Image.open(sch_png)
    panels = Image.new("RGB", (300, 400), (255, 255, 255))
    panels.paste(multimeter_panel("V", "16.998 V"), (0, 0))
    panels.paste(multimeter_panel("A", "32.695 mA"), (0, 200))
    W = sch.width + panels.width + 30
    H = max(sch.height, panels.height)
    img = Image.new("RGB", (W, H), (255, 255, 255))
    img.paste(sch, (0, (H - sch.height) // 2))
    img.paste(panels, (sch.width + 30, (H - panels.height) // 2))
    img.save(dst)
    print("wrote", dst.name)


def main() -> int:
    summary = json.loads((RUN / "summary.json").read_text(encoding="utf-8"))

    raw = {t: SCH / f"circuit_{t}.png" for t in ("341", "342", "344", "346")}
    cropped = {}
    for t, p in raw.items():
        c = OUT / f"_sch_{t}.png"
        crop_schematic(p, c)
        cropped[t] = c

    compose_341(cropped["341"], OUT / "fig_3_4_1.png")
    cropped["342"].replace(OUT / "fig_3_4_2.png")
    cropped["344"].replace(OUT / "fig_3_4_4.png")
    cropped["346"].replace(OUT / "fig_3_4_6.png")

    # 图 3-4-3  one-port V-I characteristic, V1 0..20 V
    pts = [(e["v1"], e["i_mA"] / 1000.0) for e in summary["fig_3_4_2"]]
    grapher(OUT / "fig_3_4_3.png",
            "有源一端口电路伏安特性", "DC Transfer Characteristic",
            "V1 Voltage (V)", "Current (A)",
            (0, 20), (-0.006, 0.036), [(pts, CURVE, "")], mark_every=10)

    # 图 3-4-5  overlay of the one-port and its Thevenin equivalent
    pts2 = [(e["v2"], e["i_mA"] / 1000.0) for e in summary["fig_3_4_4"]]
    grapher(OUT / "fig_3_4_5.png",
            "有源一端口电路、等效电路伏安特性曲线",
            "DC Transfer Characteristic",
            "Voltage (V)", "Current (A)",
            (0, 20), (-0.006, 0.036),
            [(pts, CURVE, "I(V1) 有源一端口电路", False),
             (pts2, CURVE2, "I(V2) 戴维南等效电路（虚线，与实线重合）", True)],
            mark_every=10)

    # 图 3-4-9  P(R5)
    curve = [(e["R5"], e["P_mW"] / 1000.0) for e in summary["fig_3_4_6"]["curve"]]
    vmax = max(p for _, p in curve)
    e6 = summary["fig_3_4_6"]
    grapher(OUT / "fig_3_4_9.png",
            "验证最大功率传输定理", "Device Parameter Sweep",
            "resistance (Ω)", "Power (W)",
            (0, 5000), (0, 0.35), [(curve, CURVE, "")],
            mark_every=250,
            crosshair=(e6["Rmax_ohm"], vmax,
                       [f"x1  {e6['Rmax_ohm']:.0f} Ω",
                        f"y1  {vmax * 1000:.1f} mW",
                        "Pmax = Uoc² / (4Req)"]))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
