#!/usr/bin/env python3
"""Plot textbook 3.3 results (Pillow only; no matplotlib dependency)."""

from __future__ import annotations

import json
import os
from pathlib import Path

from PIL import Image, ImageDraw, ImageFont

ROOT = Path(__file__).resolve().parents[1]
RUN = ROOT / "runs" / "exp_33_book"
OUT = RUN / "figures"
OUT.mkdir(parents=True, exist_ok=True)

FONT = "C:/Windows/Fonts/msyh.ttc"
if not os.path.exists(FONT):
    FONT = "C:/Windows/Fonts/arial.ttf"

I_KEYS = ["I1_mA", "I2_mA", "I3_mA"]
V_KEYS = ["U1_V", "U2_V", "U3_V", "U4_V", "U5_V"]
LABELS = {"I1_mA": "I1", "I2_mA": "I2", "I3_mA": "I3",
          "U1_V": "U1", "U2_V": "U2", "U3_V": "U3", "U4_V": "U4", "U5_V": "U5"}


def font(size: int):
    try:
        return ImageFont.truetype(FONT, size)
    except Exception:
        return ImageFont.load_default()


def frame(draw, box, y_range, title, ylabel, ticks=5):
    left, top, right, bottom = box
    y0, y1 = y_range
    draw.rectangle(box, outline=(60, 60, 60), width=2)
    for i in range(ticks + 1):
        y = top + (bottom - top) * i / ticks
        draw.line([(left, y), (right, y)], fill=(228, 228, 228), width=1)
        yv = y1 - (y1 - y0) * i / ticks
        draw.text((left - 58, y - 8), "%.1f" % yv, fill=(60, 60, 60), font=font(12))
    draw.text((left, top - 30), title, fill=(0, 0, 0), font=font(17))
    draw.text((left - 58, top - 26), ylabel, fill=(30, 30, 30), font=font(13))
    if y0 < 0 < y1:
        yz = bottom - (0 - y0) / (y1 - y0) * (bottom - top)
        draw.line([(left, yz), (right, yz)], fill=(90, 90, 90), width=2)


def bar(draw, box, y_range, center, value, width, color, label):
    left, top, right, bottom = box
    y0, y1 = y_range
    yz = bottom - (0 - y0) / (y1 - y0) * (bottom - top) if y0 < 0 < y1 else bottom
    yv = bottom - (value - y0) / (y1 - y0) * (bottom - top)
    draw.rectangle([center - width / 2, min(yz, yv), center + width / 2, max(yz, yv)],
                   fill=color, outline=(40, 40, 40))
    ty = min(yz, yv) - 19 if value >= 0 else max(yz, yv) + 3
    tw = draw.textlength(label, font=font(11))
    draw.text((center - tw / 2, ty), label, fill=(20, 20, 20), font=font(11))


def panel(draw, box, y_range, title, ylabel, keys, both, single, colors, legend):
    frame(draw, box, y_range, title, ylabel)
    left, top, right, bottom = box
    n = len(keys)
    span = (right - left) / n
    for gi, k in enumerate(keys):
        cx = left + span * (gi + 0.5)
        for vi, (val, lab) in enumerate((
            (both[k], "%.3f" % both[k]),
            (single[k], "%.3f" % single[k]),
        )):
            off = (vi - 0.5) * 66
            bar(draw, box, y_range, cx + off, val, 48, colors[vi], lab)
        tw = draw.textlength(LABELS[k], font=font(14))
        draw.text((cx - tw / 2, bottom + 8), LABELS[k], fill=(20, 20, 20), font=font(14))
    lx = left + 10
    for i, text in enumerate(legend):
        draw.rectangle([lx, top + 8, lx + 16, top + 24], fill=colors[i], outline=(40, 40, 40))
        draw.text((lx + 24, top + 8), text, fill=(20, 20, 20), font=font(13))
        lx += 24 + draw.textlength(text, font=font(13)) + 26


def load():
    data = json.loads((RUN / "summary.json").read_text(encoding="utf-8"))
    out = {}
    for key in ("linear", "nonlinear"):
        d = {e["case"]: e for e in data[key]}
        b, x, z = d["both"], d["us1_only"], d["us2_only"]
        out[key] = (b, {k: x[k] + z[k] for k in I_KEYS + V_KEYS})
    return out


def figure(kind: str, data, title: str, sub: str, fname: str, cur_range, vol_range):
    both, single = data
    img = Image.new("RGB", (1200, 880), "white")
    draw = ImageDraw.Draw(img)
    draw.text((40, 14), title, fill=(0, 0, 0), font=font(22))
    draw.text((40, 50), sub, fill=(80, 80, 80), font=font(14))
    colors = [(200, 60, 50), (60, 120, 200)]
    legend = ["双源共同作用（仿真）", "两单源响应之和"]
    panel(draw, (120, 130, 1140, 380), cur_range, "支路电流 (mA)", "I / mA",
          I_KEYS, both, single, colors, legend)
    panel(draw, (120, 520, 1140, 790), vol_range, "支路电压 (V)", "U / V",
          V_KEYS, both, single, colors, legend)
    img.save(OUT / fname)


def main():
    data = load()
    figure("linear", data["linear"],
           "图 3-3-1 线性电路：电压、电流满足叠加",
           "红色 = 双源共同作用仿真值；蓝色 = Us1 单独作用 + Us2 单独作用（代数相加）",
           "fig_linear_superposition.png", (-4.0, 9.0), (-9.0, 5.0))
    figure("nonlinear", data["nonlinear"],
           "图 3-3-2 非线性电路（R5 → 1N4007）：叠加定理不成立",
           "红色 = 双源共同作用仿真值；蓝色 = 两单源响应之和；两者明显不相等",
           "fig_nonlinear_superposition.png", (-7.0, 9.0), (-9.0, 5.0))
    print(OUT / "fig_linear_superposition.png")
    print(OUT / "fig_nonlinear_superposition.png")


if __name__ == "__main__":
    main()
