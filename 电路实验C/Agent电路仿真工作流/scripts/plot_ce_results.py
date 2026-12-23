#!/usr/bin/env python3
"""Plot CE amplifier results (Pillow only; no matplotlib dependency)."""

from __future__ import annotations

import csv
import json
import os
from pathlib import Path

from PIL import Image, ImageDraw, ImageFont

ROOT = Path(__file__).resolve().parents[1]
RUN = ROOT / "runs" / "exp_ce_amp"
OUT = RUN / "figures"
OUT.mkdir(parents=True, exist_ok=True)

FONT = "C:/Windows/Fonts/msyh.ttc"
if not os.path.exists(FONT):
    FONT = "C:/Windows/Fonts/arial.ttf"


def font(size: int):
    try:
        return ImageFont.truetype(FONT, size)
    except Exception:
        return ImageFont.load_default()


def read_csv(path: Path):
    with path.open(encoding="utf-8") as fh:
        rows = list(csv.reader(fh))
    header = rows[0]
    data = [[float(x) for x in row] for row in rows[1:] if row]
    return header, data


def panel(draw, box, series, title, xlim, ylim, xlabel="t / ms", ylabel="V", ticks=5):
    left, top, right, bottom = box
    draw.rectangle(box, outline=(60, 60, 60), width=2)
    x0, x1 = xlim
    y0, y1 = ylim
    # grid
    for i in range(ticks + 1):
        x = left + (right - left) * i / ticks
        y = top + (bottom - top) * i / ticks
        draw.line([(x, top), (x, bottom)], fill=(225, 225, 225), width=1)
        draw.line([(left, y), (right, y)], fill=(225, 225, 225), width=1)
        xv = x0 + (x1 - x0) * i / ticks
        yv = y1 - (y1 - y0) * i / ticks
        draw.text((x - 18, bottom + 6), "%.1f" % xv, fill=(60, 60, 60), font=font(12))
        draw.text((left - 40, y - 8), "%.2f" % yv, fill=(60, 60, 60), font=font(12))
    draw.text(((left + right) // 2 - 30, bottom + 26), xlabel, fill=(30, 30, 30), font=font(14))
    draw.text((left - 34, top - 24), ylabel, fill=(30, 30, 30), font=font(14))
    draw.text((left, top - 26), title, fill=(0, 0, 0), font=font(16))
    for label, xs, ys, color in series:
        pts = []
        for xv, yv in zip(xs, ys):
            px = left + (xv - x0) / (x1 - x0) * (right - left)
            py = bottom - (yv - y0) / (y1 - y0) * (bottom - top)
            pts.append((px, py))
        if len(pts) > 1:
            draw.line(pts, fill=color, width=2)
        if label:
            draw.text((left + 10, top + 8 + 18 * series.index((label, xs, ys, color))), label, fill=color, font=font(13))


def load_series(path: Path, t_min=0.005):
    header, data = read_csv(path)
    idx = {name: i for i, name in enumerate(header)}
    rows = [r for r in data if r[idx["time"]] >= t_min]
    t = [r[idx["time"]] * 1000 for r in rows]
    return t, rows, idx


def fig_amplitude():
    img = Image.new("RGB", (1200, 760), "white")
    draw = ImageDraw.Draw(img)
    draw.text((40, 16), "共射放大器：小信号与大信号输出波形", fill=(0, 0, 0), font=font(22))
    for i, (name, title, ylim) in enumerate([
        ("amp010mV", "Vin = 10 mV（THD 0.19%）", (-0.15, 0.15)),
        ("amp500mV", "Vin = 500 mV（THD 27.5%）", (-4.5, 4.5)),
    ]):
        t, rows, idx = load_series(RUN / "sweep" / (name + ".csv"))
        vo = [r[idx["V(out)"]] for r in rows]
        panel(draw, (95, 95 + i * 330, 1140, 350 + i * 330),
              [("V(out)", t, vo, (200, 40, 40))], title, (5.0, 10.0), ylim)
    out = OUT / "fig_amplitude.png"
    img.save(out)
    return out


def fig_bias():
    img = Image.new("RGB", (1200, 980), "white")
    draw = ImageDraw.Draw(img)
    draw.text((40, 16), "偏置点对非线性失真的影响（Vin = 200 mV）", fill=(0, 0, 0), font=font(22))
    cases = [
        ("rw10k_200mV", "Rw=10k（VCE=3.41 V，THD 2.19%）", "3.59–7.74 V"),
        ("rw20k_200mV", "Rw=20k（VCE=6.37 V，THD 5.75%）", "5.78–9.63 V"),
        ("rw50k_200mV", "Rw=50k（VCE=9.87 V，THD 24.7%）", "8.50–11.21 V"),
    ]
    for i, (name, title, rng) in enumerate(cases):
        t, rows, idx = load_series(RUN / "bias" / (name + ".csv"))
        vc = [r[idx["V(c)"]] for r in rows]
        panel(draw, (95, 95 + i * 285, 1140, 300 + i * 285),
              [("V(c)  " + rng, t, vc, (30, 90, 200))], title, (5.0, 10.0), (0.0, 12.0))
    out = OUT / "fig_bias.png"
    img.save(out)
    return out


def fig_thd():
    summary = json.loads((RUN / "sweep" / "summary.json").read_text(encoding="utf-8"))
    xs = [item["amplitude_mv"] for item in summary]
    ys = [item["vout"]["thd_percent"] for item in summary]
    img = Image.new("RGB", (1200, 760), "white")
    draw = ImageDraw.Draw(img)
    draw.text((40, 16), "THD 随输入幅度变化（Rw=20k）", fill=(0, 0, 0), font=font(22))
    panel(draw, (95, 95, 1140, 660),
          [("THD", xs, ys, (200, 40, 40))],
          "输入幅度 / mV", (0.0, 550.0), (0.0, 30.0), xlabel="Vin / mV", ylabel="THD / %")
    for x, y in zip(xs, ys):
        px = 95 + (x - 0) / 550 * (1140 - 95)
        py = 660 - (y - 0) / 30 * (660 - 95)
        draw.ellipse([px - 4, py - 4, px + 4, py + 4], fill=(200, 40, 40))
        draw.text((px + 6, py - 8), "%.2f" % y, fill=(120, 20, 20), font=font(12))
    # bias-shift comparison point
    px = 95 + 200 / 550 * (1140 - 95)
    py = 660 - 24.68 / 30 * (660 - 95)
    draw.ellipse([px - 5, py - 5, px + 5, py + 5], fill=(30, 90, 200))
    draw.text((px + 8, py - 10), "Rw=50k: 24.68%", fill=(30, 90, 200), font=font(13))
    out = OUT / "fig_thd.png"
    img.save(out)
    return out


if __name__ == "__main__":
    print(fig_amplitude())
    print(fig_bias())
    print(fig_thd())
