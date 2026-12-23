#!/usr/bin/env python3
"""Plot superposition-theorem results (Pillow only; no matplotlib dependency)."""

from __future__ import annotations

import json
import os
from pathlib import Path

from PIL import Image, ImageDraw, ImageFont

ROOT = Path(__file__).resolve().parents[1]
RUN = ROOT / "runs" / "exp_superposition"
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


def load_summary():
    items = json.loads((RUN / "summary.json").read_text(encoding="utf-8"))
    return {item["case"]: item for item in items}


def frame(draw, box, y_range, title, ylabel, ticks=5):
    left, top, right, bottom = box
    y0, y1 = y_range
    draw.rectangle(box, outline=(60, 60, 60), width=2)
    for i in range(ticks + 1):
        y = top + (bottom - top) * i / ticks
        draw.line([(left, y), (right, y)], fill=(225, 225, 225), width=1)
        yv = y1 - (y1 - y0) * i / ticks
        draw.text((left - 56, y - 8), "%.2f" % yv, fill=(60, 60, 60), font=font(12))
    draw.text((left, top - 30), title, fill=(0, 0, 0), font=font(17))
    draw.text((left - 56, top - 26), ylabel, fill=(30, 30, 30), font=font(13))
    # zero baseline
    if y0 < 0 < y1:
        yz = bottom - (0 - y0) / (y1 - y0) * (bottom - top)
        draw.line([(left, yz), (right, yz)], fill=(90, 90, 90), width=2)
    return box


def bar(draw, box, y_range, center, value, width, color, label):
    left, top, right, bottom = box
    y0, y1 = y_range
    yz = bottom - (0 - y0) / (y1 - y0) * (bottom - top) if y0 < 0 < y1 else bottom
    yv = bottom - (value - y0) / (y1 - y0) * (bottom - top)
    draw.rectangle([center - width / 2, min(yz, yv), center + width / 2, max(yz, yv)],
                   fill=color, outline=(40, 40, 40))
    ty = min(yz, yv) - 20 if value >= 0 else max(yz, yv) + 4
    tw = draw.textlength(label, font=font(12))
    draw.text((center - tw / 2, ty), label, fill=(20, 20, 20), font=font(12))


def grouped_panel(draw, box, y_range, title, ylabel, groups, colors, legend):
    frame(draw, box, y_range, title, ylabel)
    left, top, right, bottom = box
    n = len(groups)
    span = (right - left) / n
    for gi, (name, values) in enumerate(groups):
        cx = left + span * (gi + 0.5)
        for vi, (v, lab) in enumerate(values):
            off = (vi - (len(values) - 1) / 2) * 62
            bar(draw, box, y_range, cx + off, v, 44, colors[vi], lab)
        tw = draw.textlength(name, font=font(14))
        draw.text((cx - tw / 2, bottom + 8), name, fill=(20, 20, 20), font=font(14))
    # legend
    lx = left + 10
    for i, text in enumerate(legend):
        draw.rectangle([lx, top + 8, lx + 16, top + 24], fill=colors[i], outline=(40, 40, 40))
        draw.text((lx + 24, top + 8), text, fill=(20, 20, 20), font=font(13))
        lx += 24 + draw.textlength(text, font=font(13)) + 28


def fig_vi(s):
    both, v1, v2 = s["both"], s["v1_only"], s["v2_only"]
    img = Image.new("RGB", (1200, 800), "white")
    draw = ImageDraw.Draw(img)
    draw.text((40, 14), "叠加定理验证：电压与电流均可叠加", fill=(0, 0, 0), font=font(22))
    colors = [(200, 60, 50), (60, 120, 200)]
    legend = ["双源共同作用（实测）", "两单源响应之和"]

    va_groups = [("V_A / V",
                  [(both["Va"], "%.3f" % both["Va"]),
                   (v1["Va"] + v2["Va"], "%.3f" % (v1["Va"] + v2["Va"]))])]
    grouped_panel(draw, (110, 110, 1140, 330), (0.0, 10.0),
                  "节点电压（V）", "V / V", va_groups, colors, legend)

    cur_groups = [
        ("I_R1 / mA", [(both["IR1_mA"], "%.3f" % both["IR1_mA"]),
                       (v1["IR1_mA"] + v2["IR1_mA"], "%.3f" % (v1["IR1_mA"] + v2["IR1_mA"]))]),
        ("I_R2 / mA", [(both["IR2_mA"], "%.3f" % both["IR2_mA"]),
                       (v1["IR2_mA"] + v2["IR2_mA"], "%.3f" % (v1["IR2_mA"] + v2["IR2_mA"]))]),
        ("I_R3 / mA", [(both["IR3_mA"], "%.3f" % both["IR3_mA"]),
                       (v1["IR3_mA"] + v2["IR3_mA"], "%.3f" % (v1["IR3_mA"] + v2["IR3_mA"]))]),
    ]
    grouped_panel(draw, (110, 480, 1140, 720), (-4.0, 6.0),
                  "支路电流（mA，参考方向见报告第 4 节）", "I / mA",
                  cur_groups, colors, legend)
    out = OUT / "fig_superposition_vi.png"
    img.save(out)
    return out


def fig_power(s):
    both, v1, v2 = s["both"], s["v1_only"], s["v2_only"]
    img = Image.new("RGB", (1200, 720), "white")
    draw = ImageDraw.Draw(img)
    draw.text((40, 14), "功率不满足叠加：P_R3(双源) ≠ P_R3(V1) + P_R3(V2)", fill=(0, 0, 0), font=font(20))
    colors = [(200, 60, 50), (60, 120, 200)]
    groups = [("P_R3 / mW",
               [(both["PR3_mW"], "%.3f" % both["PR3_mW"]),
                (v1["PR3_mW"] + v2["PR3_mW"], "%.3f" % (v1["PR3_mW"] + v2["PR3_mW"]))])]
    grouped_panel(draw, (150, 130, 1100, 600), (0.0, 25.0),
                  "R3 消耗功率（mW）", "P / mW", groups, colors,
                  ["双源共同作用", "两单源功率之和"])
    draw.text((150, 630), "P = U²/R 是二次关系：U 可叠加，P 不可叠加。",
              fill=(90, 20, 20), font=font(15))
    out = OUT / "fig_power.png"
    img.save(out)
    return out


if __name__ == "__main__":
    summary = load_summary()
    print(fig_vi(summary))
    print(fig_power(summary))
