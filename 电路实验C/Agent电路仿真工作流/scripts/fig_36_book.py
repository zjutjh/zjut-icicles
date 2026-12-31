#!/usr/bin/env python3
"""按教材 3.6 的仿真数据绘制报告插图。

输入  runs/exp_36_book/summary.json
      runs/exp_36_book/schematics/circuit_361lamp.png（图 3-6-1，白炽灯）
      runs/exp_36_book/schematics/circuit_362.png     （图 3-6-2）
输出  runs/exp_36_book/figures/
    fig_3_6_1.png  图 3-6-1 RC 串联仿真电路（白炽灯）
    fig_3_6_2.png  电压三角形相量图（一只灯 / 两只灯并联）
    fig_3_6_3.png  图 3-6-2 感性负载功率因数提高仿真电路
    fig_3_6_4.png  各支路电流、有功功率、功率因数随 C 的变化
    fig_3_6_5.png  C = 1 μF 时的电流相量图（KCL）
"""

from __future__ import annotations

import cmath
import json
import math
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.lines import Line2D
from matplotlib.patches import Arc
from PIL import Image

ROOT = Path(__file__).resolve().parents[1]
RUN = ROOT / "runs" / "exp_36_book"
SCH = RUN / "schematics"
OUT = RUN / "figures"
OUT.mkdir(parents=True, exist_ok=True)

S = json.loads((RUN / "summary.json").read_text(encoding="utf-8"))

plt.rcParams["font.sans-serif"] = ["Microsoft YaHei", "SimHei"]
plt.rcParams["axes.unicode_minus"] = False
plt.rcParams["font.size"] = 8

RED = "#c62828"
BLUE = "#1a5fb4"
GREEN = "#1b7f3b"
PURPLE = "#8e44ad"
GRAY = "#666666"


def crop_schematic(src: Path, dst: Path) -> None:
    """裁掉 Multisim 图纸空白边缘与网格点，保留电路本体。"""
    image = Image.open(src).convert("RGB")
    arr = np.asarray(image).astype(np.int16)
    from scipy import ndimage
    r, g, b = arr[:, :, 0], arr[:, :, 1], arr[:, :, 2]
    h, w = arr.shape[:2]
    spread = np.max(arr, axis=2) - np.min(arr, axis=2)
    gray = (spread <= 14) & (r >= 90) & (r <= 245)
    arr[gray] = 255
    # 以彩色元件/走线定位电路本体（忽略零星彩色噪点），四周留白容纳数值文字
    colored = (spread > 60)
    labels, count = ndimage.label(colored, structure=np.ones((3, 3)))
    sizes = np.bincount(labels.ravel())
    colored = np.isin(labels, [i for i in range(1, count + 1) if sizes[i] >= 40])
    ys, xs = np.where(colored)
    margin = 48
    crop = (max(0, xs.min() - margin), max(0, ys.min() - margin),
            min(w, xs.max() + margin), min(h, ys.max() + margin))
    image = Image.fromarray(arr.astype("uint8")).crop(crop)
    image.save(dst)
    print("cropped", dst.name, image.size)


def arrow(ax, x, y, color, label, lw=2.2, text_xy=None, ha="left", va="center",
          start=(0, 0)):
    ax.annotate(
        "", xy=(x, y), xytext=start,
        arrowprops=dict(arrowstyle="-|>", color=color, lw=lw,
                        shrinkA=0, shrinkB=0),
    )
    if label:
        tx, ty = text_xy if text_xy is not None else (x / 2, y / 2)
        ax.text(tx, ty, label, color=color, fontsize=11, ha=ha, va=va,
                fontweight="bold",
                bbox=dict(facecolor="white", edgecolor="none", pad=0.8))


def style_axis(ax, xlim, ylim, title):
    ax.set_xlim(*xlim)
    ax.set_ylim(*ylim)
    ax.set_aspect("equal", adjustable="box")
    ax.axhline(0, color="#999999", lw=0.8)
    ax.axvline(0, color="#999999", lw=0.8)
    ax.grid(True, color="#dddddd", lw=0.6)
    ax.set_title(title, fontsize=11, fontweight="bold", pad=8)
    ax.tick_params(labelsize=8)


def voltage_triangles() -> None:
    cases = S["series"]["cases"]
    fig, axes = plt.subplots(1, 2, figsize=(7.2, 3.0))
    for ax, case in zip(axes, cases):
        ur, uc, us = case["UR_V"], case["UC_V"], case["US_V"]
        arrow(ax, ur, 0, RED, "")
        ax.annotate("", xy=(ur, -uc), xytext=(ur, 0),
                    arrowprops=dict(arrowstyle="-|>", color=BLUE, lw=2.2,
                                    shrinkA=0, shrinkB=0))
        arrow(ax, ur, -uc, GREEN, "")
        ax.plot([ur - 8, ur - 8, ur], [0, -8, -8], color=GRAY, lw=0.8)
        r = 0.40 * ur
        theta = math.radians(-case["phi_deg"])
        ax.add_patch(Arc((0, 0), 2 * r, 2 * r,
                         theta1=math.degrees(theta), theta2=0,
                         color=PURPLE, lw=1.4))
        ax.text(r * 0.95 * math.cos(theta / 2),
                r * 0.55 * math.sin(theta / 2),
                f"φ={case['phi_deg']:.2f}°", color=PURPLE, fontsize=9,
                fontweight="bold",
                bbox=dict(facecolor="white", edgecolor="none", pad=0.6))
        handles = [
            Line2D([0], [0], color=RED, lw=2.2, label=f"$U_R$={ur:.2f} V"),
            Line2D([0], [0], color=BLUE, lw=2.2, label=f"$U_C$={uc:.2f} V"),
            Line2D([0], [0], color=GREEN, lw=2.6, label=f"$U_S$={us:.2f} V"),
        ]
        ax.legend(handles=handles, loc="lower right", fontsize=8,
                  framealpha=0.95)
        style_axis(ax, (-20, 240), (-150, 22), case["label"])
    fig.tight_layout()
    fig.savefig(OUT / "fig_3_6_2.png", dpi=220)
    plt.close(fig)


def sweep_curves() -> None:
    sweep = S["power_factor"]["sweep"]
    c = np.array([e["C_uF"] for e in sweep])
    current = np.array([e["I_A"] * 1e3 for e in sweep])
    il = np.array([e["IL_A"] * 1e3 for e in sweep])
    ic = np.array([e["IC_A"] * 1e3 for e in sweep])
    power = np.array([e["P_W"] for e in sweep])
    cosphi = np.array([e["cosphi"] for e in sweep])

    fig, axes = plt.subplots(1, 3, figsize=(6.8, 3.0))

    ax = axes[0]
    ax.plot(c, current, "o-", color=RED, lw=2, ms=4, label="总电流 $I$")
    ax.plot(c, il, "s--", color=BLUE, lw=1.6, ms=3.5, label="负载电流 $I_L$")
    ax.plot(c, ic, "^-.", color=GREEN, lw=1.6, ms=3.5, label="电容电流 $I_C$")
    ax.set_xlabel("并联电容 C / μF")
    ax.set_ylabel("电流 / mA")
    ax.set_xlim(-0.3, 10.3)
    ax.set_ylim(0, 730)
    ax.set_xticks(range(11))
    ax.grid(True, color="#dddddd")
    ax.legend(fontsize=7, loc="upper left", framealpha=0.95)
    ax.set_title("(a) 各支路电流", fontsize=9, fontweight="bold")
    ax.annotate("最小值 ≈139 mA\n(C≈4 μF)", xy=(4, 139), xytext=(5.2, 62),
                fontsize=7, color=RED,
                arrowprops=dict(arrowstyle="->", color=RED, lw=0.9))

    ax = axes[1]
    ax.plot(c, power, "o-", color=PURPLE, lw=2, ms=4)
    ax.axhline(power.mean(), ls=":", color=GRAY, lw=1)
    ax.set_xlabel("并联电容 C / μF")
    ax.set_ylabel("有功功率 P / W")
    ax.set_xlim(-0.3, 10.3)
    ax.set_ylim(0, 40)
    ax.set_xticks(range(11))
    ax.grid(True, color="#dddddd")
    ax.set_title("(b) 电路端口有功功率", fontsize=9, fontweight="bold")
    ax.text(0.35, power.mean() + 1.2, f"P ≈ {power.mean():.2f} W（保持不变）",
            fontsize=7, color=PURPLE)

    ax = axes[2]
    ax.plot(c, cosphi, "o-", color="#e07b00", lw=2, ms=4)
    ax.axhline(1.0, ls=":", color=GRAY, lw=1)
    ax.set_xlabel("并联电容 C / μF")
    ax.set_ylabel("功率因数 cosφ")
    ax.set_xlim(-0.3, 10.3)
    ax.set_ylim(0, 1.12)
    ax.set_xticks(range(11))
    ax.grid(True, color="#dddddd")
    ax.set_title("(c) 功率因数", fontsize=9, fontweight="bold")
    peak = int(np.argmax(cosphi))
    ax.annotate(f"cosφ≈{cosphi[peak]:.3f}\nC={c[peak]:.0f} μF",
                xy=(c[peak] - 0.15, cosphi[peak] - 0.02), xytext=(0.25, 0.86),
                fontsize=7, color="#a35a00",
                arrowprops=dict(arrowstyle="->", color="#a35a00", lw=0.9))

    fig.tight_layout()
    fig.savefig(OUT / "fig_3_6_4.png", dpi=220)
    plt.close(fig)


def current_phasor() -> None:
    e = next(x for x in S["power_factor"]["sweep"] if x["C_uF"] == 1)
    il = complex(*e["phasor"]["IL"]) * 1e3
    ic = complex(*e["phasor"]["IC"]) * 1e3
    it = il + ic
    fig, ax = plt.subplots(figsize=(5.4, 4.8))
    arrow(ax, il.real, il.imag, BLUE, "", lw=2.4)
    ax.annotate("", xy=(il.real + ic.real, il.imag + ic.imag),
                xytext=(il.real, il.imag),
                arrowprops=dict(arrowstyle="-|>", color=GREEN, lw=2.4,
                                shrinkA=0, shrinkB=0))
    arrow(ax, it.real, it.imag, RED, "", lw=2.8)
    ax.plot([0, ic.real], [0, ic.imag], color=GREEN, lw=0.9, ls=(0, (4, 3)))
    ax.plot([ic.real, it.real], [ic.imag, it.imag], color=BLUE, lw=0.9,
            ls=(0, (4, 3)))
    ax.annotate("", xy=(205, 0), xytext=(0, 0),
                arrowprops=dict(arrowstyle="-|>", color=GRAY, lw=1.0,
                                linestyle="--", shrinkA=0, shrinkB=0))
    ax.text(120, 6, "$U$ 参考方向", color=GRAY, fontsize=9, ha="center",
            va="bottom")
    ax.text(58, -28, f"φ={e['phi_deg']:.2f}°", color=PURPLE,
            fontsize=10, fontweight="bold")
    ax.text(il.real / 2 - 6, il.imag / 2 + 4, "$I_L$", color=BLUE,
            fontsize=11, fontweight="bold", ha="right", va="bottom")
    ax.text(il.real + 5, il.imag + ic.imag / 2, "$I_C$", color=GREEN,
            fontsize=11, fontweight="bold", ha="left", va="center")
    ax.text(it.real / 2 - 14, it.imag / 2 + 2, "$I$", color=RED,
            fontsize=12, fontweight="bold", ha="right", va="bottom")
    ax.text(
        2, -356,
        f"$I_L$={abs(il):.1f} mA（滞后 U "
        f"{abs(math.degrees(cmath.phase(il))):.2f}°）\n"
        f"$I_C$={abs(ic):.1f} mA（超前 U 90°）\n"
        f"$I$={abs(it):.1f} mA（滞后 U {abs(e['phi_deg']):.2f}°）",
        color=GRAY, fontsize=7.5, ha="left", va="bottom", linespacing=1.4,
    )
    style_axis(ax, (-25, 235), (-372, 105),
               "C = 1 μF 时的电流相量图（KCL：$\\vec{I}=\\vec{I}_L+\\vec{I}_C$）")
    ax.set_xlabel("与电压同相分量 / mA")
    ax.set_ylabel("正交分量 / mA")
    fig.tight_layout()
    fig.savefig(OUT / "fig_3_6_5.png", dpi=220)
    plt.close(fig)


def main() -> int:
    crop_schematic(SCH / "circuit_361lamp.png", OUT / "fig_3_6_1.png")
    crop_schematic(SCH / "circuit_362.png", OUT / "fig_3_6_3.png")
    voltage_triangles()
    sweep_curves()
    current_phasor()
    print("figures written to", OUT)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
