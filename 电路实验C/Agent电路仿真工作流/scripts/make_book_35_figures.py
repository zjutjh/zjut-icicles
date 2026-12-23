#!/usr/bin/env python3
"""Render the 3.5 report figures.

  fig_3_5_1.png  图 3-5-1 一阶 RC 充放电仿真电路
  fig_3_5_2.png  图 3-5-2 输入方波与电容电压响应的示波器显示
  fig_3_5_3.png  图 3-5-3 不同电容值时的电容电压响应曲线
  fig_3_5_4.png  图 3-5-4 RC 电阻电压仿真电路
  fig_3_5_5.png  图 3-5-5 电阻电压响应的示波器显示
  fig_3_5_6.png  图 3-5-6 不同电阻时的电阻电压响应曲线

Run with a 64-bit Python that has Pillow:
    python scripts/make_book_35_figures.py
"""

from __future__ import annotations

import json
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw, ImageFont

ROOT = Path(__file__).resolve().parents[1]
RUN = ROOT / "runs" / "exp_dynamic"
SCH = RUN / "schematics"
OUT = RUN / "figures"
OUT.mkdir(parents=True, exist_ok=True)

FONT_PATH = "C:/Windows/Fonts/msyh.ttc"
BOLD_PATH = "C:/Windows/Fonts/msyhbd.ttc"

SUMMARY = json.loads((RUN / "summary.json").read_text(encoding="utf-8"))


def font(size: int, bold: bool = False):
    path = BOLD_PATH if bold and Path(BOLD_PATH).exists() else FONT_PATH
    try:
        return ImageFont.truetype(path, size)
    except Exception:
        return ImageFont.load_default()


# --------------------------------------------------------------- cropping ---
def _shift(mask, dy: int, dx: int):
    out = np.zeros_like(mask)
    h, w = mask.shape
    out[max(0, dy):h + min(0, dy), max(0, dx):w + min(0, dx)] = \
        mask[max(0, -dy):h + min(0, -dy), max(0, -dx):w + min(0, -dx)]
    return out


def crop_schematic(src: Path, dst: Path, pad: int = 30, pad_top: int = 38) -> None:
    """Trim the sheet frame, the dot grid and stray junction dots.

    Only connected ink blobs of at least 60 pixels are kept, so the single-pixel
    background grid and the odd stray dot are ignored.
    """
    from collections import deque

    im = Image.open(src).convert("RGB")
    w, h = im.size
    a = np.asarray(im).astype(int)
    r, g, b = a[:, :, 0], a[:, :, 1], a[:, :, 2]
    ink = (((r < 120) & (g < 120) & (b < 120))
           | ((r > 130) & (g < 90) & (b < 90))
           | ((b > 130) & (r < 110) & (g < 110)))
    inset = 60
    ink[:inset, :] = ink[h - inset:, :] = False
    ink[:, :inset] = ink[:, w - inset:] = False

    seen = np.zeros((h, w), dtype=bool)
    ys, xs = np.where(ink)
    minx, miny, maxx, maxy = w, h, 0, 0
    for sy, sx in zip(ys, xs):
        if seen[sy, sx]:
            continue
        q = deque([(sy, sx)])
        seen[sy, sx] = True
        comp = []
        while q:
            cy, cx = q.popleft()
            comp.append((cy, cx))
            for ny in (cy - 1, cy, cy + 1):
                for nx in (cx - 1, cx, cx + 1):
                    if 0 <= ny < h and 0 <= nx < w and ink[ny, nx] and not seen[ny, nx]:
                        seen[ny, nx] = True
                        q.append((ny, nx))
        if len(comp) < 60:
            continue
        cys = [p[0] for p in comp]
        cxs = [p[1] for p in comp]
        minx, maxx = min(minx, min(cxs)), max(maxx, max(cxs))
        miny, maxy = min(miny, min(cys)), max(maxy, max(cys))

    if maxx <= minx:
        box = (0, 0, w, h)
    else:
        box = (max(0, minx - pad), max(0, miny - pad_top),
               min(w, maxx + pad), min(h, maxy + pad))
    out = im.crop(box)

    # 去掉 Multisim 的浅灰点阵背景：孤立的灰点变白，示波器面板等成片灰色保留
    b = np.asarray(out).astype(int)
    rr, gg, bb = b[:, :, 0], b[:, :, 1], b[:, :, 2]
    gray = (abs(rr - gg) < 14) & (abs(gg - bb) < 14) & (rr > 160) & (rr < 235)
    dark = (rr < 100) & (gg < 100) & (bb < 100)
    mark = (gray | dark).astype(int)
    nb = sum(_shift(mark, dy, dx) for dy in (-1, 0, 1) for dx in (-1, 0, 1)
             if (dy, dx) != (0, 0))
    kill = (gray | dark) & (nb == 0)
    b[kill] = 255
    Image.fromarray(b.astype("uint8")).save(dst)
    print("cropped", dst.name, tuple(int(v) for v in box), "grid dots cleared:", int(kill.sum()))


# ------------------------------------------------------------------ grapher --
BG = (255, 255, 255)
FRAME = (70, 70, 70)
GRID = (214, 214, 214)
CURVES = [(198, 34, 34), (26, 92, 190), (20, 140, 70), (140, 60, 170)]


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
            x_range, y_range, series, x_ticks=10, y_ticks=8,
            size=(1000, 620), crosshair=None) -> None:
    img = Image.new("RGB", size, BG)
    d = ImageDraw.Draw(img)
    left, top, right, bottom = 108, 76, size[0] - 44, size[1] - 80
    d.text((left, 12), title_cn, fill=(0, 0, 0), font=font(23, True))
    d.text((left, 44), title_en, fill=(30, 30, 30), font=font(17))

    x0, x1 = x_range
    y0, y1 = y_range
    xstep = (x1 - x0) / x_ticks
    for i in range(x_ticks + 1):
        x = left + (right - left) * i / x_ticks
        d.line([(x, top), (x, bottom)], fill=GRID)
        val = x0 + xstep * i
        txt = f"{val:.0f}" if abs(xstep - round(xstep)) < 1e-9 else f"{val:.1f}"
        tw = d.textlength(txt, font=font(14))
        d.text((x - tw / 2, bottom + 8), txt, fill=(40, 40, 40), font=font(14))
    ystep = (y1 - y0) / y_ticks
    for i in range(y_ticks + 1):
        y = top + (bottom - top) * i / y_ticks
        d.line([(left, y), (right, y)], fill=GRID)
        val = y1 - ystep * i
        txt = f"{val:.0f}" if abs(ystep - round(ystep)) < 1e-9 else f"{val:.1f}"
        tw = d.textlength(txt, font=font(14))
        d.text((left - 12 - tw, y - 9), txt, fill=(40, 40, 40), font=font(14))

    d.rectangle([left, top, right, bottom], outline=FRAME, width=2)

    def to_px(xv, yv):
        return (left + (xv - x0) / (x1 - x0) * (right - left),
                bottom - (yv - y0) / (y1 - y0) * (bottom - top))

    if y0 <= 0 <= y1:
        _, yz = to_px(x0, 0)
        d.line([(left, yz), (right, yz)], fill=(130, 130, 130), width=1)

    for pts, color, label in series:
        coords = [to_px(xv, yv) for xv, yv in pts]
        if len(coords) > 1:
            d.line(coords, fill=color, width=2)

    d.text(((left + right) / 2 - d.textlength(xlabel, font=font(17)) / 2,
            bottom + 40), xlabel, fill=(0, 0, 0), font=font(17))

    lab = Image.new("RGBA", (240, 34), (0, 0, 0, 0))
    ImageDraw.Draw(lab).text((0, 0), ylabel, fill=(0, 0, 0), font=font(17))
    lab = lab.rotate(90, expand=True)
    img.paste(lab, (left - 76, int((top + bottom) / 2 - lab.size[1] / 2)), lab)

    lx, ly = right - 250, top + 14
    box_h = 26 * len(series) + 10
    d.rectangle([lx - 10, ly - 8, right - 8, ly + box_h], fill=(255, 255, 248),
                outline=(160, 160, 160))
    for pts, color, label in series:
        d.line([(lx, ly + 8), (lx + 30, ly + 8)], fill=color, width=3)
        d.text((lx + 38, ly - 3), label, fill=(20, 20, 20), font=font(14))
        ly += 26

    if crosshair:
        cx, cy, note = crosshair
        px_, py_ = to_px(cx, cy)
        d.line([(px_, top), (px_, bottom)], fill=(150, 150, 150), width=1)
        d.line([(left, py_), (right, py_)], fill=(150, 150, 150), width=1)
        d.ellipse([px_ - 5, py_ - 5, px_ + 5, py_ + 5], outline=(180, 30, 30), width=2)
        bx, by = left + 20, top + 16
        d.rectangle([bx, by, bx + 250, by + 20 * len(note) + 10],
                    fill=(255, 255, 235), outline=(150, 150, 150))
        for i, line in enumerate(note):
            d.text((bx + 10, by + 5 + i * 20), line, fill=(20, 20, 20), font=font(14))

    img.save(path)
    print("wrote", path.name)


# -------------------------------------------------------------------- scope --
CH_A = (0, 90, 200)
CH_B = (198, 34, 34)


def scope_panel(path: Path, title: str, t_us, ch_a, ch_b, t_max: float,
                y_range, ch_labels, cursors, timebase: str,
                a_scale: str, b_scale: str, size=(980, 660)) -> None:
    """Multisim-style oscilloscope display: cursor table, plot, scale bar."""
    W, H = size
    img = Image.new("RGB", size, (240, 240, 240))
    d = ImageDraw.Draw(img)

    # window frame + title bar
    d.rectangle([0, 0, W - 1, H - 1], outline=(120, 120, 120), width=2)
    d.rectangle([1, 1, W - 2, 26], fill=(222, 226, 232), outline=(120, 120, 120))
    d.text((10, 5), title, fill=(25, 25, 25), font=font(15, True))
    d.line([(W - 24, 7), (W - 12, 19)], fill=(90, 90, 90), width=2)
    d.line([(W - 12, 7), (W - 24, 19)], fill=(90, 90, 90), width=2)

    # cursor table: header row + Time / Channel_A / Channel_B
    tx, ty = 12, 34
    col_w = [116, 156, 156, 156]
    row_h = 18
    n_rows = 4
    d.rectangle([tx, ty, tx + sum(col_w), ty + row_h * n_rows],
                fill=(250, 250, 250), outline=(150, 150, 150))
    for r in range(1, n_rows):
        d.line([(tx, ty + r * row_h), (tx + sum(col_w), ty + r * row_h)],
               fill=(150, 150, 150))
    cx = tx
    for i in range(4):
        d.line([(cx, ty), (cx, ty + row_h * n_rows)], fill=(150, 150, 150))
        cx += col_w[i]
    d.line([(cx, ty), (cx, ty + row_h * n_rows)], fill=(150, 150, 150))
    for j, name in enumerate(["", "T1", "T2", "T2-T1"]):
        d.text((tx + sum(col_w[:j]) + 8, ty + 2), name, fill=(40, 40, 40),
               font=font(12, True))

    def cell(i, j, text, color=(30, 30, 30)):
        x = tx + sum(col_w[:j]) + 8
        y = ty + (i + 1) * row_h + 1
        d.text((x, y), text, fill=color, font=font(12))

    for i, name in enumerate(["Time", "Channel_A", "Channel_B"]):
        cell(i, 0, name)
        cell(i, 1, cursors["t1"][i], CH_A if i else (30, 30, 30))
        cell(i, 2, cursors["t2"][i], CH_B if i else (30, 30, 30))
        cell(i, 3, cursors["dt"][i])

    # plot area
    left, top, right, bottom = 70, 120, W - 40, H - 132
    d.rectangle([left, top, right, bottom], fill=(255, 255, 255), outline=(90, 90, 90), width=2)
    xdiv, ydiv = 10, 8
    for i in range(1, xdiv):
        x = left + (right - left) * i / xdiv
        d.line([(x, top), (x, bottom)], fill=(215, 215, 215))
    for i in range(1, ydiv):
        y = top + (bottom - top) * i / ydiv
        d.line([(left, y), (right, y)], fill=(215, 215, 215))
        d.line([(left, top), (right, top)], fill=(215, 215, 215))

    y0, y1 = y_range

    def to_px(xv, yv):
        return (left + (xv / t_max) * (right - left),
                bottom - (yv - y0) / (y1 - y0) * (bottom - top))

    if y0 <= 0 <= y1:
        _, yz = to_px(0, 0)
        d.line([(left, yz), (right, yz)], fill=(160, 160, 160), width=1)

    for xs, ys, color in ((t_us, ch_a, CH_A), (t_us, ch_b, CH_B)):
        pts = [to_px(x, y) for x, y in zip(xs, ys)]
        step = max(1, len(pts) // 2600)
        d.line(pts[::step], fill=color, width=2)

    # channel legend inside plot (top right)
    d.text((right - 210, top + 8), ch_labels[0], fill=CH_A, font=font(12, True))
    d.text((right - 210, top + 26), ch_labels[1], fill=CH_B, font=font(12, True))

    # cursor lines
    t1, t2 = cursors["t1_us"], cursors["t2_us"]
    for tv, color in ((t1, CH_A), (t2, CH_B)):
        x = left + (tv / t_max) * (right - left)
        d.line([(x, top), (x, bottom)], fill=color, width=1)
        d.text((x - 12, top - 14), f"T{1 if tv == t1 else 2}", fill=color, font=font(11, True))

    d.text((right - 62, bottom + 6), "Time (s)", fill=(40, 40, 40), font=font(12))

    # bottom scale bar
    by = H - 108
    d.rectangle([10, by, W - 12, H - 12], fill=(238, 238, 238), outline=(150, 150, 150))
    d.text((20, by + 4), "Timebase", fill=(30, 30, 30), font=font(13, True))
    d.text((20, by + 26), "Scale:  " + timebase, fill=(30, 30, 30), font=font(12))
    d.text((20, by + 48), "X pos.(Div):  0", fill=(30, 30, 30), font=font(12))
    d.text((300, by + 4), "Channel A", fill=(30, 30, 30), font=font(13, True))
    d.text((300, by + 26), "Scale:  " + a_scale, fill=CH_A, font=font(12))
    d.text((300, by + 48), "Y pos.(Div):  0", fill=(30, 30, 30), font=font(12))
    d.text((520, by + 4), "Channel B", fill=(30, 30, 30), font=font(13, True))
    d.text((520, by + 26), "Scale:  " + b_scale, fill=CH_B, font=font(12))
    d.text((520, by + 48), "Y pos.(Div):  0", fill=(30, 30, 30), font=font(12))
    d.text((740, by + 4), "Trigger", fill=(30, 30, 30), font=font(13, True))
    d.text((740, by + 26), "Edge:  A  B  Ext", fill=(30, 30, 30), font=font(12))
    d.text((740, by + 48), "Level:  0 V", fill=(30, 30, 30), font=font(12))

    img.save(path)
    print("wrote", path.name)


def main() -> int:
    # ---------------------------------------------------------- 电路图 ---------
    crop_schematic(SCH / "circuit_351.png", OUT / "fig_3_5_1.png")
    crop_schematic(SCH / "circuit_354.png", OUT / "fig_3_5_4.png")

    # --------------------------------------------------- 图 3-5-2 示波器 ------
    d = SUMMARY["fig_3_5_2"]
    t = [p["t_us"] for p in d]
    vin = [p["vin"] for p in d]
    uc = [p["uc"] for p in d]
    tau = SUMMARY["tau"]
    t1 = tau["t_632_us"]
    t2 = 244.953
    ta = [p for p in d if abs(p["t_us"] - t1) < 0.3][0]
    tb = [p for p in d if abs(p["t_us"] - t2) < 0.3][0]
    scope_panel(
        OUT / "fig_3_5_2.png", "Oscilloscope-XSC1", t, vin, uc, t_max=1000.0,
        y_range=(-1.0, 6.0), ch_labels=("A  输入方波", "B  电容电压 uC"),
        cursors={
            "t1": (f"{t1:.3f} us", f"{ta['vin']:.3f} V", f"{ta['uc']:.3f} V"),
            "t2": (f"{t2:.3f} us", f"{tb['vin']:.3f} V", f"{tb['uc']:.3f} V"),
            "dt": (f"{t2 - t1:.3f} us", "0.000 V", "0.000 V"),
            "t1_us": t1, "t2_us": t2,
        },
        timebase="100 us/Div", a_scale="2 V/Div", b_scale="2 V/Div")

    # ----------------------------------------- 图 3-5-3 不同 C 的 uC 曲线 -----
    series = []
    for i, e in enumerate(SUMMARY["fig_3_5_3"]):
        pts = [(p["t_us"], p["uc"]) for p in e["points"]]
        series.append((pts, CURVES[i], f"V(2)  C={e['C_nF']:.0f}nF"))
    grapher(OUT / "fig_3_5_3.png",
            "不同电容值时一阶 RC 电路的电容电压响应",
            "Device Parameter Sweep",
            "Time (us)", "Voltage (V)", (0, 1000), (-1, 6), series,
            y_ticks=7)

    # --------------------------------------------------- 图 3-5-5 示波器 ------
    d = SUMMARY["fig_3_5_5"]
    t = [p["t_us"] for p in d]
    vin = [p["vin"] for p in d]
    ur = [p["ur"] for p in d]
    t1 = 18.939
    t2 = 125.000
    ta = [p for p in d if abs(p["t_us"] - t1) < 0.3][0]
    tb = [p for p in d if abs(p["t_us"] - t2) < 0.3][0]
    scope_panel(
        OUT / "fig_3_5_5.png", "Oscilloscope-XSC1", t, vin, ur, t_max=1000.0,
        y_range=(-6.0, 6.0), ch_labels=("A  输入方波", "B  电阻电压 uR"),
        cursors={
            "t1": (f"{t1:.3f} us", f"{ta['vin']:.3f} V", f"{ta['ur']:.3f} V"),
            "t2": (f"{t2:.3f} us", f"{tb['vin']:.3f} V", f"{tb['ur']:.3f} V"),
            "dt": (f"{t2 - t1:.3f} us", "0.000 V", "0.000 V"),
            "t1_us": t1, "t2_us": t2,
        },
        timebase="100 us/Div", a_scale="2 V/Div", b_scale="2 V/Div")

    # ----------------------------------------- 图 3-5-6 不同 R 的 uR 曲线 -----
    series = []
    for i, e in enumerate(SUMMARY["fig_3_5_6"]):
        pts = [(p["t_us"], p["ur"]) for p in e["points"]]
        series.append((pts, CURVES[i], f"V(2)  R={e['R_k']:.0f}k"))
    grapher(OUT / "fig_3_5_6.png",
            "不同电阻值时一阶 RC 电路的电阻电压响应",
            "Device Parameter Sweep",
            "Time (us)", "Voltage (V)", (0, 1000), (-6, 6), series)

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
