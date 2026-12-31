#!/usr/bin/env python3
"""Run the textbook 3.7 (resonant circuits) experiments on Multisim 14.

  图 3-7-4  RLC 串联谐振：XFG1 - C(0.1uF) - L(30mH) - R(200Ω)，XBP1 测 R 两端
            Bode 扫描 1k~10k，分辨率 1000 点/十倍频 -> f0 / fL / fH
  表 3-7-1  谐振点 f = 2.904 kHz、幅值 1.414 V（有效值 1 V）时测 UR0 / UL0 / UC0
            R = 0.2 kΩ 与 R = 1 kΩ 各测一次
  图 3-7-8  R 参数扫描 AC Analysis（10 Hz ~ 1 MHz）：R = 200Ω / 1kΩ 的 V(3) 幅频、相频
  图 3-7-9  LC 并联谐振：XFG1 - [L(4.7mH)+R0(10Ω)] ∥ C(0.01uF) - R(200Ω)，V(2)
            图 3-7-10 Bode 扫描 1 Hz ~ 1 GHz，分辨率 100 点/十倍频
  图 3-7-11 R = 200Ω / 2kΩ 时 V(2) 的幅频、相频（AC 参数扫描）

Run:
  . .\\scripts\\multisim-env.ps1
  & $env:MULTISIM_MCP_PYTHON scripts\\run_book_37.py
"""

from __future__ import annotations

import cmath
import csv
import json
import math
import os
import shutil
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / "runs" / "exp_resonance"
OUT.mkdir(parents=True, exist_ok=True)

os.environ.setdefault("MULTISIM_MCP_TEMPLATE_DIR", str(ROOT / ".runtime" / "component-pack-14.0"))
os.environ.setdefault("MULTISIM_MCP_EWD", str(ROOT / ".runtime" / "node" / "node_modules" / "electronics-workbench-decoder" / "dist" / "ewd.js"))
os.environ.setdefault("MULTISIM_MCP_EWE", str(ROOT / ".runtime" / "node" / "node_modules" / "electronics-workbench-decoder" / "dist" / "ewe.js"))
os.environ.setdefault("MULTISIM_MCP_WORKDIR", str(ROOT / ".runtime" / "work"))
sys.path.insert(0, str(ROOT / ".runtime" / "python32" / "Lib" / "site-packages"))

from multisim_mcp import server  # noqa: E402
from multisim_mcp.spice_raw import parse_raw  # noqa: E402


# --------------------------------------------------------------------------- #
#  Netlists (textbook 图 3-7-4 / 图 3-7-9)
# --------------------------------------------------------------------------- #
def net_series(r_value: float | str, ac: float = 1.0, r_name: str = "R1") -> str:
    return f"""* 3.7 RLC series resonance - fig 3-7-4
V1 1 0 AC {ac:g}
C1 1 2 0.1u
L1 2 3 30m
{r_name} 3 0 {r_value}
.end
"""


def net_parallel(r_value: float | str, ac: float = 1.0) -> str:
    return f"""* 3.7 LC parallel resonance - fig 3-7-9
V1 1 0 AC {ac:g}
L1 1 3 4.7m
R0 3 2 10
C1 1 2 0.01u
R1 2 0 {r_value}
.end
"""


def run_ac(netlist: str, commands: str, max_points: int = 5000):
    """Run one Multisim AC analysis, return (columns, complex rows, raw result)."""
    res = server._run_spice_netlist_impl(netlist, commands, max_points=max_points)
    if not res.get("success") or not res.get("raw"):
        raise RuntimeError(f"AC analysis failed: {res.get('log_tail', '')[-800:]}")
    parsed = parse_raw(res["raw"])
    cols = [c.lower() for c in parsed["columns"]]
    rows = [
        [complex(r, m) for r, m in zip(re_row, im_row)]
        for re_row, im_row in zip(parsed["real_rows"], parsed["imaginary_rows"])
    ]
    return cols, rows, res


def write_csv(name: str, header: list[str], rows: list[list[float]]) -> None:
    with open(OUT / name, "w", newline="", encoding="utf-8") as fh:
        writer = csv.writer(fh)
        writer.writerow(header)
        for row in rows:
            writer.writerow([f"{v:.10g}" for v in row])


def solve_crossing(freqs: list[float], mags: list[float], target: float,
                   rising: bool | None = None) -> float | None:
    """Interpolate the frequency where |H| crosses target (linear in log f)."""
    for i in range(len(freqs) - 1):
        h0, h1 = mags[i], mags[i + 1]
        if rising is True and not (h0 <= target <= h1):
            continue
        if rising is False and not (h0 >= target >= h1):
            continue
        if h0 == h1:
            continue
        frac = (target - h0) / (h1 - h0)
        if not 0.0 <= frac <= 1.0:
            continue
        return 10 ** (math.log10(freqs[i]) + frac * (math.log10(freqs[i + 1]) - math.log10(freqs[i])))
    return None


def interp_mag(freqs: list[float], mags: list[float], f: float) -> float | None:
    if f < freqs[0] or f > freqs[-1]:
        return None
    lf = math.log10(f)
    for i in range(len(freqs) - 1):
        l0, l1 = math.log10(freqs[i]), math.log10(freqs[i + 1])
        if l0 <= lf <= l1:
            frac = (lf - l0) / (l1 - l0)
            return mags[i] + frac * (mags[i + 1] - mags[i])
    return None


# --------------------------------------------------------------------------- #
#  1. RLC 串联电路：波特图示仪（1k~10k，1000 点/十倍频，R = 200 Ω）
# --------------------------------------------------------------------------- #
def series_bode(resolution: int, r_value: float, tag: str) -> dict:
    cols, rows, res = run_ac(net_series(r_value), f"ac dec {resolution} 1k 10k", max_points=5000)
    i1, i3 = cols.index("v(1)"), cols.index("v(3)")
    freqs = [row[0].real for row in rows]
    h = [row[i3] / row[i1] for row in rows]
    mags = [abs(x) for x in h]
    k = max(range(len(mags)), key=lambda i: mags[i])
    write_csv(
        f"series_bode_{tag}.csv",
        ["freq_Hz", "H_re", "H_im", "H_mag", "H_phase_deg"],
        [[f, x.real, x.imag, abs(x), math.degrees(cmath.phase(x))] for f, x in zip(freqs, h)],
    )
    half = 1.0 / math.sqrt(2.0)
    fl = solve_crossing(freqs, mags, half, rising=True)
    fh = solve_crossing(freqs, mags, half, rising=False)
    # Also locate the crossing at the exact cursor values printed in the book
    # (999.994643m / 707.001228m / 706.999371m are read from the same curve).
    fl_cursor = solve_crossing(freqs, mags, 0.707001228, rising=True)
    fh_cursor = solve_crossing(freqs, mags, 0.706999371, rising=False)
    return {
        "R_ohm": r_value,
        "resolution_pts_per_dec": resolution,
        "f_start_Hz": freqs[0],
        "f_stop_Hz": freqs[-1],
        "n_points": len(freqs),
        "f0_grid_index": k,
        "f0_Hz": freqs[k],
        "f0_kHz": freqs[k] / 1000.0,
        "H_max": mags[k],
        "H_max_milli": mags[k] * 1000.0,
        "fL_exact_Hz": fl,
        "fH_exact_Hz": fh,
        "bandwidth_exact_kHz": (fh - fl) / 1000.0,
        "Q_from_bandwidth_exact": freqs[k] / (fh - fl),
        "fL_cursor_Hz": fl_cursor,
        "fH_cursor_Hz": fh_cursor,
        "H_at_2p904k": interp_mag(freqs, mags, 2904.0),
        "H_at_2p423k": interp_mag(freqs, mags, 2423.0),
        "H_at_3p485k": interp_mag(freqs, mags, 3485.0),
        "run_id": res["run_id"],
    }


# --------------------------------------------------------------------------- #
#  表 3-7-1：谐振点 f = 2.904 kHz，幅值 1.414 V（峰），测 UR0 / UL0 / UC0
# --------------------------------------------------------------------------- #
def series_table_point(r_ohm: float, f_hz: float = 2904.0) -> dict:
    cols, rows, res = run_ac(net_series(r_ohm, ac=1.414), f"ac lin 1 {f_hz:g} {f_hz:g}", max_points=10)
    row = rows[0]
    v1, v2, v3 = row[cols.index("v(1)")], row[cols.index("v(2)")], row[cols.index("v(3)")]
    i_l = row[cols.index("i(l1)")]
    v_r = v3
    v_l = v2 - v3
    v_c = v1 - v2
    rms = 1.0 / math.sqrt(2.0)
    return {
        "R_ohm": r_ohm,
        "R_kohm": r_ohm / 1000.0,
        "f_Hz": f_hz,
        "V_source_peak": abs(v1),
        "V_source_rms": abs(v1) * rms,
        "I_rms_mA": abs(i_l) * rms * 1000.0,
        "UR0_peak_V": abs(v_r),
        "UR0_rms_V": abs(v_r) * rms,
        "UL0_peak_V": abs(v_l),
        "UL0_rms_V": abs(v_l) * rms,
        "UC0_peak_V": abs(v_c),
        "UC0_rms_V": abs(v_c) * rms,
        "UL0_phase_deg": math.degrees(cmath.phase(v_l)),
        "UC0_phase_deg": math.degrees(cmath.phase(v_c)),
        "Q_from_voltages": (abs(v_l) * rms) / (abs(v_r) * rms),
        "phase_error_deg": abs(math.degrees(cmath.phase(v_l))) - abs(math.degrees(cmath.phase(v_c))),
        "run_id": res["run_id"],
    }


# --------------------------------------------------------------------------- #
#  2. R 参数扫描：AC 分析 10 Hz ~ 1 MHz，R = 200 Ω / 1 kΩ
# --------------------------------------------------------------------------- #
def series_param_sweep() -> dict:
    out = {}
    for r_value in (200, 1000):
        cols, rows, res = run_ac(net_series(r_value, ac=1.414, r_name="R3"), "ac dec 200 10 1meg", max_points=5000)
        i3 = cols.index("v(3)")
        freqs = [row[0].real for row in rows]
        v3 = [row[i3] for row in rows]
        mags = [abs(x) for x in v3]
        phases = [math.degrees(cmath.phase(x)) for x in v3]
        k = max(range(len(mags)), key=lambda i: mags[i])
        tag = str(r_value)
        write_csv(
            f"series_sweep_R{tag}.csv",
            ["freq_Hz", "mag_V", "phase_deg"],
            [[f, m, p] for f, m, p in zip(freqs, mags, phases)],
        )
        out[tag] = {
            "R_ohm": r_value,
            "f_start_Hz": freqs[0],
            "f_stop_Hz": freqs[-1],
            "n_points": len(freqs),
            "peak_Hz": freqs[k],
            "peak_V": mags[k],
            "mag_at_10Hz": mags[0],
            "phase_at_10Hz_deg": phases[0],
            "mag_at_1MHz": mags[-1],
            "phase_at_1MHz_deg": phases[-1],
            "run_id": res["run_id"],
        }
    return out


# --------------------------------------------------------------------------- #
#  3.(1) LC 并联谐振：波特图示仪 1 Hz ~ 1 GHz，100 点/十倍频，R = 200 Ω
# --------------------------------------------------------------------------- #
def parallel_bode() -> dict:
    cols, rows, res = run_ac(net_parallel(200), "ac dec 100 1 1g", max_points=5000)
    i1, i2 = cols.index("v(1)"), cols.index("v(2)")
    freqs = [row[0].real for row in rows]
    h = [row[i2] / row[i1] for row in rows]
    mags = [abs(x) for x in h]
    phases = [math.degrees(cmath.phase(x)) for x in h]
    k = min(range(len(mags)), key=lambda i: mags[i])
    write_csv(
        "parallel_bode.csv",
        ["freq_Hz", "H_re", "H_im", "H_mag", "H_phase_deg"],
        [[f, x.real, x.imag, abs(x), math.degrees(cmath.phase(x))] for f, x in zip(freqs, h)],
    )
    # exact analytic minimum of the continuous response (for reference)
    return {
        "R_ohm": 200,
        "resolution_pts_per_dec": 100,
        "f_start_Hz": freqs[0],
        "f_stop_Hz": freqs[-1],
        "n_points": len(freqs),
        "notch_grid_index": k,
        "notch_Hz": freqs[k],
        "notch_kHz": freqs[k] / 1000.0,
        "notch_ratio": mags[k],
        "notch_milli": mags[k] * 1000.0,
        "mag_at_1Hz": mags[0],
        "mag_at_1GHz": mags[-1],
        "phase_at_1Hz_deg": phases[0],
        "phase_at_1GHz_deg": phases[-1],
        "run_id": res["run_id"],
    }


# --------------------------------------------------------------------------- #
#  3.(2) 并联电路 R 参数扫描：R = 200 Ω / 2 kΩ，100 Hz ~ 1 MHz
# --------------------------------------------------------------------------- #
def parallel_param_sweep() -> dict:
    out = {}
    for r_value in (200, 2000):
        cols, rows, res = run_ac(net_parallel(r_value, ac=1.0), "ac dec 200 100 1meg", max_points=5000)
        i2 = cols.index("v(2)")
        freqs = [row[0].real for row in rows]
        v2 = [row[i2] for row in rows]
        mags = [abs(x) for x in v2]
        phases = [math.degrees(cmath.phase(x)) for x in v2]
        write_csv(
            f"parallel_sweep_R{r_value}.csv",
            ["freq_Hz", "mag_V", "phase_deg"],
            [[f, m, p] for f, m, p in zip(freqs, mags, phases)],
        )
        out[str(r_value)] = {
            "R_ohm": r_value,
            "f_start_Hz": freqs[0],
            "f_stop_Hz": freqs[-1],
            "n_points": len(freqs),
            "mag_at_100Hz": mags[0],
            "mag_at_1MHz": mags[-1],
            "min_mag_V": min(mags),
            "phase_min_deg": min(phases),
            "phase_max_deg": max(phases),
            "run_id": res["run_id"],
        }
    return out


def main() -> int:
    L = 30e-3
    C = 0.1e-6
    f0_theory = 1.0 / (2.0 * math.pi * math.sqrt(L * C))
    Q_theory = 2.0 * math.pi * f0_theory * L / 200.0
    fL_theory = f0_theory * (math.sqrt(1 + 1 / (4 * Q_theory ** 2)) - 1 / (2 * Q_theory))
    fH_theory = f0_theory * (math.sqrt(1 + 1 / (4 * Q_theory ** 2)) + 1 / (2 * Q_theory))

    summary: dict = {
        "series_theory": {
            "L_H": L,
            "C_F": C,
            "R_ohm": 200.0,
            "f0_Hz": f0_theory,
            "f0_kHz": f0_theory / 1000.0,
            "Q": Q_theory,
            "fL_Hz": fL_theory,
            "fH_Hz": fH_theory,
            "BW_Hz": fH_theory - fL_theory,
        },
        "series_bode_200": series_bode(1000, 200, "R200"),
        "series_bode_1000": series_bode(1000, 1000, "R1000"),
        "table_3_7_1": [series_table_point(200), series_table_point(1000)],
        "series_param_sweep": series_param_sweep(),
        "parallel_bode_200": parallel_bode(),
        "parallel_param_sweep": parallel_param_sweep(),
    }

    # Parallel tank theory (L + R0 in series, shunted by C)
    Lp, Cp, R0 = 4.7e-3, 0.01e-6, 10.0
    w0p = math.sqrt(1.0 / (Lp * Cp) - (R0 / Lp) ** 2)
    summary["parallel_theory"] = {
        "L_H": Lp, "C_F": Cp, "R0_ohm": R0,
        "f0_simple_kHz": 1.0 / (2 * math.pi * math.sqrt(Lp * Cp)) / 1000.0,
        "f0_with_R0_kHz": w0p / (2 * math.pi) / 1000.0,
        "C_over_L_R2": (Cp / Lp) * R0 ** 2,
        "Q": w0p * Lp / R0,
    }

    (OUT / "summary.json").write_text(
        json.dumps(summary, ensure_ascii=False, indent=1), encoding="utf-8")

    s = summary["series_bode_200"]
    print("series theory f0 = %.4f kHz, Q = %.4f, fL = %.2f Hz, fH = %.2f Hz"
          % (f0_theory / 1000, Q_theory, fL_theory, fH_theory))
    print("series Bode R=200: f0 = %.4f kHz (idx %d), Hmax = %.9f (%.6f m)"
          % (s["f0_kHz"], s["f0_grid_index"], s["H_max"], s["H_max_milli"]))
    print("  exact fL = %.2f Hz, fH = %.2f Hz, BW = %.4f kHz, Q = %.4f"
          % (s["fL_exact_Hz"], s["fH_exact_Hz"], s["bandwidth_exact_kHz"], s["Q_from_bandwidth_exact"]))
    print("  cursor fL = %.2f Hz, fH = %.2f Hz" % (s["fL_cursor_Hz"], s["fH_cursor_Hz"]))
    print("  H at 2.904k = %.9f, 2.423k = %.9f, 3.485k = %.9f"
          % (s["H_at_2p904k"], s["H_at_2p423k"], s["H_at_3p485k"]))
    s1 = summary["series_bode_1000"]
    print("series Bode R=1000: f0 = %.4f kHz, Hmax=%.6f, fL=%.1f Hz, fH=%.1f Hz, BW=%.4f kHz, Q=%.4f"
          % (s1["f0_kHz"], s1["H_max"], s1["fL_exact_Hz"], s1["fH_exact_Hz"],
             s1["bandwidth_exact_kHz"], s1["Q_from_bandwidth_exact"]))
    for row in summary["table_3_7_1"]:
        print("Table R=%g: UR0=%.4f V, UL0=%.4f V, UC0=%.4f V (rms), Q_U=%.4f"
              % (row["R_ohm"], row["UR0_rms_V"], row["UL0_rms_V"], row["UC0_rms_V"], row["Q_from_voltages"]))
    for tag, d in summary["series_param_sweep"].items():
        print("series sweep R=%s: peak %.1f Hz %.4f V, phase 10Hz %.2f -> 1MHz %.2f"
              % (tag, d["peak_Hz"], d["peak_V"], d["phase_at_10Hz_deg"], d["phase_at_1MHz_deg"]))
    p = summary["parallel_bode_200"]
    print("parallel Bode: notch %.3f Hz (%.4f kHz), ratio %.9f (%.6f m), n=%d"
          % (p["notch_Hz"], p["notch_kHz"], p["notch_ratio"], p["notch_milli"], p["n_points"]))
    print("parallel theory:", summary["parallel_theory"])
    for tag, d in summary["parallel_param_sweep"].items():
        print("parallel sweep R=%s: mag100=%.4f, mag1M=%.4f, min=%.5f, phase %.1f..%.1f"
              % (tag, d["mag_at_100Hz"], d["mag_at_1MHz"], d["min_mag_V"],
                 d["phase_min_deg"], d["phase_max_deg"]))
    print("saved", OUT / "summary.json")
    return 0


if __name__ == "__main__":
    sys.exit(main())
