#!/usr/bin/env python3
"""Run the textbook 3.5 (dynamic circuits) experiments on Multisim.

  图 3-5-2  RC 充放电：V1(时钟 5V/2kHz/50%) - R1(10k) - C1(4000pF)
  图 3-5-3  C 参数扫描 2nF / 8nF / 14nF / 20nF，输出 uC
  图 3-5-5  RC 电阻电压：V1 - C1(0.01uF) - R1(1k)，输出 uR
  图 3-5-6  R 参数扫描 1k / 5k / 9k / 13k，输出 uR

Run:
  . .\\scripts\\multisim-env.ps1
  & $env:MULTISIM_MCP_PYTHON scripts\\run_book_35.py
"""

from __future__ import annotations

import json
import shutil
import sys
from pathlib import Path

from multisim_mcp import server

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / "runs" / "exp_dynamic"
OUT.mkdir(parents=True, exist_ok=True)

V_HI, F, DUTY = 5.0, 2e3, 0.5
PERIOD = 1.0 / F
PW = PERIOD * DUTY
PULSE = f"PULSE(0 {V_HI:g} 0 1n 1n {PW:g} {PERIOD:g})"

RC_R, RC_C = 10e3, 4000e-12          # 图 3-5-1
C_SWEEP = [2e-9, 8e-9, 14e-9, 20e-9]

UR_C, UR_R = 0.01e-6, 1e3            # 图 3-5-4
R_SWEEP = [1e3, 5e3, 9e3, 13e3]


def net_rc(cap: float) -> str:
    return f"""* 3.5 RC charge/discharge
V1 3 0 {PULSE}
R1 3 2 {RC_R:g}
C1 2 0 {cap:g}
.end
"""


def net_ur(res: float) -> str:
    return f"""* 3.5 RC resistor voltage
V1 1 0 {PULSE}
C1 1 2 {UR_C:g}
R1 2 0 {res:g}
.end
"""


def run(net: str, tstep: str, tstop: str, tag: str) -> list[dict]:
    res = server._run_spice_netlist_impl(net, f"tran {tstep} {tstop} 0 {tstep}",
                                         max_points=100000)
    if not res.get("success"):
        raise RuntimeError(f"{tag}: simulation failed: {res.get('log_tail', '')[-800:]}")
    csv_path = Path(res["csv"])
    dst = OUT / f"{tag}.csv"
    shutil.copy2(csv_path, dst)
    lines = dst.read_text(encoding="utf-8").splitlines()
    header = [n.lower().replace(" voltage (v)", "").strip()
              for n in lines[0].split(",")]
    rows = []
    for line in lines[1:]:
        if not line.strip():
            continue
        parts = [float(x) for x in line.split(",") if x]
        rows.append({n: parts[i] for i, n in enumerate(header) if i < len(parts)})
    print(f"  {tag}: {len(rows)} points")
    return rows


def tau_from_curve(rows: list[dict], col: str, t_end: float) -> dict:
    """时间常数：取第一个上升沿后 u 到达 0.632·Umax 的时刻。"""
    seg = [r for r in rows if r["time"] <= t_end]
    umax = max(r[col] for r in seg)
    target = 0.632 * umax
    for a, b in zip(seg, seg[1:]):
        if a[col] < target <= b[col]:
            span = b[col] - a[col]
            frac = (target - a[col]) / span if span else 0.0
            return {
                "umax": umax,
                "t_632": a["time"] + frac * (b["time"] - a["time"]),
                "u_at_632": target,
            }
    raise RuntimeError("no 0.632 crossing found")


def main() -> int:
    summary: dict = {}

    # ---------------------------------------------------- 图 3-5-2 / 时间常数 --
    rows = run(net_rc(RC_C), "0.1u", "1m", "fig_3_5_2")
    summary["fig_3_5_2"] = [
        {"t_us": r["time"] * 1e6, "vin": r["v(3)"], "uc": r["v(2)"]} for r in rows
    ]
    m = tau_from_curve(rows, "v(2)", 0.25e-3)
    summary["tau"] = {
        "R_ohm": RC_R, "C_f": RC_C,
        "tau_theory_us": RC_R * RC_C * 1e6,
        "umax": m["umax"], "t_632_us": m["t_632"] * 1e6,
        "tau_measured_us": m["t_632"] * 1e6,
        "u_at_632": m["u_at_632"],
    }
    print("τ 理论 %.2f µs, 测得 %.2f µs (Umax %.3f V, 0.632Umax %.3f V)"
          % (RC_R * RC_C * 1e6, m["t_632"] * 1e6, m["umax"], m["u_at_632"]))

    # ------------------------------------------------------- 图 3-5-3 C 扫描 --
    sweep_c = []
    for cap in C_SWEEP:
        rr = run(net_rc(cap), "0.5u", "1m", f"fig_3_5_3_C{cap * 1e9:.0f}n")
        sweep_c.append({
            "C_nF": cap * 1e9,
            "tau_us": RC_R * cap * 1e6,
            "points": [{"t_us": r["time"] * 1e6, "uc": r["v(2)"]} for r in rr],
        })
    summary["fig_3_5_3"] = sweep_c

    # ------------------------------------------------------- 图 3-5-5 uR 波形 --
    rows = run(net_ur(UR_R), "0.1u", "1m", "fig_3_5_5")
    summary["fig_3_5_5"] = [
        {"t_us": r["time"] * 1e6, "vin": r["v(1)"], "ur": r["v(2)"]} for r in rows
    ]
    m2 = tau_from_curve(rows, "v(2)", 0.25e-3)
    summary["tau_ur"] = {
        "R_ohm": UR_R, "C_f": UR_C,
        "tau_theory_us": UR_R * UR_C * 1e6,
        "umax": m2["umax"], "tau_measured_us": m2["t_632"] * 1e6,
    }
    print("uR: τ 理论 %.2f µs, 测得 %.2f µs" % (UR_R * UR_C * 1e6, m2["t_632"] * 1e6))

    # ------------------------------------------------------- 图 3-5-6 R 扫描 --
    sweep_r = []
    for res in R_SWEEP:
        rr = run(net_ur(res), "0.5u", "1m", f"fig_3_5_6_R{res / 1e3:.0f}k")
        sweep_r.append({
            "R_k": res / 1e3,
            "tau_us": res * UR_C * 1e6,
            "points": [{"t_us": r["time"] * 1e6, "ur": r["v(2)"]} for r in rr],
        })
    summary["fig_3_5_6"] = sweep_r

    (OUT / "summary.json").write_text(
        json.dumps(summary, ensure_ascii=False, indent=1), encoding="utf-8")
    print("saved", OUT / "summary.json")
    return 0


if __name__ == "__main__":
    sys.exit(main())
