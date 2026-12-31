#!/usr/bin/env python3
"""按《电路实验》3.6（正弦稳态）教材页面重新采集仿真数据。

教材参数（图 3-6-1、图 3-6-2）：
  * 交流电源 AC_POWER：有效值 220 V，频率 50 Hz，相位 0°
  * 图 3-6-1：虚拟白炽灯 220 V / 25 W（额定等效电阻 U²/P = 1936 Ω），
    串联电容 4.7 μF；一只灯、两只灯并联两种情况
  * 图 3-6-2：L = 2 H、R1 = 80 Ω、R = 230 Ω 的感性负载，
    并联 10 μF 可变电容，C 从 0 到 10 μF（步进 1 μF，即 10%）

仿真：Multisim 14.0 命令引擎 AC 分析，工作频率 50 Hz，读取复相量。

用法：
  . .\\scripts\\multisim-env.ps1
  & $env:MULTISIM_MCP_PYTHON scripts\\run_36_book.py
"""

from __future__ import annotations

import cmath
import json
import math
import shutil
import sys
from pathlib import Path

from multisim_mcp import server
from multisim_mcp.spice_raw import parse_raw

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / "runs" / "exp_36_book"
OUT.mkdir(parents=True, exist_ok=True)

V_RMS = 220.0          # AC_POWER Voltage (RMS)
FREQ = 50.0            # AC_POWER Frequency
OMEGA = 2.0 * math.pi * FREQ
AC = "DC 0 AC 220 0"   # 相量 220∠0°（有效值）

LAMP_V, LAMP_W = 220.0, 25.0
R_LAMP = LAMP_V ** 2 / LAMP_W          # 1936 Ω
C_SERIES = 4.7e-6                      # 图 3-6-1
L_LOAD = 2.0                           # 图 3-6-2  L = 2 H
R1_LOAD = 80.0                         # 图 3-6-2  R1 = 80 Ω
R_LOAD = 230.0                         # 图 3-6-2  R = 230 Ω
C_STEPS = [i * 1e-6 for i in range(11)]


def net_series(resistance: float) -> str:
    return f"""* 3.6 RC series voltage triangle (fig 3-6-1)
V1 1 0 {AC}
R1 1 2 {resistance:g}
C1 2 0 {C_SERIES * 1e6:g}u
.end
"""


def net_pf(cap: float) -> str:
    cap_line = f"C1 1 0 {cap * 1e6:g}u\n" if cap > 0 else ""
    return f"""* 3.6 power factor improvement (fig 3-6-2)
V1 1 0 {AC}
L1 1 2 {L_LOAD:g}
R1 2 3 {R1_LOAD:g}
R2 3 0 {R_LOAD:g}
{cap_line}.end
"""


def run_ac(netlist: str, tag: str) -> dict[str, complex]:
    """50 Hz 交流分析，返回各列复相量（列名小写）。"""
    res = server._run_spice_netlist_impl(netlist, "ac lin 1 50 50", max_points=10)
    if not res.get("success"):
        raise RuntimeError(f"{tag}: AC 分析失败: {res.get('log_tail', '')[-800:]}")
    shutil.copy2(res["csv"], OUT / f"{tag}.csv")
    parsed = parse_raw(res["raw"])
    columns = [name.lower() for name in parsed["columns"]]
    real = parsed["real_rows"][0]
    imag = parsed["imaginary_rows"][0]
    return {name: complex(real[i], imag[i]) for i, name in enumerate(columns)}


def collect_series() -> list[dict]:
    cases = []
    for label, n in (("一只白炽灯", 1), ("两只白炽灯并联", 2)):
        r = R_LAMP / n
        d = run_ac(net_series(r), f"series_{n}lamp")
        u1, u2 = d["v(1)"], d["v(2)"]
        ur, uc = u1 - u2, u2
        i = ur / r                       # 电阻（白炽灯）上的电流相量
        phi = math.degrees(cmath.phase(u1) - cmath.phase(i))
        cases.append({
            "label": label,
            "lamps": n,
            "R_ohm": r,
            "US_V": abs(u1),
            "UR_V": abs(ur),
            "UC_V": abs(uc),
            "I_A": abs(i),
            "phi_deg": abs(phi),
            "current_leads": phi > 0,
            "triangle_check_V": math.hypot(abs(ur), abs(uc)),
            "phasor": {"US": [u1.real, u1.imag],
                       "UR": [ur.real, ur.imag],
                       "UC": [uc.real, uc.imag]},
        })
    return cases


def collect_pf() -> tuple[list[dict], dict]:
    sweep = []
    phasor_c1u: dict = {}
    for cap in C_STEPS:
        micro = round(cap * 1e6)
        d = run_ac(net_pf(cap), f"pf_C{micro}")
        u = d["v(1)"]
        il = d["i(l1)"]
        i_in = -d["i(v1)"]                # 电源送出的电流
        ic = 1j * OMEGA * cap * u         # 电容电流相量
        p = abs(il) ** 2 * (R1_LOAD + R_LOAD)
        phi = math.degrees(cmath.phase(u) - cmath.phase(i_in))
        entry = {
            "C_uF": micro,
            "I_A": abs(i_in),
            "IL_A": abs(il),
            "IC_A": abs(ic),
            "P_W": p,
            "S_VA": abs(u) * abs(i_in),
            "phi_deg": phi,
            "cosphi": math.cos(math.radians(phi)),
            "current_lags": phi > 0,
            "kcl_error_mA": abs(il + ic + d["i(v1)"]) * 1e3,
            "phasor": {"U": [u.real, u.imag],
                       "IL": [il.real, il.imag],
                       "IC": [ic.real, ic.imag],
                       "I": [i_in.real, i_in.imag]},
        }
        sweep.append(entry)
        if micro == 1:
            phasor_c1u = entry["phasor"]
    return sweep, phasor_c1u


def main() -> int:
    summary = {
        "textbook": {
            "source_Vrms": V_RMS,
            "freq_Hz": FREQ,
            "lamp": {"rated_V": LAMP_V, "rated_W": LAMP_W, "R_ohm": R_LAMP},
            "series_C_uF": C_SERIES * 1e6,
            "pf_L_H": L_LOAD,
            "pf_R1_ohm": R1_LOAD,
            "pf_R_ohm": R_LOAD,
        },
        "series": {"cases": collect_series()},
    }
    sweep, phasor = collect_pf()
    summary["power_factor"] = {
        "sweep": sweep,
        "phasor_C1u": phasor,
        "P_constant_W": sweep[0]["P_W"],
        "cosphi_max": max(e["cosphi"] for e in sweep),
        "cosphi_max_C_uF": max(sweep, key=lambda e: e["cosphi"])["C_uF"],
        "I_min_A": min(e["I_A"] for e in sweep),
        "I_min_C_uF": min(sweep, key=lambda e: e["I_A"])["C_uF"],
    }

    # 与理想复数运算对照（只做自检，不参与报告数据）
    z = complex(R1_LOAD + R_LOAD, OMEGA * L_LOAD)
    g = (R1_LOAD + R_LOAD) / abs(z) ** 2
    b = -OMEGA * L_LOAD / abs(z) ** 2
    errs = []
    for e in sweep:
        y = complex(g, b + OMEGA * e["C_uF"] * 1e-6)
        i_ideal = abs(y) * V_RMS
        il_ideal = V_RMS / abs(z)
        errs.append(abs(e["I_A"] - i_ideal) / i_ideal)
        errs.append(abs(e["IL_A"] - il_ideal) / il_ideal)
    summary["power_factor"]["max_relative_error"] = max(errs)

    (OUT / "summary.json").write_text(
        json.dumps(summary, ensure_ascii=False, indent=1), encoding="utf-8")

    for c in summary["series"]["cases"]:
        print(f"{c['label']}: US={c['US_V']:.3f} UR={c['UR_V']:.3f} "
              f"UC={c['UC_V']:.3f} V, I={c['I_A']*1e3:.3f} mA, "
              f"phi={c['phi_deg']:.2f}°, sqrt={c['triangle_check_V']:.3f}")
    print("C/uF    I/mA    IL/mA   IC/mA   P/W     cosphi  phi/deg")
    for e in sweep:
        print(f"{e['C_uF']:5d}  {e['I_A']*1e3:7.2f}  {e['IL_A']*1e3:7.2f}  "
              f"{e['IC_A']*1e3:7.2f}  {e['P_W']:6.2f}  {e['cosphi']:.4f}  "
              f"{e['phi_deg']:7.2f}")
    print("max rel. error vs ideal:", summary["power_factor"]["max_relative_error"])
    print("saved", OUT / "summary.json")
    return 0


if __name__ == "__main__":
    sys.exit(main())
