#!/usr/bin/env python3
"""Run the textbook 3.6 (sinusoidal steady-state) experiments on Multisim.

  图 3-6-1  RC 串联电压三角形：V1(220Vrms/50Hz) - R1(白炽灯) - C1(4.7uF)
           白炽灯 220V/25W 等效电阻 1936Ω；两只并联 968Ω
  图 3-6-2  功率因数提高：V1 - (L1 2H + R1 80Ω + R2 230Ω) ∥ C1(0~10uF)

AC analysis is run at the single working frequency 50 Hz.  Multisim's raw
file keeps the complex phasors, so the report can use both magnitudes and
phase angles (voltage/current triangles).

Run:
  . .\\scripts\\multisim-env.ps1
  & $env:MULTISIM_MCP_PYTHON scripts\\run_book_36.py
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
OUT = ROOT / "runs" / "exp_sinusoidal"
OUT.mkdir(parents=True, exist_ok=True)

V_RMS = 220.0
FREQ = 50.0
OMEGA = 2.0 * math.pi * FREQ
AC = "DC 0 AC 220 0 SIN(0 311.127 50)"

R_LAMP = V_RMS**2 / 25.0          # 220V/25W -> 1936 Ω
C_SERIES = 4.7e-6                 # 图 3-6-1
L_LOAD = 2.0                      # 图 3-6-2
R_LOAD_1 = 80.0
R_LOAD_2 = 230.0
C_SWEEP = [i * 1e-6 for i in range(11)]


def net_series(resistance: float) -> str:
    return f"""* 3.6 RC series voltage triangle
V1 1 0 {AC}
R1 1 2 {resistance:g}
C1 2 0 {C_SERIES * 1e6:g}u
.end
"""


def net_pf(cap: float) -> str:
    cap_line = f"C1 1 0 {cap * 1e6:g}u\n" if cap > 0 else ""
    return f"""* 3.6 power factor improvement
V1 1 0 {AC}
L1 1 2 {L_LOAD:g}
R1 2 3 {R_LOAD_1:g}
R2 3 0 {R_LOAD_2:g}
{cap_line}.end
"""


def run_ac(netlist: str, tag: str) -> dict[str, complex]:
    """Run a 50 Hz AC analysis and return phasors keyed by lowercase column."""
    res = server._run_spice_netlist_impl(
        netlist, "ac lin 1 50 50", max_points=10)
    if not res.get("success"):
        raise RuntimeError(f"{tag}: AC analysis failed: {res.get('log_tail', '')[-800:]}")
    shutil.copy2(res["csv"], OUT / f"{tag}.csv")
    parsed = parse_raw(res["raw"])
    columns = [name.lower() for name in parsed["columns"]]
    real = parsed["real_rows"][0]
    imag = parsed["imaginary_rows"][0]
    return {name: complex(real[i], imag[i]) for i, name in enumerate(columns)}


def collect_series() -> list[dict]:
    cases = []
    for label, n_lamp in (("一只灯", 1), ("两只灯并联", 2)):
        resistance = R_LAMP / n_lamp
        d = run_ac(net_series(resistance), f"series_{n_lamp}lamp")
        u1 = d["v(1)"]
        u2 = d["v(2)"]
        ur = u1 - u2
        uc = u2
        current_angle = math.degrees(cmath.phase(ur))
        cases.append({
            "label": label,
            "lamps": n_lamp,
            "R_ohm": resistance,
            "US_V": abs(u1),
            "UR_V": abs(ur),
            "UC_V": abs(uc),
            "phi_deg_signed": current_angle,
            "phi_deg": abs(current_angle),
            "current_leads": current_angle > 0,
            "triangle_check_V": math.hypot(abs(ur), abs(uc)),
            "phasor": {"US": [u1.real, u1.imag], "UR": [ur.real, ur.imag],
                       "UC": [uc.real, uc.imag]},
        })
    return cases


def collect_pf() -> tuple[list[dict], dict]:
    sweep = []
    phasor_c1u: dict = {}
    for cap in C_SWEEP:
        micro = round(cap * 1e6)
        d = run_ac(net_pf(cap), f"pf_C{micro}")
        u = d["v(1)"]
        il = d["i(l1)"]
        iv1 = d["i(v1)"]
        i_delivered = -iv1
        ic = 1j * OMEGA * cap * u
        kcl = il + ic + iv1
        active_power = abs(il) ** 2 * (R_LOAD_1 + R_LOAD_2)
        phi = math.degrees(cmath.phase(u) - cmath.phase(i_delivered))
        cosphi = math.cos(math.radians(phi))
        entry = {
            "C_uF": micro,
            "I_A": abs(i_delivered),
            "IL_A": abs(il),
            "IC_A": abs(ic),
            "P_W": active_power,
            "S_VA": abs(u) * abs(i_delivered),
            "phi_deg": phi,
            "cosphi": cosphi,
            "current_lags": phi > 0,
            "kcl_error_mA": abs(kcl) * 1e3,
            "phasor": {"U": [u.real, u.imag],
                       "IL": [il.real, il.imag],
                       "IC": [ic.real, ic.imag],
                       "I": [i_delivered.real, i_delivered.imag]},
        }
        sweep.append(entry)
        if micro == 1:
            phasor_c1u = entry["phasor"]
    return sweep, phasor_c1u


def main() -> int:
    summary: dict = {
        "source": {"V_rms": V_RMS, "freq_Hz": FREQ, "V_peak": V_RMS * math.sqrt(2)},
        "series": {
            "C_F": C_SERIES,
            "R_lamp_ohm": R_LAMP,
            "cases": collect_series(),
        },
    }
    sweep, phasor = collect_pf()
    summary["power_factor"] = {
        "L_H": L_LOAD,
        "R1_ohm": R_LOAD_1,
        "R2_ohm": R_LOAD_2,
        "sweep": sweep,
        "phasor_C1u": phasor,
    }

    # Cross-check the AC phasor results against ideal complex arithmetic.
    z_load = complex(R_LOAD_1 + R_LOAD_2, OMEGA * L_LOAD)
    g = (R_LOAD_1 + R_LOAD_2) / abs(z_load) ** 2
    b_l = -OMEGA * L_LOAD / abs(z_load) ** 2
    errors = []
    for e in sweep:
        y = complex(g, b_l + OMEGA * e["C_uF"] * 1e-6)
        i_ideal = abs(y) * V_RMS
        il_ideal = V_RMS / abs(z_load)
        errors.append(abs(e["I_A"] - i_ideal) / i_ideal)
        errors.append(abs(e["IL_A"] - il_ideal) / il_ideal)
    summary["power_factor"]["max_relative_error"] = max(errors)

    (OUT / "summary.json").write_text(
        json.dumps(summary, ensure_ascii=False, indent=1), encoding="utf-8")

    for c in summary["series"]["cases"]:
        print(f"{c['label']}: Us={c['US_V']:.3f} Ur={c['UR_V']:.3f} "
              f"Uc={c['UC_V']:.3f} V, phi={c['phi_deg']:.2f}°, "
              f"sqrt={c['triangle_check_V']:.3f} V")
    print("C(uF)   I(A)    IL(A)   IC(A)   P(W)   cosphi  phi(deg)")
    for e in sweep:
        print(f"{e['C_uF']:5d}  {e['I_A']:.4f}  {e['IL_A']:.4f}  "
              f"{e['IC_A']:.4f}  {e['P_W']:.2f}  {e['cosphi']:.4f}  "
              f"{e['phi_deg']:7.2f}")
    print("max relative error vs ideal:", summary["power_factor"]["max_relative_error"])
    print("saved", OUT / "summary.json")
    return 0


if __name__ == "__main__":
    sys.exit(main())
