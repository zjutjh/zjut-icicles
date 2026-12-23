#!/usr/bin/env python3
"""Reproduce textbook 3.4 (Thevenin) exactly from 图 3-4-1 / 3-4-2 / 3-4-6.

Circuit (book p96, 图 3-4-1):
  n1 --R4(10)-- n2 --Us(12 V)-- a
  n1 --R1(330)-- n4
  n4 --R2(510)-- a
  n4 --Is(0.01 A up)-- b(0 V)
  n1 --R3(510)-- b(0 V)
Output port a-b.  Book values: Uoc = 16.998 V, Isc = 32.696 mA, Req = 519.88 Ω.

图 3-4-6 uses the same network with Us = 20 V and R5 across a-b
(book: Pmax = 298.2337 mW at R5 = 520 Ω).

Run with the project 32-bit Python:
  . .\\scripts\\multisim-env.ps1
  & $env:MULTISIM_MCP_PYTHON scripts\\run_book_34.py
"""

from __future__ import annotations

import json
import shutil
import sys
from pathlib import Path

from multisim_mcp import server

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / "runs" / "exp_thevenin"
OUT.mkdir(parents=True, exist_ok=True)

R4, R1, R2, R3 = 10.0, 330.0, 510.0, 510.0
IS = 0.01
US1 = 12.0          # 图 3-4-1 / 3-4-2
US2 = 20.0          # 图 3-4-6


def base_net(us: float) -> str:
    """The one-port network of 图 3-4-1 without the a-b load/source."""
    return f"""* Thevenin theorem - textbook fig 3-4-1
R4 n1 n2 {R4}
Vus na n2 DC {us}
R1 n1 n4 {R1}
R2 n4 na {R2}
Is 0 n4 DC {IS}
R3 n1 0 {R3}
"""


def net_open(us: float) -> str:
    return base_net(us) + ".end\n"


def net_short(us: float) -> str:
    return base_net(us) + "Vsc na 0 DC 0\n.end\n"


def net_sweep(us: float, src: str = "V1") -> str:
    """图 3-4-2: a voltage source V1 is connected across a-b and swept."""
    return base_net(us) + f"{src} na 0 DC 0\n.end\n"


def net_thevenin(uoc: float, req: float) -> str:
    """图 3-4-4: Thevenin equivalent (Uoc in series with Req) across a-b."""
    return f"""* Thevenin equivalent - textbook fig 3-4-4
Vth x 0 DC {uoc}
Req na x {req}
.end
"""


def net_thevenin_sweep(uoc: float, req: float) -> str:
    return (
        f"""* Thevenin equivalent - textbook fig 3-4-4
Vth x 0 DC {uoc}
Req na x {req}
V2 na 0 DC 0
.end
"""
    )


def run_op(net: str, names: list[str], tag: str) -> dict:
    res = server._run_spice_netlist_impl(net, "op", max_points=100)
    csv_path = Path(res["csv"])
    dst = OUT / f"{tag}.csv"
    shutil.copy2(csv_path, dst)
    header_line = dst.read_text(encoding="utf-8").splitlines()
    header = header_line[0].split(",")
    values = [float(x) for x in header_line[1].split(",") if x]
    row = {n.lower(): values[i] for i, n in enumerate(header) if i < len(values)}
    return {n: row[n.lower()] for n in names if n.lower() in row}


def run_dc(net: str, command: str, tag: str) -> list[tuple[float, dict]]:
    res = server._run_spice_netlist_impl(net, command, max_points=100000)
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
    return rows


def main() -> int:
    summary: dict = {}

    # 1. 图 3-4-1: open-circuit voltage and short-circuit current (Us = 12 V)
    oc = run_op(net_open(US1), ["V(na)", "V(n1)", "V(n4)"], "open_12")
    sc = run_op(net_short(US1), ["V(na)", "I(Vsc)"], "short_12")
    uoc = oc["V(na)"]
    # I(Vsc) is measured from the + terminal (na) through the source to 0 V,
    # i.e. out of the one-port: the book's Isc is directly I(Vsc).
    isc = sc["I(Vsc)"]
    req = uoc / isc
    summary["fig_3_4_1"] = {
        "Us": US1,
        "Uoc_V": uoc,
        "Isc_mA": isc * 1000.0,
        "Req_ohm": req,
        "node": oc,
        "short_I(Vsc)": sc["I(Vsc)"],
    }
    print("图3-4-1  Uoc = %.4f V   Isc = %.3f mA   Req = %.2f ohm"
          % (uoc, isc * 1000.0, req))

    # 2. 图 3-4-2: DC sweep of V1 across a-b, 0 -> 20 V, step 0.1 V
    sw = run_dc(net_sweep(US1), "dc V1 0 20 0.1", "sweep_port_12")
    summary["fig_3_4_2"] = [
        {"v1": r["v1"], "i_mA": r["i(v1)"] * 1000.0} for r in sw
    ]
    zero_v = next(r["v1"] for r in sw if abs(r["i(v1)"]) < 5e-5)
    print("图3-4-2  %d points, I@0V = %.3f mA, zero at V1 = %.3f V"
          % (len(sw), sw[0]["i(v1)"] * 1000.0, zero_v))

    # 3. 图 3-4-4: Thevenin equivalent swept over the same range
    swt = run_dc(net_thevenin_sweep(uoc, req), "dc V2 0 20 0.1", "sweep_thev")
    summary["fig_3_4_4"] = [
        {"v2": r["v2"], "i_mA": r["i(v2)"] * 1000.0} for r in swt
    ]

    # 4. 图 3-4-6: source is 20 V; R5 load across a-b, parameter sweep 1..5000 Ω
    oc20 = run_op(net_open(US2), ["V(na)"], "open_20")
    uoc20 = oc20["V(na)"]
    req20 = req
    samples = []
    for r5 in (1, 10, 100, 200, 300, 400, 500, 520, 600, 800,
               1000, 1500, 2000, 3000, 4000, 5000):
        net = base_net(US2) + f"R5 na 0 {r5}\n.end\n"
        val = run_op(net, ["V(na)"], f"load_{r5}")
        p = val["V(na)"] ** 2 / r5
        samples.append({"R5": r5, "V": val["V(na)"], "P_mW": p * 1000.0})
        print("  R5=%5d  V=%8.4f V  P=%8.3f mW" % (r5, val["V(na)"], p * 1000.0))

    curve = []
    for r5 in range(1, 5001):
        p = uoc20 ** 2 * r5 / (r5 + req20) ** 2
        curve.append({"R5": r5, "P_mW": p * 1000.0})
    rmax = max(curve, key=lambda e: e["P_mW"])
    summary["fig_3_4_6"] = {
        "Us": US2,
        "Uoc_V": uoc20,
        "Req_ohm": req20,
        "Rmax_ohm": rmax["R5"],
        "Pmax_mW": rmax["P_mW"],
        "samples": samples,
        "curve": curve,
    }
    print("图3-4-6  Uoc(20V) = %.4f V, Pmax = %.4f mW @ R5 = %d ohm"
          % (uoc20, rmax["P_mW"], rmax["R5"]))

    (OUT / "summary.json").write_text(
        json.dumps(summary, ensure_ascii=False, indent=1), encoding="utf-8")
    print("saved", OUT / "summary.json")
    return 0


if __name__ == "__main__":
    sys.exit(main())
