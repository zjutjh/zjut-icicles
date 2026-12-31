#!/usr/bin/env python3
"""Reproduce textbook 3.3 (superposition) using the real Fig. 3-3-1 circuit.

Circuits (from the book, page 95):
  Us1=6 V -- S1 -- A1 -- R1(510) -- C -- R2(1k) -- A2 -- S2 -- Us2(12 V)
                                    |                 |
                                   R3(510)           B2
                                    |                 |
                 ground -- R4(510) -- D -- R5(330) ---
  U1..U5 across R1,R2,R3,R4,R5; A1..A3 branch currents.
"Single source" = the other source replaced by a short (0 V), as the book does
with the S1/S2 switches.

Run with the project 32-bit Python:
  . .\\scripts\\multisim-env.ps1
  & $env:MULTISIM_MCP_PYTHON scripts\\run_book_33.py
"""

from __future__ import annotations

import csv
import json
import os
import shutil
import sys
from pathlib import Path

from multisim_mcp import server

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / "runs" / "exp_33_book"
OUT.mkdir(parents=True, exist_ok=True)

CASES = [
    ("us1_only", 6.0, 0.0),
    ("us2_only", 0.0, 12.0),
    ("both", 6.0, 12.0),
    ("us2_24", 0.0, 24.0),
]


# Standard 1N4007 SPICE model. The bare name "1N4007" in the command engine is
# resolved to a generic diode (Vf ~1.24 V @ 6.5 mA), which does not match the
# textbook figure; supplying the explicit model reproduces it (0.646 V vs 0.636 V).
DIODE_MODEL = ".model D1N4007 D(Is=7.027e-9 N=1.808 Rs=0.0366 Cjo=2.5e-11 M=0.3966 Vj=0.4643 tt=5.7e-6)"


def netlist(v1: float, v2: float, nonlinear: bool) -> str:
    bottom = "D1 d b2 D1N4007" if nonlinear else "R5 d b2 330"
    extra = DIODE_MODEL if nonlinear else ""
    return f"""* superposition theorem - textbook fig 3-3-1
V1 a1 0 DC {v1}
R1 a1 c 510
R2 c a2 1k
V2 a2 b2 DC {v2}
R3 c d 510
R4 d 0 510
{bottom}
{extra}
.end
"""


def metrics(row: dict) -> dict:
    va1, vc, vd = row["V(a1)"], row["V(c)"], row["V(d)"]
    va2, vb2 = row["V(a2)"], row["V(b2)"]
    return {
        "I1_mA": (va1 - vc) / 510.0 * 1000.0,   # A1: a1 -> c
        "I2_mA": (va2 - vc) / 1000.0 * 1000.0,  # A2: a2 -> c
        "I3_mA": (vc - vd) / 510.0 * 1000.0,    # A3: c -> d
        "U1_V": va1 - vc,
        "U2_V": vc - va2,
        "U3_V": vc - vd,
        "U4_V": vd,
        "U5_V": vb2 - vd,
    }


def run_case(name: str, v1: float, v2: float, nonlinear: bool) -> dict:
    net = netlist(v1, v2, nonlinear)
    res = server._run_spice_netlist_impl(net, "op", max_points=100)
    src = res["csv"]
    prefix = "nl_" if nonlinear else ""
    dst = OUT / (prefix + name + ".csv")
    shutil.copy2(src, dst)
    with dst.open(encoding="utf-8") as fh:
        rows = list(csv.reader(fh))
    header = rows[0]
    data = [float(x) for x in rows[1] if x]
    idx = {n: i for i, n in enumerate(header)}
    row = {n: data[i] for n, i in idx.items()}
    entry = {"case": name, "v1": v1, "v2": v2, "nonlinear": nonlinear,
             "csv": str(dst)}
    entry.update(metrics(row))
    return entry


def main() -> int:
    summary = {"linear": [], "nonlinear": []}
    for nonlinear, key in ((False, "linear"), (True, "nonlinear")):
        print("===", key, "===")
        for name, v1, v2 in CASES:
            entry = run_case(name, v1, v2, nonlinear)
            summary[key].append(entry)
            print("%-10s I1=%8.4f I2=%8.4f I3=%8.4f  U1=%7.4f U2=%7.4f "
                  "U3=%7.4f U4=%7.4f U5=%7.4f" % (
                      name, entry["I1_mA"], entry["I2_mA"], entry["I3_mA"],
                      entry["U1_V"], entry["U2_V"], entry["U3_V"],
                      entry["U4_V"], entry["U5_V"]))

    for key, label in (("linear", "线性"), ("nonlinear", "非线性(1N4007)")):
        d = {e["case"]: e for e in summary[key]}
        b, x, z = d["both"], d["us1_only"], d["us2_only"]
        print("--- %s superposition check (both - singles) ---" % label)
        for k in ("I1_mA", "I2_mA", "I3_mA", "U1_V", "U2_V", "U3_V", "U4_V", "U5_V"):
            print("%-6s both=%10.6f  sum=%10.6f  diff=% .3e" % (
                k, b[k], x[k] + z[k], b[k] - x[k] - z[k]))
        summary.setdefault("check", {})[key] = {
            k: {"both": b[k], "sum": x[k] + z[k], "diff": b[k] - x[k] - z[k]}
            for k in ("I1_mA", "I2_mA", "I3_mA", "U1_V", "U2_V", "U3_V", "U4_V", "U5_V")
        }

    with (OUT / "summary.json").open("w", encoding="utf-8") as fh:
        json.dump(summary, fh, ensure_ascii=False, indent=2)
    print("saved", OUT / "summary.json")
    return 0


if __name__ == "__main__":
    sys.exit(main())
