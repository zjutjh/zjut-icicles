#!/usr/bin/env python3
"""Run the three remaining course benchmarks through the local Multisim 14.0 stack.

Usage (after `. .\\scripts\\multisim-env.ps1`):
    .runtime\\python32\\python.exe scripts\\run_benchmarks.py
"""

from __future__ import annotations

import csv
import json
import math
import os
import sys
import traceback

from multisim_mcp import server

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
RUNS = os.path.join(ROOT, "runs")

RLC_NETLIST = """* series RLC step
V1 in 0 DC 0 PULSE(0 1 0 1n 1n 10m 20m)
R1 in n1 100
L1 n1 out 10m
C1 out 0 1u
.end
"""

RECT_NETLIST = """* half-wave rectifier
V1 in 0 DC 0 SIN(0 10 50)
D1 in out D1N4148
C1 out 0 100u
RL out 0 1k
.model D1N4148 D(IS=2.52n RS=0.568 N=1.752 CJO=4p M=0.4 TT=20n BV=100 IBV=100u)
.end
"""

BJT_NETLIST = """* bjt common emitter
VCC vcc 0 DC 12
VS sig 0 DC 0 AC 1
CIN sig b 10u
R1 vcc b 47k
R2 b 0 10k
Q1 c b e Q2N2222
RC vcc c 4.7k
RE e 0 1k
CE e 0 100u
COUT c out 10u
RL out 0 10k
.model Q2N2222 NPN(IS=14.34f XTI=3 EG=1.11 VAF=74.03 BF=255.9 NE=1.307 ISE=14.34f IKF=0.2847 XTB=1.5 BR=6.092 NC=2 ISC=0 IKR=0 RC=1 CJC=7.306p MJC=0.3416 VJC=0.75 FC=0.5 CJE=22.01p MJE=0.377 VJE=0.75 TR=46.91n TF=411.1p ITF=0.6 VTF=1.7 XTF=3 RB=10)
.end
"""


def run_one(name: str, netlist: str, commands: str, title: str, mode: str) -> dict:
    out = os.path.join(RUNS, name)
    suffix = 0
    while os.path.exists(out):
        suffix += 1
        out = os.path.join(RUNS, "%s_%d" % (name, suffix))
    print("[run] %s (%s) -> %s" % (name, mode, out), flush=True)
    if mode == "netlist":
        # Multisim 14.0: the full pipeline reuses the schematic-open circuit and
        # a second "source" duplicates elements, so transient runs fail with
        # "Internal simulation error". A standalone blank circuit works.
        result = server._run_spice_netlist_impl(
            netlist, commands, out, timeout=300.0, max_points=5000
        )
        return {"name": name, "output": out, "result": result, "csv": result.get("csv")}
    result = server._run_circuit_experiment_impl(
        netlist, commands, out, title=title, timeout=300.0, max_points=5000
    )
    return {
        "name": name,
        "output": out,
        "result": result,
        "csv": os.path.join(out, "data.csv"),
    }


def read_csv(path: str):
    with open(path, encoding="utf-8") as handle:
        rows = list(csv.reader(handle))
    header = rows[0]
    data = []
    for row in rows[1:]:
        try:
            data.append([float(x) for x in row])
        except Exception:
            continue
    return header, data


def index_of(header, *names):
    for name in names:
        for i, item in enumerate(header):
            if item.strip().lower() == name.lower():
                return i
        for i, item in enumerate(header):
            if item.strip().lower().startswith(name.lower()):
                return i
    return None


def metrics_rlc(csv_path: str) -> dict:
    header, data = read_csv(csv_path)
    ti = index_of(header, "time")
    oi = index_of(header, "V(out)")
    if ti is None or oi is None:
        return {"error": "missing columns", "header": header}
    peak = max(data, key=lambda row: row[oi])
    steady = data[-1][oi]
    return {
        "header": header,
        "points": len(data),
        "steady": steady,
        "peak": peak[oi],
        "peak_time_s": peak[ti],
        "overshoot_percent": (peak[oi] - steady) / steady * 100 if steady else None,
        "theory": {
            "f0_hz": 1 / (2 * math.pi * math.sqrt(10e-3 * 1e-6)),
            "zeta": (100 / 2) * math.sqrt(1e-6 / 10e-3),
        },
    }


def metrics_rect(csv_path: str) -> dict:
    header, data = read_csv(csv_path)
    ti = index_of(header, "time")
    oi = index_of(header, "V(out)")
    if ti is None or oi is None:
        return {"error": "missing columns", "header": header}
    late = [row for row in data if row[ti] >= 0.06]
    vmax = max(row[oi] for row in late)
    vmin = min(row[oi] for row in late)
    return {
        "header": header,
        "points": len(data),
        "peak_all": max(row[oi] for row in data),
        "steady_vmax": vmax,
        "steady_vmin": vmin,
        "ripple_v": vmax - vmin,
    }


def metrics_bjt_op(csv_path: str) -> dict:
    header, data = read_csv(csv_path)
    row = data[0] if data else []
    values = {header[i]: row[i] for i in range(min(len(header), len(row)))}
    vc = values.get("V(c)")
    ve = values.get("V(e)")
    vb = values.get("V(b)")
    return {
        "header": header,
        "values": values,
        "ic_mA": ((12.0 - vc) / 4700.0 * 1000.0) if vc is not None else None,
        "vce": (vc - ve) if (vc is not None and ve is not None) else None,
        "vbe": (vb - ve) if (vb is not None and ve is not None) else None,
    }


def metrics_bjt_ac(csv_path: str) -> dict:
    header, data = read_csv(csv_path)
    fi = index_of(header, "frequency")
    oi = index_of(header, "V(out)")
    si = index_of(header, "V(sig)", "V(in)")
    if fi is None or oi is None:
        return {"error": "missing columns", "header": header}
    row = min(data, key=lambda item: abs(item[fi] - 1000.0))
    gain = row[oi] / row[si] if si is not None and row[si] else row[oi]
    return {
        "header": header,
        "points": len(data),
        "frequency_hz": row[fi],
        "v_out": row[oi],
        "v_sig": row[si] if si is not None else None,
        "gain": gain,
        "gain_db": 20 * math.log10(gain) if gain > 0 else None,
    }


CASES = (
    ("bench_rlc_step", RLC_NETLIST, "tran 2u 5m", "RLC series step", "netlist", metrics_rlc),
    ("bench_rectifier", RECT_NETLIST, "tran 50u 100m", "Half-wave rectifier", "netlist", metrics_rect),
    ("bench_bjt_op", BJT_NETLIST, "op", "BJT common emitter OP", "pipeline", metrics_bjt_op),
    ("bench_bjt_ac", BJT_NETLIST, "ac dec 20 10 10meg", "BJT common emitter AC", "pipeline", metrics_bjt_ac),
)


def main() -> int:
    only = {item for item in sys.argv[1:] if not item.startswith("-")}
    summary = []
    for name, netlist, commands, title, mode, metric_fn in CASES:
        if only and name not in only:
            continue
        entry = {"name": name, "commands": commands, "mode": mode}
        try:
            run = run_one(name, netlist, commands, title, mode)
            entry["output"] = run["output"]
            entry["csv"] = run["csv"]
            metrics = metric_fn(run["csv"])
            entry["metrics"] = metrics
            entry["simulation_succeeded"] = bool(run["csv"]) and "error" not in metrics
        except Exception as exc:
            entry["error"] = "%s: %s" % (type(exc).__name__, exc)
            entry["traceback"] = traceback.format_exc()[-3000:]
        summary.append(entry)
        print("[result] " + json.dumps(entry, ensure_ascii=False, default=str)[:1500], flush=True)

    path = os.path.join(RUNS, "benchmarks-summary.json")
    with open(path, "w", encoding="utf-8") as handle:
        json.dump(summary, handle, ensure_ascii=False, indent=2, default=str)
    print("[summary] " + path, flush=True)
    return 0


if __name__ == "__main__":
    sys.exit(main())
