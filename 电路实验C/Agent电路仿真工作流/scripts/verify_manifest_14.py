#!/usr/bin/env python3
"""Build RL and OPAMP5 .ms14 files for the Multisim 14.0 component manifest.

Usage (after `. .\\scripts\\multisim-env.ps1`):
    .runtime\\python32\\python.exe scripts\\verify_manifest_14.py
"""

from __future__ import annotations

import json
import os
import sys

from multisim_mcp import schematic_builder
from multisim_mcp.multisim_client import Ms14Codec
from multisim_mcp.natural_opamp import parse_natural_opamp_request

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
OUT = os.path.join(ROOT, "runs", "manifest-verify")

RL_NETLIST = """* rl verify
V1 in 0 DC 1
R1 in out 1k
L1 out 0 10m
.end
"""


def build(name: str, netlist: str, probes: list[str]) -> dict:
    xml_path = os.path.join(OUT, name + ".xml")
    ms14_path = os.path.join(OUT, name + ".ms14")
    build_result = schematic_builder.build_schematic(
        netlist, xml_path, probe_nets=probes
    )
    Ms14Codec().encode(xml_path, ms14_path)
    return {
        "name": name,
        "unsupported": build_result.get("unsupported"),
        "probes": build_result.get("probes"),
        "layout": build_result.get("layout_validation", {}).get("status"),
        "ms14": ms14_path,
        "bytes": os.path.getsize(ms14_path),
    }


def main() -> int:
    os.makedirs(OUT, exist_ok=True)
    opamp = parse_natural_opamp_request(
        "设计一个非反相运放，增益 2，输入 0.1V，正电源 15V，负电源 -15V"
    )
    results = [
        build("rl", RL_NETLIST, ["out"]),
        build("opamp", opamp["netlist"], ["out"]),
    ]
    print(json.dumps(results, ensure_ascii=False, indent=2))
    return 0


if __name__ == "__main__":
    sys.exit(main())
