#!/usr/bin/env python3
"""Build the editable Multisim schematics of textbook 3.5 (dynamic circuits).

  图 3-5-1 / 3-5-2  RC 充放电电路：V1(时钟) - R1(10k) - C1(4000pF)，示波器 XSC1
  图 3-5-4 / 3-5-5  RC 电阻电压电路：V1(时钟) - C1(0.01uF) - R1(1k)，示波器 XSC1

Layout is passed through ``component_positions`` (the builder anchor, not the
post-hoc placement API, which does not move rotated symbols consistently).

Run:
  . .\\scripts\\multisim-env.ps1
  & $env:MULTISIM_MCP_PYTHON scripts\\build_book_35_schematics.py [tag ...]
"""

from __future__ import annotations

import json
import sys
from pathlib import Path

from multisim_mcp import server

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / "runs" / "exp_dynamic" / "schematics"
OUT.mkdir(parents=True, exist_ok=True)

PULSE = "PULSE(0 5 0 1n 1n 0.25m 0.5m)"

NET_351 = f"""* 3.5 RC charge/discharge - fig 3-5-1
V1 3 0 {PULSE}
R1 3 2 10k
C1 2 0 4000p
XSC1 3 2 nc1 nc2 nc3 nc4 OSCILLOSCOPE
.end
"""

NET_354 = f"""* 3.5 RC resistor voltage - fig 3-5-4
V1 1 0 {PULSE}
C1 1 2 0.01u
R1 2 0 1k
XSC1 1 2 nc1 nc2 nc3 nc4 OSCILLOSCOPE
.end
"""

POS_351 = {
    "V1": (63, 119),
    "R1": (270, 92),
    "C1": (567, 110),
    "0": (72, 185),
    "XSC1": (582, 28),
}

POS_354 = {
    "V1": (63, 119),
    "C1": (270, 92),
    "R1": (576, 227),
    "0": (72, 185),
    "XSC1": (582, 28),
}


def _profile_dispatch(specs):
    parts = {s.refdes.upper(): (s.kind, [n.lower() for n in s.nodes])
             for s in specs if s.kind != "GND"}
    refs = set(parts)
    if refs == {"V1", "R1", "C1", "XSC1"}:
        if parts["R1"][1] == ["3", "2"]:
            return {"positions": POS_351, "vertical": set(), "vertical_c": {"C1"}}
        if parts["C1"][1] == ["1", "2"]:
            return {"positions": POS_354, "vertical": {"R1"}}
    return None


def build(tag: str, netlist: str, pos: dict) -> dict:
    ms14 = OUT / f"circuit_{tag}.ms14"
    png = OUT / f"circuit_{tag}.png"
    for p in (ms14, Path(str(ms14) + ".xml"), png):
        p.unlink(missing_ok=True)
    return server._create_schematic_impl(
        netlist=netlist,
        output_ms14=str(ms14),
        probe_nets=[],
        include_experimental_probes=False,
        open_after_build=False,
        image_path=str(png),
        overwrite=True,
        component_positions=pos,
        min_sheet_size=(8.6, 6.2),
        verify=True,
    )


def main() -> int:
    from multisim_mcp import schematic_builder as sb
    sb._ce_amp_1_2_1_profile = _profile_dispatch
    targets = {"351": (NET_351, POS_351), "354": (NET_354, POS_354)}
    which = sys.argv[1:] or list(targets)
    results = {}
    for tag in which:
        net, pos = targets[tag]
        try:
            res = build(tag, net, pos)
            results[tag] = (res.get("layout_validation") or {}).get("status")
            print(tag, "layout", results[tag], "png", (OUT / f"circuit_{tag}.png").stat().st_size)
        except Exception as exc:  # noqa: BLE001
            results[tag] = {"error": repr(exc)}
            print(tag, "FAILED:", repr(exc))
    (OUT / "build_results.json").write_text(
        json.dumps(results, ensure_ascii=False, indent=1), encoding="utf-8")
    return 0


if __name__ == "__main__":
    sys.exit(main())
