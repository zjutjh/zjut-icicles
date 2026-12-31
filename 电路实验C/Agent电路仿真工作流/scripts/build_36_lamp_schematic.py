#!/usr/bin/env python3
"""按教材图 3-6-1 生成带虚拟白炽灯的原理图（灯泡符号，不用等效电阻）。

用本地 Multisim 样例提取的虚拟白炽灯模板（kind=LAMP）建图；
电路：V1(220 Vrms/50 Hz) - LAMP1(白炽灯) - C1(4.7 uF) - 地。
"""

from __future__ import annotations

import sys
from pathlib import Path

GFX = Path(__file__).resolve().parents[1]

import multisim_mcp.schematic_builder as sb
from multisim_mcp import server

sb.COMPONENT_DEFINITIONS["LAMP"] = sb.ComponentDefinition(
    "LAMP",
    "lamp_element.xml",
    "sym_lamp.xml",
    ("lamp_port1.xml", "lamp_port2.xml"),
    306,
    189,
    135,
    "",
)

_orig_parse = sb.parse_netlist


def parse_with_lamp(netlist: str):
    lamp_lines = []
    kept = []
    for line in netlist.splitlines():
        text = line.strip()
        if text.upper().startswith("LAMP") and not text.startswith("*"):
            lamp_lines.append(text)
        else:
            kept.append(line)
    parsed = _orig_parse("\n".join(kept))
    for line in lamp_lines:
        parts = line.split()
        parsed.components.append(
            sb.ComponentSpec(kind="LAMP", refdes=parts[0],
                             nodes=[parts[1], parts[2]])
        )
    return parsed


sb.parse_netlist = parse_with_lamp

OUT = GFX / "runs" / "exp_36_book" / "schematics"
OUT.mkdir(parents=True, exist_ok=True)

NET_361 = """* 3.6 fig 3-6-1 lamp
V1 1 0 DC 0 AC 220 0 SIN(0 311.127 50)
LAMP1 1 2
C1 2 0 4.7u
.end
"""

POS_361 = {"V1": (63, 119), "LAMP1": (315, 108), "C1": (600, 120), "0": (72, 185)}
POS_362 = {"V1": (63, 119), "LAMP1": (270, 108), "LAMP2": (450, 108),
           "C1": (600, 120), "0": (72, 185)}


def main() -> int:
    tag = sys.argv[1] if len(sys.argv) > 1 else "361lamp"
    netlist = NET_361
    positions = POS_361
    if tag.endswith("2"):
        netlist = """* 3.6 two lamps in parallel
V1 1 0 DC 0 AC 220 0 SIN(0 311.127 50)
LAMP1 1 2
LAMP2 1 2
C1 2 0 4.7u
.end
"""
        positions = POS_362
    ms14 = OUT / f"circuit_{tag}.ms14"
    xml = Path(str(ms14) + ".xml")
    png = OUT / f"circuit_{tag}.png"
    for p in (ms14, xml, png):
        p.unlink(missing_ok=True)
    res = sb.build_schematic(
        netlist,
        xml,
        probe_nets=[],
        component_positions=positions,
        min_sheet_size=(8.6, 6.2),
    )
    from multisim_mcp.multisim_client import Ms14Codec

    Ms14Codec().encode(str(xml), str(ms14))
    server.client.new_circuit()
    server.client.open_circuit(str(ms14))
    server.client.get_circuit_image(str(png), 0)
    print("layout:", (res.get("layout_validation") or {}).get("status"))
    print("png:", png.stat().st_size)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
