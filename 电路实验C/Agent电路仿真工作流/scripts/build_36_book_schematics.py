#!/usr/bin/env python3
"""按教材图 3-6-1 / 图 3-6-2 生成可编辑的 Multisim 原理图。

用法：
  . .\\scripts\\multisim-env.ps1
  & $env:MULTISIM_MCP_PYTHON scripts\\build_36_book_schematics.py [tag ...]

tag: 361（RC 串联电压三角形）、362（感性负载功率因数提高）
"""

from __future__ import annotations

import json
import sys
from pathlib import Path

from multisim_mcp import server

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / "runs" / "exp_36_book" / "schematics"
OUT.mkdir(parents=True, exist_ok=True)

AC = "DC 0 AC 220 0 SIN(0 311.127 50)"

NET_361 = f"""* 3.6 fig 3-6-1 RC series voltage triangle
V1 1 0 {AC}
R1 1 2 1936
C1 2 0 4.7u
.end
"""

NET_362 = f"""* 3.6 fig 3-6-2 power factor improvement
V1 1 0 {AC}
L1 1 2 2
R1 2 3 80
R2 3 0 230
C1 1 0 10u
.end
"""

POS_362 = {"V1": (63, 119), "C1": (180, 180), "L1": (330, 108),
           "R1": (620, 140), "R2": (620, 320), "0": (63, 380)}


def build(tag: str, netlist: str, positions: dict | None = None) -> dict:
    ms14 = OUT / f"circuit_{tag}.ms14"
    xml = Path(str(ms14) + ".xml")
    png = OUT / f"circuit_{tag}.png"
    for p in (ms14, xml, png):
        p.unlink(missing_ok=True)
    result = server._create_schematic_impl(
        netlist=netlist,
        output_ms14=str(ms14),
        probe_nets=[],
        include_experimental_probes=False,
        open_after_build=False,
        image_path=str(png),
        overwrite=True,
        component_positions=positions,
        min_sheet_size=(8.6, 6.2),
        verify=True,
    )
    sys.path.insert(0, str(Path(__file__).resolve().parent))
    from straighten_wires import straighten

    straighten(xml)

    from multisim_mcp.multisim_client import Ms14Codec

    Ms14Codec().encode(str(xml), str(ms14))
    server.client.new_circuit()
    server.client.open_circuit(str(ms14))
    server.client.get_circuit_image(str(png), 0)
    return result


def main() -> int:
    targets = {"361": NET_361, "362": NET_362}
    positions = {"362": POS_362}
    which = sys.argv[1:] or list(targets)
    results = {}
    for tag in which:
        try:
            res = build(tag, targets[tag], positions.get(tag))
            results[tag] = (res.get("layout_validation") or {}).get("status")
            print(tag, "layout", results[tag],
                  "png", (OUT / f"circuit_{tag}.png").stat().st_size)
        except Exception as exc:  # noqa: BLE001
            results[tag] = {"error": repr(exc)}
            print(tag, "FAILED:", repr(exc))
    (OUT / "build_results.json").write_text(
        json.dumps(results, ensure_ascii=False, indent=1), encoding="utf-8")
    return 0


if __name__ == "__main__":
    sys.exit(main())
