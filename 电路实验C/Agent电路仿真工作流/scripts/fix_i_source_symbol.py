#!/usr/bin/env python3
"""Remove the baked-in drawing offset of the current-source symbol.

The component pack's ``sym_i.xml`` stores the current source's artwork at a
non-zero local offset (Transformer-M20/M21 = 288/387) while its pin connectors
sit at 0/0.  The schematic builder therefore draws the circle away from the
wire it routed.  This post-processor rebases the artwork (and its refdes /
value labels) onto the symbol origin so the symbol lands on its pins.

Run with the project 32-bit Python after build_book_34_schematics.py:
  & $env:MULTISIM_MCP_PYTHON scripts\\fix_i_source_symbol.py 341
"""
from __future__ import annotations

import sys
import xml.etree.ElementTree as ET
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
RUN = ROOT / "runs" / "exp_thevenin" / "schematics"

GRAPHICS = {
    "CIITSymbolBorderRect", "CODEllipseComp", "CODPolygonComp", "CODLineComp",
    "CIITPinSymbolComp", "CIITSymTextCompName", "CIITSymTextCompValue",
    "CIITSymTextCompLocation",
}
PIN_TEXT = {"CIITPinSymTextCompName", "CIITPinSymTextCompNumber",
            "CIITPinConnectorComp"}


def fix(tag: str) -> int:
    xml = RUN / f"circuit_{tag}.ms14.xml"
    root = ET.parse(xml).getroot()
    changed = 0
    for sym in root.iter("CIITSymbolComp"):
        name = sym.find(".//CIITSymTextCompName")
        refdes = (name.get("Output", "") if name is not None else "")
        if not refdes.upper().endswith("IS"):
            continue
        border = sym.find("./Objects/Item[@Class='CIITSymbolBorderRect']")
        if border is None or len(border) == 0:
            continue
        dx = float(border[0].get("Transformer-M20", "0"))
        dy = float(border[0].get("Transformer-M21", "0"))
        if dx == 0 and dy == 0:
            continue
        for item in sym.findall("./Objects/Item"):
            cls = item.get("Class")
            if cls not in GRAPHICS:
                continue
            node = item[0]
            node.set("Transformer-M20", f"{float(node.get('Transformer-M20', 0)) - dx:g}.")
            node.set("Transformer-M21", f"{float(node.get('Transformer-M21', 0)) - dy:g}.")
            changed += 1
        print(f"  {tag}: {refdes} artwork rebased by ({-dx:g}, {-dy:g})")
    if changed:
        root_bak = xml.with_suffix(".xml.orig")
        if not root_bak.exists():
            root_bak.write_bytes(xml.read_bytes())
        ET.ElementTree(root).write(xml, encoding="utf-8", xml_declaration=True)
    print(f"{tag}: {changed} items adjusted")
    return changed


if __name__ == "__main__":
    for t in sys.argv[1:] or ["341", "342", "346"]:
        fix(t)
