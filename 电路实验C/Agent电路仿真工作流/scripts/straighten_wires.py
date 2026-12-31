#!/usr/bin/env python3
"""Collapse detour wires into straight segments (schematic cosmetics only).

The builder's router sometimes walks a wire around a component's bounding box
even when a straight run between the two attachment points is collinear and
clear (it happens around the current source and around R2).  Replacing such a
wire's point list with its two endpoints keeps the net identical — same two
endpoints, same node — and only changes what is drawn.

Usage:
    python scripts/straighten_wires.py runs/exp_thevenin/schematics/circuit_341.ms14.xml
"""
from __future__ import annotations

import sys
import xml.etree.ElementTree as ET
from pathlib import Path


def straighten(xml_path: Path) -> int:
    root = ET.parse(xml_path).getroot()
    fixed = 0
    for item in root.iter("Item"):
        if item.get("Class") != "CIITLinkComp" or len(item) == 0:
            continue
        node = item[0]
        points = node.find("Points")
        if points is None:
            continue
        pts = points.findall("Item")
        if len(pts) <= 2:
            continue
        x0, y0 = float(pts[0].get("X")), float(pts[0].get("Y"))
        x1, y1 = float(pts[-1].get("X")), float(pts[-1].get("Y"))
        if abs(x0 - x1) > 0.01 and abs(y0 - y1) > 0.01:
            continue                      # genuine L bend, keep it
        for extra in pts[1:-1]:
            points.remove(extra)
        fixed += 1
        print(f"  link {item.get('ID')}: ({x0:g},{y0:g}) -> ({x1:g},{y1:g}) straightened")
    if fixed:
        ET.ElementTree(root).write(xml_path, encoding="utf-8", xml_declaration=True)
    return fixed


if __name__ == "__main__":
    for arg in sys.argv[1:]:
        print(arg, straighten(Path(arg)))
