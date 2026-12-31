#!/usr/bin/env python3
"""Add design-level free-text labels to a Multisim .ms14 XML and encode it.

Multisim stores visible free text as CODTextComp items under the design-level
CODComposite/Objects container. The schematic builder does not emit them, so
this post-processor clones the attribute set used by the licensed samples and
inserts one item per label. Electrical connectivity is untouched.

Usage:
    .runtime\\python32\\python.exe scripts\\add_schematic_text.py \
        --xml circuit.ms14.xml --out-ms14 circuit_textbook.ms14 \
        --labels-json labels.json
"""

from __future__ import annotations

import argparse
import copy
import json
import re
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

TEXT_ATTRS = {
    "Class": "CODTextComp",
    "instID": "0",
    "Stretchable": "1",
    "Moveable": "1",
    "LabelSelectable": "1",
    "Selectable": "1",
    "LockedPenColor": "0",
    "LockedBrushColor": "0",
    "Layer": "26",
    "PenColor": "0",
    "FgColor": "0",
    "BgColor": "0",
    "Font-Height": "7",
    "Font-Width": "0",
    "Font-Escapement": "0",
    "Font-Orientation": "0",
    "Font-Weight": "400",
    "Font-Italic": "0",
    "Font-Underline": "0",
    "Font-StrikeOut": "0",
    "Font-CharSet": "0",
    "Font-OutPrecision": "3",
    "Font-ClipPrecision": "2",
    "Font-Quality": "1",
    "Font-PitchAndFamily": "34",
    "Font-FaceName": "&ASCArial",
    "Transformer-M00": "1.",
    "Transformer-M01": "0.",
    "Transformer-M10": "0.",
    "Transformer-M11": "1.",
    "Hidden": "0",
    "HorizontalAlign": "0",
    "VerticalAlign": "0",
    "KeepCurrentFont": "0",
}


def _design_objects(root: ET.Element) -> ET.Element:
    """Return the design-level CODComposite/Objects container."""
    parents = {child: parent for parent in root.iter() for child in parent}
    for composite in root.iter("CODComposite"):
        parent = parents.get(composite)
        if parent is not None and parent.tag == "Components":
            objects = composite.find("Objects")
            if objects is None:
                raise ValueError("design CODComposite has no Objects container")
            return objects
    raise ValueError("design-level CODComposite/Objects not found")


def _max_id(root: ET.Element) -> int:
    best = 0
    for elem in root.iter():
        for key in ("CiID", "ID"):
            value = elem.get(key)
            if value and value.isdigit():
                best = max(best, int(value))
    return best


def add_labels(xml_path: Path, out_ms14: Path, labels: list[dict]) -> dict:
    tree = ET.parse(xml_path)
    root = tree.getroot()
    objects = _design_objects(root)
    next_id = _max_id(root) + 1
    inserted = []
    for label in labels:
        text = str(label["text"])
        x = float(label["x"])
        y = float(label["y"])
        size = int(label.get("size", 7))
        weight = int(label.get("weight", 400))
        item = ET.Element("Item", {"ID": str(next_id), "Class": "CODTextComp"})
        attrs = dict(TEXT_ATTRS)
        attrs["Output"] = "&ASC" + text
        attrs["Font-Height"] = str(size)
        attrs["Font-Weight"] = str(weight)
        attrs["Transformer-M20"] = f"{x:g}."
        attrs["Transformer-M21"] = f"{y:g}."
        item.append(ET.Element("CODTextComp", attrs))
        objects.append(item)
        inserted.append({"id": next_id, "text": text, "x": x, "y": y, "size": size, "weight": weight})
        next_id += 1

    tmp_xml = out_ms14.with_suffix(".ms14.xml")
    tree.write(tmp_xml, encoding="utf-8", xml_declaration=True)

    from multisim_mcp.multisim_client import Ms14Codec

    Ms14Codec().encode(str(tmp_xml), str(out_ms14))
    return {
        "xml": str(tmp_xml),
        "ms14": str(out_ms14),
        "labels": inserted,
        "bytes": out_ms14.stat().st_size,
    }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--xml", required=True)
    parser.add_argument("--out-ms14", required=True)
    parser.add_argument("--labels-json", required=True)
    args = parser.parse_args()

    labels = json.loads(Path(args.labels_json).read_text(encoding="utf-8"))
    result = add_labels(Path(args.xml), Path(args.out_ms14), labels)
    print(json.dumps(result, ensure_ascii=False, indent=2))
    return 0


if __name__ == "__main__":
    sys.exit(main())
