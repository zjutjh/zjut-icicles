#!/usr/bin/env python3
"""Fix the Q1 model text in a Multisim .ms14 XML.

Two problems are repaired:

1. The QNPN carrier keeps a 2N3904 CiModel whose parameters use `+`
   continuation markers. Multisim flattens the text and fails the SPICE
   netlist check with "Expected ')' in function npn".
2. The CiModel LocalName is `2N3904__BJT_NPN__1`; the .MODEL name inside the
   text must match it. Writing `.MODEL Q2N2222 ...` leaves a name mismatch.

The script rewrites the model body to a single-line Q2N2222 NPN parameter set,
keeps the LocalName as the .MODEL name, and optionally strips the free-text
labels added by add_schematic_text.py so the result can be tested without text.
"""

from __future__ import annotations

import argparse
import json
import re
import xml.etree.ElementTree as ET
from pathlib import Path

MODEL_PARAMS = (
    "NPN(IS=14.34f XTI=3 EG=1.11 VAF=74.03 BF=255.9 NE=1.307 "
    "ISE=14.34f IKF=0.2847 XTB=1.5 BR=6.092 NC=2 ISC=0 IKR=0 RC=1 CJC=7.306p "
    "MJC=0.3416 VJC=0.75 FC=0.5 CJE=22.01p MJE=0.377 VJE=0.75 TR=46.91n "
    "TF=411.1p ITF=0.6 VTF=1.7 XTF=3 RB=10)"
)

OLD_MODEL = re.compile(
    r"&amp;ASC\.MODEL\s+(2N3904(?:__BJT_NPN__1)?)\s+NPN\(([^)]*)\)",
    re.IGNORECASE,
)

# The builder inlines ".model ... NPN(...)" into the Q element template:
#   q%p %tC %tB %tE qmdl%p .model qmdl%p NPN(...)
# Multisim's schematic SPICE checker misparses that inline card. The working
# patched-05 project uses "q%p %tC %tB %tE %m %S0" and keeps the model body in
# CiModel, so use the same form here.
OLD_TEMPLATE = re.compile(
    r"&amp;ASCq%p %tC %tB %tE qmdl%p \.model qmdl%p NPN\([^)]*\)\s*"
)

TEXT_LABELS = {
    "555 Astable Multivibrator",
    "Common-Emitter Amplifier (Fig. 1.2.1)",
    "VCC", "VIN", "VB", "VC", "VE", "VOUT", "DIS", "THR", "OUT", "CTRL", "GND",
    "Q1: 2N2222",
}


def _strip_text(root: ET.Element) -> int:
    parents = {child: parent for parent in root.iter() for child in parent}
    removed = 0
    for item in list(root.iter("Item")):
        if item.get("Class") != "CODTextComp":
            continue
        child = item.find("CODTextComp")
        if child is None:
            continue
        text = (child.get("Output") or "").replace("&ASC", "")
        if text in TEXT_LABELS:
            parent = parents.get(item)
            if parent is not None:
                parent.remove(item)
                removed += 1
    return removed


def fix(xml_path: Path, out_ms14: Path, strip_labels: bool) -> dict:
    tree = ET.parse(xml_path)
    root = tree.getroot()
    removed = _strip_text(root) if strip_labels else 0
    serialized = ET.tostring(root, encoding="unicode")
    # ElementTree escapes attribute text; the model regex expects &amp;ASC.
    serialized, model_count = OLD_MODEL.subn(
        lambda m: "&amp;ASC.MODEL 2N3904__BJT_NPN__1 " + MODEL_PARAMS,
        serialized,
    )
    serialized, template_count = OLD_TEMPLATE.subn(
        "&amp;ASCq%p %tC %tB %tE %m %S0", serialized
    )
    serialized, label_count = re.subn(
        r'Output="&amp;ASC2N3904"', 'Output="&amp;ASCQ2N2222"', serialized
    )
    out_xml = out_ms14.with_suffix(".ms14.xml")
    out_xml.write_text(serialized, encoding="utf-8", newline="\n")

    from multisim_mcp.multisim_client import Ms14Codec

    Ms14Codec().encode(str(out_xml), str(out_ms14))
    plus_lines = sum(
        1 for line in serialized.splitlines()
        if "2N3904__BJT_NPN__1" in line and "NPN(" in line and "+" in line
    )
    return {
        "xml": str(out_xml),
        "ms14": str(out_ms14),
        "model_replacements": model_count,
        "template_replacements": template_count,
        "label_replacements": label_count,
        "stripped_text_items": removed,
        "model_lines_with_plus": plus_lines,
        "bytes": out_ms14.stat().st_size,
    }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--xml", required=True)
    parser.add_argument("--out-ms14", required=True)
    parser.add_argument("--strip-labels", action="store_true")
    args = parser.parse_args()
    print(json.dumps(
        fix(Path(args.xml), Path(args.out_ms14), args.strip_labels),
        ensure_ascii=False, indent=2,
    ))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
