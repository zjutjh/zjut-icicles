#!/usr/bin/env python3
"""Rewrite the generic 1N4001GP diode carrier as a 1N4007 (textbook Fig. 3-3-2).

The local component pack only ships the vendor 1N4001GP carrier. The textbook
step (5) asks for a 1N4007, so this script replaces the model name, display
name and model body with the standard 1N4007 SPICE parameters used for the
simulation runs (see scripts/run_book_33.py).
"""

from __future__ import annotations

import argparse
import json
import re
import xml.etree.ElementTree as ET
from pathlib import Path

MODEL_PARAMS = (
    "D(IS=7.027e-9 N=1.808 RS=0.0366 CJO=2.5e-11 M=0.3966 VJ=0.4643 TT=5.7e-6)"
)

OLD_MODEL = re.compile(
    r"&amp;ASC\.MODEL\s+(D1N4007(?:__DIODE__\d+)?)\s+D\s*\([^)]*\)",
    re.IGNORECASE | re.DOTALL,
)


def fix(xml_path: Path, out_ms14: Path) -> dict:
    tree = ET.parse(xml_path)
    serialized = ET.tostring(tree.getroot(), encoding="unicode")

    serialized = serialized.replace("&amp;ASCD1N4001GP", "&amp;ASCD1N4007")
    serialized = serialized.replace("&amp;ASC1N4001GP", "&amp;ASC1N4007")
    serialized = serialized.replace("1N4001GP", "1N4007")
    serialized, model_count = OLD_MODEL.subn(
        lambda m: "&amp;ASC.MODEL " + m.group(1) + " " + MODEL_PARAMS,
        serialized,
    )

    out_xml = out_ms14.with_suffix(".ms14.xml")
    out_xml.write_text(serialized, encoding="utf-8", newline="\n")

    from multisim_mcp.multisim_client import Ms14Codec

    Ms14Codec().encode(str(out_xml), str(out_ms14))
    return {
        "xml": str(out_xml),
        "ms14": str(out_ms14),
        "model_replacements": model_count,
        "leftover_1N4001GP": serialized.count("1N4001GP"),
        "bytes": out_ms14.stat().st_size,
    }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--xml", required=True)
    parser.add_argument("--out-ms14", required=True)
    args = parser.parse_args()
    print(json.dumps(fix(Path(args.xml), Path(args.out_ms14)),
                     ensure_ascii=False, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
