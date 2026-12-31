#!/usr/bin/env python3
"""Build the editable Multisim schematics of textbook 3.4.

Figures: 图 3-4-1 (measure Uoc/Isc), 图 3-4-2 (DC sweep of the one-port),
图 3-4-4 (Thevenin equivalent) and 图 3-4-6 (R5 parameter sweep).

Layout mirrors the book: R4 and Us along the top branch, R1 / R2 on the
middle row, the current source Is vertical in the centre, R3 along the bottom
row, the a-b port at the right.

Run:
  . .\\scripts\\multisim-env.ps1
  & $env:MULTISIM_MCP_PYTHON scripts\\build_book_34_schematics.py
"""

from __future__ import annotations

import json
import os
import sys
from pathlib import Path

from multisim_mcp import schematic_builder as sb
from multisim_mcp import server

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / "runs" / "exp_thevenin" / "schematics"
OUT.mkdir(parents=True, exist_ok=True)

# ---------------------------------------------------------------- netlists ---
NET_341 = """* 3.4 Thevenin - fig 3-4-1
R4 n1 n2 10
Vus na n2 DC 12
R1 n1 n4 330
R2 n4 na 510
Is 0 n4 DC 0.01
R3 n1 0 510
.end
"""

NET_342 = """* 3.4 Thevenin - fig 3-4-2
R4 n1 n2 10
Vus na n2 DC 12
R1 n1 n4 330
R2 n4 na 510
Is 0 n4 DC 0.01
R3 n1 0 510
V1 na 0 DC 0
.end
"""

NET_344 = """* 3.4 Thevenin equivalent - fig 3-4-4
Vth na x DC 16.998
Req x nb 519.88
.end
"""

NET_346 = """* 3.4 maximum power - fig 3-4-6
R4 n1 n2 10
Vus na n2 DC 20
R1 n1 n4 330
R2 n4 na 510
Is 0 n4 DC 0.01
R3 n1 0 510
R5 na 0 520
.end
"""

# ------------------------------------------------------------------ layout ---
BASE = {
    "R4": (330, 120),
    "Vus": (620, 120),
    "R1": (330, 330),
    "R2": (620, 330),
    "Is": (500, 470),
    "R3": (330, 600),
    "0": (500, 700),
}
BASE_VERTICAL = {"Vus"}          # the source is drawn horizontally, as in the book
if os.environ.get("IS_VERTICAL") == "1":
    BASE_VERTICAL.add("Is")

PROFILES: dict[str, dict] = {
    "341": {"positions": dict(BASE), "vertical": set(BASE_VERTICAL)},
    "342": {"positions": {**BASE, "V1": (680, 470)},
            "vertical": set(BASE_VERTICAL)},
    "346": {"positions": {**BASE, "R5": (680, 470)},
            "vertical": set(BASE_VERTICAL) | {"R5"}},
    "344": {"positions": {"Vth": (400, 260), "Req": (400, 500)},
            "vertical": {"Req"}},
}

LABELS = {
    "341": [("a", 715, 370), ("b", 545, 650)],
    "342": [("a", 715, 370), ("b", 545, 650)],
    "346": [("a", 715, 350), ("b", 545, 650)],
    "344": [("a", 430, 250), ("b", 430, 545)],
}


def _profile_dispatch(specs):
    parts = {s.refdes.upper(): (s.kind, s.nodes) for s in specs if s.kind != "GND"}
    refs = set(parts)
    if refs == {"R4", "VUS", "R1", "R2", "IS", "R3"}:
        return PROFILES["341"]
    if refs == {"R4", "VUS", "R1", "R2", "IS", "R3", "V1"}:
        return PROFILES["342"]
    if refs == {"VTH", "REQ"}:
        return PROFILES["344"]
    if refs == {"R4", "VUS", "R1", "R2", "IS", "R3", "R5"}:
        return PROFILES["346"]
    return None


def build(tag: str, netlist: str) -> dict:
    ms14 = OUT / f"circuit_{tag}.ms14"
    png = OUT / f"circuit_{tag}.png"
    xml = Path(str(ms14) + ".xml")
    layout = OUT / f"circuit_{tag}.layout-validation.json"
    for p in (ms14, png, xml, layout):
        if p.exists():
            p.unlink()
    res = server._create_schematic_impl(
        netlist=netlist,
        output_ms14=str(ms14),
        probe_nets=[],
        include_experimental_probes=False,
        open_after_build=False,
        image_path=str(png),
        overwrite=True,
        component_positions=None,
        min_sheet_size=(8.6, 6.2),
        verify=True,
    )
    sys.path.insert(0, str(Path(__file__).resolve().parent))
    # Collapse the router's detours around components into straight runs.
    from straighten_wires import straighten

    straighten(xml)
    # Add the book's terminal letters (a / b) as design-level text and
    # re-export the image so the figure matches 图 3-4-1 / 3-4-2 / 3-4-4 / 3-4-6.
    labels = LABELS.get(tag) or []
    if labels:
        from add_schematic_text import add_labels

        add_labels(xml, ms14, [{"text": t, "x": x, "y": y, "size": 8}
                               for t, x, y in labels])
        server.client.open_circuit(str(ms14))
        server.client.get_circuit_image(str(png), 0)
    return res


def main() -> int:
    sb._ce_amp_1_2_1_profile = _profile_dispatch
    results = {}
    for tag, net in (("341", NET_341), ("342", NET_342),
                     ("346", NET_346), ("344", NET_344)):
        try:
            res = build(tag, net)
            results[tag] = {k: v for k, v in res.items() if k != "build"}
            print(tag, "ok  layout=",
                  (res.get("layout_validation") or {}).get("status"),
                  "components=", len(res.get("verification", {}).get("components") or []))
        except Exception as exc:
            print(tag, "FAILED:", repr(exc))
            results[tag] = {"error": repr(exc)}
    (OUT / "build_results.json").write_text(
        json.dumps(results, ensure_ascii=False, indent=1), encoding="utf-8")
    return 0


if __name__ == "__main__":
    sys.exit(main())
