#!/usr/bin/env python3
"""Build the editable Multisim schematics of textbook 3.7 (resonant circuits).

  图 3-7-4  RLC 串联谐振：XFG1(+) -> C(0.1uF) -> L(30mH) -> R(200Ω) -> 地
            XBP1 IN+ 接输入，OUT+ 接 R 两端（节点 3），IN-/OUT- 接地
  图 3-7-9  LC 并联谐振：XFG1(+) -> 节点1；L(4.7mH)+R0(10Ω) 与 C(0.01uF) 并联
            于 1-2 之间；R(200Ω) 由节点 2 接地；XBP1 OUT+ 接节点 2

The Bode plotter XBP1 (4-pin virtual instrument) is not part of the stock
component pack; its native templates were extracted from the licensed
NI sample ``Analog/SpeechFilter.ms14.xml`` (component XBP2) into
``runs/exp_resonance/xbp_pack`` and copied into the local pack as ``xbp4_*``.

Run:
  . .\\scripts\\multisim-env.ps1
  & $env:MULTISIM_MCP_PYTHON scripts\\build_book_37_schematics.py [374|379 ...]
"""

from __future__ import annotations

import copy
import json
import os
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / "runs" / "exp_resonance" / "schematics"
OUT.mkdir(parents=True, exist_ok=True)

os.environ.setdefault("MULTISIM_MCP_TEMPLATE_DIR", str(ROOT / ".runtime" / "component-pack-14.0"))
os.environ.setdefault("MULTISIM_MCP_EWD", str(ROOT / ".runtime" / "node" / "node_modules" / "electronics-workbench-decoder" / "dist" / "ewd.js"))
os.environ.setdefault("MULTISIM_MCP_EWE", str(ROOT / ".runtime" / "node" / "node_modules" / "electronics-workbench-decoder" / "dist" / "ewe.js"))
os.environ.setdefault("MULTISIM_MCP_WORKDIR", str(ROOT / ".runtime" / "work"))
sys.path.insert(0, str(ROOT / ".runtime" / "python32" / "Lib" / "site-packages"))
sys.path.insert(0, str(ROOT / "scripts"))

from multisim_mcp import server, schematic_builder as sb  # noqa: E402
from multisim_mcp.schematic_builder import ComponentDefinition, ComponentSpec  # noqa: E402
from resonance_routing import apply_clean_routing  # noqa: E402

# --------------------------------------------------------------------------- #
#  Register the 4-pin Bode plotter (pins: 1=IN+, 2=IN-, 3=OUT+, 4=OUT-)
# --------------------------------------------------------------------------- #
if "XBP4" not in sb.COMPONENT_DEFINITIONS:
    sb.COMPONENT_DEFINITIONS["XBP4"] = ComponentDefinition(
        "XBP4", "xbp4_element.xml", "sym_xbp4.xml",
        ("xbp4_port1.xml", "xbp4_port2.xml", "xbp4_port3.xml", "xbp4_port4.xml"),
        1053, 1017, 180, "virtual-instrument",
    )

# The stock XFG3 template was extracted from a mirrored placement in an NI
# sample (left pin "+", right pin "-").  Textbook 图 3-7-4 / 3-7-9 use the
# standard orientation (- COM + from left to right), so use the mirrored
# template sym_xfg3_tb.xml.
sb.COMPONENT_DEFINITIONS["XFG3"] = ComponentDefinition(
    "XFG3", "xfg3_element.xml", "sym_xfg3_tb.xml",
    ("xfg3_port1.xml", "xfg3_port2.xml", "xfg3_port3.xml"),
    1053, 1197, 180, "virtual-instrument-source",
)

EXTRA_SPECS: list[ComponentSpec] = []
_orig_parse = sb.parse_netlist


def _patched_parse(text: str):
    parsed = _orig_parse(text)
    parsed.components.extend(copy.deepcopy(EXTRA_SPECS))
    return parsed


sb.parse_netlist = _patched_parse
server.parse_netlist = _patched_parse


def _tidy_labels(root: ET.Element, tag: str = "") -> None:
    """Lift the inductor name label so the OUT+ wire does not strike it;
    for the parallel circuit also move the ground reference "0" above the bus."""
    for sym in root.iter("Item"):
        if sym.get("Class") != "CIITSymbolComp":
            continue
        sc = sym.find("./CIITSymbolComp")
        if sc is None:
            continue
        name = sc.find("./Objects/Item[@Class='CIITSymTextCompName']/CIITSymTextCompName")
        if name is None:
            continue
        if name.get("Output") in {"&ASCL1"}:
            name.set("Transformer-M21", "15.")
        if tag == "379" and name.get("Output") == "&ASC0":
            name.set("Transformer-M21", "-27.")


def _add_xbp_instrument_state(root: ET.Element, refdes: str, settings: dict[str, str]) -> None:
    """Append the native Bode plotter front-panel state (from the NI sample)."""
    instruments = None
    for el in root.iter():
        if el.tag == "InstrumentsData":
            instruments = el
            break
    if instruments is None:
        return
    template = ROOT / "runs" / "exp_resonance" / "xbp_pack" / "xbp4_instrument.xml"
    state = copy.deepcopy(ET.parse(template).getroot())
    circuit = root.find(".//CiCircuit")
    cname = ""
    if circuit is not None:
        cname = str(circuit.get("LocalName") or "")
        if cname.startswith("&ASC"):
            cname = cname[4:]
    state.set("CompLongName", f"&ASC{refdes}#1/{cname or 'Design1'}:")
    for element in state.findall(".//Element"):
        key = element.get("Key", "").removeprefix("&ASC")
        data = element.find("./CDataElement")
        if data is None:
            continue
        if key == "NI_EWB_HORZ_INITIAL_VALUE":
            data.set("Data", settings.get("horz_init", "1.e-003"))
        elif key == "NI_EWB_HORZ_FINAL_VALUE":
            data.set("Data", settings.get("horz_final", "1000000000."))
        elif key == "NI_EWB_RESOLUTION_POINTS":
            data.set("Data", settings.get("resolution", "100"))
        elif key == "NI_EWB_VERT_INITIAL_LIN_VALUE":
            data.set("Data", settings.get("vert_init", "0."))
        elif key == "NI_EWB_VERT_FINAL_LIN_VALUE":
            data.set("Data", settings.get("vert_final", "1."))
    instruments.append(state)


# --------------------------------------------------------------------------- #
#  Netlists + layouts (sheet coordinates in points)
# --------------------------------------------------------------------------- #
NET_374 = """* 3.7 RLC series resonance - fig 3-7-4
C1 1 2 0.1u
L1 2 3 30m
R1 3 0 200
XFG1 1 0 nc1 FGEN WAVE=SINE FREQ=2904 AMPLITUDE=1.414
.end
"""

NET_379 = """* 3.7 LC parallel resonance - fig 3-7-9
L1 1 3 4.7m
R0 3 2 10
C1 1 2 0.01u
R1 2 0 200
XFG1 1 0 nc1 FGEN WAVE=SINE FREQ=23442 AMPLITUDE=1
.end
"""

# positions are symbol-sheet origins (see schematic_builder placement override)
POS_374 = {
    "XBP1": (243, 84),
    "XFG1": (54, 270),
    "C1": (288, 198),
    "L1": (522, 198),
    "R1": (702, 225),
    "0": (234, 405),
}

POS_379 = {
    "XFG1": (54, 226),
    "L1": (315, 174),
    "R0": (459, 174),
    "C1": (306, 264),
    "R1": (477, 318),
    "XBP1": (738, 84),
    "0": (216, 420),
}


# --------------------------------------------------------------------------- #
#  Hand-planned, crossing-minimised orthogonal wiring
#  Each wire: (net, start, end, polyline).  Endpoints are ("pin", (x, y))
#  (a component pin coordinate) or ("J", (x, y)) (a junction dot).
# --------------------------------------------------------------------------- #
def _w(net, a, b, pts):
    return {"net": net, "a": a, "b": b, "pts": pts}


ROUTE_374 = {
    "junction_degrees": {(279, 252): 3, (632, 252): 3, (297, 392): 4, (765, 392): 3},
    "wires": [
        # net 1: XBP1 IN+ - C1.left - XFG1(+)
        _w("1", ("pin", (279, 138)), ("J", (279, 252)), [(279, 138), (279, 252)]),
        _w("1", ("pin", (333, 252)), ("J", (279, 252)), [(333, 252), (279, 252)]),
        _w("1", ("pin", (135, 324)), ("J", (279, 252)), [(135, 324), (135, 340), (279, 340), (279, 252)]),
        # net 2: C1.right - L1.left
        _w("2", ("pin", (378, 252)), ("pin", (558, 252)), [(378, 252), (558, 252)]),
        # net 3: L1.right - R1.top - XBP1 OUT+ (upper route above L1)
        _w("3", ("pin", (603, 252)), ("J", (632, 252)), [(603, 252), (632, 252)]),
        _w("3", ("pin", (765, 261)), ("J", (632, 252)), [(765, 261), (765, 252), (632, 252)]),
        _w("3", ("pin", (324, 138)), ("J", (632, 252)), [(324, 138), (324, 175), (632, 175), (632, 252)]),
        # net 0: ground bus at y = 392, XBP1 OUT- loops around the right side
        _w("0", ("pin", (297, 138)), ("J", (297, 392)), [(297, 138), (297, 392)]),
        _w("0", ("pin", (297, 459)), ("J", (297, 392)), [(297, 459), (297, 392)]),
        _w("0", ("pin", (117, 324)), ("J", (297, 392)), [(117, 324), (117, 392), (297, 392)]),
        _w("0", ("J", (297, 392)), ("J", (765, 392)), [(297, 392), (765, 392)]),
        _w("0", ("pin", (765, 306)), ("J", (765, 392)), [(765, 306), (765, 392)]),
        _w("0", ("pin", (342, 138)), ("J", (765, 392)),
           [(342, 138), (342, 148), (880, 148), (880, 392), (765, 392)]),
    ],
    "labels": {"0": (252, 404), "1": (300, 240), "2": (450, 240), "3": (650, 240)},
}

ROUTE_379 = {
    "junction_degrees": {(306, 228): 3, (306, 318): 3, (540, 318): 4,
                         (279, 444): 3, (540, 444): 3, (792, 444): 3},
    "wires": [
        # net 1: node 1 trunk x = 306; IN+ sense wire along the top; XFG1(+)
        _w("1", ("pin", (774, 138)), ("J", (306, 228)), [(774, 138), (774, 152), (306, 152), (306, 228)]),
        _w("1", ("pin", (351, 228)), ("J", (306, 228)), [(351, 228), (306, 228)]),
        _w("1", ("J", (306, 228)), ("J", (306, 318)), [(306, 228), (306, 318)]),
        _w("1", ("pin", (351, 318)), ("J", (306, 318)), [(351, 318), (306, 318)]),
        _w("1", ("pin", (135, 280)), ("J", (306, 318)), [(135, 280), (135, 318), (306, 318)]),
        # net 2: L1 - R0
        _w("2", ("pin", (396, 228)), ("pin", (495, 228)), [(396, 228), (495, 228)]),
        # net 3: node 2 at (540, 318): R0 - R1 - C1 - XBP1 OUT+
        _w("3", ("pin", (540, 228)), ("J", (540, 318)), [(540, 228), (540, 318)]),
        _w("3", ("pin", (540, 354)), ("J", (540, 318)), [(540, 354), (540, 318)]),
        _w("3", ("pin", (396, 318)), ("J", (540, 318)), [(396, 318), (540, 318)]),
        _w("3", ("pin", (819, 138)), ("J", (540, 318)), [(819, 138), (819, 318), (540, 318)]),
        # net 0: ground bus at y = 444
        _w("0", ("pin", (117, 280)), ("J", (279, 444)), [(117, 280), (117, 444), (279, 444)]),
        _w("0", ("pin", (279, 474)), ("J", (279, 444)), [(279, 474), (279, 444)]),
        _w("0", ("J", (279, 444)), ("J", (540, 444)), [(279, 444), (540, 444)]),
        _w("0", ("pin", (540, 399)), ("J", (540, 444)), [(540, 399), (540, 444)]),
        _w("0", ("J", (540, 444)), ("J", (792, 444)), [(540, 444), (792, 444)]),
        _w("0", ("pin", (792, 138)), ("J", (792, 444)), [(792, 138), (792, 444)]),
        _w("0", ("pin", (837, 138)), ("J", (792, 444)), [(837, 138), (837, 444), (792, 444)]),
    ],
    "labels": {"0": (250, 456), "1": (312, 214), "2": (545, 304), "3": (468, 304)},
}

TARGETS = {
    "374": {
        "net": NET_374, "pos": POS_374,
        "xbp_nodes": ["1", "0", "3", "0"], "route": ROUTE_374,
        "xbp_settings": {"horz_init": "1000.", "horz_final": "10000.", "resolution": "1000",
                         "vert_init": "0.", "vert_final": "1."},
    },
    "379": {
        "net": NET_379, "pos": POS_379,
        "xbp_nodes": ["1", "0", "2", "0"], "route": ROUTE_379,
        "xbp_settings": {"horz_init": "1.", "horz_final": "1000000000.", "resolution": "100",
                         "vert_init": "0.", "vert_final": "1."},
    },
}


def _profile_dispatch(specs):
    parts = {s.refdes.upper(): (s.kind, [n.lower() for n in s.nodes])
             for s in specs if s.kind != "GND"}
    refs = set(parts)
    if refs == {"C1", "L1", "R1", "XFG1", "XBP1"}:
        return {"positions": POS_374, "vertical": {"R1"}, "vertical_c": set()}
    if refs == {"L1", "R0", "C1", "R1", "XFG1", "XBP1"}:
        return {"positions": POS_379, "vertical": {"R1"}, "vertical_c": set()}
    return None


def build(tag: str) -> dict:
    target = TARGETS[tag]
    ms14 = OUT / f"circuit_{tag}.ms14"
    xml = Path(str(ms14) + ".xml")
    png = OUT / f"circuit_{tag}.png"
    for p in (ms14, xml, png):
        p.unlink(missing_ok=True)
    EXTRA_SPECS[:] = [
        ComponentSpec(kind="XBP4", refdes="XBP1", nodes=target["xbp_nodes"], model="BODE")
    ]
    result = server._create_schematic_impl(
        netlist=target["net"],
        output_ms14=str(ms14),
        probe_nets=[],
        include_experimental_probes=False,
        open_after_build=False,
        image_path=None,
        overwrite=True,
        component_positions=target["pos"],
        min_sheet_size=(8.6, 6.2),
        verify=False,
    )
    # post-process: replace the auto-routed star wiring with clean hand-planned
    # orthogonal wires, then inject Bode plotter instrument state
    apply_clean_routing(xml, target["route"], sb)
    tree = ET.parse(xml)
    root = tree.getroot()
    _tidy_labels(root, tag)
    _add_xbp_instrument_state(root, "XBP1", target["xbp_settings"])
    tree.write(xml, encoding="utf-8", xml_declaration=True)

    from multisim_mcp.multisim_client import Ms14Codec
    Ms14Codec().encode(str(xml), str(ms14))
    screenshot = server.client.new_circuit()
    server.client.open_circuit(str(ms14))
    server.client.get_circuit_image(str(png), 0)
    return {"result_keys": sorted(result.keys()), "layout": result.get("layout_validation"),
            "build": {k: v for k, v in (result.get("build") or {}).items() if k != "placements"}}


def main() -> int:
    sb._ce_amp_1_2_1_profile = _profile_dispatch
    which = sys.argv[1:] or list(TARGETS)
    results = {}
    for tag in which:
        try:
            res = build(tag)
            results[tag] = {
                "layout": (res.get("layout") or {}).get("status"),
                "png_bytes": (OUT / f"circuit_{tag}.png").stat().st_size,
            }
            print(tag, "OK", results[tag])
        except Exception as exc:  # noqa: BLE001
            import traceback
            traceback.print_exc()
            results[tag] = {"error": repr(exc)}
            print(tag, "FAILED:", repr(exc))
    (OUT / "build_results.json").write_text(
        json.dumps(results, ensure_ascii=False, indent=1), encoding="utf-8")
    return 0


if __name__ == "__main__":
    sys.exit(main())
