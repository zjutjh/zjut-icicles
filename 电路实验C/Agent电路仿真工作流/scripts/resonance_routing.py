#!/usr/bin/env python3
"""Replace the auto-routed wires of the 3.7 schematics with clean orthogonal wires.

The stock schematic_builder routes every multi-pin net to a single star
junction, which produces the tangled wiring typical of dense custom layouts.
For the two small 3.7 textbook circuits we know every pin coordinate, so we
rewrite the wire / junction section of the generated .ms14 XML with explicit,
spacing-friendly Manhattan routes and real junction dots at every T node.
"""

from __future__ import annotations

import copy
import uuid
import xml.etree.ElementTree as ET
from collections import defaultdict, deque
from pathlib import Path


class _Ids:
    def __init__(self, start: int):
        self._n = start

    def next_id(self) -> str:
        value = str(self._n)
        self._n += 1
        return value

    def next_guid(self) -> str:
        return "{" + str(uuid.uuid4()).upper() + "}"


def _find_parent(root: ET.Element):
    return {child: parent for parent in root.iter() for child in parent}


def apply_clean_routing(xml_path: Path, spec: dict, sb) -> None:
    tree = ET.parse(xml_path)
    root = tree.getroot()
    parents = _find_parent(root)

    # ---------------------------------------------------------------- find ---
    objects = None
    refs = None
    elements = None
    for el in root.iter():
        if el.tag == "Objects" and objects is None:
            objects = el
        elif el.tag == "ReferencedComponents" and refs is None:
            refs = el
        elif el.tag == "Elements" and elements is None:
            elements = el
    if objects is None or refs is None:
        raise RuntimeError("COD composite containers not found")

    connector_ids = {it.get("ID") for it in root.iter("Item")
                     if it.get("Class") == "CIITPinConnectorComp" and it.get("ID")}
    # full CODPinComp items live in ReferencedComponents
    refs_items = {it.get("ID"): it for it in refs.findall("./Item") if it.get("ID")}
    extpin_by_coord: dict[tuple[int, int], str] = {}
    for pid, item in refs_items.items():
        pin = item.find("./CODPinComp")
        if pin is None or pin.get("CenterX") is None:
            continue
        target = pin.find("./ConnectList/Item")
        if target is None or target.get("ID") not in connector_ids:
            continue
        key = (round(float(pin.get("CenterX"))), round(float(pin.get("CenterY"))))
        if key in extpin_by_coord:
            raise RuntimeError(f"duplicate pin coordinate {key}")
        extpin_by_coord[key] = pid

    # node name -> (CiNode outer CiID, node text outer ID)
    node_ciid_by_name: dict[str, str] = {}
    for it in elements.findall("./Item"):
        if it.get("Class") == "CiNode":
            cn = it.find("./CiNode")
            if cn is not None:
                node_ciid_by_name[cn.get("LocalName", "").removeprefix("&ASC")] = it.get("CiID")

    old_wires = [it for it in objects.findall("./Item")
                 if it.get("Class") == "CIITLinkComp" and it.find("./CIITLinkComp") is not None]
    old_wire_ids = {it.get("ID") for it in old_wires}
    old_owner_items = [it for it in objects.findall("./Item") if it.get("Class") == "CODPinComp"]
    old_owner_ids = {it.get("ID") for it in old_owner_items}
    old_member_ids: set[str] = set()
    for owner in old_owner_items:
        for ref in owner.findall("./CODPinComp/ConnectList/Item"):
            if ref.get("ID"):
                old_member_ids.add(ref.get("ID"))

    net_node_text: dict[str, str] = {}
    net_node_ciid: dict[str, str] = {}
    node_ciid_to_name = {v: k for k, v in node_ciid_by_name.items()}
    for wire in old_wires:
        link = wire.find("./CIITLinkComp")
        node = link.get("Node")
        name = node_ciid_to_name.get(node)
        if name is not None:
            net_node_ciid[name] = node
            net_node_text[name] = link.get("NodeText")

    node_text_by_id = {it.get("ID"): it for it in objects.findall("./Item")
                       if it.get("Class") == "CODNodeTextComp"}

    # max numeric id already in use
    max_id = 0
    for el in root.iter():
        for key in ("ID", "CiID"):
            val = el.get(key)
            if val and val.isdigit():
                max_id = max(max_id, int(val))
    ids = _Ids(max_id + 1000)

    # -------------------------------------------------------------- delete ---
    for wire in old_wires:
        objects.remove(wire)
    for owner in old_owner_items:
        objects.remove(owner)
    drop_ids = old_wire_ids | old_owner_ids | old_member_ids
    for item in list(refs.findall("./Item")):
        if item.get("ID") in drop_ids:
            refs.remove(item)

    # ------------------------------------------------------------ helpers ----
    def make_wire(net: str, connect1: str, connect2: str, pts: list[tuple[float, float]]) -> str:
        wire_item = sb._wire_item(True)
        sb._remap_subtree(wire_item, ids)
        wire = wire_item.find("./CIITLinkComp")
        wire.set("Connect1", connect1)
        wire.set("Connect2", connect2)
        wire.set("Node", net_node_ciid[net])
        wire.set("NodeText", net_node_text[net])
        points = wire.find("./Points")
        for child in list(points):
            points.remove(child)
        for px, py in pts:
            points.append(ET.Element("Item", {"X": f"{px:g}", "Y": f"{py:g}"}))
        modifier = wire.find("./ElectricalObject/ModifierInfo/Element")
        value_item = modifier.find("./Item")
        if net == "0":
            modifier.set("NetModifier", "&ASCNI_EWB_NET_AUTONAMED")
            value_item.set("Value", "")
        else:
            modifier.set("NetModifier", "&ASCNI_EWB_NET_NAME")
            value_item.set("Value", f"&ASC{net}")
        objects.append(wire_item)
        sb._add_placeholder(refs, wire_item)
        return wire_item.get("ID")

    # ------------------------------------------------------------- create ----
    junctions: dict[tuple[int, int], deque] = {}
    wire_ids_by_net: dict[str, list[str]] = defaultdict(list)
    for coord, degree in spec["junction_degrees"].items():
        key = (round(coord[0]), round(coord[1]))
        owner_item, members = sb._make_junction_pins(refs, key[0], key[1], int(degree), ids)
        objects.append(owner_item)
        junctions[key] = deque(members)

    for entry in spec["wires"]:
        net = entry["net"]
        kinds = []
        connect_ids = []
        for end in ("a", "b"):
            kind, coord = entry[end]
            key = (round(coord[0]), round(coord[1]))
            if kind == "pin":
                if key not in extpin_by_coord:
                    raise KeyError(f"net {net}: no component pin at {key}; known pins sample {list(extpin_by_coord)[:8]}")
                connect_ids.append(extpin_by_coord[key])
            elif kind == "J":
                if not junctions[key]:
                    raise RuntimeError(f"net {net}: junction {key} has unused/insufficient pins")
                connect_ids.append(junctions[key].popleft())
            else:
                raise ValueError(kind)
            kinds.append(kind)
        pts = [(float(x), float(y)) for x, y in entry["pts"]]
        # geometric sanity: endpoints match the declared pin/junction points
        for coord, pt in ((entry["a"][1], pts[0]), (entry["b"][1], pts[-1])):
            if (round(coord[0]), round(coord[1])) != (round(pt[0]), round(pt[1])):
                raise ValueError(f"net {net}: polyline endpoint {pt} != declared {coord}")
        wire_ids_by_net[net].append(make_wire(net, connect_ids[0], connect_ids[1], pts))

    for key, remaining in junctions.items():
        if remaining:
            raise RuntimeError(f"junction {key} has unused member pins: {list(remaining)}")

    # ---- update node text links --------------------------------------------
    for net, texts in net_node_text.items():
        item = node_text_by_id.get(texts)
        if item is None:
            continue
        links = item.find("./CODNodeTextComp/Links")
        for child in list(links):
            links.remove(child)
        for wid in wire_ids_by_net.get(net, []):
            links.append(ET.Element("Item", {"ID": wid, "Class": "CIITLinkComp"}))
    for net, (lx, ly) in spec.get("labels", {}).items():
        item = node_text_by_id.get(net_node_text.get(net))
        if item is not None:
            comp = item.find("./CODNodeTextComp")
            comp.set("Transformer-M20", f"{lx:g}")
            comp.set("Transformer-M21", f"{ly:g}")

    tree.write(xml_path, encoding="utf-8", xml_declaration=True)
