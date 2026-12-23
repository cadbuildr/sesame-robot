"""Bill of materials of the Sesame robot (or any of its sub-assemblies).

Walks the assembly down to its leaf parts (this project's sub-assemblies are
opened; library parts and the controller board are one line each) and groups identical items. A row's fields come from the item's
``@part(bom={...})`` metadata (procurement, material, designation) and its
library stamp (item id, inputs); stdlib screws and robotics servos / horns get
their purchase name from their inputs.
"""

from __future__ import annotations

import json
from collections import OrderedDict
from typing import Any, Dict, List

from cadbuildr.foundation.library import stamp_of

_GROUPS = (
    "cadbuildr_projects.sesame_robot.cad.assemblies",
    "cadbuildr_projects.sesame_robot.cad.robot",
)


def _leaves(assembly: Any) -> List[Any]:
    from cadbuildr.foundation.compute_functions import _SOURCE_COMPONENT_ATTR

    out = []
    for root in assembly.components:
        src = getattr(root, _SOURCE_COMPONENT_ATTR, None) or root
        if type(src).__module__ in _GROUPS:
            out += _leaves(src)
        else:
            out.append(src)
    return out


# Bought library parts whose purchase name the library item does not carry.
_BOUGHT = {
    "PanHeadScrew": "Pan head self-tapping screw {size} x {length:g}",
    "HobbyServo": "{model} metal-gear micro servo",
    "ServoHorn": "{style}-arm servo horn, {spline} (supplied with the servo)",
    "OledModule": "{size} in OLED display module, SSD1306, I2C",
    "PanelMountPart": "KCD1 rocker switch",
}


def _designation(src: Any, item: Any, inputs: Dict[str, Any], meta: Dict) -> str:
    name = _BOUGHT.get(type(src).__name__)
    if name:
        return name.format(**inputs)
    name = meta.get("designation") or (item.name if item else type(src).__name__)
    return name + (" (mirrored)" if inputs.get("mirrored") else "")


def bom_rows(assembly: Any) -> List[Dict[str, Any]]:
    """``[{designation, quantity, procurement, material, item, inputs}]``,
    one row per distinct item (same class + same inputs), in build order."""
    rows: "OrderedDict[str, Dict[str, Any]]" = OrderedDict()
    for src in _leaves(assembly):
        item = getattr(type(src), "__library_item__", None)
        meta = dict((item.extra.get("bom") if item is not None else None) or {})
        if meta.get("exclude"):
            continue
        inputs = dict((stamp_of(src) or {}).get("inputs") or {})
        key = type(src).__name__ + json.dumps(inputs, sort_keys=True)
        if key not in rows:
            procurement = meta.get("procurement") or "buy"
            rows[key] = {
                "designation": _designation(src, item, inputs, meta),
                "quantity": 0,
                "procurement": procurement,
                "material": meta.get("material")
                or ("PLA" if procurement == "make" else None),
                "item": item.id if item is not None else type(src).__name__,
                "inputs": inputs,
            }
        rows[key]["quantity"] += 1
    return list(rows.values())
