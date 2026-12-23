#!/usr/bin/env python3
"""Extract reference geometry from the upstream Fusion 360 STEP export.

The Sesame robot ground-truth lives in ``hardware/cad/Sesame-ESP32-v122.step``
of the upstream project (https://github.com/dorianborian/sesame-robot). This
script reads that STEP with build123d (OCCT), walks the assembly tree, and
emits two things into ``reference/``:

* ``manifest.json`` — one row per *distinct part type* (instances grouped by
  their de-suffixed label) with world bounding box, volume, and the world
  placement (position + ZYX euler angles, degrees) of every instance. The
  Foundation assembly uses these placements to position its components.
* ``stl/<part>.<n>.stl`` — one STL per solid of a representative instance, in
  the part's own design frame, so it can be compared shape-against-shape (IoU)
  with the Foundation output regardless of where it sits in the assembly.

Run from the package root with the reference venv (build123d + numpy)::

    python scripts/extract_reference.py /path/to/Sesame-ESP32-v122.step

build123d is heavy and only needed to (re)generate the reference, so it is not
a runtime dependency of the package — the committed ``reference/`` artifacts
are what the IoU harness consumes.
"""

from __future__ import annotations

import json
import re
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
REF_DIR = ROOT / "reference"
STL_DIR = REF_DIR / "stl"

# Parts the IoU check compares: validation.PARTS (the 300-solid PCB is left out).
EXPORT_SLUGS = {
    "internal_frame",
    "bottom_cover",
    "femur_joint_l1",
    "femur_joint_l2",
    "femur_joint_r1",
    "femurjoint_r2",
    "foot_joint_l3",
    "foot_joint_l4",
    "foot_joint_r3",
    "foot_joint_r4",
    "sg90_micro_servo_9g_tower_pro_1_pea",
    "14500_7_4v_800mah_li_ion_battery_pc003_v2",
    "oled_128x64_0_96_v1",
    "compound",
    "kcd1_b2_base",
    "92000a011_passivated_18_8_stainless_steel_pan_head_phillips_screws",
}
TOLERANCE, ANGULAR_TOLERANCE = 0.005, 0.1  # mm, rad (coarser leaves open seams)

# Instance-suffix stripping: Fusion appends things like "_1", " (Mirror)",
# "-R2", trailing whitespace, etc. Group those onto one canonical part type.
_SUFFIX_RE = re.compile(r"(_\d+|_Mirror[_ ]*\(?\d*\)?|\s+)$")


def canonical(label: str) -> str:
    name = label
    for _ in range(4):
        new = _SUFFIX_RE.sub("", name).strip()
        if new == name:
            break
        name = new
    return name


def leaf_instances(node):
    """Yield (label, shape) for every leaf node that carries solids."""
    children = list(getattr(node, "children", []) or [])
    if not children:
        try:
            solids = node.solids()
        except Exception:
            solids = []
        if solids:
            yield getattr(node, "label", "?") or "?", node
        return
    for child in children:
        yield from leaf_instances(child)


def main() -> None:
    from build123d import import_step  # heavy import, reference-only

    step_path = Path(sys.argv[1]) if len(sys.argv) > 1 else Path("/tmp/sesame.step")
    print(f"Reading {step_path} ...")
    asm = import_step(str(step_path))

    groups: dict[str, list] = {}
    for label, shape in leaf_instances(asm):
        groups.setdefault(canonical(label), []).append((label, shape))

    STL_DIR.mkdir(parents=True, exist_ok=True)
    manifest = []
    for part, instances in groups.items():
        rep_label, rep = instances[0]
        bb = rep.bounding_box()
        solids = rep.solids()
        # Volume sum is expensive for parts with hundreds of solids (the dense
        # PCB). Those are massing-only, so skip the exact sum past a threshold.
        vol = round(sum(s.volume for s in solids), 3) if len(solids) <= 40 else None
        placements = []
        for label, shape in instances:
            loc = shape.location
            pos = loc.position
            orient = loc.orientation  # ZYX euler degrees
            cb = shape.bounding_box()
            placements.append(
                {
                    "label": label,
                    "position": [round(pos.X, 3), round(pos.Y, 3), round(pos.Z, 3)],
                    "orientation_deg": [
                        round(orient.X, 2),
                        round(orient.Y, 2),
                        round(orient.Z, 2),
                    ],
                    "center": [
                        round(cb.center().X, 3),
                        round(cb.center().Y, 3),
                        round(cb.center().Z, 3),
                    ],
                }
            )
        slug = re.sub(r"[^A-Za-z0-9]+", "_", part).strip("_").lower()
        row = {
            "part": part,
            "slug": slug,
            "count": len(instances),
            "size": [round(bb.size.X, 3), round(bb.size.Y, 3), round(bb.size.Z, 3)],
            "bbox_min": [round(bb.min.X, 3), round(bb.min.Y, 3), round(bb.min.Z, 3)],
            "bbox_max": [round(bb.max.X, 3), round(bb.max.Y, 3), round(bb.max.Z, 3)],
            "volume": vol,
            "solids": len(solids),
            "placements": placements,
        }
        row["_rep"] = rep  # transient, dropped before serialisation
        manifest.append(row)

    manifest.sort(
        key=lambda r: -(r["volume"] or r["size"][0] * r["size"][1] * r["size"][2])
    )

    # Write the manifest first so a slow/interrupted STL pass still leaves it.
    serialisable = [{k: v for k, v in r.items() if k != "_rep"} for r in manifest]
    (REF_DIR / "manifest.json").write_text(json.dumps(serialisable, indent=2))
    print(f"Wrote {len(manifest)} part types to {REF_DIR/'manifest.json'}")

    # Each part's DESIGN frame (its local coordinate system, assembly placement
    # removed): no arbitrary assembly rotation to undo. One file per solid keeps
    # touching solids apart.
    from build123d import export_stl, Location

    for row in manifest:
        if row["slug"] not in EXPORT_SLUGS:
            continue
        local = row["_rep"].located(Location())  # reset to design frame
        for n, body in enumerate(local.solids()):
            export_stl(
                body,
                str(STL_DIR / f"{row['slug']}.{n}.stl"),
                tolerance=TOLERANCE,
                angular_tolerance=ANGULAR_TOLERANCE,
            )
        print(f"  STL {row['slug']}")
    print(f"Exported design-frame STLs to {STL_DIR}")


if __name__ == "__main__":
    main()
