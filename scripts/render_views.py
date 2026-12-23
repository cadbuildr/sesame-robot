#!/usr/bin/env python3
"""Shaded, coloured multi-angle renders of the Sesame parts and posed robot.

Renders through a kernel-api (``CAD_COMPILE_API_BASE_URL``) part by part,
replays each leaf part's world placement from the (nested) assembly and
colours it by type. Output goes to ``renders/`` (git-ignored: regenerate it).

    CAD_COMPILE_API_BASE_URL=http://localhost:8087 python scripts/render_views.py            # stand
    python scripts/render_views.py --pose rest --grounded
    python scripts/render_views.py --leg --hip 20 --knee 40                                 # one leg
    python scripts/render_views.py --parts                                                   # every part
"""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))

from cadbuildr_projects.sesame_robot.render import (  # noqa: E402
    fresh_copy,
    leaf_placements,
    load_mesh,
    mesh_key,
    shaded_views,
)
from cadbuildr_projects.sesame_robot.cad.robot import GAITS, POSES, SesameRobot  # noqa: E402
from cadbuildr_projects.sesame_robot.cad.assemblies import SesameLeg  # noqa: E402
from cadbuildr_projects.sesame_robot.validation import PARTS  # noqa: E402

OUT = ROOT / "renders"

PRINTED = (0.95, 0.62, 0.07)
COLORS = {
    "HobbyServo": (0.13, 0.13, 0.15),
    "ServoHorn": (0.93, 0.93, 0.92),
    "Battery": (0.20, 0.72, 0.32),
    "ControllerBoard": (0.16, 0.16, 0.20),
    "OledModule": (0.10, 0.25, 0.55),
    "PanelMountPart": (0.12, 0.12, 0.13),
    "FacePlate": (0.05, 0.05, 0.07),
    "RobotEyes": (0.31, 0.84, 0.88),
    "PanHeadScrew": (0.65, 0.67, 0.70),
}

_CACHE: dict = {}


def _mesh(src, world):
    """World mesh of a placed leaf (one kernel render per distinct part)."""
    key = mesh_key(src)
    if key not in _CACHE:
        _CACHE[key] = load_mesh(fresh_copy(src))
    m = _CACHE[key].copy()
    m.apply_transform(world)
    return m


def render_assembly(asm, out_png: Path, title: str) -> Path:
    meshes = []
    for src, world in leaf_placements(asm):
        m = _mesh(src, world)
        meshes.append((m, COLORS.get(type(src).__name__, PRINTED)))
    path = shaded_views(meshes, out_png, title=title)
    print(f"[ok] {len(meshes)} parts -> {path}")
    return path


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--pose", choices=[*POSES, *GAITS], default="stand")
    ap.add_argument("--grounded", action="store_true")
    ap.add_argument("--leg", action="store_true", help="one leg sub-assembly")
    ap.add_argument("--hip", type=float, default=0.0)
    ap.add_argument("--knee", type=float, default=0.0)
    ap.add_argument("--parts", action="store_true", help="every part on its own")
    args = ap.parse_args()

    if args.parts:
        for target in PARTS:
            part = target.factory()
            m = load_mesh(part)
            ext = [round(float(x), 1) for x in m.extents]
            color = COLORS.get(type(part).__name__, PRINTED)
            shaded_views(
                [(m, color)],
                OUT / f"part_{target.label}.png",
                title=f"{target.label}  bbox={ext} mm",
            )
            print(f"[ok] {target.label:16s} bbox={ext}")
        return 0
    if args.leg:
        leg = SesameLeg(hip=args.hip, knee=args.knee)
        render_assembly(
            leg,
            OUT / f"leg_{args.hip:g}_{args.knee:g}.png",
            f"SesameLeg  hip {args.hip:g} deg / knee {args.knee:g} deg",
        )
        return 0
    robot = SesameRobot(pose=args.pose, grounded=args.grounded)
    suffix = "_grounded" if args.grounded else ""
    render_assembly(
        robot,
        OUT / f"robot_{args.pose}{suffix}.png",
        f"SesameRobot  {args.pose}{' (grounded)' if args.grounded else ''}",
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
