#!/usr/bin/env python3
"""Validate every Sesame part against the reference and write a report.

For each part in ``validation.PARTS``: render it through a kernel-api
(``CAD_COMPILE_API_BASE_URL``), then

* **envelope** (always): sorted bbox extents + volume vs its row of
  ``reference/manifest.json`` (committed, no STEP needed);
* **shape IoU** (when ``reference/stl/<slug>.<n>.stl`` exist -- regenerate those
  with ``scripts/extract_reference.py`` from the upstream STEP): exact boolean
  IoU, best of the 24 axis-aligned rotations, plus a 3-view overlay PNG.

Exits with 1 when a printed part scores below ``validation.IOU_GOAL``.

Writes ``renders/validation/report.md`` and the overlays (git-ignored).

    CAD_COMPILE_API_BASE_URL=http://localhost:8087 python scripts/validate.py [part-label ...]
"""

from __future__ import annotations

import sys
from datetime import date
from pathlib import Path

import trimesh

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))

from cadbuildr_projects.sesame_robot.render import load_mesh  # noqa: E402
from cadbuildr_projects.sesame_robot.validation import (  # noqa: E402
    IOU_GOAL,
    PARTS,
    envelope_check,
    load_reference,
    manifest_rows,
    overlay_views,
    shape_iou,
)

OUT = ROOT / "renders" / "validation"


def _fmt(values) -> str:
    return " x ".join(f"{v:.1f}" for v in values)


def main() -> int:
    only = sys.argv[1:]
    rows = manifest_rows()
    lines = [
        "# Validation report -- Sesame robot (Foundation)",
        "",
        f"_Generated {date.today().isoformat()} by `scripts/validate.py`._",
        "",
        "| part | kind | bbox ref (sorted, mm) | bbox gen (sorted, mm) | vol gen/ref | IoU |",
        "|------|------|-----------------------|-----------------------|-------------|-----|",
    ]
    ious = {"printed": [], "bought": []}
    for target in PARTS:
        if only and not any(word in target.label for word in only):
            continue
        gen = load_mesh(target.factory())
        row = rows[target.slug]
        iou_txt = "n/a"
        ref, res = load_reference(target), None
        if ref:
            try:
                res = shape_iou(gen, ref)
            except ValueError:  # a printed part must have a score
                if target.kind == "printed":
                    raise
                iou_txt = "open mesh"
        if res:
            overlay_views(
                gen,
                trimesh.util.concatenate(ref),
                OUT / f"iou_{target.label}.png",
                rotation=res.rotation,
                title=f"{target.label}  {res.summary()}",
            )
            ious[target.kind].append(res.iou)
            iou_txt = f"{res.iou:.4f}"
        if target.solids is not None:  # one solid of the row: sizes don't apply
            env_ref, env_gen, vol = "--", _fmt(sorted(gen.extents)), "--"
        else:
            env = envelope_check(gen, row)
            env_ref, env_gen = _fmt(env.bbox_ref), _fmt(env.bbox_gen)
            vol = f"{env.vol_ratio:.2f}" if env.vol_ref else "--"
        lines.append(
            f"| {target.label} | {target.kind} | {env_ref} | {env_gen} | {vol} | {iou_txt} |"
        )
        print(
            f"{target.label:16s} ref={env_ref:24s} gen={env_gen:24s} vol={vol:5s} IoU={iou_txt}"
        )
    lines.append("")
    for kind, values in ious.items():
        if values:
            lines.append(
                f"**IoU -- {kind} parts:** lowest {min(values):.4f}, "
                f"mean {sum(values) / len(values):.4f}\n"
            )
    if not any(ious.values()):
        lines.append(
            "No reference STLs found (`reference/stl/`): IoU skipped. Regenerate them "
            "with `scripts/extract_reference.py <Sesame-ESP32-v122.step>`."
        )
    OUT.mkdir(parents=True, exist_ok=True)
    (OUT / "report.md").write_text("\n".join(lines) + "\n")
    print(f"\nWrote {OUT / 'report.md'}")
    return int(any(v <= IOU_GOAL for v in ious["printed"]))


if __name__ == "__main__":
    raise SystemExit(main())
