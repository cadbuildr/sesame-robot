# CADbuildr

This workspace is used with the **CADbuildr agent** and the CADbuildr harness.

- Implement CAD geometry with **cadbuildr.foundation** in Python.
- End runnable scripts with **show(...)** so the CADbuildr viewer can render them.
- Do **not** use matplotlib, raw HTML, Three.js, or WebGL to display CAD solids
  unless the user explicitly asked for a web visualization demo (the `github-io/`
  live-render page is that explicit exception; `scripts/render_views.py` is an
  offline validation render, not a viewer).

Progressive disclosure: read the Agent Skill under
`.cadbuildr_code/skills/cadbuildr-foundation/` when you need API details.

## Project map

- `cadbuildr_projects/sesame_robot/cad/robot.py` -- `SesameRobot`, the root
  `@assembly`: `pose` (a firmware pose, `walk` with `gait_frame`, or
  `{leg: (hip_deg, knee_deg)}`), `grounded`, `screws`; `interference()`, `bom()`.
- `cad/assemblies.py` -- `SesameBody` (grounded), `SesameElectronics`,
  `SesameLeg` (hip servo => horn -> femur <- horn <= knee servo -> foot).
- `cad/leg.py`, `cad/frame.py` -- the printed parts; `cad/electronics.py` --
  battery pack and controller board.
- `reference/` -- `manifest.json` (per-part bbox / volume / placements from
  the upstream STEP).
- `scripts/validate.py` -- envelope + IoU validation; `scripts/render_views.py`
  -- shaded renders; `scripts/extract_reference.py` -- reference STLs from the
  STEP. Outputs land in `renders/` / `reference/stl/` (git-ignored).

## Rules for changes

- Place components through anchors, joints and interfaces only (`connect`,
  `add_joint` on named anchors) -- never by coordinates. `SesameRobot().check()`
  must stay `[]`.
- A new pose is a row of `POSES` in `cad/robot.py` (+hip = foot forward,
  +knee = foot lifted outward, on every leg); it must pass `interference() == []`.
- A printed part must keep an exact IoU above 0.97 (`scripts/validate.py`).
- Run `uv run pytest`, then `python bom/make_bom.py` after a design change.
