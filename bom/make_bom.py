"""Write bom/bom.csv from the model: one line per printed part or bought item.

The lines come from ``SesameRobot().bom()``. Run after a design change::

    python bom/make_bom.py
"""

import csv
import io
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))

from cadbuildr_projects.sesame_robot import SesameRobot  # noqa: E402

COLUMNS = [
    "find_number",
    "part_number",
    "description",
    "quantity",
    "unit",
    "make",
    "material",
    "notes",
]
NOTES = {
    "HobbyServo": "Tower Pro",
    "Battery": "two cells side by side, with lead and connector",
    "ControllerBoard": "Lolin / WEMOS",
}
SCREW_NOTES = {
    "M2": "servo ears, bottom cover, head",
    "M2.5": "servo horns into the femurs",
}
UNMODELLED = [("Hook-up wire", 1, "set", "power switch and display wiring")]


def rows() -> list[dict]:
    lines = []
    items = SesameRobot().bom()
    for r in sorted(items, key=lambda r: r["procurement"] != "make"):
        cls = r["item"].rsplit(":", 1)[-1]
        note = NOTES.get(cls, "") or SCREW_NOTES.get(r["inputs"].get("size", ""), "")
        lines.append((r["designation"], r["quantity"], "ea", r["procurement"],
                      r["material"] or "", note))  # fmt: skip
    lines += [(d, q, u, "buy", "", n) for d, q, u, n in UNMODELLED]
    out, count = [], {"make": 0, "buy": 0}
    for i, (desc, qty, unit, make, material, note) in enumerate(lines, start=1):
        count[make] += 1
        number = f"SES-{1 if make == 'make' else 2}{count[make]:02d}"
        values = (i, number, desc, qty, unit, make, material, note)
        out.append(dict(zip(COLUMNS, values)))
    return out


def render() -> str:
    buf = io.StringIO()
    writer = csv.DictWriter(buf, fieldnames=COLUMNS, lineterminator="\n")
    writer.writeheader()
    writer.writerows(rows())
    return buf.getvalue()


if __name__ == "__main__":
    (ROOT / "bom" / "bom.csv").write_text(render())
    print("wrote bom/bom.csv")
