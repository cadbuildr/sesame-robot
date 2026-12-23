"""Shared sketch + anchor helpers for the Sesame parts (one copy, not one per file)."""

from __future__ import annotations

import math
from typing import Iterable, Sequence, Tuple

from cadbuildr.foundation import (
    BooleanOperation,
    Circle,
    CompactPolygon,
    Extrusion,
    Loft,
    Point,
    Polygon,
    Rectangle,
    Sketch,
    make_anchor,
    plane_from_normal,
)
from cadbuildr.foundation.gen.models import BooleanOp
from cadbuildr.foundation.math_utils import (
    axis_angle_to_quaternion,
    quaternion_multiply,
)

X = (1.0, 0.0, 0.0)
Y = (0.0, 1.0, 0.0)
Z = (0.0, 0.0, 1.0)


# ── Quaternions ([w, x, y, z]) ───────────────────────────────────────────────
def rot(axis: Sequence[float], deg: float) -> list:
    """Rotation of ``deg`` degrees about ``axis``."""
    return list(axis_angle_to_quaternion(list(axis), math.radians(deg)))


def chain(*quats: Sequence[float]) -> list:
    """``q1 · q2 · …`` (apply the last one first, in the frame of the previous)."""
    out = [1.0, 0.0, 0.0, 0.0]
    for q in quats:
        out = quaternion_multiply(out, list(q))
    return out


# Bores and shafts that run along part +Y / -Y: their anchor turns Z onto it.
# (A sketch on ``part.xz()`` extrudes along -Y: the plane's normal.)
Z_ON_Y = rot(X, -90.0)
Z_ON_NEG_Y = rot(X, 90.0)


def anchor(name: str, position=(0.0, 0.0, 0.0), *quats: Sequence[float]):
    """Named anchor at ``position`` oriented by ``chain(*quats)``."""
    return make_anchor(name, tuple(position), quaternion=chain(*quats))


# ── Sketch profiles ──────────────────────────────────────────────────────────
def rect(sketch, w: float, d: float, cx: float = 0.0, cy: float = 0.0):
    """Centred ``w`` x ``d`` rectangle."""
    return Rectangle.from_center_and_sides(Point(sketch, cx, cy), w, d)


def chamfered_rect(sketch, w: float, d: float, c: float):
    """A ``w`` x ``d`` rectangle with its four corners chamfered by ``c``."""
    hw, hd = w / 2, d / 2
    return Polygon.from_points(
        sketch,
        [
            (-hw + c, -hd),
            (hw - c, -hd),
            (hw, -hd + c),
            (hw, hd - c),
            (hw - c, hd),
            (-hw + c, hd),
            (-hw, hd - c),
            (-hw, -hd + c),
        ],
    )


def bar(sketch, ax: float, ay: float, bx: float, by: float, w: float):
    """A straight bar of width ``w`` from (ax, ay) to (bx, by)."""
    dx, dy = bx - ax, by - ay
    n = math.hypot(dx, dy) or 1.0
    px, py = -dy / n * w / 2, dx / n * w / 2
    return Polygon.from_points(
        sketch,
        [
            (ax + px, ay + py),
            (bx + px, by + py),
            (bx - px, by - py),
            (ax - px, ay - py),
        ],
    )


# ── Outlines: [(x, y[, bulge]), ...] ─────────────────────────────────────────
# ``bulge`` = tan(sweep / 4) of the edge leaving the vertex, + = counter-
# clockwise (the DXF polyline convention); left out = a straight edge.
QUARTER = math.tan(math.pi / 8)  # bulge of a 90 deg fillet


def mirror_y(points: Iterable[Sequence[float]]) -> list:
    """The outline mirrored across the sketch X axis (y -> -y)."""
    return [(p[0], -p[1], *(-b for b in p[2:])) for p in points]


def box_outline(x0: float, x1: float, y0: float, y1: float) -> list:
    return [(x0, y0), (x1, y0), (x1, y1), (x0, y1)]


def prism(plane, points, start: float, end: float, cut: bool = False) -> Extrusion:
    """Extrude the outline ``points`` drawn on ``plane`` from ``start`` to ``end``."""
    return Extrusion(
        CompactPolygon.from_points(Sketch(plane), points),
        start=min(start, end),
        end=max(start, end),
        cut=cut,
    )


def side_prism(part, points, y0: float, y1: float, cut: bool = False) -> Extrusion:
    """Extrude an outline given in part (x, z) between two part-Y levels
    (``part.xz()`` extrudes along -Y)."""
    return prism(part.xz(), points, -y1, -y0, cut)


def drill(plane, centres: Iterable[Tuple[float, float]], d: float, z0: float, z1: float):
    """One cut per centre: holes of diameter ``d`` between two levels."""
    return [
        Extrusion(
            Circle(Point(Sketch(plane), x, y), d / 2),
            start=min(z0, z1),
            end=max(z0, z1),
            cut=True,
        )
        for x, y in centres
    ]


def common(a, b) -> BooleanOperation:
    """The volume shared by two solids."""
    return BooleanOperation(target=a, tools=[b], op=BooleanOp.INTERSECT)


def trim(part, point, normal, size: float = 200.0, cut: bool = True) -> Extrusion:
    """Cut away everything on the ``normal`` side of the plane through ``point``
    (``cut=False``: that half space as a solid, to subtract from another)."""
    sk = Sketch(plane_from_normal(part, point, normal))
    return Extrusion(
        Rectangle.from_center_and_sides(Point(sk, 0.0, 0.0), size, size),
        start=0.0,
        end=size,
        cut=cut,
    )


def countersink(plane, centre, d0: float, z0: float, d1: float, z1: float) -> Loft:
    """Conical cut from diameter ``d0`` at level ``z0`` to ``d1`` at ``z1``."""
    x, y = centre
    rings = [
        Circle(Point(Sketch(plane.get_parallel_plane(float(z))), x, y), d / 2)
        for d, z in ((d0, z0), (d1, z1))
    ]
    return Loft(rings, ruled=True, cut=True)


def minus(target, *tools) -> BooleanOperation:
    """``target`` with every tool solid removed."""
    return BooleanOperation(target=target, tools=list(tools), op=BooleanOp.SUBTRACT)
