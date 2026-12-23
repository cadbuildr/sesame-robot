# %%
"""The two printed links of a Sesame leg.

The hip turns about a vertical axis and the knee about a horizontal one. Both
servos drive the **femur**: a Z-shaped bracket with a pocket at each end that a
single-arm servo horn drops into. The hip servo stands in the chassis; the knee
servo sits in the **foot**, a flat link with a servo window and a toe.
"""

import math
from typing import Optional

from cadbuildr.foundation import (
    CompactPolygon,
    EdgeFinder,
    Loft,
    Part,
    Sketch,
    make_anchor,
    show,
)
from cadbuildr.foundation.gen.models import InPlaneFinderRule
from cadbuildr.foundation.interfaces import ScrewHole
from cadbuildr.foundation.library import part
from cadbuildr.robotics.interfaces import HornMount, ServoPocket
from cadbuildr.robotics.servos import servo_spec

from ._geom import QUARTER, common, countersink, drill, prism, side_prism
from .constants import (
    COLOR_PRINTED,
    FEMUR_KNEE_DROP,
    FEMUR_REACH,
    FOOT_TOE_X,
    FOOT_TOE_Y,
    HORN_SCREW,
    HORN_SCREW_PITCH,
    HORN_STYLE,
    SERVO_MODEL,
)

SERVO = servo_spec(SERVO_MODEL)
_NOSE_30, _NOSE_60 = math.tan(math.pi / 12), math.tan(math.pi / 6)  # 60 / 120 deg arcs
HORN_ARM = 16.35  # hub to tip centre of the horn pockets
HORN_FACE = -1.14  # pocket floor the horn's arm lands on
KNEE_HORN_FACE = 11.21
HEAD_DEPTH = (0.70, 0.15)  # pan heads down the hub / arm countersinks
EDGE = 0.76  # chamfer of the printed links' outer edges


def bevel_ends(part_, plane, *levels):
    """Chamfer the edges of the body built so far lying on ``plane`` at each
    of the ``levels`` along its normal."""
    for z in levels:
        part_.chamfer_edges(EDGE, EdgeFinder(rule=InPlaneFinderRule(plane, float(z))))


def horn_pocket(r0: float, r1: float, grow: float = 0.0, until: Optional[float] = None):
    """Teardrop outline of a single-arm horn: hub radius ``r0`` at the origin,
    tip radius ``r1`` at ``HORN_ARM`` along +X, all grown by ``grow``.
    ``until`` cuts it square at that x (the hub end alone)."""
    a = math.asin((r0 - r1) / HORN_ARM)  # lean of the tangent sides
    ca, sa = math.cos(a), math.sin(a)
    r0, r1 = r0 + grow, r1 + grow
    hub, tip = math.tan((math.pi + 2 * a) / 4), math.tan((math.pi - 2 * a) / 4)
    root, end = (r0 * sa, r0 * ca), (HORN_ARM + r1 * sa, r1 * ca)
    if until is not None:
        k = (until - root[0]) / (end[0] - root[0])
        end, tip = (until, root[1] + k * (end[1] - root[1])), 0.0
    return [(root[0], -root[1]), (end[0], -end[1], tip), end, (*root, hub)]


@part(
    category="Sesame/Printed parts",
    name="Femur (hip-to-knee bracket)",
    bom={"procurement": "make", "material": "PLA", "designation": "Sesame femur"},
)
class SesameFemur(Part):
    """Z-shaped bracket between the hip horn and the knee horn.

    Part frame: Z up = the hip axis, origin on the hub floor of the hip horn's
    pocket, +X radial toward the knee, the knee plate on +Y (``mirrored``: -Y).

    Interfaces:

    * ``horn`` -- ``HornMount`` in the top plate's pocket (+Z down, +X along
      the horn arm): the hip servo's horn;
    * ``knee_horn`` -- ``HornMount`` in the lower plate's pocket (+Z toward
      the knee servo, +X along the arm, back toward the hip);
    * ``horn_screw_1`` / ``_2`` and ``knee_screw_1`` / ``_2`` -- ``ScrewHole``
      through each plate into the horn: hub first, then the arm.

    Args:
        mirrored: the opposite-hand femur.
    """

    def __init__(self, mirrored: bool = False):
        super().__init__()
        s = -1.0 if mirrored else 1.0
        xy = self.xy()
        R, D = FEMUR_REACH, -FEMUR_KNEE_DROP

        def m(points):  # outline in (x, y): mirrored hand
            return [(p[0], s * p[1], *(s * b for b in p[2:])) for p in points]

        def across(points, y0, y1, cut=False):
            """Side outline (x, z) extruded between two femur-Y levels."""
            return side_prism(self, points, *sorted((s * y0, s * y1)), cut)

        zb, zt = -3.55, 1.53  # top plate
        ya, yb = 8.89, 13.97  # knee plate
        xe, r = 24.13, 6.35
        # Knee plate: a round-ended arm.
        arm = [(xe - 2.0, D + 2 * r), (xe, D + 2 * r, QUARTER), (xe + r, D + r), (R, D + r, -1.0),
               (R, D - r), (25.4, D - r), (xe - 2.0, D - r + 0.6)]  # fmt: skip
        self.add_operation(across(arm, ya, yb))
        bevel_ends(self, self.xz(), -s * ya, -s * yb)
        plate = m([
            (-6.35, yb - 3.17, -QUARTER), (-6.35 + 3.17, yb), (xe, yb),
            (xe, -r + r, -QUARTER), (xe - r, -r), (0.0, -r, -QUARTER), (-r, 0.0),
        ])  # fmt: skip
        self.add_operation(prism(xy, plate, zb, zt))
        bevel_ends(self, xy, zb, zt)

        # Web from the top plate down to the knee plate: side outline, narrowed
        # toward the knee plate by the diagonal edge.
        f = 2.54
        web = [(xe, zt - EDGE), (xe, -28.6), (22.26, -28.12), (16.29, -24.74),
               (16.29, -20.24), (19.05, -13.71), (19.05, zb - f, QUARTER), (19.05 - f, zb),
               (19.05 - f, zt - EDGE)]  # fmt: skip
        taper = [(yb, -29.0), (5.74, -29.0), (-r, -6.74), (-r, zt), (yb, zt)]
        taper = [(s * y, z) for y, z in taper]
        self.add_operation(
            common(
                common(across(web, -r, yb), prism(self.yz(), taper, -10.0, 40.0)),
                prism(xy, plate, -30.0, zt - EDGE),
            )
        )
        # Broken outer edges of the web on the knee-plate side.
        c = EDGE
        for x, dx in ((xe, 1.0), (16.29, -1.0)):
            lo = zt - 14.0 if dx > 0 else -24.74
            hi = zt if dx > 0 else -20.24
            edge = m([(x - dx * c, yb), (x + dx, yb - c - 1.0), (x + dx, yb + 1.0), (x - dx * c, yb + 1.0)])
            self.add_operation(prism(xy, edge, lo, hi, cut=True))
        # Blend between the knee plate and the web.
        blend = m([(xe - 0.5, ya + 0.5), (xe - 0.5, ya - r), (xe, ya - r, -QUARTER),
                   (xe + r, ya), (xe + r, ya + 0.5)])  # fmt: skip
        # (kept inside the web's diagonal edge)
        self.add_operation(
            common(
                prism(xy, blend, D - r, D + 8.2),
                prism(self.yz(), taper, 0.0, 40.0),
            )
        )

        # Horn pockets: deep under the hub, shallower along the arm, with a
        # broken edge around the mouth.
        def seat(points):  # horn outline on the knee plate, arm toward the hip
            return [(R - p[0], D + 0.15 + p[1], *(-b for b in p[2:])) for p in points]

        lip = 0.85
        for (r0, r1), plane, place, k, mouth, arm_z, hub_z, clip, out in (
            ((4.0, 2.65), xy, m, 1.0, zb, HORN_FACE, 0.0, 8.8, -1.0),
            ((3.75, 2.4), self.xz(), seat, -s, ya, KNEE_HORN_FACE, 12.35, 6.3, -14.0),
        ):
            # ``out``: how far the cut starts in front of the mouth
            self.add_operation(
                prism(plane, place(horn_pocket(r0, r1)), k * (mouth + out), k * arm_z, cut=True)
            )
            hub = horn_pocket(r0, r1, until=clip)
            self.add_operation(prism(plane, place(hub), k * (mouth + out), k * hub_z, cut=True))
            sections = [
                CompactPolygon.from_points(Sketch(pl), place(horn_pocket(r0, r1, grow)))
                for pl, grow in (
                    (plane.get_parallel_plane(k * mouth), lip),
                    (plane.get_parallel_plane(k * (mouth + lip)), 0.0),
                )
            ]
            self.add_operation(Loft(sections, ruled=True, cut=True))

        # Screws from outside into each horn; the hub's is countersunk.
        a = HORN_SCREW_PITCH
        for op in drill(xy, [(0.0, 0.0), (a, 0.0)], 2.5, -5.0, 3.0):
            self.add_operation(op)
        for x, d0, d1, h in ((0.0, 7.2, 2.5, 1.49), (a, 5.5, 3.7, 0.54)):
            self.add_operation(countersink(xy, (x, 0.0), d0, zt, d1, zt - h))
            self.add_operation(
                countersink(self.xz(), (R - x, D), d0, -s * yb, d1, -s * (yb - h))
            )
        lo, hi = sorted((-s * 5.0, -s * 20.0))
        for op in drill(self.xz(), [(R, D), (R - a, D)], 2.5, lo, hi):
            self.add_operation(op)
        self.paint(COLOR_PRINTED)

        self.mirrored = bool(mirrored)
        mount = HornMount(spline=SERVO["spline"], style=HORN_STYLE)
        horn = self.add_anchor(
            make_anchor("horn", (0, 0, HORN_FACE), z_axis=(0, 0, -1), x_axis=(1, 0, 0))
        )
        self.add_interface(mount, horn)
        knee = self.add_anchor(
            make_anchor("knee_horn", (R, s * KNEE_HORN_FACE, D), z_axis=(0, -s, 0), x_axis=(-1, 0, 0))
        )
        self.add_interface(HornMount(spline=SERVO["spline"], style=HORN_STYLE), knee)
        for k, x in enumerate((0.0, a), start=1):
            top = self.add_anchor(make_anchor(f"horn_screw_{k}", (x, 0.0, zt - HEAD_DEPTH[k - 1])))
            side = self.add_anchor(
                make_anchor(f"knee_screw_{k}", (R - x, s * (yb - HEAD_DEPTH[k - 1]), D), z_axis=(0, s, 0))
            )
            for anc in (top, side):
                self.add_interface(
                    ScrewHole(size=HORN_SCREW, depth=4.0, thread=False), anc, group="horn_screws"
                )


@part(
    category="Sesame/Printed parts",
    name="Foot (knee-servo link)",
    bom={"procurement": "make", "material": "PLA", "designation": "Sesame foot"},
)
class SesameFoot(Part):
    """Flat link that carries the knee servo and ends in the toe.

    Part frame: Z = the knee axis, +Z toward the femur, origin on the face the
    servo's ears land on; +X from the knee toward the toe. ``mirrored`` flips
    the foot across its X-Z plane (the opposite hand).

    Interface: ``knee_servo`` (``ServoPocket``, +X toward the output). Anchors:
    ``toe`` -- the middle of the end face -- and ``toe_1..4``, the corners of
    the toe that can touch the floor.
    """

    THICKNESS = 9.52

    def __init__(self, mirrored: bool = False):
        super().__init__()
        s = -1.0 if mirrored else 1.0
        xy, t = self.xy(), self.THICKNESS

        def m(points):
            return [(p[0], s * p[1], *(s * b for b in p[2:])) for p in points]

        # Outer outline with the servo window, open on one side for the lead.
        q = QUARTER  # 90 deg corners
        outline = m([
            (21.66, 9.52), (45.82, 3.48), (47.06, 1.90), (47.06, -5.08), (45.79, -6.35),
            (34.36, -6.35), (21.66, -9.53), (-5.01, -9.53, -q), (-11.36, -3.18),
            (-11.36, 3.17, -_NOSE_30), (-8.185, 8.669, -_NOSE_60), (-6.28, 7.569), (-6.28, -6.23),
            (16.68, -6.23), (16.68, 6.26), (-3.63, 6.26, -q), (-4.90, 7.53),
            (-4.90, 8.25, -q), (-3.63, 9.52),
        ])  # fmt: skip
        self.add_operation(prism(xy, outline, -t, 0.0))
        bevel_ends(self, xy, 0.0, -t)
        window = m([
            (39.52, -2.54), (39.52, 1.45, 0.34), (38.56, 2.68), (24.86, 6.10, 0.49),
            (23.29, 4.87), (23.29, -4.88, 0.49), (24.86, -6.11), (34.04, -3.81),
            (38.25, -3.81, q),
        ])  # fmt: skip
        self.add_operation(prism(xy, window, -t - 1.0, 1.0, cut=True))
        p, c = SERVO["ear_pitch"] / 2, 5.15
        ears = [(c - p, 0.0), (c + p, 0.0)]
        for op in drill(xy, ears, 1.74, -4.62, 1.0):
            self.add_operation(op)
        self.paint(COLOR_PRINTED)

        self.mirrored = bool(mirrored)
        pocket = self.add_anchor(
            make_anchor("knee_servo", (c, 0.0, 0.0), z_axis=(0, 0, 1), x_axis=(-1, 0, 0))
        )
        self.add_interface(ServoPocket(frame=SERVO["frame"]), pocket)
        self.add_anchor(
            make_anchor("toe", (FOOT_TOE_X, s * FOOT_TOE_Y, -t / 2), z_axis=(1, 0, 0))
        )
        corners = [(45.82, 3.48), (47.06, 1.90), (47.06, -5.08), (45.79, -6.35)]
        for k, (x, y) in enumerate(corners, start=1):
            self.add_anchor(make_anchor(f"toe_{k}", (x, s * y, -t / 2)))


if __name__ == "__main__":
    show(SesameFemur())
# %%
