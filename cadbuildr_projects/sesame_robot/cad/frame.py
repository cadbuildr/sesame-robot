# %%
"""Printed body: the chassis (internal frame), the head shell with its face
plate, and the bottom cover.

All of them share the **body frame**: origin at the centre of the parting plane
between the cover and the chassis, +X forward (the face), +Y left, +Z up. The
cover fills z -7.27..0, the chassis 0..15.7 and the head 15.7..53.9, so every
seat between them is the same anchor on both parts.

Outlines are lists of ``(x, y[, bulge])`` (see :mod:`._geom`), dimensioned on
the published Sesame STEP model.
"""

from __future__ import annotations

import math

from cadbuildr.electronics.enclosures.panel_parts import PanelMountHole
from cadbuildr.foundation import Part, make_anchor, plane_from_normal, show
from cadbuildr.foundation.interfaces import PlaneFace, ScrewHole
from cadbuildr.foundation.library import part
from cadbuildr.robotics.interfaces import ServoPocket
from cadbuildr.robotics.servos import servo_spec

from ._geom import (
    QUARTER,
    box_outline,
    common,
    drill,
    minus,
    mirror_y,
    prism,
    side_prism,
    trim,
)
from .constants import (
    BODY_LEN,
    CASE_SCREW,
    COLOR_FACE_PLATE,
    COLOR_FRAME,
    COLOR_PRINTED,
    CORNER_YAW_DEG,
    COVER_HEIGHT,
    FACE_TILT_DEG,
    FRAME_HEIGHT,
    HEAD_HEIGHT,
    HIP_X_FRONT,
    HIP_X_REAR,
    HIP_Y,
    SERVO_MODEL,
)

SERVO = servo_spec(SERVO_MODEL)
L2 = BODY_LEN / 2
T = FRAME_HEIGHT
FAR = 60.0  # past every face, for through cuts

# Shared by the chassis and the cover: the hip-servo slots leave three pairs of
# lands (rear, middle, front), the middle one split by a round-bottomed cable
# slot, and the front edge steps back behind the face.
SLOT_Y = 19.30  # inner wall of the servo slots
REAR_LAND = (-L2, -30.16)
MID_LAND = (-7.35, 8.03)
FRONT_LAND = (30.72, L2)
CABLE_SLOT = (-2.20, 2.88, 21.74)  # x0, x1, y of the round bottom's centre
FRONT_STEP = [(37.40, -11.45), (37.40, 11.45), (L2, 15.88), (L2 + 1, 15.88),
              (L2 + 1, -15.88), (L2, -15.88)]  # fmt: skip
SIDE_DRAFT = 0.837 / 0.547  # the drafted sides: mm outward per mm up
SIDE_Y0 = 26.62  # half width of the drafted sides on the parting plane

CASE_SCREWS = ((-30.67, 0.0), (29.46, 0.0))  # cover -> chassis
HEAD_SCREWS = ((-36.04, 16.79), (-36.04, -16.79), (33.62, 15.93), (33.62, -15.93))
MAGNETS = ((-31.87, 6.35), (-31.87, -6.35), (30.62, 6.35), (30.62, -6.35))
MAGNET_D, MAGNET_H = 5.25, 2.25


def hip_pockets():
    """``{corner: (x, y, pocket_yaw_deg, femur_clock_deg)}`` in body coordinates.

    The hip servos stand in the side slots, output toward the nearest end;
    ``(x, y)`` is the case centre. The femur leaves the horn along the body
    diagonal in the stand pose, ``femur_clock_deg`` from the servo's +X."""
    out = {}
    for corner, yaw in CORNER_YAW_DEG.items():
        front, left = corner.startswith("front"), corner.endswith("left")
        pocket_yaw = 0.0 if front else 180.0
        clock = (yaw - pocket_yaw + 180.0) % 360.0 - 180.0
        x = HIP_X_FRONT if front else HIP_X_REAR
        out[corner] = (x, HIP_Y if left else -HIP_Y, pocket_yaw, clock)
    return out


def ear_holes(x, y):
    """The two ear pilot centres of a hip servo lying fore-aft at (x, y)."""
    p = SERVO["ear_pitch"] / 2
    return [(x - p, y), (x + p, y)]


def _both_sides(outlines):
    return [o for pts in outlines for o in (pts, mirror_y(pts))]


# ── Chassis ──────────────────────────────────────────────────────────────────
_LAND_Y = 34.04
_LAND_C = 2.54  # corner chamfer of the lands


def _plan_half():
    """The deck outline's left half, from the front centre line to the rear."""
    x0, x1, yc = CABLE_SLOT
    r, c, y = (x1 - x0) / 2, _LAND_C, _LAND_Y
    neck = 0.26  # bulge of the slot's narrowed mouth
    fx, (m0, m1), rx = FRONT_LAND[0], MID_LAND, REAR_LAND[1]
    return [
        (L2, 0.0), (L2, y - c), (L2 - c, y), (fx + c, y), (fx, y - c), (fx, SLOT_Y),
        (m1, SLOT_Y), (m1, y - c), (m1 - c, y), (1.68, y), (1.68, 29.85, -neck),
        (x1, 27.69), (x1, yc, -QUARTER), (x1 - r, yc - r, -QUARTER),
        (x0, yc), (x0, 27.69, -neck), (-1.0, 29.85), (-1.0, y), (m0 + c, y),
        (m0, y - c), (m0, SLOT_Y), (rx, SLOT_Y), (rx, y - c), (rx - c, y),
        (-L2 + c, y), (-L2, y - c), (-L2, 0.0),
    ]  # fmt: skip


# Walls and posts standing under the deck, down to the parting plane (left
# side; mirrored for the right one).
_RIBS = [
    # front land, around the servo pocket's end
    [(34.13, 18.42, -0.3), (36.11, 16.41), (L2, 16.41), (L2, 31.5), (37.07, 34.04),
     (33.26, 34.04), (30.72, 31.5), (30.72, 27.78), (32.37, 27.78, -0.41),
     (34.54, 25.61), (34.54, 19.7, -0.16)],
    # slot wall, front half, with half of the middle land
    [(8.03, 31.5), (5.49, 34.04), (1.68, 34.04), (1.68, 29.85, -0.26), (2.88, 27.69),
     (2.88, 21.9), (6.4, 18.53, 0.19), (7.3, 18.19), (25.13, 18.19, 0.38),
     (26.39, SLOT_Y), (8.03, SLOT_Y)],
    # slot wall, rear half
    [(-1.0, 29.85), (-1.0, 34.04), (-4.81, 34.04), (-7.35, 31.5), (-7.35, SLOT_Y),
     (-27.3, SLOT_Y), (-27.3, 18.41, -0.15), (-26.58, 18.19), (-6.7, 18.19, 0.19),
     (-5.8, 18.53), (-2.2, 22.0), (-2.2, 27.69, -0.26)],
    # rear land
    [(-33.86, 19.39), (-33.86, 25.61, -0.41), (-31.7, 27.78), (-30.16, 27.78),
     (-30.16, 31.5), (-32.7, 34.04), (-37.07, 34.04), (-L2, 31.5), (-L2, 16.41),
     (-38.56, 16.41, -0.68), (-34.46, 18.77, -0.1)],
    # battery wall
    [(-1.1, 19.65), (-5.4, 15.26), (-27.3, 15.26), (-27.3, 13.6), (26.39, 13.6),
     (27.03, 14.0, 0.31), (25.15, 15.26), (6.3, 15.26), (1.7, 19.65, -0.31)],
]  # fmt: skip
# Screw / magnet blocks across the front and rear ends of the battery bay.
_END_BLOCKS = [
    [(26.39, 9.63), (26.39, -9.63, 0.41), (28.56, -11.8), (29.07, -11.8, -0.43),
     (33.36, -13.4, -0.28), (35.72, -14.5), (38.93, -14.5), (37.4, -11.45),
     (37.4, 11.45), (38.93, 14.5), (35.72, 14.5, -0.28), (33.36, 13.4, -0.43),
     (29.07, 11.8), (28.56, 11.8, 0.41)],
    [(-27.3, 14.5), (-L2, 14.5), (-L2, -14.5), (-27.3, -14.5)],
]  # fmt: skip
RIB_H = 6.47  # rib height = the wiring channel's depth

BAY = (-27.30, 26.39)  # battery bay, fore-aft
# Half of the bay's cross-section (y, z): two 8.4 mm radii under a flat roof.
_BAY_R, _BAY_Y, _BAY_Z = 8.40, 6.05, 3.74


def _bay_section(r, z_axis, z_flat, z_open, roof: bool):
    """Symmetric (y, z) outline of the battery trough: arcs of radius ``r``
    around the two cells, flat between them, straight walls to ``z_open``."""
    s = 1.0 if roof else -1.0
    dz = abs(z_flat - z_axis)
    y = _BAY_Y + math.sqrt(r * r - dz * dz)
    sweep = math.pi / 2 + math.asin(dz / r)
    b = s * math.tan(sweep / 4)
    top = z_axis + s * r
    return [
        (-y, z_open), (y, z_open), (y, z_flat, b), (_BAY_Y, top), (-_BAY_Y, top, b),
        (-y, z_flat),
    ]  # fmt: skip


@part(
    category="Sesame/Printed parts",
    name="Internal frame (chassis)",
    bom={"procurement": "make", "material": "PLA", "designation": "Sesame chassis"},
)
class InternalFrame(Part):
    """The chassis: a deck whose side slots hold the four hip servos upright,
    with the battery trough and the wiring channels underneath.

    Anchors / interfaces (body frame):

    * ``center`` -- the body origin (the robot grounds on it);
    * ``hip_<corner>`` -- ``ServoPocket`` (micro) on the deck: the servo drops
      in from above, ears on the deck, output up, +X toward the output;
      (pilots for the ear screws are drilled in the deck);
    * ``bay`` -- ``PlaneFace``: the battery and the controller connect here;
    * ``head_screw_1..4`` -- ``ScrewHole`` (group ``head_screws``), driven from
      below into the head;
    * ``shell`` / ``cover`` -- seats of the head and the bottom cover.
    """

    def __init__(self):
        super().__init__()
        xy = self.xy()
        half = _plan_half()
        # The right half runs back in reverse: each bulge moves to the start of
        # its reversed edge (mirroring and reversing cancel in its sign).
        right = [
            (p[0], -p[1], *q[2:]) for p, q in zip(half[-2:0:-1], half[-3::-1])
        ]
        self.add_operation(prism(xy, half + right, RIB_H, T))
        for pts in _both_sides(_RIBS) + _END_BLOCKS:
            self.add_operation(prism(xy, pts, 0.0, RIB_H + 0.01))
        # Front step behind the face, below the deck's top skin.
        self.add_operation(prism(xy, FRONT_STEP, -1.0, 12.70, cut=True))
        # Battery trough, and the cable notch in the left rear wall.
        bay = _bay_section(_BAY_R, _BAY_Z, 0.62, -1.0, roof=True)
        self.add_operation(prism(self.yz(), bay, *BAY, cut=True))
        r = 0.64
        notch = [(-27.98, 21.0), (-27.98, 13.41 + r, QUARTER), (-27.98 + r, 13.41),
                 (-19.48 - r, 13.41, QUARTER), (-19.48, 13.41 + r), (-19.48, 21.0)]  # fmt: skip
        self.add_operation(prism(xy, notch, -1.0, T + 1.0, cut=True))
        # Drafted sides, continuing the cover's.
        for s in (1, -1):
            z1 = 8.0
            wedge = [(s * SIDE_Y0, 0.0), (s * (SIDE_Y0 + z1 * SIDE_DRAFT), z1),
                     (s * 50.0, z1), (s * 50.0, -1.0), (s * SIDE_Y0, -1.0)]  # fmt: skip
            self.add_operation(prism(self.yz(), wedge, -FAR, FAR, cut=True))
        # Holes: servo ears, head screws (heads sunk from below), cover screws,
        # magnets, board standoff pilots.
        cuts = drill(xy, HEAD_SCREWS, 5.08, -1.0, 14.43)
        cuts += drill(xy, HEAD_SCREWS, 2.3, 14.0, T + 1.0)
        cuts += drill(xy, CASE_SCREWS, 1.44, -1.0, 6.7)
        cuts += drill(xy, MAGNETS, MAGNET_D, -1.0, MAGNET_H)
        cuts += drill(xy, [(5.42, 25.05), (-4.74, 25.05), (5.42, -25.05), (-4.74, -25.05)], 1.44, -1.0, 6.7)  # fmt: skip
        cuts += drill(xy, [(24.0, 12.4), (24.0, -12.4)], 1.76, 12.52, T + 1.0)
        cuts += drill(xy, [(-7.77, 10.83), (-7.77, -9.57)], 1.76, 12.2, T + 1.0)
        cuts += drill(xy, [(-36.34, -7.71), (-36.34, -12.02)], 1.76, 10.62, T + 1.0)
        for x, y, _, _ in hip_pockets().values():
            cuts += drill(xy, ear_holes(x, y), 1.74, 9.6, T + 1.0)
        for op in cuts:
            self.add_operation(op)

        self.add_anchor(make_anchor("center"))
        for corner, (x, y, yaw, _) in hip_pockets().items():
            sx = math.cos(math.radians(yaw))
            pocket = self.add_anchor(
                make_anchor(f"hip_{corner}", (x, y, T), z_axis=(0, 0, 1), x_axis=(sx, 0, 0))
            )
            self.add_interface(ServoPocket(frame=SERVO["frame"]), pocket, group="hips")
        bay_anchor = self.add_anchor(make_anchor("bay", z_down=True))
        self.add_interface(PlaneFace(name="bay"), bay_anchor)
        self.add_anchor(make_anchor("shell", (0.0, 0.0, T)))
        self.add_anchor(make_anchor("cover"))
        for k, (x, y) in enumerate(HEAD_SCREWS, start=1):
            a = self.add_anchor(make_anchor(f"head_screw_{k}", (x, y, 14.43), z_down=True))
            self.add_interface(
                ScrewHole(size=CASE_SCREW, depth=T - 14.43, thread=False), a, group="head_screws"
            )
        self.paint(COLOR_FRAME)


# ── Bottom cover ─────────────────────────────────────────────────────────────
@part(
    category="Sesame/Printed parts",
    name="Bottom cover",
    bom={"procurement": "make", "material": "PLA", "designation": "Sesame bottom cover"},
)
class BottomCover(Part):
    """Bottom cover: a drafted plate that closes the battery trough, screwed to
    the chassis at both ends, with four pockets for 5 x 2 mm magnets.

    Body frame, z -7.27..0. Anchors: ``mount`` (on the chassis' ``cover``),
    ``case_screw_1`` / ``_2`` (``ScrewHole``, group ``case_screws``)."""

    def __init__(self):
        super().__init__()
        xy, yz, H = self.xy(), self.yz(), COVER_HEIGHT
        # Drafted plate: (y, z) section along the body.
        yb = 17.43  # half width of the flat bottom
        section = [(-yb, -H), (yb, -H), (SIDE_Y0, -H + (SIDE_Y0 - yb) / SIDE_DRAFT),
                   (SIDE_Y0, 0.0), (-SIDE_Y0, 0.0), (-SIDE_Y0, -H + (SIDE_Y0 - yb) / SIDE_DRAFT)]  # fmt: skip
        self.add_operation(prism(yz, section, -L2, L2))
        # Plan features: servo slots (they stop above the drafted bottom),
        # cable slots and the front step.
        x0, x1, yc = CABLE_SLOT
        r = (x1 - x0) / 2
        for s in (1, -1):
            for a, b in ((REAR_LAND[1], MID_LAND[0]), (MID_LAND[1], FRONT_LAND[0])):
                slot = box_outline(a, b, *sorted((s * SLOT_Y, s * 40.0)))
                self.add_operation(prism(xy, slot, -3.27, 1.0, cut=True))
            cable = [(x0, 40.0), (x0, yc, 1.0), (x1, yc), (x1, 40.0)]
            self.add_operation(
                prism(xy, cable if s > 0 else mirror_y(cable), -H - 1, 1.0, cut=True)
            )
        self.add_operation(prism(xy, FRONT_STEP, -H - 1, 1.0, cut=True))
        # Bevelled front and rear bottom edges, (x, z).
        for pts, y in (
            ([(37.40, -4.73), (34.86, -H), (34.86, -H - 1), (41.0, -H - 1), (41.0, -4.73)], 15.0),
            ([(L2, -4.73), (37.07, -H), (37.07, -H - 1), (41.0, -H - 1), (41.0, -4.73)], FAR),
            ([(-L2, -4.73), (-38.87, -5.48), (-34.53, -H), (-34.53, -H - 1),
              (-41.0, -H - 1), (-41.0, -4.73)], FAR),
        ):  # fmt: skip
            self.add_operation(side_prism(self, pts, -y, y, cut=True))
        # Trough under the cells: 8.66 mm radii flaring to the parting plane.
        z_ax, R, f = _BAY_Z, 8.66, 2.54
        z_mid, y_mid, y_top = -1.12, 13.22, 15.32
        big = math.tan(math.acos((z_ax - z_mid) / R) / 4)
        small = -math.tan(math.acos((z_mid + f) / f) / 4)
        trough = [(-_BAY_Y, z_ax - R), (_BAY_Y, z_ax - R, big), (y_mid, z_mid, small),
                  (y_top, 0.0), (y_top, 1.0), (-y_top, 1.0), (-y_top, 0.0, small),
                  (-y_mid, z_mid, big)]  # fmt: skip
        self.add_operation(prism(yz, trough, -24.81, 26.39, cut=True))
        cuts = drill(xy, CASE_SCREWS, 7.0, -H - 1, -6.2)
        cuts += drill(xy, CASE_SCREWS, 5.84, -H - 1, -1.8)
        cuts += drill(xy, CASE_SCREWS, 2.3, -2.0, 1.0)
        cuts += drill(xy, MAGNETS, MAGNET_D, -MAGNET_H, 1.0)
        for op in cuts:
            self.add_operation(op)
        self.paint(COLOR_PRINTED)
        self.add_anchor(make_anchor("mount"))
        belly = [(34.5, yb), (34.5, -yb), (-34.5, yb), (-34.5, -yb)]
        for k, (x, y) in enumerate(belly, start=1):  # corners the belly rests on
            self.add_anchor(make_anchor(f"belly_{k}", (x, y, -H), z_down=True))
        for k, (x, y) in enumerate(CASE_SCREWS, start=1):
            a = self.add_anchor(make_anchor(f"case_screw_{k}", (x, y, -1.8), z_down=True))
            self.add_interface(
                ScrewHole(size=CASE_SCREW, depth=1.8, thread=False), a, group="case_screws"
            )


# ── Head ─────────────────────────────────────────────────────────────────────
# Side profiles are (x, z) and sections (y, z), z from the parting plane.
_TILT = math.tan(math.radians(FACE_TILT_DEG))  # face lean-back, mm per mm up
Z0, Z1 = T, T + HEAD_HEIGHT  # shell bottom, ear tips
Z_ROOF = 49.35
_OUTER_SIDE = [(L2, Z0), (L2, 21.91), (29.99, 48.16), (28.28, Z_ROOF), (-27.30, Z_ROOF),
               (-L2, 37.09), (-L2, Z0)]  # fmt: skip
_OUTER_SECTION = [(18.69, Z0), (18.69, 31.64), (14.06, 48.13), (12.45, Z_ROOF)]
_INNER_SECTION = [(16.66, Z0), (16.66, 31.36), (12.31, 46.86), (10.69, 48.08)]
_CAVITY = [(34.90, Z0), (35.04, 18.87), (24.33, 48.08), (-25.69, 48.08),
           (-38.34, 35.49), (-38.34, Z0)]  # fmt: skip
# Slot behind the face for the OLED module and the face plate.
_DISPLAY_BAY = [(38.34, Z0), (38.34, 21.69), (38.54, 21.76), (29.18, 47.48), (8.97, 40.12), (16.0, Z0)]
DISPLAY_BAY_Y = 14.17
FACE_WINDOW = (21.7, 12.65)  # clear opening, across x up the face
PLATE = (25.44, 15.19, 1.37)  # width, height, thickness
SWITCH = "rocker-kcd1"
SWITCH_CUTOUT = (19.17, 12.9)  # KCD1 rocker, across x up the slope


# Corner bevels: vertical at the front and rear, then following the leaning face
# and the rear slope.
_CORNER_BEVELS = (
    ((L2, 15.52, Z0), (1.0, 1.0, 0.0)),
    ((L2, 15.52, 21.91), (0.664, 0.707, 0.243)),
    ((-L2, 17.42, Z0), (-1.0, 1.0, 0.0)),
    ((-L2, 15.88, 37.09), (-0.457, 0.624, 0.634)),
)

_INNER_BEVELS = (
    ((-38.34, 15.39, Z0), (-1.0, 1.0, 0.0)),
    ((-38.34, 14.20, 35.49), (-0.457, 0.624, 0.634)),
)


def _closed(half):
    """A symmetric section from its +Y half, bottom to top."""
    return half + [(-y, z) for y, z in reversed(half)]


def _face_point(up: float, inward: float = 0.0):
    """(x, z) of a point ``up`` along the face from its lower edge, ``inward``
    behind the outer surface."""
    a = math.radians(FACE_TILT_DEG)
    c, s = math.cos(a), math.sin(a)
    return (L2 - up * s - inward * c, 21.91 + up * c - inward * s)


def _face_block(up0, up1, in0, in1):
    return [_face_point(up0, in0), _face_point(up1, in0), _face_point(up1, in1),
            _face_point(up0, in1)]  # fmt: skip


FACE_UP = 15.46  # centre of the window up the face


@part(
    category="Sesame/Printed parts",
    name="Head shell",
    bom={"procurement": "make", "material": "PLA", "designation": "Sesame head shell"},
)
class BodyShell(Part):
    """The hollow faceted head: a leaning face with the display window, two
    ears, drafted sides notched over the hip servos, and a rear slope with
    the power-switch cut-out.

    Body frame. Anchors / interfaces:

    * ``base`` -- on the chassis' ``shell`` seat;
    * ``face`` -- centre of the display window on the outer face (+Z out of
      the face, +X to the robot's left);
    * ``plate`` -- the seat of the face plate behind the window;
    * ``display`` -- where the display module's glass lands, behind the plate;
    * ``switch`` -- ``PanelMountHole`` in the rear slope for the KCD1 rocker.
    """

    def __init__(self):
        super().__init__()
        xy, yz = self.xy(), self.yz()

        def solid(side, section, half_y=FAR):
            return common(
                side_prism(self, side, -half_y, half_y),
                prism(yz, _closed(section), -FAR, FAR),
            )

        w = DISPLAY_BAY_Y
        inner_corners = [
            trim(self, (x, s * y, z), (nx, s * ny, nz), cut=False)
            for s in (1, -1)
            for (x, y, z), (nx, ny, nz) in _INNER_BEVELS
        ]
        cavity = minus(solid(_CAVITY, _INNER_SECTION), *inner_corners)
        self.add_operation(
            minus(solid(_OUTER_SIDE, _OUTER_SECTION), cavity, side_prism(self, _DISPLAY_BAY, -w, w))
        )
        for s in (1, -1):  # bevelled corners: (point, outward normal)
            for (x, y, z), (nx, ny, nz) in _CORNER_BEVELS:
                self.add_operation(trim(self, (x, s * y, z), (nx, s * ny, nz)))
        # Screw bosses in the four corners.
        h = Z0 + 3.17
        front = [(38.4, 13.87), (32.70, 13.87), (29.48, 16.70), (31.0, 16.70), (36.5, 16.70), (38.4, 14.8)]
        rear = [(-38.4, 14.96), (-33.72, 14.96), (-32.30, 16.70), (-37.1, 16.70), (-38.4, 15.4)]
        for pts in _both_sides([front, rear]):
            self.add_operation(prism(xy, pts, Z0, h))
        # Pad under the roof with a magnet pocket.
        pad = [(24.36, 3.81), (15.75, 3.81, 1.0), (15.75, -3.81), (24.36, -3.81)]
        self.add_operation(prism(xy, pad, 46.33, 48.10))
        for op in drill(xy, [(15.75, 0.0)], 5.24, 46.0, 48.45):
            self.add_operation(op)
        # Recessed panel lines along the drafted sides.
        for x0, x1, z in ((-15.7, 29.7, 33.11), (-32.9, -19.0, 37.43)):
            y = 18.69 - (z - 31.64) * 0.2804
            band = [(y - 0.24, z - 0.07), (y + 0.3, z + 0.08), (y - 0.39, z + 2.53),
                    (y - 0.93, z + 2.38)]  # fmt: skip
            for pts in (band, [(-a, b) for a, b in band]):
                self.add_operation(prism(yz, pts, x0, x1, cut=True))
        # Ears.
        ear = [(30.31, 47.30), (30.31, 52.62, -QUARTER), (29.04, Z1), (22.47, Z1),
               (18.31, 50.25), (16.15, Z_ROOF), (16.15, 48.1), (28.0, 48.1)]  # fmt: skip
        for y0, y1 in ((4.95, 14.66), (-14.66, -4.95)):
            self.add_operation(side_prism(self, ear, y0, y1))
            # Blind pilot up into each ear from the head's inside.
            ear_axis = plane_from_normal(
                self, (25.24, (y0 + y1) / 2 - math.copysign(0.23, y0), 45.48), (0.42, 0.0, 0.91)
            )
            self.add_operation(drill(ear_axis, [(0.0, 0.0)], 2.0, 0.0, 5.3)[0])
        # Pilots for the display module's lower screws, square to the face.
        t = math.radians(FACE_TILT_DEG)
        for y in (14.93, -14.93):
            pilot = plane_from_normal(self, (33.45, y, 22.36), (math.cos(t), 0.0, math.sin(t)))
            self.add_operation(drill(pilot, [(0.0, 0.0)], 1.76, 0.0, 4.6)[0])
        # Notches over the hip servos.
        r = 1.90
        notch = [(-8.62, Z0 - 1), (9.40, Z0 - 1), (9.40, Z0 + 0.3), (8.13, Z0 + 1.27),
                 (8.13, 24.59 - r, QUARTER), (8.13 - r, 24.59), (-7.35 + r, 24.59, QUARTER),
                 (-7.35, 24.59 - r), (-7.35, Z0 + 1.27), (-8.62, Z0 + 0.3)]  # fmt: skip
        self.add_operation(side_prism(self, notch, -FAR, FAR, cut=True))
        # Cable opening at the rear (toward the USB port).
        r = 2.05
        port = [(-5.24, Z0 - 1), (6.02, Z0 - 1), (6.02, 21.74 - r, QUARTER), (6.02 - r, 21.74),
                (-5.24 + r, 21.74, QUARTER), (-5.24, 21.74 - r)]  # fmt: skip
        self.add_operation(prism(yz, port, -L2 - 1, -36.0, cut=True))
        # Display window and switch cut-out, square to their faces.
        ww, wh = FACE_WINDOW
        window = _face_block(FACE_UP - wh / 2, FACE_UP + wh / 2, -1.0, 3.0)
        self.add_operation(side_prism(self, window, -ww / 2, ww / 2, cut=True))
        (sx, sz), (nx, nz) = self.switch_seat()
        a, b = SWITCH_CUTOUT[1] / 2, 4.0
        hole = [(sx + i * a * -nz + j * b * nx, sz + i * a * nx + j * b * nz)
                for i, j in ((-1, -1), (1, -1), (1, 1), (-1, 1))]  # fmt: skip
        sw = SWITCH_CUTOUT[0] / 2
        self.add_operation(side_prism(self, hole, -sw, sw, cut=True))
        for op in drill(xy, HEAD_SCREWS, 1.76, Z0 - 1, h + 0.01):
            self.add_operation(op)
        self.paint(COLOR_PRINTED)

        self.add_anchor(make_anchor("base", (0.0, 0.0, Z0)))
        t = math.radians(FACE_TILT_DEG)
        out = (math.cos(t), 0.0, math.sin(t))
        # The display module hangs header down: its x runs to the robot's right.
        # It sits 0.7 mm below the window's centre, clear of the shell's roof.
        seats = (
            ("face", FACE_UP, 0.0, 1),
            ("plate", FACE_UP, 1.03, 1),
            ("display", FACE_UP - 0.7, 1.03 + PLATE[2], -1),
        )
        for name, up, inward, left in seats:
            x, z = _face_point(up, inward)
            self.add_anchor(
                make_anchor(name, (x, 0.0, z), z_axis=out, x_axis=(0, left, 0))
            )
        switch = self.add_anchor(
            make_anchor("switch", (sx, 0.0, sz), z_axis=(nx, 0.0, nz), x_axis=(0, 1, 0))
        )
        self.add_interface(PanelMountHole(kind=SWITCH, wall=1.27), switch)

    @staticmethod
    def switch_seat():
        """((x, z), (nx, nz)): centre and outward normal of the switch cut-out."""
        n = math.hypot(12.31, 12.26)
        return (-33.89, 42.79), (-12.26 / n, 12.31 / n)


@part(
    category="Sesame/Printed parts",
    name="Face plate",
    bom={"procurement": "make", "material": "PLA", "designation": "Sesame face plate"},
)
class FacePlate(Part):
    """The flat panel behind the display window. Frame: centred on its front
    face, +Z out of the face, +X to the robot's left. Anchor: ``mount``."""

    def __init__(self):
        super().__init__()
        w, h, t = PLATE
        self.add_operation(
            prism(self.xy(), box_outline(-w / 2, w / 2, -h / 2, h / 2), -t, 0.0)
        )
        self.paint(COLOR_FACE_PLATE)
        self.add_anchor(make_anchor("mount"))
        self.add_anchor(make_anchor("back", (0.0, 0.0, -t), z_down=True))


if __name__ == "__main__":
    show(BodyShell())
# %%
