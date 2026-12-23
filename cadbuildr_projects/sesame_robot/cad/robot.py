# %%
"""The full Sesame ESP32 quadruped: body + electronics + four legs.

Hierarchy (one sub-assembly per functional group, see :mod:`.assemblies`)::

    SesameRobot
      SesameBody          grounded: chassis, head, face plate, display, switch, cover
      SesameElectronics   connect(bay <-> body.bay)
      SesameLeg x 4       connect(hip servo flange <-> body.hip_<corner> pocket)
        hip servo => horn -> femur <- horn <= knee servo -> foot (+ screws)

Every joint reads 0 in the stand pose, so a pose is a table
``{leg: (hip_deg, knee_deg)}`` -- positive hip swings a foot forward,
positive knee lifts it outward, on every leg. ``pose`` is a configuration
input: the viewer switches between the poses of the Sesame firmware, or plays
its ``walk`` one keyframe at a time with ``gait_frame``::

    show(SesameRobot(pose="rest", grounded=True))
    show(SesameRobot(pose="walk", gait_frame=2, grounded=True))
    robot.set_pose("wave")                    # re-pose a built robot
    robot.interference()                      # parts that clash in this pose
    robot.bom()                               # bill of materials rows
"""

from cadbuildr.foundation import Assembly, show
from cadbuildr.foundation.library import Num, OneOf, assembly
from cadbuildr.foundation.math_utils import compose_tf, invert_tf, tf_relative_to_frame
from cadbuildr.robotics.posing import Gait, apply_leg_poses, ground_on_toes

from .assemblies import LEGS, SesameBody, SesameElectronics, SesameLeg

FRONT_LEGS = tuple(leg for leg in LEGS if leg.startswith("front"))
REAR_LEGS = tuple(leg for leg in LEGS if leg.startswith("rear"))

# ── Poses ───────────────────────────────────────────────────────────────────
# Servo angles (0..180 deg) of the Sesame firmware's stand pose, by channel:
# 1 / 2 are the front / rear hips, 3 / 4 the front / rear knees.
FIRMWARE_STAND = dict(R1=135, R2=45, L1=45, L2=135, R3=180, R4=0, L3=0, L4=180)
# leg -> ((hip channel, sense), (knee channel, sense)): pose = sense * (angle - stand)
CHANNELS = {
    "front_left": (("L1", -1), ("L3", 1)),
    "front_right": (("R1", 1), ("R3", -1)),
    "rear_left": (("L2", -1), ("L4", -1)),
    "rear_right": (("R2", 1), ("R4", 1)),
}


def from_firmware(**angles: float) -> dict:
    """The ``{leg: (hip, knee)}`` table of firmware servo angles, channels left
    out standing."""
    unknown = set(angles) - set(FIRMWARE_STAND)
    if unknown:
        raise ValueError(f"Unknown servo channels {sorted(unknown)}")
    a = {**FIRMWARE_STAND, **angles}
    return {
        leg: tuple(float(s * (a[ch] - FIRMWARE_STAND[ch])) for ch, s in joints)
        for leg, joints in CHANNELS.items()
    }


# The poses of upstream's firmware (movement-sequences.h).
POSES = {
    "stand": {},
    "rest": from_firmware(**{ch: 90 for ch in FIRMWARE_STAND}),
    "wave": from_firmware(R4=80, L3=180, L2=90, R1=100),
    "bow": from_firmware(L1=0, R1=180, L2=180, R2=0, L3=90, R3=90),
    "pushup": from_firmware(L1=0, R1=180, L3=90, R3=90),
    "crab": from_firmware(R1=90, R2=90, L1=90, L2=90, L3=45, L4=135),
    "shrug": from_firmware(R3=0, R4=180, L3=180, L4=0),
    "dead": from_firmware(R3=90, R4=90, L3=90, L4=90),
}
_A_SWINGS = dict(R1=170, L2=106, L1=78, R2=18)
_B_SWINGS = dict(L1=10, R2=76, R1=102, L2=164)
_A_UP = dict(R3=143, L4=148, L3=10, R4=14)
_B_UP = dict(R3=171, L4=176, L3=38, R4=42)
GAITS = {
    "walk": Gait(
        "walk",
        [
            from_firmware(**_A_SWINGS, **_A_UP),
            from_firmware(**_A_SWINGS, **_B_UP),
            from_firmware(**_B_SWINGS, **_B_UP),
            from_firmware(**_B_SWINGS, **_A_UP),
        ],
    )
}
POSE_CHOICES = {**{k: "pose" for k in POSES}, **{k: "gait" for k in GAITS}}


@assembly(
    category="Sesame",
    name="Sesame quadruped",
    configurations={
        "Rest (on the floor)": dict(pose="rest", grounded=True),
        "Wave (on the floor)": dict(pose="wave", grounded=True),
        "Walk, frame 1 (on the floor)": dict(pose="walk", gait_frame=1, grounded=True),
    },
)
class SesameRobot(Assembly):
    """Sesame ESP32 quadruped robot, posed by joint angles.

    The body is grounded; the electronics bay and the four legs connect to
    it through interfaces. ``self.legs[leg]`` are the leg sub-assemblies
    (``self.hips`` / ``self.knees``: their servo joints, ``self.feet``: the
    feet). Re-pose a built robot with :meth:`set_pose`.

    Args:
        pose: a named pose (stand, rest, wave, bow, pushup, crab, shrug,
            dead), the ``walk`` gait (see ``gait_frame``) or a table
            ``{leg: (hip_deg, knee_deg)}``.
        gait_frame: keyframe of the gait (wraps around); ignored for poses.
        grounded: rest on the floor on its lowest toes or belly (the body
            tilts) instead of holding the body level at ride height, like a
            robot on a test stand.
        screws: model the screws.
    """

    def __init__(
        self,
        pose: OneOf[POSE_CHOICES] = "stand",
        gait_frame: Num(min=0, max=3, step=1, integer=True, unit=None) = 0,
        grounded: bool = False,
        screws: bool = True,
    ):
        super().__init__()
        self.body = body = SesameBody(screws=screws)
        self.shell = body.shell
        ground_on_toes(self, body, [])  # grounds the body at its origin
        self._ground_joint = self.__dict__["_floor_ground_joint"]

        self.electronics = SesameElectronics()
        self.connect(self.electronics.interface("bay"), body.interface("bay"))

        self.legs, self.hips, self.knees, self.feet = {}, {}, {}, {}
        for leg in LEGS:
            limb = SesameLeg(corner=leg, screws=screws)
            self.connect(limb.interface("mount"), body.interface(f"hip_{leg}"))
            self.legs[leg] = limb
            self.hips[leg], self.knees[leg], self.feet[leg] = (
                limb.hip,
                limb.knee,
                limb.foot,
            )
        # Ride height: the stand pose's toes on the floor.
        self.ride_height = -min(self._z_in_body(a) for a in self.contacts())
        self.set_pose(pose, grounded=grounded, gait_frame=gait_frame)

    def contacts(self) -> list:
        """The anchors that can touch the floor: toe corners and belly."""
        toes = [
            self.feet[leg].anchor(f"toe_{k}") for leg in LEGS for k in range(1, 5)
        ]
        return toes + [self.body.cover.anchor(f"belly_{k}") for k in range(1, 5)]

    # ── posing ────────────────────────────────────────────────────────────
    def pose_table(self, pose, gait_frame: int = 0) -> dict:
        """The ``{leg: (hip, knee)}`` table a pose input stands for."""
        if isinstance(pose, str):
            if pose in POSES:
                return POSES[pose]
            if pose in GAITS:
                return GAITS[pose].frame(int(gait_frame))
            raise ValueError(
                f"Unknown pose {pose!r}; expected one of {list(POSE_CHOICES)}"
            )
        unknown = set(pose) - set(LEGS)
        if unknown:
            raise ValueError(f"Unknown legs {sorted(unknown)}; expected {LEGS}")
        return pose

    def set_pose(self, pose, grounded: bool = False, gait_frame: int = 0):
        """Drive the servos to ``pose`` (see the class Args); every angle is
        checked before any joint moves. ``grounded``: see the class Args."""
        table = self.pose_table(pose, gait_frame)
        apply_leg_poses({k: leg.chain for k, leg in self.legs.items()}, table)
        if grounded:
            ground_on_toes(self, self.body, self.contacts())
        else:
            self._ground_joint.child_anchor = self._body_fixed_floor()
            self._ground_joint.resolve()
        return self

    def _body_fixed_floor(self):
        """Floor point under the level body at the stand pose's ride height."""
        return self.body.anchor("center").offset(
            [0.0, 0.0, -self.ride_height], name="floor"
        )

    def _z_in_body(self, anchor) -> float:
        """Height of ``anchor`` in body coordinates. Frames are walked to the
        top of their chain (rendered sub-assemblies chain to the converted
        root, not ``self.frame``)."""
        at = tf_relative_to_frame(anchor.frame)
        body = tf_relative_to_frame(self.body.anchor("center").frame)
        return compose_tf(*invert_tf(*body), *at)[0][2]

    # ── checks ────────────────────────────────────────────────────────────
    def interference(self, tolerance: float = 0.5):
        """Links that clash in the current pose: bounding boxes overlapping by
        more than ``tolerance`` mm (foundation ``check_interference``).

        Parts that touch by design are not compared: each leg's own parts, the
        body with the parts mounted in it, and the screws. What is left are
        clashes of the moving links with the body and with each other. Pass the
        robot to ``check_interference(exact=True)`` to compare real solids."""
        allow = [(self.body, self.body), (self.electronics, self.body)]
        allow += self.body.screws
        hips = [leg.hip_servo for leg in self.legs.values()]
        allow += [(a, b) for i, a in enumerate(hips) for b in hips[i + 1 :]]
        for leg in self.legs.values():
            allow += [(leg, leg), (leg.hip_servo, self.body), *leg.screws]
        hits = self.check_interference(
            tolerance=tolerance, allow=allow, include_unknown=False
        )
        return [h for h in hits if h.is_overlap]

    def bom(self):
        """Bill-of-materials rows (see :func:`..bom.bom_rows`)."""
        from .bom import bom_rows

        return bom_rows(self)


if __name__ == "__main__":
    show(SesameRobot(pose="rest", grounded=True))
# %%
