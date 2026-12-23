# %%
"""The three functional groups of the robot, one sub-assembly each.

* :class:`SesameBody` -- the grounded printed body: chassis, head shell with
  its face plate, display and power switch, bottom cover, and their screws.
  Exposes the four hip ``ServoPocket`` s and the electronics ``bay``.
* :class:`SesameElectronics` -- the battery in the chassis trough and the
  controller board on the deck.
* :class:`SesameLeg` -- hip servo => horn -> femur <- horn <= knee servo -> foot,
  ``=>`` a servo output turning a horn, ``->`` a rigid seat. The hip servo
  stands in the chassis; the knee servo sits in the foot and pushes against the
  femur, so it moves with the foot.

Nothing is placed by coordinates: every component sits on an anchor of its
parent or connects through an interface.
"""

import math
from typing import ClassVar, Dict, Literal

from cadbuildr.electronics.boards.displays import OledModule
from cadbuildr.electronics.enclosures.panel_parts import PanelMountPart
from cadbuildr.foundation import (
    Assembly,
    BoolParameter,
    FloatParameter,
    JointLimits,
    RigidJoint,
    make_anchor,
    show,
)
from cadbuildr.foundation.interfaces import PlaneFace
from cadbuildr.foundation.library import Num, assembly
from cadbuildr.robotics.horns import ServoHorn
from cadbuildr.robotics.kinematics import Posable, ServoJoint, attach, mount_servo
from cadbuildr.robotics.legs import LegChain
from cadbuildr.robotics.servos import HobbyServo
from cadbuildr.stdlib.fasteners.screws_and_bolts.pan_head_screws_part import (
    PanHeadScrew,
)

from .constants import (
    CASE_SCREW,
    FRAME_HEIGHT,
    HORN_ARM_LENGTH,
    HORN_SCREW,
    HORN_STYLE,
    SCREW_LEN,
    SERVO_MODEL,
)
from .electronics import Battery, ControllerBoard, RobotEyes
from .frame import SWITCH, BodyShell, BottomCover, FacePlate, InternalFrame, hip_pockets
from .leg import SERVO, SesameFemur, SesameFoot

LEGS = ("front_left", "front_right", "rear_left", "rear_right")


def rigid(parent_anchor, child_anchor):
    """Rigid joint seating ``child_anchor`` on ``parent_anchor`` (axes aligned)."""
    return RigidJoint(
        parent_anchor=parent_anchor,
        child_anchor=child_anchor,
        flip=BoolParameter(value=False),
    )


def case_screw():
    return PanHeadScrew(CASE_SCREW, SCREW_LEN, with_thread=False)


def horn_screw():
    return PanHeadScrew(HORN_SCREW, SCREW_LEN, with_thread=False)


@assembly(category="Sesame/Assemblies", name="Body")
class SesameBody(Assembly):
    """The printed body with the parts fixed to it: the chassis (grounded),
    the head shell (face plate, display, power switch) and the bottom cover.

    Interfaces: ``hip_<corner>`` (``ServoPocket``, group ``hips``) and ``bay``
    (``PlaneFace``). Anchor ``center``: the body origin.

    Args:
        screws: model the cover and head screws.
    """

    def __init__(self, screws: bool = True):
        super().__init__()
        self.frame_part = frame = InternalFrame()
        self.ground(frame.anchor("center"))
        self.shell = shell = BodyShell()
        self.add_joint(rigid(frame.anchor("shell"), shell.anchor("base")))
        self.plate = plate = FacePlate()
        self.add_joint(rigid(shell.anchor("plate"), plate.anchor("mount")))
        self.add_joint(rigid(plate.anchor("mount"), RobotEyes().anchor("mount")))
        # The display lies behind the plate, header down, its active area
        # centred on the window.
        self.oled = oled = OledModule("0.96")
        screen = oled.interface("port_DS1").anchor
        self.add_joint(rigid(shell.anchor("display"), screen))
        self.switch = PanelMountPart(SWITCH)
        self.connect(self.switch.interface("seat"), shell.interface("switch"))
        self.cover = cover = BottomCover()
        self.add_joint(rigid(frame.anchor("cover"), cover.anchor("mount")))
        self.screws = []
        if screws:
            self.screws += self.connect_all(case_screw, cover.group("case_screws"))
            self.screws += self.connect_all(case_screw, frame.group("head_screws"))
        self.add_anchor(make_anchor("center"))
        # body-origin reference robotics ground_on_toes reads (added before
        # placement so it chains up once the body is grounded)
        self.add_anchor(make_anchor("_origin"))
        self.expose(frame.interface("bay"), "bay")
        for leg in LEGS:
            self.expose(frame.interface(f"hip_{leg}"), f"hip_{leg}", group="hips")


@assembly(category="Sesame/Assemblies", name="Electronics bay")
class SesameElectronics(Assembly):
    """Battery and controller on their seats, in body coordinates: the cells
    lie fore-aft in the trough between chassis and cover, the board on the
    deck with its USB-C socket at the head's rear opening.

    Interface ``bay`` (``PlaneFace``, normal up): connects to the body's."""

    BATTERY_SEAT = (0.79, 0.0, 3.74)
    BOARD_SEAT = (-20.6, 0.4, FRAME_HEIGHT + 1.5)

    def __init__(self):
        super().__init__()
        bay = self.add_anchor(make_anchor("bay"))
        self.add_interface(PlaneFace(name="bay"), bay)
        self.battery, self.board = Battery(), ControllerBoard()
        seat = self.add_anchor(make_anchor("battery_seat", self.BATTERY_SEAT))
        self.add_joint(rigid(seat, self.battery.anchor("mount")))
        seat = self.add_anchor(  # board +Y (the USB socket) to the rear
            make_anchor("board_seat", self.BOARD_SEAT, z_axis=(0, 0, 1), x_axis=(0, 1, 0))
        )
        self.add_joint(rigid(seat, self.board.anchor("mount")))


def clocked_drive(asm, servo, horn, angle, *, name, sign, zero, limits) -> ServoJoint:
    """Press ``horn`` on ``servo`` and turn it to pose ``angle`` (deg).

    The horn goes on the spline at any tooth, so the pose range ``limits`` is
    the servo's travel shifted by the clocking the horn is fitted at; ``zero``
    is the horn direction (deg from the servo's +X) where the pose reads 0."""
    lo, hi = limits
    if abs((hi - lo) - servo.travel_deg) > 1e-6:
        raise ValueError(f"{name}: {limits} is not the servo's {servo.travel_deg} deg")
    joint = ServoJoint(name, servo, None, lo, hi, sign, zero)
    joint.check(angle)
    joint.connection = asm.connect(
        horn.interface("spline"),
        servo.interface("output"),
        name=name,
        angle=math.radians(sign * (angle + zero)),
    )
    ends = sorted(math.radians(sign * (a + zero)) for a in limits)
    joint.joint.limits = JointLimits(
        min=FloatParameter(value=ends[0]), max=FloatParameter(value=ends[1])
    )
    joint.joint.resolve()  # validates the limits
    return joint


@assembly(
    category="Sesame/Assemblies",
    name="Leg (hip servo, femur, knee servo, foot)",
    configurations={
        "Stand": dict(hip=0, knee=0),
        "Step forward": dict(hip=25, knee=35),
        "Foot level": dict(hip=0, knee=90),
        "Foot up": dict(hip=0, knee=180),
    },
)
class SesameLeg(Posable, Assembly):
    """One leg. The hip servo is this assembly's base: ``mount`` is its ear
    flange (``ServoFlange``), connecting to a body hip pocket.

    Pose angles, 0 = the stand pose (femur along the body diagonal, foot
    straight down): positive ``hip`` swings the foot forward, positive ``knee``
    lifts it outward -- the same on every corner. The knee servo stands at the
    end of its travel in the stand pose: a foot cannot tuck in under the body.

    ``self.chain`` is the robotics ``LegChain``.

    Args:
        hip: hip angle (front legs -135..45, rear legs -45..135).
        knee: knee angle (0 down, 90 level, 180 straight up).
        corner: body corner the leg is built for.
        screws: model the ear and horn screws.
    """

    POSES: ClassVar[Dict[str, Dict[str, float]]] = {"stand": {"hip": 0.0, "knee": 0.0}}

    def __init__(
        self,
        hip: Num(min=-135, max=135, step=5, unit="deg") = 0.0,
        knee: Num(min=0, max=180, step=5, unit="deg") = 0.0,
        corner: Literal[
            "front_left", "front_right", "rear_left", "rear_right"
        ] = "front_left",
        screws: bool = True,
    ):
        super().__init__()
        if corner not in LEGS:
            raise ValueError(f"Unknown leg {corner!r}; expected one of {LEGS}")
        self.corner = corner
        front, left = corner.startswith("front"), corner.endswith("left")
        # Diagonal corners share the femur's hand; the foot takes the other.
        mirrored = front != left
        self.femur = femur = SesameFemur(mirrored=mirrored)
        self.foot = foot = SesameFoot(mirrored=not mirrored)
        self.hip_servo = hip_servo = HobbyServo(model=SERVO_MODEL)
        self.knee_servo = knee_servo = HobbyServo(model=SERVO_MODEL)
        self.horns = hip_horn, knee_horn = [
            ServoHorn(HORN_STYLE, SERVO["spline"], HORN_ARM_LENGTH) for _ in range(2)
        ]
        self.ground(hip_servo)
        self.expose(hip_servo.interface("flange"), "mount")

        hip_sign = -1.0 if left else 1.0  # forward: clockwise on the left side
        hip_joint = clocked_drive(
            self,
            hip_servo,
            hip_horn,
            hip,
            name="hip",
            sign=hip_sign,
            zero=hip_sign * hip_pockets()[corner][3],
            limits=(-135.0, 45.0) if front else (-45.0, 135.0),
        )
        attach(self, femur, hip_horn, mount="horn")
        self.connect(knee_horn.interface("face"), femur.interface("knee_horn"))
        knee_joint = clocked_drive(
            self,
            knee_servo,
            knee_horn,
            knee,
            name="knee",
            sign=-1.0 if mirrored else 1.0,
            zero=-90.0,
            limits=(0.0, 180.0),
        )
        mount_servo(self, knee_servo, foot.interface("knee_servo"))
        self.chain = LegChain(
            hip_servo, knee_servo, femur, foot, hip_joint, knee_joint, self.horns
        )
        self.add_servo_joint(hip_joint, "hip")
        self.add_servo_joint(knee_joint, "knee")
        self.screws = []
        if screws:
            for servo in (hip_servo, knee_servo):
                self.screws += self.connect_all(case_screw, servo.group("ears"))
            self.screws += self.connect_all(horn_screw, femur.group("horn_screws"))

    @property
    def hip(self):
        return self.chain.hip

    @property
    def knee(self):
        return self.chain.knee

    @property
    def angles(self):
        """``(hip_deg, knee_deg)`` from the stand pose."""
        return (self.hip.angle_deg, self.knee.angle_deg)

    def set_angles(self, hip: float = 0.0, knee: float = 0.0):
        """Drive both servos (pose degrees); raises ``ServoTravelError``
        outside their travel."""
        return self.set_pose({"hip": hip, "knee": knee})


if __name__ == "__main__":
    show(SesameLeg(hip=20.0, knee=40.0))
# %%
