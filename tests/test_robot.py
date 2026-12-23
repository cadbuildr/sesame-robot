"""Kinematics, poses, gaits and checks of the SesameRobot (pure Python, no kernel)."""

import math

import pytest

from cadbuildr.foundation.math_utils import (
    quaternion_rotate_vector,
    tf_relative_to_frame,
)
from cadbuildr.robotics.kinematics import ServoTravelError

from cadbuildr_projects.sesame_robot.cad.assemblies import SesameLeg
from cadbuildr_projects.sesame_robot.cad.constants import FEMUR_KNEE_DROP
from cadbuildr_projects.sesame_robot.cad.robot import (
    CHANNELS,
    FIRMWARE_STAND,
    GAITS,
    LEGS,
    POSES,
    SesameRobot,
    from_firmware,
)


@pytest.fixture(scope="module")
def robot():
    return SesameRobot()


def _world(frame):
    """Robot-space transform (walked to the top of the frame chain)."""
    return tf_relative_to_frame(frame)


def _pos(frame):
    return [round(v, 6) for v in _world(frame)[0]]


def _axis(frame):
    return quaternion_rotate_vector(list(_world(frame)[1]), [0.0, 0.0, 1.0])


def _toes(robot):
    return {leg: _pos(robot.feet[leg].anchor("toe").frame) for leg in LEGS}


def _flat(robot):
    toes = _toes(robot)
    return [v for leg in LEGS for v in toes[leg]]


def _toe_bottoms(robot):
    """Lowest toe corner of each foot."""
    return {
        leg: min(_pos(foot.anchor(f"toe_{k}").frame)[2] for k in range(1, 5))
        for leg, foot in robot.feet.items()
    }


def _lowest(robot):
    return min(_pos(a.frame)[2] for a in robot.contacts())


# ── Structure ────────────────────────────────────────────────────────────────
def test_hierarchy_body_electronics_and_four_legs(robot):
    names = [c.name.value for c in robot.components]
    assert names == ["sesame_body", "sesame_electronics"] + ["sesame_leg"] * 4
    for leg in robot.legs.values():
        kinds = sorted(c.name.value for c in leg.components)
        assert kinds.count("hobby_servo") == 2
        assert kinds.count("servo_horn") == 2
        assert kinds.count("pan_head_screw") == 8  # 2 x 2 ear screws + 4 horn screws


def test_check_is_clean(robot):
    """Every component is grounded or connected: Check OK in the viewer."""
    assert robot.check() == []
    assert SesameRobot(pose="walk", gait_frame=1, grounded=True).check() == []


def test_stand_reads_zero_on_every_joint(robot):
    assert all(leg.angles == pytest.approx((0.0, 0.0)) for leg in robot.legs.values())


# ── Real kinematics: vertical hip, horizontal knee, bent femur ───────────────
def test_hips_turn_about_vertical_axes_and_knees_about_horizontal_ones(robot):
    for leg in robot.legs.values():
        assert _axis(leg.hip_servo.anchor("output").frame) == pytest.approx(
            [0, 0, 1], abs=1e-9
        )
        knee = _axis(leg.knee_servo.anchor("output").frame)
        assert knee[2] == pytest.approx(0.0, abs=1e-9)


def test_femur_is_bent_the_knee_sits_below_the_hip_horn(robot):
    for leg in robot.legs.values():
        hip = _pos(leg.femur.frame)
        knee = _pos(leg.knee_servo.anchor("output").frame)
        assert hip[2] - knee[2] == pytest.approx(FEMUR_KNEE_DROP, abs=0.01)


def test_knee_servo_moves_with_the_foot():
    leg = SesameLeg()

    def ear():
        return _pos(leg.knee_servo.anchor("ear_1").frame)

    before = ear()
    leg.set_angles(knee=90.0)
    assert math.dist(before, ear()) > 10.0


def test_stand_toes_rest_on_the_floor_left_right_symmetrically(robot):
    toes = _toes(robot)
    for end in ("front", "rear"):
        left, right = toes[f"{end}_left"], toes[f"{end}_right"]
        assert left == pytest.approx([right[0], -right[1], right[2]], abs=1e-6)
    assert _toe_bottoms(robot) == pytest.approx({leg: 0.0 for leg in LEGS}, abs=1e-3)
    x, y, _ = toes["front_left"]
    assert x > 50 and y > 40  # out on the front-left diagonal


# ── Poses ───────────────────────────────────────────────────────────────────
@pytest.mark.parametrize("pose", [p for p in POSES if p != "stand"])
def test_pose_moves_only_the_posed_legs(robot, pose):
    stand = _toes(robot)
    posed = _toes(SesameRobot(pose=pose))
    moved = {leg for leg in LEGS if posed[leg] != pytest.approx(stand[leg], abs=1e-6)}
    assert moved == {leg for leg, a in POSES[pose].items() if any(a)}


def test_pose_angles_mean_the_same_on_every_leg():
    """+hip swings a foot forward (+X); +knee lifts it outward."""
    base = _toes(SesameRobot())
    fwd = _toes(SesameRobot(pose={leg: (20.0, 0.0) for leg in LEGS}))
    out = _toes(SesameRobot(pose={leg: (0.0, 40.0) for leg in LEGS}))
    for leg in LEGS:
        assert fwd[leg][0] > base[leg][0] + 3.0
        assert math.hypot(*out[leg][:2]) > math.hypot(*base[leg][:2]) + 5.0
        assert out[leg][2] > base[leg][2] + 1.0


def test_firmware_angles_become_pose_angles():
    assert all(a == (0.0, 0.0) for a in from_firmware().values())
    # every servo centred: legs straight out sideways, feet level
    assert POSES["rest"] == {
        "front_left": (-45.0, 90.0),
        "front_right": (-45.0, 90.0),
        "rear_left": (45.0, 90.0),
        "rear_right": (45.0, 90.0),
    }
    with pytest.raises(ValueError, match="Unknown servo channels"):
        from_firmware(X9=10)


@pytest.mark.parametrize("channel", sorted(FIRMWARE_STAND))
def test_model_travel_is_the_firmware_travel(channel):
    """Both ends of every servo channel (0 and 180 deg) can be reached."""
    leg, k = next(
        (leg, k)
        for leg, pair in CHANNELS.items()
        for k, (ch, _) in enumerate(pair)
        if ch == channel
    )
    limb = SesameLeg(corner=leg)
    for angle in (0, 180):
        pose = from_firmware(**{channel: angle})[leg]
        limb.set_angles(*pose)
        assert limb.angles[k] == pytest.approx(pose[k])


def test_pose_sets_joint_angles():
    robot = SesameRobot(pose="bow")
    for leg in LEGS:
        assert robot.legs[leg].angles == pytest.approx(POSES["bow"][leg])


@pytest.mark.parametrize("pose", ["stand", "rest", "walk"])
def test_set_pose_on_a_built_robot_matches_building_it_posed(pose):
    robot = SesameRobot(pose="wave")
    robot.to_dag()  # re-posing must still work after a render
    assert _flat(robot.set_pose(pose)) == pytest.approx(_flat(SesameRobot(pose=pose)))


@pytest.mark.parametrize("pose", [*POSES, *GAITS])
def test_grounded_pose_rests_on_the_floor(pose):
    robot = SesameRobot(pose=pose, grounded=True)
    assert _lowest(robot) == pytest.approx(0.0, abs=1e-3)
    down = [a for a in robot.contacts() if abs(_pos(a.frame)[2]) < 1e-3]
    assert len(down) >= 2


def test_rest_lies_level_on_the_belly():
    robot = SesameRobot(pose="rest", grounded=True)
    assert min(_toe_bottoms(robot).values()) > 0.0
    for k in range(1, 5):
        belly = _pos(robot.body.cover.anchor(f"belly_{k}").frame)
        assert belly[2] == pytest.approx(0.0, abs=1e-3)


def test_wave_lifts_the_front_left_foot():
    toes = _toe_bottoms(SesameRobot(pose="wave", grounded=True))
    assert toes["front_left"] > 50.0


def test_body_fixed_is_the_default_and_set_pose_can_switch_back():
    robot = SesameRobot(pose="wave", grounded=True)
    robot.set_pose("wave")
    body = _world(robot.body.anchor("center").frame)
    assert body[0] == pytest.approx([0.0, 0.0, robot.ride_height])
    assert body[1] == pytest.approx([1.0, 0.0, 0.0, 0.0])


# ── Gait ────────────────────────────────────────────────────────────────────
def test_walk_lifts_diagonal_pairs_in_turn_and_wraps():
    walk = GAITS["walk"]
    assert len(walk) == 4
    assert _flat(SesameRobot(pose="walk", gait_frame=5)) == pytest.approx(
        _flat(SesameRobot(pose="walk", gait_frame=1))
    )
    pairs = [("front_right", "rear_left"), ("front_left", "rear_right")]
    for frame, (up, down) in ((0, pairs), (2, pairs[::-1])):
        knees = {leg: a[1] for leg, a in walk.frame(frame).items()}
        assert min(knees[leg] for leg in up) > max(knees[leg] for leg in down) + 15


# ── Interference per pose ────────────────────────────────────────────────────
@pytest.mark.parametrize("pose,frame", [(p, 0) for p in POSES] + [("walk", i) for i in range(4)])
def test_no_clash_in_any_pose(pose, frame):
    robot = SesameRobot(pose=pose, gait_frame=frame, screws=False)
    assert robot.interference() == []


def test_interference_reports_a_clash():
    """The front and rear legs of one side swung toward each other collide."""
    pose = {"front_left": (-90.0, 0.0), "rear_left": (90.0, 0.0)}
    hits = SesameRobot(pose=pose, screws=False).interference()
    assert hits


# ── Fail loudly ──────────────────────────────────────────────────────────────
def test_servo_travel_is_enforced():
    with pytest.raises(ServoTravelError):
        SesameRobot(pose={"front_right": (0.0, -10.0)})  # no tuck under the body
    with pytest.raises(ServoTravelError):
        SesameRobot(pose={"front_right": (50.0, 0.0)})


def test_unknown_leg_or_pose_is_rejected():
    with pytest.raises(ValueError, match="Unknown legs"):
        SesameRobot(pose={"middle": (0.0, 0.0)})
    with pytest.raises(ValueError, match="Unknown pose"):
        SesameRobot(pose="moonwalk")


def test_leg_alone_builds_posed():
    leg = SesameLeg(hip=20.0, knee=40.0)
    assert leg.angles == pytest.approx((20.0, 40.0))
    assert leg.check() == []
