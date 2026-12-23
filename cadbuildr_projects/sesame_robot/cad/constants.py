"""Shared dimensions of the Sesame quadruped (mm, degrees).

Measured on the published Sesame STEP model; ``reference/manifest.json`` lists
its parts with their sizes, volumes and placements. Outlines that belong to a
single part stay next to that part in :mod:`.frame` and :mod:`.leg`.
"""

# ── Bought parts ────────────────────────────────────────────────────────────
SERVO_MODEL = "MG90S"
HORN_STYLE = "single"
HORN_ARM_LENGTH = 13.93  # puts a hole of the 2.5 mm row over the arm screw
HORN_SCREW = "M2.5"
HORN_SCREW_PITCH = 11.43  # hub screw -> arm screw
CASE_SCREW = "M2"  # self-tapping: servo ears, cover, head
SCREW_LEN = 5.0

# ── Printed legs ────────────────────────────────────────────────────────────
FEMUR_REACH = 36.83  # hip axis -> knee axis, radially
FEMUR_KNEE_DROP = 22.60  # knee axis below the hip horn's seat
FOOT_TOE_X = 47.06  # knee axis -> toe
FOOT_TOE_Y = -2.2

# ── Printed body ────────────────────────────────────────────────────────────
BODY_LEN = 79.22  # fore-aft, all three body parts
FRAME_HEIGHT = 15.70
COVER_HEIGHT = 7.27
HEAD_HEIGHT = 38.19
FACE_TILT_DEG = 20.0  # the face leans back

# Hip-servo case centres in the chassis slots (body frame).
HIP_X_FRONT = 19.35
HIP_X_REAR = -18.75
HIP_Y = 25.40
# Stand pose: the legs splay along the body diagonals (deg about Z).
CORNER_YAW_DEG = {
    "front_left": 45.0,
    "front_right": -45.0,
    "rear_left": 135.0,
    "rear_right": -135.0,
}

# ── Colours ─────────────────────────────────────────────────────────────────
COLOR_PRINTED = "#f2a01e"
COLOR_FRAME = "#f2a01e"
COLOR_FACE_PLATE = "#101014"
COLOR_BATTERY = "#2bb24c"
COLOR_EYE = "#4fd6e0"
