# Sesame robot

![The Sesame robot standing](preview.png)

Parametric Python CAD of the **Sesame ESP32 quadruped robot** designed by
Dorian Todd, built with CADbuildr Foundation. The printed parts match the
original STEP model, the bought parts come from shared CADbuildr libraries,
and the robot takes the poses of the original firmware.

[Project page](https://cadbuildr--sesame-robot.cadbuildr.io/) ·
[Turn it around in 3D](https://hub.cadbuildr.com/projects/cadbuildr/sesame-robot) ·
[Original project](https://github.com/dorianborian/sesame-robot)

## Install

You need [uv](https://docs.astral.sh/uv/).

```bash
git clone https://github.com/cadbuildr/sesame-robot && cd sesame-robot
uv sync
uv run pytest
```

`cadbuildr-electronics` and `cadbuildr-robotics` come from the CADbuildr Hub
package index configured in `pyproject.toml`.

## Usage

```python
from cadbuildr.foundation import show
from cadbuildr_projects.sesame_robot import SesameLeg, SesameRobot

show(SesameRobot())                                            # stand, body held level
show(SesameRobot(pose="wave", grounded=True))                  # resting on the floor
show(SesameRobot(pose="walk", gait_frame=2, grounded=True))    # walk keyframe
show(SesameRobot(pose={"front_left": (20, 40)}))               # (hip, knee) in degrees
show(SesameLeg(hip=20, knee=40))                               # one leg

robot = SesameRobot()
robot.set_pose("rest")      # re-pose a built robot
robot.interference()        # [] -- no clash in this pose
robot.bom()                 # bill of materials rows
robot.check()               # [] -- every part is connected
```

Pose angles mean the same on every leg. 0 is the stand pose: femur on the body
diagonal, foot straight down. Positive `hip` swings the foot forward, positive
`knee` lifts it outward. The knee servo stands at the end of its travel in the
stand pose, so a foot cannot tuck in under the body.

Poses: `stand`, `rest`, `wave`, `bow`, `pushup`, `crab`, `shrug`, `dead`; gait:
`walk` (4 keyframes). They are the servo angles of the original firmware;
`from_firmware(R1=170, L3=38)` in `cad/robot.py` converts any others.

## Structure

```
SesameRobot                 pose, gait_frame, grounded, screws
  SesameBody                grounded: chassis, head shell, face plate, eyes,
                            display, power switch, bottom cover, screws
  SesameElectronics         battery cells, ESP32-S2 controller board
  SesameLeg x 4             hip servo => horn -> femur <- horn <= knee servo -> foot
```

`=>` is a servo output turning a horn, `->` a rigid seat. The hip servos stand
in the chassis; each knee servo sits in the foot and pushes against the femur,
so it moves with the foot.

```
cadbuildr_projects/sesame_robot/
  cad/frame.py         chassis, bottom cover, head shell, face plate
  cad/leg.py           femur and foot
  cad/electronics.py   battery, controller board, eyes
  cad/assemblies.py    body, electronics bay, leg
  cad/robot.py         the robot, poses, walk, clash check
  cad/bom.py           bill of materials rows
  render.py            kernel-api rendering and shaded views
  validation.py        list of validated parts, exact shape IoU, overlays
bom/                   bom.csv, written by make_bom.py
reference/             manifest.json: sizes, volumes and placements in the STEP
scripts/               extract_reference.py, validate.py, render_views.py
views/                 the 3D views of the project page
site/                  the web page: 3D layers in assets/models, joint axes and poses in assets/rig.json
```

## Fidelity

`scripts/validate.py` compares each part with its solid in
`Sesame-ESP32-v122.step`: volume of the exact intersection over volume of the
union (IoU). Every printed part scores above **0.97**.

| Printed part | IoU |
|---|---|
| Chassis | 0.994 |
| Bottom cover | 0.996 |
| Head shell | 0.978 |
| Face plate | 0.997 |
| Femurs L1 / L2 / R1 / R2 | 0.977 / 0.977 / 0.976 / 0.973 |
| Feet L3 / L4 / R3 / R4 | 0.980 / 0.984 / 0.984 / 0.981 |

Bought parts follow the dimensions of their library, not the simplified shapes
drawn in the STEP, so their IoU is lower: servo 0.69, battery cells 0.74, ear
screw 0.57, power switch 0.27. The display and the horn screw have no score:
their meshes in the STEP do not close.

```bash
export CAD_COMPILE_API_BASE_URL=http://localhost:8087   # any CADbuildr kernel-api
python scripts/extract_reference.py Sesame-ESP32-v122.step   # needs build123d
python scripts/validate.py
python scripts/render_views.py --pose rest --grounded
```

`renders/` and `reference/stl/` are generated and git-ignored.

## Bought parts

| Part | Library |
|---|---|
| 8 x MG90S servo and single-arm horn | `cadbuildr-robotics` |
| 0.96 in OLED display, KCD1 power switch, 14500 cells | `cadbuildr-electronics` |
| M2 and M2.5 pan head screws | `cadbuildr-stdlib` |
| LOLIN S2 Mini board | laid out here with the `cadbuildr-electronics` board framework; component positions are estimated |

## Credits and licence

The Sesame robot is designed by [Dorian Todd](https://www.doriantodd.com/)
([dorianborian/sesame-robot](https://github.com/dorianborian/sesame-robot),
Apache-2.0). This repository is an independent parametric model: dimensions and
placements are measured from the original STEP export, and no original file is
bundled. Licensed under Apache-2.0; see [LICENSE](LICENSE) and [NOTICE](NOTICE).
