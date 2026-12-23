# %%
"""What Sesame buys: every part comes from a shared CADbuildr library.

* display -- ``cadbuildr.electronics`` :class:`OledModule` (0.96 in SSD1306);
* power switch -- ``cadbuildr.electronics.enclosures`` ``PanelMountPart``
  (KCD1 rocker);
* battery -- two ``cadbuildr.electronics.batteries`` 14500 cells
  (:class:`Battery`);
* controller -- a LOLIN S2 Mini outline laid out with the
  ``cadbuildr.electronics`` board framework (:class:`ControllerBoard`).

Servos and horns come from ``cadbuildr.robotics``, screws from
``cadbuildr.stdlib`` (see :mod:`.assemblies`).
"""

from cadbuildr.electronics import PCB
from cadbuildr.electronics.batteries import CylindricalCell
from cadbuildr.electronics.components import USBTypeC
from cadbuildr.electronics.components.module_parts import Chip
from cadbuildr.foundation import (
    Assembly,
    BoolParameter,
    Part,
    RigidJoint,
    make_anchor,
    show,
)
from cadbuildr.foundation.library import assembly, part

from ._geom import box_outline, prism
from .constants import COLOR_BATTERY, COLOR_EYE

CELL_DIA, CELL_LEN = 14.0, 50.0
CELL_PITCH = 14.4  # two 14 mm cells side by side in the trough

BOARD_W, BOARD_L = 25.4, 34.3  # LOLIN S2 Mini outline


@assembly(
    category="Sesame/Bought parts",
    name="Battery pack (2 x 14500)",
    bom={
        "procurement": "buy",
        "designation": "14500 Li-ion pack, 7.4 V 800 mAh (2S)",
    },
)
class Battery(Assembly):
    """2S pack of 14500 Li-ion cells lying side by side.

    Frame: centred, cells along X, side by side along Y. Anchor: ``mount``.
    The shrink wrap and the lead are not modelled."""

    def __init__(self):
        super().__init__()
        self.add_anchor(make_anchor("mount"))
        self.cells = []
        for k, s in enumerate((1.0, -1.0), start=1):  # opposite polarity
            cell = CylindricalCell("14500", diameter=CELL_DIA, length=CELL_LEN)
            cell.paint(COLOR_BATTERY)
            seat = self.add_anchor(
                make_anchor(
                    f"cell_{k}",
                    (-s * CELL_LEN / 2, s * CELL_PITCH / 2, 0.0),
                    z_axis=(s, 0.0, 0.0),
                    x_axis=(0.0, 1.0, 0.0),
                )
            )
            self.add_joint(
                RigidJoint(
                    parent_anchor=seat,
                    child_anchor=cell.anchor("negative"),
                    flip=BoolParameter(value=True),
                )
            )
            self.cells.append(cell)


@assembly(
    category="Sesame/Bought parts",
    name="ESP32-S2 controller board",
    bom={"procurement": "buy", "designation": "LOLIN S2 Mini (ESP32-S2) board"},
)
class ControllerBoard(PCB):
    """The controller: a LOLIN S2 Mini sized board, 25.4 x 34.3 mm.

    The board outline and thickness follow the published Sesame model. The
    component positions are estimated from the board's usual layout: USB-C on
    the short edge (+Y), the ESP32-S2 in the middle, two buttons beside the
    socket. Anchor ``mount``: the middle of the underside."""

    def __init__(self):
        super().__init__(
            BOARD_W, BOARD_L, thickness=1.0, color="black", name="ESP32-S2 board"
        )
        self.place(Chip(7.0, 7.0, 0.85), ref="U1", x=0.0, y=-2.0)
        self.place(USBTypeC(), ref="J1", x=0.0, y=BOARD_L / 2 - 3.6, rotation=180.0)
        for ref, x in (("SW1", -8.0), ("SW2", 8.0)):
            self.place(Chip(3.5, 4.6, 1.5), ref=ref, x=x, y=BOARD_L / 2 - 5.0)
        self.add_anchor(make_anchor("mount"))


EYE_W, EYE_H, EYE_DY, EYE_T = 5.2, 9.0, 5.4, 0.2


@part(
    category="Sesame/Face",
    name="Eyes",
    bom={"exclude": True, "notes": "graphic shown on the display, not a part"},
)
class RobotEyes(Part):
    """The two bright eyes the display shows, as a 0.2 mm film on the face
    plate. Anchor ``mount``: the plate's front face."""

    def __init__(self):
        super().__init__()
        for s in (-1, 1):
            c, w, h = s * EYE_DY, EYE_W / 2, EYE_H / 2
            self.add_operation(
                prism(self.xy(), box_outline(c - w, c + w, -h, h), 0.0, EYE_T)
            )
        self.paint(COLOR_EYE)
        self.add_anchor(make_anchor("mount"))


if __name__ == "__main__":
    show(ControllerBoard())
# %%
