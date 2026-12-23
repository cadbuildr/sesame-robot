"""The Sesame ESP32 quadruped robot in CADbuildr Foundation.

Declared as a library (``cadbuildr.libraries`` entry point ``sesame_robot``):
the robot, its three sub-assemblies and every part are configurables the
viewer lists and edits through widgets.
"""

from .cad.assemblies import SesameBody, SesameElectronics, SesameLeg
from .cad.robot import GAITS, POSES, SesameRobot

LIBRARY_ID = "sesame_robot"
LIBRARY_NAME = "Sesame robot"
LIBRARY_TAB = "Sesame"
TOOLBAR = {
    "tab": LIBRARY_TAB,
    "sections": [
        {"id": "robot", "label": "Robot", "items": ["SesameRobot", "SesameLeg"]},
        {
            "id": "groups",
            "label": "Sub-assemblies",
            "items": ["SesameBody", "SesameElectronics"],
        },
        {
            "id": "printed",
            "label": "Printed parts",
            "items": [
                "BodyShell",
                "InternalFrame",
                "BottomCover",
                "SesameFemur",
                "SesameFoot",
                "FacePlate",
                "RobotEyes",
            ],
        },
        {
            "id": "bought",
            "label": "Bought parts",
            "items": ["Battery", "ControllerBoard"],
        },
    ],
}

__all__ = [
    "GAITS",
    "POSES",
    "SesameBody",
    "SesameElectronics",
    "SesameLeg",
    "SesameRobot",
]
