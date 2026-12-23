"""Front door of the Sesame robot project: the full quadruped assembly.

Opened by the CADbuildr viewer as the project entrypoint (declared in
pyproject.toml). Change ``pose`` to one of the firmware's poses ("rest",
"sit", "wave", ...) or play the walk cycle with ``gait_frame=i``.
"""

if __name__ == "__main__":
    from cadbuildr.foundation import show

    from cadbuildr_projects.sesame_robot.cad.robot import SesameRobot

    show(SesameRobot(pose="rest", grounded=True))
