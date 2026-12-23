"""The Sesame robot waving a front foot, on its other three feet."""

from cadbuildr.foundation import show

from cadbuildr_projects.sesame_robot import SesameRobot

show(SesameRobot(pose="wave", grounded=True))
