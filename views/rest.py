"""The Sesame robot resting: belly on the floor, legs straight out."""

from cadbuildr.foundation import show

from cadbuildr_projects.sesame_robot import SesameRobot

show(SesameRobot(pose="rest", grounded=True))
