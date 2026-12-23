"""One Sesame leg: hip servo, femur, knee servo and foot, with every screw."""

from cadbuildr.foundation import show

from cadbuildr_projects.sesame_robot import SesameLeg

show(SesameLeg(hip=20, knee=40))
