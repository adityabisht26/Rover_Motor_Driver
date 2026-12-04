"""The panels of the dashboard. Each one is a class with

    paint(canvas, rect, telemetry)

which draws the panel into `rect`. A panel keeps what it needs between two pictures (the numbers it eases,
the phase of an animation) and nothing else; it never reads the teleop node and never looks at another panel.
"""
from rover_control.dashboard.panels.camera import CameraPanel
from rover_control.dashboard.panels.command import CommandPanel
from rover_control.dashboard.panels.footer import FooterPanel
from rover_control.dashboard.panels.header import HeaderPanel
from rover_control.dashboard.panels.motors import MotorsPanel

__all__ = ['CameraPanel', 'CommandPanel', 'FooterPanel', 'HeaderPanel', 'MotorsPanel']
