"""What the rover can actually do, from drive.yaml.

The file is rover_description/config/drive.yaml when that package is installed, because the robot model and
the simulation read the same numbers there. Without that package it is this package's own config/drive.yaml.

A skid-steer rover turns by running its two sides at different speeds, so driving and turning share the
same motor speed budget:

    v_side = v -/+ w * track_effective / 2          |v_side| <= max_linear

`clamp` keeps a (v, w) command inside that budget and gives turning priority: the yaw rate is kept and the
forward speed is reduced, so the rover follows the commanded curve instead of running wide.
"""
import os

import yaml


def default_file():
    """drive.yaml of rover_description when that package is installed, otherwise this package's own."""
    from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
    try:
        return os.path.join(get_package_share_directory('rover_description'), 'config', 'drive.yaml')
    except PackageNotFoundError:
        return os.path.join(get_package_share_directory('rover_control'), 'config', 'drive.yaml')


class DriveLimits:
    def __init__(self, cfg):
        self.max_linear = float(cfg['max_linear'])                 # m/s, both sides at full motor speed
        self.track_effective = float(cfg['track_effective'])       # m, skid-steer effective track
        self.max_angular = float(cfg['max_angular'])               # rad/s
        self.max_linear_accel = float(cfg['max_linear_accel'])     # m/s^2, speeding up
        self.max_angular_accel = float(cfg['max_angular_accel'])   # rad/s^2
        # spinning on the spot can never be faster than both sides at full speed in opposite directions
        self.max_angular = min(self.max_angular, 2.0 * self.max_linear / self.track_effective)

    @classmethod
    def load(cls, path=''):
        with open(path or default_file()) as fh:
            return cls(yaml.safe_load(fh))

    def clamp(self, v, w):
        """Nearest command the motors can deliver, keeping the yaw rate (turn priority)."""
        w = max(-self.max_angular, min(self.max_angular, w))
        v_room = max(0.0, self.max_linear - abs(w) * self.track_effective / 2.0)
        return max(-v_room, min(v_room, v)), w

    def side_speeds(self, v, w):
        """(left, right) ground speed of the wheels in m/s on the real rover."""
        half = w * self.track_effective / 2.0
        return v - half, v + half
