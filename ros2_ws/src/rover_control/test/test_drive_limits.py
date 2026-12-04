"""colcon test --packages-select rover_control   (or: python3 -m pytest ros2_ws/src/rover_control/test)"""
import os

import pytest

from rover_control.drive_limits import DriveLimits

HERE = os.path.dirname(__file__)                # the model package's file if it is beside this one, else our own
DRIVE_FILE = next(path for path in (os.path.join(HERE, '..', '..', 'rover_description', 'config', 'drive.yaml'),
                                    os.path.join(HERE, '..', 'config', 'drive.yaml')) if os.path.exists(path))


@pytest.fixture
def limits():
    return DriveLimits.load(DRIVE_FILE)


def test_spin_rate_is_what_full_motor_speed_gives(limits):
    assert limits.max_angular <= 2 * limits.max_linear / limits.track_effective + 1e-9
    left, right = limits.side_speeds(0.0, limits.max_angular)
    assert right == pytest.approx(limits.max_linear, rel=0.02)
    assert left == pytest.approx(-right)


def test_turning_has_priority(limits):
    v, w = limits.clamp(limits.max_linear, 0.35)
    assert w == 0.35
    left, right = limits.side_speeds(v, w)
    assert right == pytest.approx(limits.max_linear)
    assert 0.0 <= left < right


def test_every_command_fits_the_motors(limits):
    for v in (-5, -0.8, -0.3, 0, 0.3, 0.8, 5):
        for w in (-5, -0.7, -0.2, 0, 0.2, 0.7, 5):
            left, right = limits.side_speeds(*limits.clamp(v, w))
            assert max(abs(left), abs(right)) <= limits.max_linear + 1e-9
