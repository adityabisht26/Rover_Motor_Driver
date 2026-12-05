"""The vehicle model behind the dashboard's drive node (no ROS needed)."""
import os
import random

import pytest

from rover_control.drive_limits import DriveLimits
from rover_control.vehicle import Controls, Vehicle

HERE = os.path.dirname(__file__)                # the model package's file if it is beside this one, else our own
DRIVE_FILE = next(path for path in (os.path.join(HERE, '..', '..', 'rover_description', 'config', 'drive.yaml'),
                                    os.path.join(HERE, '..', 'config', 'drive.yaml')) if os.path.exists(path))
DT = 0.02


@pytest.fixture
def limits():
    return DriveLimits.load(DRIVE_FILE)


def drive(vehicle, seconds, *held):
    """Keep the named keys down for `seconds`; returns every command sent."""
    controls = Controls.from_keys(set(held))
    return [vehicle.update(controls, DT) for _ in range(int(round(seconds / DT)))]


# ---------------------------------------------------------------------------- throttle and brake
def test_holding_forward_builds_up_to_full_speed(limits):
    vehicle = Vehicle(limits)
    sent = drive(vehicle, 3.0, 'forward')
    assert sent[10][0] == pytest.approx(11 * DT * vehicle.accel)            # not there at once
    steps = [b[0] - a[0] for a, b in zip(sent, sent[1:])]
    assert max(steps) <= limits.max_linear_accel * DT + 1e-9
    assert sent[-1] == pytest.approx((limits.max_linear, 0.0))


def test_letting_go_rolls_to_a_stop(limits):
    vehicle = Vehicle(limits)
    drive(vehicle, 3.0, 'forward')
    sent = drive(vehicle, 3.0)
    assert sent[5][0] > 0.9 * limits.max_linear                             # still rolling
    stopped_after = next(i for i, (v, _) in enumerate(sent) if v == 0.0) * DT
    assert stopped_after == pytest.approx(limits.max_linear / vehicle.coast, abs=0.05)
    assert sent[-1] == (0.0, 0.0)


def test_reverse_key_brakes_first_then_drives_backwards(limits):
    vehicle = Vehicle(limits)
    drive(vehicle, 3.0, 'forward')
    sent = [v for v, _ in drive(vehicle, 3.0, 'reverse')]
    crossing = next(i for i, v in enumerate(sent) if v <= 0.0)
    assert crossing * DT == pytest.approx(limits.max_linear / vehicle.brake, abs=0.05)
    assert vehicle.brake > 2.0 * vehicle.coast                                # much sooner than rolling out
    assert all(a >= b for a, b in zip(sent, sent[1:]))                      # never speeds up forward again
    assert sent[-1] == pytest.approx(-limits.max_linear)


def test_top_speed_setting(limits):
    vehicle = Vehicle(limits, top=0.5)
    assert drive(vehicle, 3.0, 'forward')[-1][0] == pytest.approx(0.5 * limits.max_linear)
    assert drive(vehicle, 3.0, 'forward', 'boost')[-1][0] == pytest.approx(limits.max_linear)    # Shift
    assert drive(vehicle, 3.0, 'forward')[-1][0] == pytest.approx(0.5 * limits.max_linear)
    vehicle.top = 0.2                                                       # lowered while driving
    assert drive(vehicle, 3.0, 'forward')[-1][0] == pytest.approx(0.2 * limits.max_linear)


# ---------------------------------------------------------------------------- steering
def test_steering_while_driving_keeps_the_rover_moving(limits):
    vehicle = Vehicle(limits, curve=0.5)
    drive(vehicle, 3.0, 'forward')
    sent = drive(vehicle, 2.0, 'forward', 'left')
    assert all(v > 0.0 for v, _ in sent)
    assert sent[-1] == pytest.approx((0.5 * limits.max_linear, 0.5 * limits.max_angular))
    again = drive(vehicle, 2.0, 'forward')                                  # steering key released
    assert again[-1] == pytest.approx((limits.max_linear, 0.0))
    assert drive(vehicle, 2.0, 'forward', 'right')[-1][1] == pytest.approx(-0.5 * limits.max_angular)


def test_steering_wheel_turns_and_returns_gradually(limits):
    vehicle = Vehicle(limits)
    drive(vehicle, 3.0, 'forward')
    yaw = [w for _, w in drive(vehicle, 2.0, 'forward', 'left') + drive(vehicle, 2.0, 'forward')]
    assert 0.0 < yaw[3] < 0.2 * limits.max_angular                          # no jump to full lock
    assert max(abs(b - a) for a, b in zip(yaw, yaw[1:])) <= limits.max_angular_accel * DT * 1.05
    assert yaw[-1] == 0.0


def test_standing_still_it_turns_on_the_spot(limits):
    vehicle = Vehicle(limits)
    assert drive(vehicle, 2.0, 'left')[-1] == pytest.approx((0.0, limits.max_angular))
    assert drive(vehicle, 2.0)[-1] == (0.0, 0.0)
    assert drive(vehicle, 2.0, 'right')[-1] == pytest.approx((0.0, -limits.max_angular))


def test_turn_radius_is_the_same_for_every_top_speed(limits):
    radii = []
    for top in (0.3, 0.6, 1.0):
        vehicle = Vehicle(limits, top=top, curve=0.5)
        v, w = drive(vehicle, 5.0, 'forward', 'left')[-1]
        radii.append(v / w)
    assert radii == pytest.approx([limits.track_effective / 2.0] * 3, rel=0.02)


def test_reverse_steers_like_a_car(limits):
    vehicle = Vehicle(limits)
    v, w = drive(vehicle, 4.0, 'reverse', 'left')[-1]
    assert v < 0.0 and w < 0.0                      # backing up with the wheel to the left: rear goes left


def test_every_command_fits_the_motors(limits):
    rng = random.Random(3)
    vehicle = Vehicle(limits)
    names = ['forward', 'reverse', 'left', 'right', 'boost']
    for _ in range(400):
        if rng.random() < 0.1:
            vehicle.top = rng.choice((0.05, 0.3, 0.7, 1.0))
            vehicle.curve = rng.choice((0.1, 0.5, 0.9))
        controls = Controls.from_keys({name for name in names if rng.random() < 0.35})
        for _ in range(rng.randint(1, 75)):
            v, w = vehicle.update(controls, DT)
            left, right = limits.side_speeds(v, w)
            assert max(abs(left), abs(right)) <= limits.max_linear + 1e-9
            allowed = max(vehicle.limit * limits.max_linear, abs(vehicle.speed))    # top lowered while driving
            assert abs(v) + abs(w) * limits.track_effective / 2.0 <= allowed * 1.011


# ---------------------------------------------------------------------------- keys
def test_keys_become_throttle_and_steering():
    assert Controls.from_keys({'forward', 'right'}).steer == -1
    assert Controls.from_keys({'forward', 'reverse'}).throttle == 0
