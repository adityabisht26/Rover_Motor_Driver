"""The vehicle model behind teleop_key and the terminal's held-key logic (no ROS needed)."""
import os
import random

import pytest

from rover_control.drive_limits import DriveLimits
from rover_control.teleop_key import DRIVE_KEYS, keys_from
from rover_control.vehicle import Controls, HeldKeys, Vehicle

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


# ---------------------------------------------------------------------------- keys in a terminal
def type_held(keys, names, start, seconds, delay=0.5, interval=0.033):
    """The events a terminal sends for a key held down: one press, a pause, then the repeat."""
    keys.press(names, start)
    t = start + delay
    while t < start + seconds:
        keys.press(names, t)
        t += interval
    return t - interval if seconds > delay else start


def test_a_held_key_is_down_until_shortly_after_it_is_let_go():
    keys = HeldKeys(repeat_delay=0.75, release_gap=0.25)
    last = type_held(keys, ('forward',), 0.0, 3.0)
    assert keys.held(0.3) == {'forward'}            # before the terminal starts repeating
    assert keys.held(2.9) == {'forward'}
    assert keys.held(last + 0.2) == {'forward'}
    assert keys.held(last + 0.3) == set()


def test_a_tap_is_a_short_push():
    keys = HeldKeys(repeat_delay=0.75)
    keys.press(('forward',), 10.0)
    assert keys.held(10.7) == {'forward'}
    assert keys.held(10.8) == set()


def test_a_steering_key_keeps_the_throttle_down():
    keys = HeldKeys()
    type_held(keys, ('forward',), 0.0, 2.0)
    last = type_held(keys, ('left',), 2.0, 2.0)     # only the last key pressed repeats
    assert keys.held(3.9) == {'forward', 'left'}
    assert keys.held(last + 0.3) == set()


def test_nothing_else_is_kept_down_by_another_key():
    keys = HeldKeys()
    type_held(keys, ('left',), 0.0, 2.0)
    type_held(keys, ('forward',), 2.0, 3.0)         # steering was let go: straight ahead
    assert keys.held(4.5) == {'forward'}
    type_held(keys, ('forward', 'boost'), 5.0, 1.0)
    type_held(keys, ('left',), 6.0, 2.0)
    assert keys.held(7.9) == {'forward', 'left'}    # the boost is not carried along


def test_pressing_the_opposite_key_lets_go():
    keys = HeldKeys()
    keys.press(('forward', 'left'), 0.0)
    keys.press(('reverse',), 0.1)
    assert keys.held(0.2) == {'reverse', 'left'}
    keys.press(('right',), 0.3)
    assert keys.held(0.35) == {'reverse', 'right'}


def test_a_settings_key_does_not_interrupt():
    keys = HeldKeys()
    last = type_held(keys, ('forward',), 0.0, 2.0)
    keys.press((), last + 0.1)                      # e.g. "5" for the top speed
    assert keys.held(last + 0.7) == {'forward'}
    assert keys.held(last + 1.0) == set()


def test_keys():
    assert keys_from('\x1b[A\x1b[B\x1b[C\x1b[D') == ['w', 's', 'd', 'a']
    assert keys_from('\x1b[1;2A\x1bOB') == ['W', 's']            # Shift + up, and the other arrow encoding
    assert keys_from('W q\x1b') == ['W', ' ', 'q']
    assert keys_from('\x1b[3~5') == ['5']                         # some other escape sequence, then a key
    assert DRIVE_KEYS['q'] == ('forward', 'left') and ' ' not in DRIVE_KEYS
    assert Controls.from_keys({'forward', 'right'}).steer == -1
    assert Controls.from_keys({'forward', 'reverse'}).throttle == 0
