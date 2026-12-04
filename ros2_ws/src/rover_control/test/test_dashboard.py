"""The parts of the dashboard that hold no drawing: what is shown (model) and how numbers glide (smooth)."""
import types

import pytest

from rover_control import teensy_link as tl
from rover_control.dashboard import model
from rover_control.dashboard.smooth import Eased, History, Pulse, blend


def node(status=None, status_age=0.05, report=None, bridge=True, armed=False, top=1.0, asked=(0.0, 0.0),
         notice=('', -1e9), now=100.0):
    """A stand-in for the teleop node, as snapshot() reads it."""
    live = status is not None and status_age < tl.ALIVE_S
    return types.SimpleNamespace(
        status=status, status_time=now - status_age, report=report, notice=notice,
        teensy_live=lambda: live, bridge_live=lambda: bridge and report is not None, armed=lambda: armed,
        heartbeat_rate=lambda: 10.0 if live else 0.0, motors=lambda: asked,
        vehicle=types.SimpleNamespace(top=top))


RUNNING = tl.Status('RUN', 0.5, -0.2, 0.71, 0.48, 3725.0, 9, 1.0, 0.6, 0.04)
LINK_OK = tl.Report(tl.OK, 10.0, 1.8, '/dev/ttyACM0')


def test_a_running_rover_is_shown_with_output_and_target_of_every_wheel():
    t = model.snapshot(node(RUNNING, report=LINK_OK, armed=True, top=0.6), {'forward', 'right'}, 100.0, 99.7, 'R1')
    assert (t.title, t.port, t.link, t.link_level, t.transport) == ('R1', '/dev/ttyACM0', 'CONNECTED', model.GOOD,
                                                                    'USB SERIAL UP')
    assert [(w.name, w.side, w.row) for w in t.wheels] == [('L1', 0, 0), ('L2', 0, 1), ('R1', 1, 0), ('R2', 1, 1)]
    assert [w.output for w in t.wheels] == [0.71, 0.71, 0.48, 0.48]
    assert [w.target for w in t.wheels] == [1.0, 1.0, 0.6, 0.6] and {w.word for w in t.wheels} == {'FORWARD'}
    assert t.state == 'RUN' and (t.v, t.w) == (0.5, -0.2) and t.armed and t.live
    assert t.command == 'W+D - FORWARD RIGHT' and (t.speed_percent, t.speed_level) == (60, 3)
    assert t.round_trip_ms == 1.8 and t.heartbeat_hz == 10.0
    assert t.updated_s == pytest.approx(0.05) and t.keyboard_s == pytest.approx(0.3)
    assert t.uptime_s == pytest.approx(3725.05) and t.command_age_s == pytest.approx(0.09)   # ages count on


def test_without_telemetry_nothing_is_made_up():
    t = model.snapshot(node(asked=(0.4, 0.4)), {'forward'}, 100.0)
    assert not t.live and t.state == '' and t.v is None and t.w is None and t.uptime_s is None
    assert all(w.output is None and w.word == 'NO DATA' and w.target == 0.4 for w in t.wheels)
    assert t.updated_s is None and t.command_age_s is None and t.round_trip_ms is None and t.keyboard_s is None
    assert (t.link, t.link_level, t.port) == ('NO BRIDGE', model.OFF, '')


def test_a_heartbeat_that_stopped_is_an_alarm_and_old_values_are_not_shown():
    lost = model.snapshot(node(RUNNING, status_age=3.0, report=LINK_OK, bridge=False), set(), 100.0)
    assert (lost.link, lost.link_level) == ('LINK LOST', model.BAD) and not lost.live
    assert lost.v is None and all(w.output is None for w in lost.wheels) and lost.updated_s == pytest.approx(3.0)
    silent = model.snapshot(node(RUNNING, status_age=3.0, report=tl.Report(tl.SILENT, 0.0, None, '/dev/ttyACM0')),
                            set(), 100.0)
    assert (silent.link, silent.link_level, silent.transport) == ('NO HEARTBEAT', model.BAD, 'USB SERIAL OPEN')


@pytest.mark.parametrize('bridge, link, live, seen, words, level', [
    (True, tl.OK, True, True, 'CONNECTED', model.GOOD), (True, tl.DEAF, True, True, 'ONE-WAY LINK', model.WARN),
    (True, tl.SILENT, False, False, 'NO HEARTBEAT', model.BAD),
    (True, tl.CLOSED, False, False, 'NOT CONNECTED', model.BAD),
    (False, None, True, True, 'CONNECTED', model.GOOD), (False, None, False, True, 'LINK LOST', model.BAD),
    (False, None, False, False, 'NO BRIDGE', model.OFF)])
def test_link_words(bridge, link, live, seen, words, level):
    assert model.link_state(bridge, link, live, seen)[:2] == (words, level)


def test_a_notice_is_shown_for_three_seconds():
    assert model.snapshot(node(notice=('let go', 98.0)), set(), 100.0).notice == 'let go'
    assert model.snapshot(node(notice=('let go', 96.0)), set(), 100.0).notice == ''


@pytest.mark.parametrize('held, words', [
    (set(), 'NONE - STOP'), ({'forward'}, 'W - FORWARD'), ({'reverse'}, 'S - REVERSE'), ({'left'}, 'A - TURN LEFT'),
    ({'right'}, 'D - TURN RIGHT'), ({'forward', 'left'}, 'W+A - FORWARD LEFT'),
    ({'reverse', 'right'}, 'S+D - REVERSE RIGHT'), ({'forward', 'reverse'}, 'NONE - STOP'),
    ({'forward', 'reverse', 'left'}, 'A - TURN LEFT'), ({'boost'}, 'NONE - STOP'),
    ({'forward', 'boost'}, 'W - FORWARD  FULL POWER')])
def test_command_words(held, words):
    assert model.command_words(held) == words


def test_small_words():
    words = [model.direction_word(x) for x in (0.3, -0.3, 0.0, 0.004, None)]
    assert words == ['FORWARD', 'REVERSE', 'STOPPED', 'STOPPED', 'NO DATA']
    levels = [model.speed_level(x) for x in (0.2, 0.4, 0.6, 0.8, 1.0, 0.05, 0.55)]
    assert levels == [(20, 1), (40, 2), (60, 3), (80, 4), (100, 5), (5, 1), (55, 3)]
    assert [model.level_speed(n) for n in (0, 1, 3, 5, 6)] == [0.2, 0.2, 0.6, 1.0, 1.0]
    clocks = [model.clock(s) for s in (None, 0, 59.9, 3732, 360000)]
    assert clocks == ['--:--:--', '00:00:00', '00:00:59', '01:02:12', '100:00:00']
    assert [model.age(s) for s in (None, 0.0, 0.123, 4.26, 150.0)] == ['--', '0.00s', '0.12s', '4.3s', '>99s']


def test_an_eased_number_lands_softly_and_never_overshoots():
    value = Eased(0.0, settle_s=0.2)
    seen = [value.step(1.0, 1 / 60.0) for _ in range(12)]          # 0.2 s at 60 pictures a second
    assert all(b > a for a, b in zip(seen, seen[1:])) and max(seen) <= 1.0
    assert seen[0] < 0.3 and 0.93 < seen[-1] < 0.97                  # 95 % of the step after settle_s
    for _ in range(120):
        value.step(1.0, 1 / 60.0)
    assert value.value == 1.0                                       # it arrives, it does not creep for ever
    assert value.step(None, 0.1) == 1.0 and value.step(float('nan'), 0.1) == 1.0 and value.step(0.0, 0.0) == 1.0
    assert Eased(0.0, 0.2).step(1.0, 5.0) == pytest.approx(1.0)     # a long pause between pictures: no overshoot
    assert value.jump(0.25) == 0.25


def test_the_same_time_gives_the_same_motion_at_any_picture_rate():
    fast, slow = Eased(0.0, 0.2), Eased(0.0, 0.2)
    for _ in range(60):
        fast.step(1.0, 1 / 120.0)
    for _ in range(15):
        slow.step(1.0, 1 / 30.0)
    assert fast.value == pytest.approx(slow.value, abs=1e-6)


def test_pulse_history_and_blend():
    pulse = Pulse(0.4)
    assert pulse.level(1.0) == 0.0
    pulse.fire(10.0)
    assert pulse.level(10.0) == 1.0 and 0.0 < pulse.level(10.2) < 0.5 and pulse.level(10.4) == 0.0
    history = History(span_s=2.0)
    for i in range(10):
        history.add(0.5 * i, i)
    assert history.points(4.5) == [(2.0, 5.0), (1.5, 6.0), (1.0, 7.0), (0.5, 8.0), (0.0, 9.0)]
    assert history.points(10.0) == []
    assert [blend(2.0, 4.0, s) for s in (-1.0, 0.0, 0.25, 1.0, 3.0)] == [2.0, 2.0, 2.5, 4.0, 4.0]
