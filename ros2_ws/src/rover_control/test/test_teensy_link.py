import pytest

from rover_control import teensy_link as tl
from rover_control.video_feed import raw_to_rgb
from rover_control.webcam_stream import cameras, pick_webcam


def test_a_status_line_is_read_with_outputs_as_fractions():
    s = tl.parse_status('T RUN 0.300 -0.200 35 -99 123456 41 60 -100 40')
    assert s == tl.Status('RUN', 0.3, -0.2, 0.35, -0.99, 123.456, 41, 0.6, -1.0, 0.04)
    assert tl.armed(s) and tl.armed(tl.parse_status('T ARMED 0.000 0.000 0 0 5 0 0 0 650'))
    disarmed = tl.parse_status('T DISARMED 0.000 0.000 0 0 5 0 0 0 -1')
    assert not tl.armed(disarmed) and disarmed.command_age_s is None and not tl.armed(None)


@pytest.mark.parametrize('line', ['', 'T', 'T RUN 1 2 3', 'T RUN a 0 0 0 1 2 0 0 0', 'T FLYING 0 0 0 0 1 2 0 0 0',
                                  'T STOP 0.000 0.000 0 0', 'T RUN 0.300 0.000 35 35 1 2',
                                  'I fw=2.1 vmax=0.817', 'E arm refused', 'T RUN 0 0 0 0 1.5 2 0 0 0',
                                  'T RUN 0 0 0 0 1 2 0 0 soon', 'B OK 5.0 1.0 /dev/x', 'P 4'])
def test_other_lines_are_not_a_status(line):
    assert tl.parse_status(line) is None


def test_the_answer_to_a_heartbeat_is_read():
    assert tl.parse_pong('P 41') == 41
    for line in ('P', 'P x', 'P -1', 'P 1 2', 'T RUN 0 0 0 0 1 2 0 0 0', 'E P 4'):
        assert tl.parse_pong(line) is None


def test_the_bridge_report_survives_the_round_trip():
    line = tl.report_line(tl.OK, 10.0, 1.84, '/dev/ttyACM0')
    assert line == 'B OK 10.0 1.8 /dev/ttyACM0'
    assert tl.parse_report(line) == tl.Report('OK', 10.0, 1.8, '/dev/ttyACM0')
    unknown = tl.parse_report(tl.report_line(tl.SILENT, 0.0, None, '/dev/ttyACM0'))
    assert unknown.round_trip_ms is None and unknown.link == tl.SILENT
    assert tl.parse_report('B CLOSED 0.0 -1.0 /dev/serial/by-id/usb Teensy').port == '/dev/serial/by-id/usb Teensy'
    assert tl.parse_report('B MAYBE 1 1 x') is None and tl.parse_report('T RUN 0 0 0 0 1 2 0 0 0') is None
    assert tl.parse_report('B OK fast 1 x') is None and tl.parse_report('B OK 5.0 /dev/x') is None


def status(ack):
    return tl.Status('ARMED', 0.0, 0.0, 0.0, 0.0, 1.0, ack, 0.0, 0.0, None)


def test_the_round_trip_is_the_time_from_a_heartbeat_to_its_answer():
    h = tl.Heartbeat()
    assert h.round_trip_ms(5.0) is None
    h.next_line(10.0)                                   # H 1
    h.on_pong(1, 10.0021)
    assert h.round_trip_ms(10.1) == pytest.approx(2.1, abs=0.01)
    assert h.link(10.1, True) == tl.SILENT              # an answer alone is no heartbeat of the Teensy
    h.on_status(status(0), 10.05)
    assert h.link(10.1, True) == tl.OK                  # ... but it proves that the Teensy hears the PC
    h.on_pong(7, 10.2)                                  # a number that was never sent
    h.on_pong(1, 9.0)                                   # an answer from before the question
    assert h.round_trip_ms(10.2) == pytest.approx(2.1, abs=0.01)
    assert h.round_trip_ms(12.0) is None                # no fresh answer: not known
    h.next_line(12.0)
    h.on_pong(2, 12.015)
    assert h.round_trip_ms(12.1) == pytest.approx(15.0, abs=0.01)
    h.reset()
    assert h.round_trip_ms(12.1) is None


def test_the_link_is_closed_without_a_port_and_silent_without_a_heartbeat():
    h = tl.Heartbeat()
    assert h.link(10.0, port_open=False) == tl.CLOSED
    assert h.link(10.0, port_open=True) == tl.SILENT
    h.on_status(status(0), 10.0)
    assert h.link(10.5, True) != tl.SILENT and h.link(11.5, True) == tl.SILENT


def test_the_link_is_ok_only_when_the_teensy_sends_our_number_back():
    h = tl.Heartbeat()
    now = 100.0
    assert h.due(now)
    first = h.next_line(now)
    assert first == b'H 1\n' and not h.due(now + 0.1) and h.due(now + 0.2)
    h.on_status(status(0), now + 0.1)                   # it talks, but has not heard us
    assert h.link(now + 0.1, True) == tl.DEAF
    h.on_status(status(1), now + 0.2)                   # our number 1 came back
    assert h.link(now + 0.2, True) == tl.OK
    for step in range(1, 20):                           # we keep sending, it keeps answering number 1 only
        h.next_line(now + 0.2 * step)
        h.on_status(status(1), now + 0.2 * step)
    assert h.link(now + 3.8, True) == tl.DEAF
    h.on_status(status(h.number), now + 3.9)
    assert h.link(now + 3.9, True) == tl.OK


def test_the_heartbeat_rate_counts_the_last_two_seconds():
    h = tl.Heartbeat()
    for i in range(50):
        h.on_status(status(0), 0.2 * i)                 # 5 per second for 10 s
    assert h.rate(9.8) == pytest.approx(5.0, abs=0.5)
    assert h.rate(13.0) == 0.0


def test_a_reopened_port_starts_from_nothing():
    h = tl.Heartbeat()
    h.next_line(1.0)
    h.on_status(status(1), 1.1)
    assert h.link(1.1, True) == tl.OK
    h.reset()
    assert h.link(1.2, True) == tl.SILENT and h.due(1.2)


def test_numbers_start_again_without_ever_being_zero():
    h = tl.Heartbeat()
    h.number = 999999
    assert h.next_line(0.0) == b'H 1000000\n' and h.next_line(0.2) == b'H 1\n'


# ---------------------------------------------------------------------- pictures
def test_raw_pictures_become_rgb_whatever_their_channel_order():
    bgr = bytes([10, 20, 30, 40, 50, 60])               # two pixels: blue, green, red
    assert raw_to_rgb(2, 1, 6, 'bgr8', bgr) == bytes([30, 20, 10, 60, 50, 40])
    assert raw_to_rgb(2, 1, 6, 'rgb8', bgr) == bgr
    assert raw_to_rgb(1, 1, 4, 'bgra8', bytes([1, 2, 3, 255])) == bytes([3, 2, 1])
    assert raw_to_rgb(2, 1, 2, 'mono8', bytes([7, 9])) == bytes([7, 7, 7, 9, 9, 9])


def test_rows_longer_than_the_picture_are_cut_and_bad_pictures_refused():
    padded = bytes([1, 2, 3, 0, 0, 4, 5, 6, 0, 0])      # 1 pixel per row, 5 bytes per row
    assert raw_to_rgb(1, 2, 5, 'rgb8', padded) == bytes([1, 2, 3, 4, 5, 6])
    assert raw_to_rgb(2, 2, 6, 'rgb8', bytes(6)) is None            # too little data
    assert raw_to_rgb(2, 1, 6, '16UC1', bytes(6)) is None           # not a colour picture
    assert raw_to_rgb(0, 1, 0, 'rgb8', b'') is None


def test_the_webcam_is_the_first_camera_that_is_not_a_realsense(tmp_path):
    for number, name, index in ((0, 'Intel(R) RealSense(TM) Depth Camera 455', 0), (1, 'Intel(R) RealSense(TM)', 1),
                                (4, 'Intel(R) RealSense(TM) Depth Camera 455', 0), (10, 'HD Webcam', 0),
                                (6, 'Integrated Camera', 0), (7, 'Integrated Camera', 1)):
        entry = tmp_path / ('video%d' % number)
        entry.mkdir()
        (entry / 'name').write_text(name + '\n')
        (entry / 'index').write_text('%d\n' % index)
    found = cameras(str(tmp_path))
    assert [path for path, _ in found] == ['/dev/video0', '/dev/video4', '/dev/video6', '/dev/video10']
    assert pick_webcam(found) == '/dev/video6'
    assert pick_webcam(found[:2]) is None and pick_webcam([]) is None
