"""What the dashboard shows, as plain words and numbers. No Qt and no ROS in this file.

snapshot() reads the teleop node once per picture and returns a Telemetry. The panels only ever see that,
so a panel can be tested, or shown with made-up values, without a rover.
"""
import collections

from rover_control import teensy_link

LEVELS = 5                              # speed levels: level n = n / LEVELS of full motor speed
GOOD, WARN, BAD, OFF = 'good', 'warn', 'bad', 'off'     # how a state is coloured

# name: L1 front left, L2 rear left, R1 front right, R2 rear right, as on the rover's driver boards
# output, target: fraction of full, -1 .. 1; None = not known (no telemetry)
Wheel = collections.namedtuple('Wheel', 'name side row output target word')

Telemetry = collections.namedtuple('Telemetry', [
    'title',            # name shown top left
    'port',             # serial port of the Teensy as the bridge names it, '' when there is no bridge
    'link',             # CONNECTED, ONE-WAY LINK, NO HEARTBEAT, NOT CONNECTED, LINK LOST, NO BRIDGE
    'link_level',       # GOOD, WARN, BAD or OFF
    'transport',        # USB SERIAL UP / USB SERIAL DOWN / NO BRIDGE
    'updated_s',        # seconds since the Teensy's last status line, None when there never was one
    'round_trip_ms',    # heartbeat PC -> Teensy -> PC, None when not known
    'heartbeat_hz',     # status lines of the Teensy per second
    'live',             # the Teensy's status lines are arriving
    'wheels',           # four Wheel, in the order L1, L2, R1, R2
    'state',            # the Teensy's own state: DISARMED, ARMED, RUN; '' without telemetry
    'v', 'w',           # what the Teensy drives at now (m/s, rad/s); None without telemetry
    'command',          # what the keys ask for, e.g. 'W - FORWARD'
    'armed',            # True / False
    'notice',           # something the driver should read, '' when there is nothing
    'speed_percent', 'speed_level',
    'uptime_s',         # how long the Teensy has been running, None without telemetry
    'command_age_s',    # since the Teensy got its last drive command, None when not known
    'keyboard_s',       # since the last key was pressed or released, None before the first
])


def direction_word(fraction):
    if fraction is None:
        return 'NO DATA'
    if fraction > 0.005:
        return 'FORWARD'
    if fraction < -0.005:
        return 'REVERSE'
    return 'STOPPED'


def command_words(held):
    """The keys that are down, as the driver would name them and what they ask of the rover."""
    throttle = ('forward' in held) - ('reverse' in held)
    steer = ('left' in held) - ('right' in held)
    keys = [key for key, on in (('W', throttle > 0), ('S', throttle < 0), ('A', steer > 0), ('D', steer < 0)) if on]
    if not keys:
        return 'NONE - STOP'
    words = {1: 'FORWARD', -1: 'REVERSE', 0: 'TURN'}[throttle] + {1: ' LEFT', -1: ' RIGHT', 0: ''}[steer]
    return '%s - %s%s' % ('+'.join(keys), words, '  FULL POWER' if 'boost' in held else '')


def speed_level(top):
    """(percent, level) for a top speed given as a fraction of full motor speed."""
    level = min(LEVELS, max(1, int(round(top * LEVELS))))
    return int(round(100.0 * top)), level


def level_speed(level):
    return min(LEVELS, max(1, level)) / float(LEVELS)


def clock(seconds):
    """h:mm:ss as on a stopwatch; dashes when not known."""
    if seconds is None:
        return '--:--:--'
    seconds = int(seconds)
    return '%02d:%02d:%02d' % (seconds // 3600, seconds // 60 % 60, seconds % 60)


def age(seconds, cap=99.0):
    """A short "how long ago": 0.00s, 4.2s, >99s; dashes when not known."""
    if seconds is None:
        return '--'
    if seconds >= cap:
        return '>%.0fs' % cap
    return '%.2fs' % seconds if seconds < 1.0 else '%.1fs' % seconds


def link_state(bridge_live, link, teensy_live, seen_before=False):
    """(words, level, transport) from what the bridge says about the link and whether heartbeats arrive.
    seen_before: the Teensy's heartbeat has arrived at some time since the dashboard was started."""
    if not bridge_live:
        if teensy_live:                         # heartbeats without the bridge's own report: it is there
            return 'CONNECTED', GOOD, 'USB SERIAL UP'
        if seen_before:                         # it was there and is gone: that is an alarm, not a start-up state
            return 'LINK LOST', BAD, 'BRIDGE NOT ANSWERING'
        return 'NO BRIDGE', OFF, 'BRIDGE NOT RUNNING'
    if link == teensy_link.OK:
        return 'CONNECTED', GOOD, 'USB SERIAL UP'
    if link == teensy_link.DEAF:
        return 'ONE-WAY LINK', WARN, 'USB SERIAL UP'
    if link == teensy_link.SILENT:
        return 'NO HEARTBEAT', BAD, 'USB SERIAL OPEN'
    return 'NOT CONNECTED', BAD, 'USB SERIAL DOWN'


def snapshot(node, held, now, key_time=None, title='VYOMI'):
    """Everything the panels show, read from the teleop node at the time `now` (time.monotonic())."""
    live = node.teensy_live()
    bridge = node.bridge_live()
    status = node.status if live else None
    report = node.report if bridge else None
    link, level, transport = link_state(bridge, report.link if report else None, live, node.status is not None)
    asked_left, asked_right = node.motors()             # what the teleop's own command asks of each side
    if status is not None:
        left, right = status.left, status.right
        target_left, target_right = status.target_left, status.target_right
    else:
        left = right = None
        target_left, target_right = asked_left, asked_right
    wheels = tuple(Wheel(name, side, row, output, target, direction_word(output))
                   for name, side, row, output, target in (('L1', 0, 0, left, target_left),
                                                           ('L2', 0, 1, left, target_left),
                                                           ('R1', 1, 0, right, target_right),
                                                           ('R2', 1, 1, right, target_right)))
    since = now - node.status_time
    percent, speed = speed_level(node.vehicle.top)
    notice = node.notice[0] if now - node.notice[1] < 3.0 else ''
    command_age = None
    if status is not None and status.command_age_s is not None:
        command_age = status.command_age_s + since
    return Telemetry(
        title=title, port=report.port if report else '', link=link, link_level=level, transport=transport,
        updated_s=since if node.status is not None else None,
        round_trip_ms=report.round_trip_ms if report else None,
        heartbeat_hz=node.heartbeat_rate(), live=live, wheels=wheels,
        state=status.state if status else '', v=status.v if status else None, w=status.w if status else None,
        command=command_words(held), armed=bool(node.armed()), notice=notice,
        speed_percent=percent, speed_level=speed,
        uptime_s=status.uptime_s + since if status else None,
        command_age_s=command_age, keyboard_s=None if key_time is None else now - key_time)
