"""Keyboard teleoperation that drives like a vehicle: publishes geometry_msgs/Twist on /cmd_vel.

    ros2 run rover_control teleop_key                                  # opens a small driving window
    ros2 run rover_control dashboard                                   # the telemetry dashboard (real rover)
    ros2 run rover_control teleop_key --ros-args -p ui:=terminal       # keys are read in the terminal
    ros2 run rover_control teleop_key --ros-args -p speed:=0.5

Hold a key to drive; let go and the rover rolls to a stop (see vehicle.py for the model).

The rover only drives while it is ARMED. R arms, Space disarms; closing the teleop disarms too. With the
Teensy bridge running, arming is the Teensy's own state (topic teensy/arm asks for it, the Teensy's status
line says what it is); in simulation the teleop keeps the state itself. The driving window also shows the
Teensy's heartbeat and telemetry and the live picture of a camera topic.

Parameters
    video_topic   camera picture for the driving window: sensor_msgs/CompressedImage or sensor_msgs/Image
                  (default /webcam/image_raw/compressed, see webcam_stream; simulation:
                  /camera/camera/color/image_raw)
    ui            auto (default: window when there is a display, else terminal), window, dashboard, terminal
    speed         top speed, 0.05 .. 1 of full motor speed (keys 1 .. 9, 0); Shift gives full speed
    curve         share of the motor speed that full steering takes at top speed, 0.1 .. 0.9 (keys [ ])
    accel, coast, brake    m/s^2: speeding up, rolling out with no key down, braking with the opposite key
    repeat_delay  terminal only: pause in seconds before the terminal repeats a held key
    rate          commands per second

The command is always one the real motors can deliver (drive_limits.py), so the rover in Gazebo moves the
way the real one will: full speed straight ahead, and in a turn forward speed is traded for yaw rate.
"""
import os
import select
import signal
import sys
import termios
import time
import tty

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import Bool, String

from rover_control import teensy_link
from rover_control.drive_limits import DriveLimits
from rover_control.vehicle import Controls, HeldKeys, Vehicle

HELP = """
Rover teleop (terminal)               max {v:.2f} m/s, {w:.2f} rad/s ({wd:.0f} deg/s)
------------------------------------------------------------------
   q   w   e        hold w / s : drive forward / reverse; let go to roll to a stop
   a   s   d        hold a / d : steer left / right; standing still: turn on the spot
   z       c        hold q e z c : drive and steer with one key
                    the opposite key brakes             (arrow keys = w s a d)

   r          : ARM (needed before the rover drives)    Space : DISARM (motors off at once)
   1 ... 9, 0 : top speed 10 % ... 90 %, 100 %          + / - : 5 % steps
   Shift + key: full speed while held                   [ / ] : gentler / sharper steering
   Ctrl-C     : stop, disarm and quit

A terminal sees only one held key at a time: to steer while driving, hold w, then also hold a or d,
or use q / e. The driving window (ui:=window) has no such limit.
"""

# what a key does while it is down
DRIVE_KEYS = {
    'w': ('forward',), 's': ('reverse',), 'x': ('reverse',), 'a': ('left',), 'd': ('right',),
    'q': ('forward', 'left'), 'e': ('forward', 'right'), 'z': ('reverse', 'left'), 'c': ('reverse', 'right'),
}
ARROWS = {'A': 'w', 'B': 's', 'C': 'd', 'D': 'a'}          # ESC [ A/B/C/D


class TeleopKey(Node):
    def __init__(self):
        super().__init__('teleop_key')
        self.limits = DriveLimits.load(self.declare_parameter('drive_file', '').value)
        self.vehicle = Vehicle(
            self.limits,
            top=float(self.declare_parameter('speed', 1.0).value),
            curve=float(self.declare_parameter('curve', 0.65).value),
            accel=float(self.declare_parameter('accel', 0.6).value),
            coast=float(self.declare_parameter('coast', 0.5).value),
            brake=float(self.declare_parameter('brake', 1.6).value))
        self.repeat_delay = float(self.declare_parameter('repeat_delay', 0.75).value)
        self.rate = float(self.declare_parameter('rate', 30.0).value)
        self.ui = str(self.declare_parameter('ui', 'auto').value)
        self.video_topic = str(self.declare_parameter('video_topic', '/webcam/image_raw/compressed').value)
        self.pub = self.create_publisher(Twist, 'cmd_vel', 10)
        self.arm_pub = self.create_publisher(Bool, 'teensy/arm', 10)
        self.command = (0.0, 0.0)
        self.held = set()                           # drive keys that are down
        self.local_armed = False                    # the armed state when there is no Teensy (simulation)
        self.notice = ('', -1e9)                    # something the driver should read, and when it was said
        # what comes back: odometry (simulation), the Teensy's status line and the bridge's link report
        self.odom = (0.0, 0.0, -1e9)                # v, w, when
        self.status, self.status_time = None, -1e9  # teensy_link.Status: the Teensy's heartbeat
        self.report, self.report_time = None, -1e9  # teensy_link.Report: what the bridge says about the link
        self.beats = []                             # when the last heartbeats arrived
        self.create_subscription(Odometry, 'odom', self.on_odom, 1)
        self.create_subscription(String, 'teensy/status', self.on_teensy, 20)

    def on_odom(self, msg):
        self.odom = (msg.twist.twist.linear.x, msg.twist.twist.angular.z, time.monotonic())

    def on_teensy(self, msg):
        now = time.monotonic()
        status = teensy_link.parse_status(msg.data)
        if status is not None:
            self.status, self.status_time = status, now
            self.beats = [t for t in self.beats if now - t <= 2.0] + [now]
            return
        report = teensy_link.parse_report(msg.data)
        if report is not None:
            self.report, self.report_time = report, now
        elif msg.data.startswith('E arm refused'):
            self.say('Teensy: let go of the drive keys to arm')
        elif msg.data.startswith('E control loop stalled'):
            self.say('Teensy fault: motors switched off')

    def say(self, words):
        self.notice = (words, time.monotonic())

    def odom_live(self):
        return time.monotonic() - self.odom[2] < 1.0

    def teensy_live(self):
        """The Teensy's heartbeat is arriving."""
        return time.monotonic() - self.status_time < teensy_link.ALIVE_S

    def bridge_live(self):
        """The Teensy bridge is running (whether or not it reaches the Teensy)."""
        return time.monotonic() - self.report_time < 1.5

    def heartbeat_rate(self):
        now = time.monotonic()
        return sum(now - t <= 2.0 for t in self.beats) / 2.0

    def armed(self):
        """With a Teensy (or its bridge) the Teensy's own word counts; without, the teleop's."""
        if self.bridge_live() or self.teensy_live():
            return self.teensy_live() and teensy_link.armed(self.status)
        return self.local_armed

    def request_arm(self, on):
        if on and self.held - {'boost'}:
            self.say('let go of the drive keys to arm')
            return
        if self.bridge_live() or self.teensy_live():
            self.local_armed = False
            if on and not self.teensy_live():
                self.say('the Teensy does not answer: cannot arm')
                return
            self.arm_pub.publish(Bool(data=bool(on)))
        else:
            self.local_armed = bool(on)
            if not on:
                self.arm_pub.publish(Bool(data=False))      # harmless without a bridge, right with one

    def step(self, held, dt):
        """held: names of the drive keys that are down (see DRIVE_KEYS)."""
        self.held = set(held)
        if self.armed():
            self.command = self.vehicle.update(Controls.from_keys(held), dt)
        else:                                       # disarmed: nothing but "stand still" is sent
            self.vehicle.stop()
            self.command = (0.0, 0.0)
        self.publish(*self.command)

    def setting(self, key):
        """Keys that change a setting instead of driving. Returns False for any other key."""
        vehicle = self.vehicle
        if len(key) != 1:
            return False
        if key in '123456789':
            vehicle.top = int(key) / 10.0
        elif key == '0':
            vehicle.top = 1.0
        elif key in '+=':
            vehicle.top = min(1.0, vehicle.top + 0.05)
        elif key in '-_':
            vehicle.top = max(0.05, vehicle.top - 0.05)
        elif key == ']':
            vehicle.curve = min(0.9, vehicle.curve + 0.1)
        elif key == '[':
            vehicle.curve = max(0.1, vehicle.curve - 0.1)
        elif key in 'rR':
            self.request_arm(True)
        elif key == ' ':
            self.request_arm(False)
        else:
            return False
        return True

    def publish(self, v, w):
        msg = Twist()
        msg.linear.x = v
        msg.angular.z = w
        self.pub.publish(msg)

    def motors(self):
        """(left, right) motor speed as a fraction of full speed, on the real rover."""
        left, right = self.limits.side_speeds(*self.command)
        return left / self.limits.max_linear, right / self.limits.max_linear

    def status_line(self):
        """What the terminal shows."""
        left, right = self.motors()
        words = self.notice[0] if time.monotonic() - self.notice[1] < 3.0 else ''
        return ('%-8s top %3.0f %%  steering %2.0f %%   v %+5.2f m/s   w %+5.2f rad/s   motors L %+4.0f %%  R %+4.0f %%'
                '   %-40s') % ('ARMED' if self.armed() else 'DISARMED', 100 * self.vehicle.top,
                               100 * self.vehicle.curve, self.command[0], self.command[1], 100 * left, 100 * right,
                               words)


def keys_from(data):
    """Split what the terminal sent into keys. Arrow keys become w/s/d/a; a key typed with Shift comes out
    in upper case. Other escape sequences are skipped whole."""
    keys, i = [], 0
    while i < len(data):
        if data[i] != '\x1b':
            keys.append(data[i])
            i += 1
        elif data[i + 1:i + 2] in ('[', 'O'):
            end = i + 2
            while end < len(data) and not '@' <= data[end] <= '~':
                end += 1
            sequence = data[i + 2:end + 1]                       # parameters, then the letter that ends it
            if sequence[-1:] in ARROWS:
                key = ARROWS[sequence[-1]]
                keys.append(key.upper() if ';2' in sequence else key)
            i = end + 1
        else:
            i += 1
    return keys


def run_terminal(node):
    if not sys.stdin.isatty():
        sys.exit('teleop_key reads the keyboard: start it in a terminal with "ros2 run rover_control teleop_key"')
    fd = sys.stdin.fileno()
    saved = termios.tcgetattr(fd)
    lim = node.limits
    print(HELP.format(v=lim.max_linear, w=lim.max_angular, wd=lim.max_angular * 57.2958))
    keys = HeldKeys(repeat_delay=node.repeat_delay)
    period = 1.0 / node.rate
    try:
        tty.setcbreak(fd)
        next_tick = last = time.monotonic()
        shown, shown_at = '', 0.0
        while rclpy.ok():
            ready, _, _ = select.select([fd], [], [], max(0.0, next_tick - time.monotonic()))
            now = time.monotonic()
            if ready:
                for key in keys_from(os.read(fd, 64).decode(errors='ignore')):
                    names = DRIVE_KEYS.get(key.lower(), ())
                    if names and key.isupper():
                        names += ('boost',)                      # typed with Shift
                    elif names:
                        keys.release('boost')
                    if key == ' ':                               # disarm: every held key is let go as well
                        keys = HeldKeys(repeat_delay=node.repeat_delay)
                    if names or node.setting(key):
                        keys.press(names, now)
            if now >= next_tick:
                next_tick = max(next_tick + period, now)
                for _ in range(8):                               # take in the Teensy's and the bridge's lines
                    rclpy.spin_once(node, timeout_sec=0.0)
                node.step(keys.held(now), min(0.2, now - last))
                last = now
                line = node.status_line()
                if line != shown and now - shown_at >= 0.1:      # ten updates a second are plenty to read
                    sys.stdout.write('\r' + line + ' ')
                    sys.stdout.flush()
                    shown, shown_at = line, now
    finally:
        termios.tcsetattr(fd, termios.TCSADRAIN, saved)
        print()


def window_ui(dashboard=False):
    """The module of the driving window or of the dashboard, or None when there is no display or no Qt."""
    if not (os.environ.get('DISPLAY') or os.environ.get('WAYLAND_DISPLAY')):
        return None
    try:
        if dashboard:
            from rover_control.dashboard import window
            return window
        from rover_control import teleop_window
    except ImportError:
        return None
    return teleop_window


def main(ui=None):
    """ui: use this user interface whatever the parameter says (the `dashboard` program does that)."""
    # rclpy must not shut down on Ctrl-C by itself: the last message this node sends has to be "stop"
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    for sig in (signal.SIGTERM, signal.SIGHUP):
        signal.signal(sig, signal.default_int_handler)          # raise KeyboardInterrupt like Ctrl-C
    node = TeleopKey()
    if ui is not None:
        node.ui = ui
    try:
        window = window_ui(node.ui == 'dashboard') if node.ui in ('auto', 'window', 'dashboard') else None
        if node.ui in ('window', 'dashboard') and window is None:
            sys.exit('ui:=%s needs a display and PyQt5 (sudo apt install python3-pyqt5)' % node.ui)
        if window is not None:
            window.run_window(node)
        else:
            run_terminal(node)
    except KeyboardInterrupt:
        pass
    finally:
        for _ in range(5):                           # make sure the stop and the disarm arrive
            node.publish(0.0, 0.0)
            node.arm_pub.publish(Bool(data=False))
            time.sleep(0.02)
        node.destroy_node()
        rclpy.shutdown()


def dashboard():
    """Entry point of `ros2 run rover_control dashboard`."""
    main(ui='dashboard')


if __name__ == '__main__':
    main()
