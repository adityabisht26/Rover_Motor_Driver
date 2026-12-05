"""The node behind the dashboard: it turns the keys held in the dashboard into geometry_msgs/Twist on
/cmd_vel, arms and disarms the Teensy and listens to what the Teensy and the bridge report.

    ros2 run rover_control dashboard
    ros2 run rover_control dashboard --ros-args -p speed:=0.5

Hold a key to drive; let go and the rover rolls to a stop (see vehicle.py for the model).

The rover only drives while it is ARMED. R arms, Space disarms; closing the dashboard disarms too. With the
Teensy bridge running, arming is the Teensy's own state (topic teensy/arm asks for it, the Teensy's status
line says what it is); without a bridge the node keeps the state itself.

Parameters
    video_topic   camera picture for the dashboard: sensor_msgs/CompressedImage or sensor_msgs/Image
                  (default /webcam/image_raw/compressed, see webcam_stream)
    speed         top speed, 0.05 .. 1 of full motor speed (keys Q / E and 1 .. 5); Shift gives full speed
    curve         share of the motor speed that full steering takes at top speed, 0.1 .. 0.9
    accel, coast, brake    m/s^2: speeding up, rolling out with no key down, braking with the opposite key
    rate          commands per second
    title, camera read by the dashboard's window (dashboard/window.py)

The command is always one the real motors can deliver (drive_limits.py): full speed straight ahead, and in
a turn forward speed is traded for yaw rate.
"""
import os
import signal
import sys
import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import Bool, String

from rover_control import teensy_link
from rover_control.drive_limits import DriveLimits
from rover_control.vehicle import Controls, Vehicle


class DriveNode(Node):
    def __init__(self):
        super().__init__('rover_dashboard')
        self.limits = DriveLimits.load(self.declare_parameter('drive_file', '').value)
        self.vehicle = Vehicle(
            self.limits,
            top=float(self.declare_parameter('speed', 1.0).value),
            curve=float(self.declare_parameter('curve', 0.65).value),
            accel=float(self.declare_parameter('accel', 0.6).value),
            coast=float(self.declare_parameter('coast', 0.5).value),
            brake=float(self.declare_parameter('brake', 1.6).value))
        self.rate = float(self.declare_parameter('rate', 30.0).value)
        self.video_topic = str(self.declare_parameter('video_topic', '/webcam/image_raw/compressed').value)
        self.pub = self.create_publisher(Twist, 'cmd_vel', 10)
        self.arm_pub = self.create_publisher(Bool, 'teensy/arm', 10)
        self.command = (0.0, 0.0)
        self.held = set()                           # drive keys that are down
        self.local_armed = False                    # the armed state when there is no Teensy and no bridge
        self.notice = ('', -1e9)                    # something the driver should read, and when it was said
        # what comes back: the Teensy's status line and the bridge's link report
        self.status, self.status_time = None, -1e9  # teensy_link.Status: the Teensy's heartbeat
        self.report, self.report_time = None, -1e9  # teensy_link.Report: what the bridge says about the link
        self.beats = []                             # when the last heartbeats arrived
        self.create_subscription(String, 'teensy/status', self.on_teensy, 20)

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
        """With a Teensy (or its bridge) the Teensy's own word counts; without, this node's."""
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
        """held: names of the drive keys that are down: forward, reverse, left, right, boost."""
        self.held = set(held)
        if self.armed():
            self.command = self.vehicle.update(Controls.from_keys(held), dt)
        else:                                       # disarmed: nothing but "stand still" is sent
            self.vehicle.stop()
            self.command = (0.0, 0.0)
        self.publish(*self.command)

    def publish(self, v, w):
        msg = Twist()
        msg.linear.x = v
        msg.angular.z = w
        self.pub.publish(msg)

    def motors(self):
        """(left, right) motor speed as a fraction of full speed, on the real rover."""
        left, right = self.limits.side_speeds(*self.command)
        return left / self.limits.max_linear, right / self.limits.max_linear


def dashboard_window():
    """The module of the dashboard's window, or None when there is no display or no Qt."""
    if not (os.environ.get('DISPLAY') or os.environ.get('WAYLAND_DISPLAY')):
        return None
    try:
        from rover_control.dashboard import window
    except ImportError:
        return None
    return window


def main():
    """Entry point of `ros2 run rover_control dashboard`."""
    # rclpy must not shut down on Ctrl-C by itself: the last message this node sends has to be "stop"
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    for sig in (signal.SIGTERM, signal.SIGHUP):
        signal.signal(sig, signal.default_int_handler)          # raise KeyboardInterrupt like Ctrl-C
    node = DriveNode()
    try:
        window = dashboard_window()
        if window is None:
            sys.exit('the dashboard needs a display and PyQt5 (sudo apt install python3-pyqt5)')
        window.run_window(node)
    except KeyboardInterrupt:
        pass
    finally:
        for _ in range(5):                           # make sure the stop and the disarm arrive
            node.publish(0.0, 0.0)
            node.arm_pub.publish(Bool(data=False))
            time.sleep(0.02)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
