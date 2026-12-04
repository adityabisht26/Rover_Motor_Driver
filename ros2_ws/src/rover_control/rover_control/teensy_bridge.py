"""Forward /cmd_vel to the Teensy 4.1 motor controller (firmware/teensy41) over USB serial.

    ros2 run rover_control teensy_bridge --ros-args -p port:=/dev/ttyACM0

Topics
    cmd_vel         in   geometry_msgs/Twist   sent on as "V <linear m/s> <angular rad/s>" 20 times a second
                                               while fresh, "S" once when it stops
    teensy/arm      in   std_msgs/Bool         true: "A 1" (arm), false: "A 0" (disarm; cuts the motors at once)
    teensy/status   out  std_msgs/String       every line from the Teensy (its "T" line is its heartbeat), and
                                               the bridge's own "B" line about the link (teensy_link.py)

The bridge sends the Teensy a heartbeat five times a second and times how long the answer takes: that round
trip is in the "B" line. What the Teensy sends is read in a thread of its own, so that it is stamped when it
arrives and not when the next timer tick comes round. The Teensy stops the motors by itself when it
gets no drive command for 0.5 s and disarms when it hears nothing at all for 2 s, so a crashed PC, a pulled
cable or a closed teleop terminal all end with a standing rover that has to be armed again. The bridge
disarms the Teensy when it is closed.
"""
import fcntl
import math
import os
import queue
import select
import termios
import threading
import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from std_msgs.msg import Bool, String

from rover_control import teensy_link
from rover_control.drive_limits import DriveLimits


class SerialPort:
    """USB CDC serial port in raw, non-blocking mode (no pyserial needed)."""

    def __init__(self, path):
        self.lock = threading.Lock()            # held while reading, so that the port is not closed under it
        self.closed = False
        self.fd = os.open(path, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        try:
            fcntl.ioctl(self.fd, termios.TIOCEXCL)             # nobody else may open the port meanwhile
            attrs = termios.tcgetattr(self.fd)
            attrs[0] = attrs[1] = attrs[3] = 0                 # no input/output/line processing
            attrs[2] = termios.CS8 | termios.CREAD | termios.CLOCAL
            attrs[4] = attrs[5] = termios.B115200              # ignored by USB CDC, set for UART adapters
            attrs[6][termios.VMIN] = attrs[6][termios.VTIME] = 0
            termios.tcsetattr(self.fd, termios.TCSANOW, attrs)
            termios.tcflush(self.fd, termios.TCIOFLUSH)
        except Exception:
            os.close(self.fd)
            raise

    def write(self, data):
        try:
            os.write(self.fd, data)
        except BlockingIOError:
            pass                                               # board is not reading; the next frame replaces it

    def receive(self, timeout):
        """Waits up to `timeout` seconds for bytes. Returns them, b'' when none came, None when the port is
        gone (unplugged, closed)."""
        with self.lock:
            if self.closed:
                return None
            try:
                if not select.select([self.fd], [], [], timeout)[0]:
                    return b''
                return os.read(self.fd, 4096) or None          # readable and empty: the other end is gone
            except BlockingIOError:
                return b''
            except (OSError, ValueError):
                return None

    def close(self):
        with self.lock:
            if not self.closed:
                self.closed = True
                try:
                    os.close(self.fd)
                except OSError:
                    pass


def frame(v, w):
    """One drive command line. 0x03 (Ctrl-C) must never be sent: it would interrupt the firmware."""
    return ('V %.3f %.3f\n' % (v, w)).encode('ascii')


class TeensyBridge(Node):
    def __init__(self):
        super().__init__('teensy_bridge')
        self.port_name = self.declare_parameter('port', '/dev/ttyACM0').value
        self.cmd_timeout = float(self.declare_parameter('cmd_timeout', 0.5).value)
        rate = float(self.declare_parameter('rate', 20.0).value)
        self.limits = DriveLimits.load(self.declare_parameter('drive_file', '').value)
        self.port = None
        self.retry_at = 0.0
        self.rx = b''
        self.arrived = queue.SimpleQueue()      # (port, when, bytes or None for "port lost") from the reader
        self.closing = False
        self.reader_thread = threading.Thread(target=self.reader, daemon=True)
        self.reader_thread.start()
        self.cmd = (0.0, 0.0)
        self.cmd_time = None
        self.driving = False
        self.heartbeat = teensy_link.Heartbeat()
        self.link = None                        # what the last "B" line said
        self.reported_at = 0.0
        self.status_pub = self.create_publisher(String, 'teensy/status', 10)
        self.create_subscription(Twist, 'cmd_vel', self.on_cmd, 10)
        self.create_subscription(Bool, 'teensy/arm', self.on_arm, 10)
        self.create_timer(1.0 / rate, self.on_timer)

    def on_cmd(self, msg):
        v, w = msg.linear.x, msg.angular.z
        if math.isfinite(v) and math.isfinite(w):
            self.cmd = (v, w)
            self.cmd_time = time.monotonic()

    def on_arm(self, msg):
        if self.port is None:
            self.get_logger().warning('%s asked for, but the Teensy is not connected'
                                      % ('arming' if msg.data else 'disarming'))
            return
        try:
            self.port.write(b'A 1\n' if msg.data else b'A 0\n')
        except OSError:
            pass                                               # the timer notices the lost port
        self.get_logger().info('arm requested' if msg.data else 'disarm sent')

    def report(self, now):
        """Tell the windows how the link is: five times a second, and at once when it changes."""
        link = self.heartbeat.link(now, self.port is not None)
        if link != self.link or now - self.reported_at >= 0.2:
            if link != self.link and self.link is not None:
                log = self.get_logger().info if link == teensy_link.OK else self.get_logger().warning
                log('Teensy link: %s' % link)
            self.link, self.reported_at = link, now
            line = teensy_link.report_line(link, self.heartbeat.rate(now), self.heartbeat.round_trip_ms(now),
                                           self.port_name)
            self.status_pub.publish(String(data=line))

    def connect(self):
        now = time.monotonic()
        if now < self.retry_at:
            return
        self.retry_at = now + 1.0
        try:
            self.port = SerialPort(self.port_name)
        except OSError as exc:
            self.get_logger().warning('cannot open %s: %s' % (self.port_name, exc), throttle_duration_sec=10.0)
            return
        self.rx = b''
        self.driving = False
        self.heartbeat.reset()
        self.port.write(b'\n?\n')                              # ask the firmware for its settings
        self.get_logger().info('connected to %s' % self.port_name)

    def reader(self):
        """Its own thread: waits for bytes from the Teensy and notes the moment they arrive."""
        while not self.closing:
            port = self.port
            if port is None:
                time.sleep(0.05)
                continue
            data = port.receive(0.05)
            if data == b'':
                continue
            self.arrived.put((port, time.monotonic(), data))
            while data is None and self.port is port and not self.closing:
                time.sleep(0.02)                               # until the timer has taken the lost port away

    def lose_port(self, why, now):
        self.get_logger().error('lost %s: %s' % (self.port_name, why))
        self.port.close()
        self.port = None
        self.report(now)

    def on_timer(self):
        now = time.monotonic()
        if self.port is None:
            self.connect()
            if self.port is None:
                self.report(now)
                return
        fresh = self.cmd_time is not None and now - self.cmd_time < self.cmd_timeout
        try:
            if self.heartbeat.due(now):
                sent = time.monotonic()                        # as close to the write as possible
                self.port.write(self.heartbeat.next_line(sent))
            if fresh:
                self.port.write(frame(*self.cmd))
            elif self.driving:
                self.port.write(b'S\n')
            self.driving = fresh
        except OSError as exc:
            self.lose_port(exc, now)
            return
        while True:
            try:
                port, when, data = self.arrived.get_nowait()
            except queue.Empty:
                break
            if port is not self.port:                          # left over from a port that is closed by now
                continue
            if data is None:
                self.lose_port('the Teensy is gone', now)
                return
            *lines, self.rx = (self.rx + data).split(b'\n')
            self.rx = self.rx[-256:]
            for raw in lines:
                line = raw.decode('ascii', errors='ignore').strip()
                if line:
                    self.on_line(line, when)
        self.report(now)

    def on_line(self, line, when):
        """One line from the Teensy, which arrived at the time `when`."""
        number = teensy_link.parse_pong(line)
        if number is not None:                                 # the answer to our heartbeat: not passed on
            self.heartbeat.on_pong(number, when)
            return
        self.status_pub.publish(String(data=line))
        status = teensy_link.parse_status(line)
        if status is not None:
            self.heartbeat.on_status(status, when)
        elif line.startswith('I '):
            self.get_logger().info('firmware: ' + line[2:])
            self.check_settings(line)
        elif line.startswith('E '):
            self.get_logger().warning('firmware: ' + line[2:])

    def check_settings(self, line):
        """Warn when the firmware was tuned with other numbers than drive.yaml."""
        reported = dict(item.split('=', 1) for item in line.split()[1:] if '=' in item)
        if reported.get('fw') != teensy_link.FIRMWARE:
            self.get_logger().error(
                'the Teensy runs firmware %s, this bridge reads version %s: its status lines will not be '
                'understood. Load firmware/teensy41 onto it.' % (reported.get('fw', '?'), teensy_link.FIRMWARE))
        for key, expected in (('vmax', self.limits.max_linear), ('track', self.limits.track_effective)):
            try:
                value = float(reported[key])
            except (KeyError, ValueError):
                continue
            if abs(value - expected) > 0.01 * expected:
                self.get_logger().warning(
                    'firmware %s=%.3f but drive.yaml says %.3f - update one of them' % (key, value, expected))

    def stop(self):
        self.closing = True
        if self.port is not None:
            try:
                self.port.write(b'S\nA 0\n')                   # stop and disarm
            except OSError:
                pass
            self.port.close()


def main():
    rclpy.init()
    node = TeensyBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.stop()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
