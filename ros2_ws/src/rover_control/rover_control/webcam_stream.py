"""Publish a USB webcam as JPEG pictures for the driving window.

    ros2 run rover_control webcam_stream
    ros2 run rover_control webcam_stream --ros-args -p device:=/dev/video6

Runs on the computer the webcam is plugged into (the rover's). Each picture is compressed to JPEG and
published best effort with a queue of one, so over a slow radio link old pictures are dropped and the
window always shows the newest one.

Parameters
    device      auto (default): the first camera that is not a RealSense. A RealSense has several
                /dev/video entries of its own, and opening one of them would get in its driver's way.
                Or a path such as /dev/video6 (`v4l2-ctl --list-devices` shows which is which)
    width, height, fps    640 x 480 at 15 by default; the camera delivers the nearest it can do
    quality     JPEG quality 10 .. 95 (default 70): lower means less data and a coarser picture
    topic       webcam/image_raw/compressed
"""
import glob
import os
import time

import cv2
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CompressedImage

RETRY_S = 2.0


def cameras(root='/sys/class/video4linux'):
    """(device path, name) of every camera the kernel knows, one entry per picture stream."""
    found = []
    for entry in glob.glob(os.path.join(root, 'video*')):
        try:
            with open(os.path.join(entry, 'name')) as fh:
                name = fh.read().strip()
            with open(os.path.join(entry, 'index')) as fh:
                first = int(fh.read()) == 0             # the other entries of a camera carry no pictures
            number = int(os.path.basename(entry)[5:])
        except (OSError, ValueError):
            continue
        if first:
            found.append((number, '/dev/video%d' % number, name))
    return [(path, name) for _, path, name in sorted(found)]


def pick_webcam(found):
    """The first camera that is not a RealSense, or None."""
    for path, name in found:
        if 'realsense' not in name.lower():
            return path
    return None


class WebcamStream(Node):
    def __init__(self):
        super().__init__('webcam_stream')
        self.wanted = str(self.declare_parameter('device', 'auto').value)
        self.device = None
        self.width = int(self.declare_parameter('width', 640).value)
        self.height = int(self.declare_parameter('height', 480).value)
        self.fps = min(60.0, max(1.0, float(self.declare_parameter('fps', 15.0).value)))
        self.quality = min(95, max(10, int(self.declare_parameter('quality', 70).value)))
        self.frame_id = str(self.declare_parameter('frame_id', 'webcam').value)
        topic = str(self.declare_parameter('topic', 'webcam/image_raw/compressed').value)
        qos = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.publisher = self.create_publisher(CompressedImage, topic, qos)
        self.capture = None
        self.retry_at = 0.0
        self.sent = 0
        self.sent_bytes = 0
        self.create_timer(1.0 / self.fps, self.on_timer)
        self.create_timer(10.0, self.on_report)

    def open(self):
        now = time.monotonic()
        if now < self.retry_at:
            return
        self.retry_at = now + RETRY_S
        if self.wanted == 'auto':
            found = cameras()
            self.device = pick_webcam(found)
            if self.device is None:
                self.get_logger().warning('no webcam found (cameras: %s)' % (', '.join(
                    '%s %s' % camera for camera in found) or 'none'), throttle_duration_sec=10.0)
                return
        else:
            self.device = int(self.wanted) if self.wanted.isdigit() else self.wanted
        capture = cv2.VideoCapture(self.device, cv2.CAP_V4L2)
        if not capture.isOpened():
            capture.release()
            self.get_logger().warning('cannot open the camera %s' % self.device, throttle_duration_sec=10.0)
            return
        capture.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG'))     # lets USB 2 carry 30 pictures/s
        capture.set(cv2.CAP_PROP_FRAME_WIDTH, self.width)
        capture.set(cv2.CAP_PROP_FRAME_HEIGHT, self.height)
        capture.set(cv2.CAP_PROP_FPS, self.fps)
        capture.set(cv2.CAP_PROP_BUFFERSIZE, 1)                                # the newest picture, not a queue
        self.capture = capture
        self.get_logger().info('camera %s open: %d x %d at %.0f pictures/s'
                               % (self.device, capture.get(cv2.CAP_PROP_FRAME_WIDTH),
                                  capture.get(cv2.CAP_PROP_FRAME_HEIGHT), capture.get(cv2.CAP_PROP_FPS)))

    def on_timer(self):
        if self.capture is None:
            self.open()
            if self.capture is None:
                return
        ok, picture = self.capture.read()
        if not ok or picture is None:
            self.get_logger().warning('the camera %s gives no picture; opening it again' % self.device)
            self.close()
            return
        ok, encoded = cv2.imencode('.jpg', picture, [cv2.IMWRITE_JPEG_QUALITY, self.quality])
        if not ok:
            return
        msg = CompressedImage(format='jpeg', data=encoded.tobytes())
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.frame_id
        self.publisher.publish(msg)
        self.sent += 1
        self.sent_bytes += len(msg.data)

    def on_report(self):
        if self.sent:
            self.get_logger().info('%.1f pictures/s, %.0f kB each, %.2f Mbit/s'
                                   % (self.sent / 10.0, self.sent_bytes / self.sent / 1e3,
                                      self.sent_bytes * 8 / 10.0 / 1e6))
        self.sent = self.sent_bytes = 0

    def close(self):
        if self.capture is not None:
            self.capture.release()
            self.capture = None


def main():
    rclpy.init()
    node = WebcamStream()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.close()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
