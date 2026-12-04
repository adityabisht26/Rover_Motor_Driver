"""The newest picture of a camera topic, for the driving window. No Qt in this file.

The topic may carry sensor_msgs/CompressedImage (JPEG, as rover_control/webcam_stream publishes it) or
sensor_msgs/Image (as the simulated camera does). Which of the two, and whether it is sent reliably or best
effort, is looked up from the publisher, so the subscription always fits.
"""
import collections
import time

import numpy as np
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CompressedImage, Image

TYPES = {'sensor_msgs/msg/CompressedImage': CompressedImage, 'sensor_msgs/msg/Image': Image}
# encoding of a raw image -> (bytes per pixel, order of the channels to take for red, green, blue)
RAW = {'rgb8': (3, (0, 1, 2)), 'bgr8': (3, (2, 1, 0)), 'rgba8': (4, (0, 1, 2)), 'bgra8': (4, (2, 1, 0)),
       'mono8': (1, (0, 0, 0))}

Frame = collections.namedtuple('Frame', 'kind data width height')      # kind: 'rgb' (raw RGB888) or 'encoded'


def raw_to_rgb(width, height, step, encoding, data):
    """A raw image as RGB888 bytes (width * height * 3), or None if the encoding is not one of RAW."""
    if encoding not in RAW or width <= 0 or height <= 0:
        return None
    size, order = RAW[encoding]
    if step < width * size or len(data) < step * height:
        return None
    rows = np.frombuffer(data, dtype=np.uint8, count=step * height).reshape(height, step)
    pixels = rows[:, :width * size].reshape(height, width, size)
    return np.ascontiguousarray(pixels[:, :, list(order)]).tobytes()


class VideoFeed:
    def __init__(self, node, topic):
        self.node = node
        self.topic = node.resolve_topic_name(topic)
        self.subscription = None
        self.signature = None                   # (message type, reliable) of the current subscription
        self.frame = None                       # the newest Frame
        self.frame_time = -1e9
        self.note = ''                          # why there is no picture, when the reason is known
        self.arrivals = collections.deque(maxlen=60)
        self.checked = -1e9

    def poll(self):
        """Call regularly: subscribes once somebody publishes the topic, and again if the way it is
        published changes."""
        now = time.monotonic()
        if now - self.checked < 1.0:
            return
        self.checked = now
        publishers = self.node.get_publishers_info_by_topic(self.topic)
        if not publishers:
            return
        kind = publishers[0].topic_type
        if kind not in TYPES:
            self.note = '%s is not an image topic' % kind
            return
        reliable = all(p.qos_profile.reliability == ReliabilityPolicy.RELIABLE for p in publishers)
        if (kind, reliable) == self.signature:
            return
        if self.subscription is not None:
            self.node.destroy_subscription(self.subscription)
        qos = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=1,
                         reliability=ReliabilityPolicy.RELIABLE if reliable else ReliabilityPolicy.BEST_EFFORT)
        callback = self.on_compressed if TYPES[kind] is CompressedImage else self.on_raw
        self.subscription = self.node.create_subscription(TYPES[kind], self.topic, callback, qos)
        self.signature = (kind, reliable)

    def close(self):
        """Stop receiving pictures (they are the bulk of what the radio carries). poll() subscribes again."""
        if self.subscription is not None:
            self.node.destroy_subscription(self.subscription)
        self.subscription, self.signature, self.checked = None, None, -1e9

    def keep(self, frame):
        self.frame, self.frame_time, self.note = frame, time.monotonic(), ''
        self.arrivals.append(self.frame_time)

    def on_compressed(self, msg):
        self.keep(Frame('encoded', bytes(msg.data), 0, 0))

    def on_raw(self, msg):
        data = raw_to_rgb(msg.width, msg.height, msg.step, msg.encoding, msg.data)
        if data is None:
            self.note = 'image encoding %s cannot be shown' % msg.encoding
        else:
            self.keep(Frame('rgb', data, msg.width, msg.height))

    def age(self):
        """Seconds since the newest picture arrived."""
        return time.monotonic() - self.frame_time

    def rate(self):
        """Pictures per second over the last two seconds."""
        now = time.monotonic()
        return sum(now - t <= 2.0 for t in self.arrivals) / 2.0
