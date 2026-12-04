"""The driving window of teleop_key: an arrow-key panel with the camera picture beside it.

A window gets real key-press and key-release events, so keys can be held together (up and left) and
letting go is seen at once - a terminal can do neither. On the left it shows the keys that are down, the
command that is sent, a speedometer and the output of each wheel motor (the Teensy's own report when the
bridge is running, otherwise what the command asks for), and below that the ARM / DISARM keys. On the right
is the live picture of the camera topic, and below it the Teensy's heartbeat and what it reports.

The window must have the keyboard focus; when it loses it, every key counts as released and the rover
rolls to a stop. The arrows and the ARM / DISARM keys on the screen also work with the mouse.
"""
import math
import os
import signal
import sys
import time

import rclpy
from PyQt5.QtCore import QPointF, QRectF, Qt, QTimer
from PyQt5.QtGui import QColor, QFont, QImage, QPainter, QPen, QPolygonF
from PyQt5.QtWidgets import QApplication, QWidget

from rover_control import teensy_link
from rover_control.video_feed import VideoFeed

QT_KEYS = {
    Qt.Key_Up: ('forward',), Qt.Key_W: ('forward',),
    Qt.Key_Down: ('reverse',), Qt.Key_S: ('reverse',), Qt.Key_X: ('reverse',),
    Qt.Key_Left: ('left',), Qt.Key_A: ('left',),
    Qt.Key_Right: ('right',), Qt.Key_D: ('right',),
    Qt.Key_Shift: ('boost',),
    Qt.Key_Q: ('forward', 'left'), Qt.Key_E: ('forward', 'right'),
    Qt.Key_Z: ('reverse', 'left'), Qt.Key_C: ('reverse', 'right'),
}

PANEL, DRIVE = 360, 404                     # the arrow-key panel: its width and height
WIDTH, HEIGHT = PANEL + 520, DRIVE + 66     # with the camera panel on the right and the status row below
VIDEO = QRectF(PANEL + 20, 34, 480, 360)    # where the camera picture is drawn
ARM_KEY, DISARM_KEY = QRectF(24, DRIVE + 12, 150, 34), QRectF(186, DRIVE + 12, 150, 34)
# arrows on the screen: name -> (rectangle, direction the arrow points, degrees anticlockwise from right)
PAD = {
    'forward': (QRectF(151, 40, 58, 58), 90), 'left': (QRectF(87, 104, 58, 58), 180),
    'reverse': (QRectF(151, 104, 58, 58), 270), 'right': (QRectF(215, 104, 58, 58), 0),
}
# wheels, top = front: name, motor label, left or right column, row
WHEELS = (('FL', 'L1', 0, 0), ('RL', 'L2', 0, 1), ('FR', 'R1', 1, 0), ('RR', 'R2', 1, 1))

BACK, KEY, TRACK, EDGE = QColor(46, 48, 53), QColor(75, 79, 87), QColor(31, 32, 35), QColor(88, 92, 100)
TEXT, DIM, ORANGE = QColor(240, 240, 240), QColor(160, 165, 172), QColor(232, 122, 30)
EMBER = QColor(140, 80, 28)                 # the heartbeat lamp between two beats


def clean_snap_environment():
    """A terminal inside a snap-packaged editor (VS Code from the Snap Store) carries the snap's own GTK
    paths, which make Qt programs abort at start-up. Drop them for this process."""
    for name in ('GSETTINGS_SCHEMA_DIR', 'GTK_PATH', 'GTK_EXE_PREFIX', 'GIO_MODULE_DIR',
                 'GDK_PIXBUF_MODULE_FILE', 'GDK_PIXBUF_MODULEDIR', 'GTK_IM_MODULE_FILE', 'LOCPATH'):
        if '/snap/' in os.environ.get(name, ''):
            del os.environ[name]
    original = os.environ.get('XDG_DATA_DIRS_VSCODE_SNAP_ORIG')
    if original and '/snap/' in os.environ.get('XDG_DATA_DIRS', ''):
        os.environ['XDG_DATA_DIRS'] = original


def font(size, bold=False):
    result = QFont('Sans')
    result.setPointSizeF(size)
    result.setBold(bold)
    return result


def arrow_head(tip, heading, size):
    """Triangle with its point at `tip`, pointing along `heading` (radians, screen y down)."""
    back = QPointF(tip.x() - size * math.cos(heading), tip.y() - size * math.sin(heading))
    side = QPointF(-math.sin(heading) * size * 0.6, math.cos(heading) * size * 0.6)
    return QPolygonF([tip, back + side, back - side])


class DriveWindow(QWidget):
    def __init__(self, node):
        super().__init__()
        self.node = node
        self.down = set()                       # Qt codes of the drive keys that are down
        self.clicked = set()                    # arrows held with the mouse
        self.setWindowTitle('IRC rover - arrow key drive')
        self.setFixedSize(WIDTH, HEIGHT)
        self.setWindowFlag(Qt.WindowStaysOnTopHint)
        self.setFocusPolicy(Qt.StrongFocus)
        self.feed = VideoFeed(node, node.video_topic)
        self.image = None                       # the camera picture that is shown
        self.image_time = None                  # VideoFeed.frame_time of that picture
        self.last = time.monotonic()
        self.timer = QTimer(self)
        self.timer.timeout.connect(self.tick)
        self.timer.start(max(1, int(1000.0 / node.rate)))

    def held(self):
        return {name for key in self.down for name in QT_KEYS[key]} | self.clicked

    # ------------------------------------------------------------------ input
    def keyPressEvent(self, event):
        if event.isAutoRepeat():
            return
        if event.key() == Qt.Key_Escape:
            self.close()
        elif event.key() in QT_KEYS:
            self.down.add(event.key())
        else:
            self.node.setting(event.text())

    def keyReleaseEvent(self, event):
        if not event.isAutoRepeat():
            self.down.discard(event.key())

    def mousePressEvent(self, event):
        where = QPointF(event.pos())
        if ARM_KEY.contains(where):
            self.node.request_arm(True)
        elif DISARM_KEY.contains(where):
            self.node.request_arm(False)
        self.clicked = {name for name, (rect, _) in PAD.items() if rect.contains(where)}

    def mouseReleaseEvent(self, event):
        self.clicked = set()

    def focusOutEvent(self, event):
        self.down.clear()                       # a key let go while another window has the focus is never seen
        self.clicked = set()
        super().focusOutEvent(event)

    def tick(self):
        self.feed.poll()
        for _ in range(8):                      # take in odometry, the Teensy's report and camera pictures
            rclpy.spin_once(self.node, timeout_sec=0.0)
        now = time.monotonic()
        self.node.step(self.held(), min(0.2, now - self.last))
        self.last = now
        self.update()

    # ------------------------------------------------------------------ drawing
    def paintEvent(self, event):
        node, vehicle = self.node, self.node.vehicle
        v, w = node.command
        full = node.limits.max_linear
        held = self.held()
        painter = QPainter(self)
        painter.setRenderHint(QPainter.Antialiasing)
        painter.fillRect(self.rect(), BACK)

        def text(rect, words, colour=TEXT, size=9, bold=False, align=Qt.AlignCenter):
            painter.setPen(colour)
            painter.setFont(font(size, bold))
            painter.drawText(rect, align | Qt.AlignVCenter if align != Qt.AlignCenter else align, words)

        text(QRectF(0, 8, PANEL, 22), 'hold arrows to drive      Shift full power      + / -  speed', DIM, 8)

        armed = node.armed()
        for name, (rect, direction) in PAD.items():
            lit = armed and name in held
            painter.setPen(Qt.NoPen)
            painter.setBrush(ORANGE if lit else KEY)
            painter.drawRect(rect)
            heading = -math.radians(direction)
            tip = QPointF(rect.center().x() + 10 * math.cos(heading), rect.center().y() + 10 * math.sin(heading))
            painter.setBrush(TEXT)
            painter.drawPolygon(arrow_head(tip, heading, 20))

        if node.teensy_live():
            status = 'Teensy drivers ON' if node.status.state == 'RUN' else 'Teensy drivers idle'
        else:
            status = 'Gazebo simulation' if node.odom_live() else 'Teensy not connected'
        speed = 'FULL POWER' if 'boost' in held else 'speed %.0f %%' % (100 * vehicle.top)
        text(QRectF(0, 172, PANEL, 22), '%s        %s' % (speed, status), TEXT, 10)
        text(QRectF(0, 194, PANEL, 20), 'cmd_vel   v = %+.2f m/s    w = %+.2f rad/s' % (v, w), DIM, 8.5)

        # speedometer
        bar = QRectF(40, 242, 280, 14)
        text(QRectF(40, 220, 140, 20), 'speedometer', DIM, 8.5, align=Qt.AlignLeft)
        moving = 'forward' if v > 0.005 else 'reverse' if v < -0.005 else 'turning' if abs(w) > 0.005 else 'stopped'
        text(QRectF(160, 220, 160, 20), '%.2f m/s  %s' % (abs(v), moving), TEXT, 10, True, Qt.AlignRight)
        painter.setPen(QPen(EDGE, 1))
        painter.setBrush(TRACK)
        painter.drawRect(bar)
        painter.setPen(Qt.NoPen)
        painter.setBrush(ORANGE)
        painter.drawRect(QRectF(bar.left(), bar.top(), bar.width() * min(1.0, abs(v) / full), bar.height()))
        painter.setPen(QPen(TEXT, 2))                                # the top speed in force
        mark = bar.left() + bar.width() * vehicle.limit
        painter.drawLine(QPointF(mark, bar.top() - 3), QPointF(mark, bar.bottom() + 3))
        for tenth in range(0, int(full * 10) + 1, 2):                # a number every 0.2 m/s
            x = bar.left() + bar.width() * tenth / 10.0 / full
            painter.setPen(QPen(EDGE, 1))
            painter.drawLine(QPointF(x, bar.bottom()), QPointF(x, bar.bottom() + 4))
            text(QRectF(x - 20, bar.bottom() + 4, 40, 14), '%.1f' % (tenth / 10.0), DIM, 7.5)

        # output of each wheel motor
        if node.teensy_live():
            sides, caption = (node.status.left, node.status.right), 'Teensy motor output per wheel (top = front)'
        else:
            sides, caption = node.motors(), 'motor output per wheel (top = front)'
        text(QRectF(0, 284, PANEL, 18), caption, DIM, 8)
        body = QRectF(152, 306, 56, 86)
        painter.setPen(QPen(EDGE, 1))
        painter.setBrush(Qt.NoBrush)
        painter.drawRect(body)
        painter.setPen(Qt.NoPen)
        painter.setBrush(EDGE)
        painter.drawPolygon(arrow_head(QPointF(body.center().x(), body.center().y() - 6), -math.pi / 2, 12))
        for name, motor, column, row in WHEELS:
            output = max(-1.0, min(1.0, sides[column]))
            gauge = QRectF(222 if column else 62, 316 + row * 46, 76, 16)
            label = QRectF(302 if column else 12, 308 + row * 46, 46, 32)
            painter.setPen(QPen(EDGE, 1))
            painter.setBrush(TRACK)
            painter.drawRect(gauge)
            painter.setPen(Qt.NoPen)
            painter.setBrush(ORANGE)                                 # from the middle: right is forward
            half = gauge.width() / 2.0
            painter.drawRect(QRectF(gauge.center().x() + min(0.0, output) * half, gauge.top() + 1,
                                    abs(output) * half, gauge.height() - 2))
            align = Qt.AlignLeft if column else Qt.AlignRight
            text(label.adjusted(0, 0, 0, -16), '%s %s' % (name, motor), TEXT, 8, align=align)
            text(label.adjusted(0, 16, 0, 0), '%+d %%' % round(100 * output), TEXT, 8, align=align)

        if not self.hasFocus():                 # over the drive panel only: picture and status stay readable
            painter.fillRect(QRectF(0, 0, PANEL, DRIVE), QColor(46, 48, 53, 225))
            text(QRectF(0, 0, PANEL, DRIVE), 'Click this window to drive\n\nkeys only reach the window in front',
                 ORANGE, 12, True)
        self.paint_arming(painter, text, armed)
        self.paint_camera(painter, text)
        self.paint_heartbeat(painter, text)
        painter.end()

    def paint_arming(self, painter, text, armed):
        """The ARM and DISARM keys: the one that says what the rover is, is lit."""
        painter.setPen(Qt.NoPen)
        painter.setBrush(ORANGE if armed else KEY)
        painter.drawRect(ARM_KEY)
        text(ARM_KEY, 'ARMED' if armed else 'ARM      R', TEXT, 10, True)
        painter.setPen(Qt.NoPen if armed else QPen(EDGE, 1))
        painter.setBrush(KEY if armed else TRACK)
        painter.drawRect(DISARM_KEY)
        text(DISARM_KEY, 'DISARM   Space' if armed else 'DISARMED', TEXT if armed else DIM, 10, True)
        words, said = self.node.notice
        below = QRectF(0, DISARM_KEY.bottom() + 2, PANEL, 18)
        if time.monotonic() - said < 3.0:
            text(below, words, ORANGE, 8.5)
        else:
            text(below, 'Space or closing the window disarms' if armed else 'the motors only run while armed', DIM, 8)

    def picture(self):
        """The newest camera picture as a QImage; decoded once per picture."""
        feed = self.feed
        if feed.frame is not None and feed.frame_time != self.image_time:
            frame, self.image_time = feed.frame, feed.frame_time
            if frame.kind == 'encoded':
                image = QImage.fromData(frame.data)
            else:                                # the copy keeps the pixels alive after the frame is replaced
                image = QImage(frame.data, frame.width, frame.height, 3 * frame.width, QImage.Format_RGB888).copy()
            if image.isNull():
                feed.note = 'a picture arrived that cannot be decoded'
            else:
                self.image = image
        return self.image

    def paint_camera(self, painter, text):
        feed = self.feed
        image = self.picture()
        live = image is not None and feed.age() < 1.0
        painter.setPen(QPen(EDGE, 1))
        painter.drawLine(QPointF(PANEL, 0), QPointF(PANEL, HEIGHT))
        text(QRectF(VIDEO.left(), 8, 300, 22), 'camera   %s' % feed.topic, DIM, 8.5, align=Qt.AlignLeft)
        info = '%d x %d   %.0f fps' % (image.width(), image.height(), feed.rate()) if live else 'no video'
        text(QRectF(VIDEO.right() - 200, 8, 200, 22), info, TEXT if live else DIM, 10, True, Qt.AlignRight)
        painter.setPen(QPen(EDGE, 1))
        painter.setBrush(TRACK)
        painter.drawRect(VIDEO)
        if image is not None:                    # as large as fits, in its own proportions
            inside = VIDEO.adjusted(1, 1, -1, -1)
            scale = min(inside.width() / image.width(), inside.height() / image.height())
            size = (image.width() * scale, image.height() * scale)
            painter.setRenderHint(QPainter.SmoothPixmapTransform)
            painter.drawImage(QRectF(inside.center().x() - size[0] / 2, inside.center().y() - size[1] / 2, *size),
                              image)
        if live:
            return
        if image is not None:                    # an old picture must not pass for a live one
            painter.fillRect(VIDEO.adjusted(1, 1, -1, -1), QColor(31, 32, 35, 190))
            text(VIDEO, 'video lost %.0f s ago' % feed.age(), ORANGE, 12, True)
        else:
            text(VIDEO.adjusted(0, -24, 0, -24), 'no picture on this topic yet', DIM, 10)
            text(VIDEO.adjusted(0, 24, 0, 24), feed.note or 'ros2 run rover_control webcam_stream', DIM, 8.5)

    def paint_heartbeat(self, painter, text):
        """The Teensy's heartbeat and what it reports about itself."""
        node = self.node
        now = time.monotonic()
        painter.setPen(QPen(EDGE, 1))
        painter.drawLine(QPointF(0, DRIVE), QPointF(WIDTH, DRIVE))
        left, right = VIDEO.left(), VIDEO.right()
        alive = node.teensy_live()
        link = node.report.link if node.bridge_live() else None
        painter.setPen(Qt.NoPen)                 # the lamp flashes at every heartbeat
        painter.setBrush(ORANGE if alive and now - node.status_time < 0.12 else EMBER if alive else EDGE)
        painter.drawEllipse(QRectF(left, DRIVE + 13, 14, 14))
        if alive and link == teensy_link.DEAF:
            words, colour = 'Teensy heartbeat arrives, but it does not hear the PC', ORANGE
        elif alive:
            words, colour = 'Teensy heartbeat   %.0f per second' % node.heartbeat_rate(), TEXT
        elif link == teensy_link.CLOSED:
            words, colour = 'Teensy not connected   %s' % node.report.port, ORANGE
        elif link is not None:
            words, colour = 'no heartbeat from the Teensy for %.0f s' % min(999, now - node.status_time), ORANGE
        elif node.odom_live():
            words, colour = 'Gazebo simulation: no Teensy', DIM
        else:
            words, colour = 'no Teensy bridge running', DIM
        text(QRectF(left + 24, DRIVE + 9, 360, 22), words, colour, 9.5, align=Qt.AlignLeft)
        if alive:
            up = int(node.status.uptime_s)
            text(QRectF(right - 160, DRIVE + 9, 160, 22), 'running %d:%02d:%02d' % (up // 3600, up // 60 % 60, up % 60),
                 DIM, 8.5, align=Qt.AlignRight)
        row = QRectF(left, DRIVE + 36, right - left, 22)
        if alive:
            status = node.status
            text(row, status.state, ORANGE if status.state == 'RUN' else TEXT, 10, True, Qt.AlignLeft)
            text(row.adjusted(110, 0, 0, 0),
                 'Teensy drives at   v = %+.2f m/s    w = %+.2f rad/s' % (status.v, status.w), TEXT, 9.5,
                 align=Qt.AlignLeft)
        elif node.odom_live():
            text(row, 'ARMED' if node.armed() else 'DISARMED', TEXT, 10, True, Qt.AlignLeft)
            text(row.adjusted(110, 0, 0, 0), 'odometry   v = %+.2f m/s    w = %+.2f rad/s' % node.odom[:2], TEXT, 9.5,
                 align=Qt.AlignLeft)
        else:
            text(row, 'no telemetry', DIM, 9.5, align=Qt.AlignLeft)


def run_window(node):
    """Show the window and drive until it is closed, Esc is pressed or the process is told to stop."""
    clean_snap_environment()
    app = QApplication(sys.argv[:1])
    for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
        signal.signal(sig, lambda *_: app.quit())       # seen at the next timer tick
    window = DriveWindow(node)
    window.show()
    window.raise_()
    window.activateWindow()
    print('Rover drive window open - click it, then hold the arrow keys or W A S D. Esc or Ctrl-C quits.')
    app.exec_()
