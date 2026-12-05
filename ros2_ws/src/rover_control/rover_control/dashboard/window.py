"""The dashboard window: keys in, sixty pictures a second out, and the list of which panel goes where.

Everything is drawn on a surface of 1280 x 720 units that is scaled to the window, so the dashboard looks
the same small, large or full screen.
"""
import collections
import os
import signal
import sys
import time

import rclpy
from PyQt5.QtCore import QPointF, QRectF, Qt, QTimer
from PyQt5.QtGui import QColor, QPainter, QPainterPath, QPen, QPixmap, QRadialGradient
from PyQt5.QtWidgets import QApplication, QWidget

from rover_control.dashboard import model, panels, theme
from rover_control.dashboard.canvas import Canvas, View
from rover_control.dashboard.smooth import Eased, blend
from rover_control.video_feed import VideoFeed

WIDTH, HEIGHT = theme.SURFACE
MARGIN = 46.0
FRAMES_PER_SECOND = 60

DRIVE_KEYS = {
    Qt.Key_Up: 'forward', Qt.Key_W: 'forward', Qt.Key_Down: 'reverse', Qt.Key_S: 'reverse',
    Qt.Key_Left: 'left', Qt.Key_A: 'left', Qt.Key_Right: 'right', Qt.Key_D: 'right', Qt.Key_Shift: 'boost',
}

# Which panel goes where. `wide` is its rectangle while the camera panel is switched off, `narrow` while it
# is on: then the picture is the main stage and the telemetry stands in a column to its right. In between
# the panels glide from one to the other. To add a panel: write it in panels/, give it a line here.
Slot = collections.namedtuple('Slot', 'name wide narrow')
FULL = WIDTH - 2 * MARGIN
STAGE = 764.0                           # width of the camera panel
COLUMN_X = MARGIN + STAGE + 28.0        # where the telemetry column starts beside it
COLUMN = WIDTH - MARGIN - COLUMN_X
LAYOUT = (
    Slot('header', QRectF(MARGIN, 26, FULL, 100), QRectF(MARGIN, 26, FULL, 100)),
    Slot('camera', QRectF(-STAGE - 40, 138, STAGE, 556), QRectF(MARGIN, 138, STAGE, 556)),
    Slot('motors', QRectF(MARGIN, 140, FULL, 290), QRectF(COLUMN_X, 138, COLUMN, 252)),
    Slot('command', QRectF(MARGIN, 444, FULL, 140), QRectF(COLUMN_X, 400, COLUMN, 146)),
    Slot('footer', QRectF(MARGIN, 600, FULL, 90), QRectF(COLUMN_X, 556, COLUMN, 138)),
)


def between(a, b, share):
    return QRectF(blend(a.left(), b.left(), share), blend(a.top(), b.top(), share),
                  blend(a.width(), b.width(), share), blend(a.height(), b.height(), share))


class DashboardWindow(QWidget):
    def __init__(self, node):
        super().__init__()
        self.node = node
        self.title = str(node.declare_parameter('title', 'VYOMI').value)
        self.view = View()
        self.view.camera_on = bool(node.declare_parameter('camera', True).value)
        self.camera = Eased(1.0 if self.view.camera_on else 0.0, 0.45)
        self.feed = VideoFeed(node, node.video_topic)
        self.panels = {'header': panels.HeaderPanel(), 'motors': panels.MotorsPanel(),
                       'camera': panels.CameraPanel(self.feed), 'command': panels.CommandPanel(),
                       'footer': panels.FooterPanel()}
        self.down = set()                       # Qt codes of the drive keys that are down
        self.key_time = None                    # when a key was last pressed or released
        self.overlay = None                     # scan lines and darkened corners, drawn once per window size
        self.last_step = self.last_paint = time.monotonic()
        self.setWindowTitle('%s - rover telemetry' % self.title)
        self.resize(WIDTH, HEIGHT)
        self.setMinimumSize(800, 450)
        self.setFocusPolicy(Qt.StrongFocus)
        self.timer = QTimer(self)
        self.timer.setTimerType(Qt.PreciseTimer)
        self.timer.timeout.connect(self.tick)
        self.timer.start(int(1000 / FRAMES_PER_SECOND))

    def held(self):
        return {DRIVE_KEYS[key] for key in self.down}

    # ------------------------------------------------------------------ keys
    def keyPressEvent(self, event):
        if event.isAutoRepeat():
            return
        key, node = event.key(), self.node
        self.key_time = time.monotonic()
        if key in DRIVE_KEYS:
            self.down.add(key)
        elif key in (Qt.Key_X, Qt.Key_Escape):
            self.close()
        elif key == Qt.Key_R:
            node.request_arm(not node.armed())
        elif key == Qt.Key_Space:
            node.request_arm(False)
        elif key in (Qt.Key_Q, Qt.Key_E):
            level = model.speed_level(node.vehicle.top)[1] + (1 if key == Qt.Key_E else -1)
            node.vehicle.top = model.level_speed(level)
        elif Qt.Key_1 <= key <= Qt.Key_0 + model.LEVELS:
            node.vehicle.top = model.level_speed(key - Qt.Key_0)
        elif key == Qt.Key_F:
            self.view.camera_on = not self.view.camera_on
        elif key == Qt.Key_F11:
            self.showNormal() if self.isFullScreen() else self.showFullScreen()

    def keyReleaseEvent(self, event):
        if not event.isAutoRepeat():
            self.key_time = time.monotonic()
            self.down.discard(event.key())

    def focusOutEvent(self, event):
        self.down.clear()                       # a key let go while another window has the focus is never seen
        super().focusOutEvent(event)

    # ------------------------------------------------------------------ time
    def tick(self):
        now, node = time.monotonic(), self.node
        if self.view.camera_on:
            self.feed.poll()
        elif self.camera.value < 0.02:
            self.feed.close()                   # no picture on the screen: none over the radio either
        for _ in range(12):                     # take in the Teensy's lines, the bridge's report and pictures
            rclpy.spin_once(node, timeout_sec=0.0)
        if now - self.last_step >= 1.0 / node.rate - 0.002:
            node.step(self.held(), min(0.2, now - self.last_step))
            self.last_step = now
        self.update()

    # ------------------------------------------------------------------ drawing
    def resizeEvent(self, event):
        self.overlay = None
        super().resizeEvent(event)

    def make_overlay(self):
        """Scan lines, darkened corners and the rim of the screen: the same for every picture."""
        overlay = QPixmap(self.size())
        overlay.fill(Qt.transparent)
        painter = QPainter(overlay)
        painter.setRenderHint(QPainter.Antialiasing)
        wide, high = self.width(), self.height()
        painter.setPen(QPen(QColor(0, 0, 0, 34), 1))
        for y in range(0, high, 3):
            painter.drawLine(0, y, wide, y)
        shade = QRadialGradient(QPointF(wide / 2.0, high / 2.0), 0.75 * max(wide, high))
        shade.setColorAt(0.55, QColor(0, 0, 0, 0))
        shade.setColorAt(1.0, QColor(0, 0, 0, 150))
        painter.fillRect(overlay.rect(), shade)
        rim = QPainterPath()
        rim.addRoundedRect(QRectF(7, 7, wide - 14, high - 14), 16, 16)
        painter.setPen(QPen(theme.faded(theme.LINE, 0.9), 1.4))
        painter.setBrush(Qt.NoBrush)
        painter.drawPath(rim)
        painter.end()
        return overlay

    def paintEvent(self, event):
        now = time.monotonic()
        dt = min(0.1, now - self.last_paint)
        self.last_paint = now
        view = self.view
        view.camera = self.camera.step(1.0 if view.camera_on else 0.0, dt)
        view.full_screen = self.isFullScreen()
        telemetry = model.snapshot(self.node, self.held(), now, self.key_time, self.title)

        painter = QPainter(self)
        painter.fillRect(self.rect(), theme.BACK)
        scale = min(self.width() / WIDTH, self.height() / HEIGHT)
        painter.translate((self.width() - WIDTH * scale) / 2.0, (self.height() - HEIGHT * scale) / 2.0)
        painter.scale(scale, scale)
        canvas = Canvas(painter, now, dt, view)
        for slot in LAYOUT:
            painter.save()
            self.panels[slot.name].paint(canvas, between(slot.wide, slot.narrow, view.camera), telemetry)
            painter.restore()
        painter.resetTransform()
        if self.overlay is None:
            self.overlay = self.make_overlay()
        painter.drawPixmap(0, 0, self.overlay)
        painter.end()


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


def run_window(node):
    """Show the dashboard and drive until it is closed or the process is told to stop."""
    clean_snap_environment()
    app = QApplication(sys.argv[:1])
    for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
        signal.signal(sig, lambda *_: app.quit())       # seen at the next timer tick
    window = DashboardWindow(node)
    window.show()
    window.raise_()
    window.activateWindow()
    print('Rover dashboard open - click it, then R arms and W A S D or the arrow keys drive. X or Ctrl-C quits.')
    app.exec_()
