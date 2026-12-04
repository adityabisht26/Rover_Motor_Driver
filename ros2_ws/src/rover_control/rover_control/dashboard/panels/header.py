"""Top of the screen: which rover, how it is connected, and the heartbeat of the link."""
import math

from PyQt5.QtCore import QPointF, QRectF, Qt
from PyQt5.QtGui import QPen, QPolygonF

from rover_control.dashboard import model, theme
from rover_control.dashboard.canvas import RIGHT
from rover_control.dashboard.smooth import Eased, History, Pulse

TRACE_S = 20.0                          # the heartbeat trace shows this many seconds
TRACE_FLOOR_MS = 5.0                    # ... on a scale that is never finer than this


class HeaderPanel:
    def __init__(self):
        self.beat = Pulse(0.45)
        self.trace = History(TRACE_S)
        self.last_updated = None
        self.scale = Eased(TRACE_FLOOR_MS, 0.8)
        self.glow = Eased(0.0, 0.3)

    def paint(self, c, rect, t):
        if t.updated_s is not None and (self.last_updated is None or t.updated_s < self.last_updated):
            self.beat.fire(c.now)                               # a new status line arrived
            if t.round_trip_ms is not None:
                self.trace.add(c.now, t.round_trip_ms)
        self.last_updated = t.updated_s
        colour = theme.LEVEL[t.link_level]
        left, right, top = rect.left(), rect.right(), rect.top()

        c.text(left, top + 26, t.title, theme.BRIGHT, theme.TITLE, True, glow=1.0)
        c.text(left, top + 56, t.port or 'NO SERIAL PORT REPORTED', theme.DIM, theme.BODY)
        fresh = t.updated_s is not None and t.updated_s < 1.0
        c.pairs(left, top + 82, [
            ('UPDATED', model.age(t.updated_s) + ' AGO' if t.updated_s is not None else 'NEVER',
             theme.TEXT if fresh else theme.WARN),
            ('', t.transport, theme.TEXT if t.link_level == model.GOOD else colour),
            ('INPUT', 'KEYBOARD / ROS 2', theme.TEXT)])

        good, bad = t.link_level == model.GOOD, t.link_level == model.BAD
        glow = self.glow.step(1.0 if good else 0.0, c.dt)
        if bad:                                 # a lost link beats slowly, so that it is not overlooked
            glow = 1.2 + 1.2 * math.sin(c.now * 5.0)
        c.badge(right, top + 26, t.link, colour, theme.BODY, filled=good or bad, align=RIGHT, glow=glow)

        # heartbeat: round trip, rate, a lamp that flashes with every status line, and a trace
        words = '%.1f ms' % t.round_trip_ms if t.round_trip_ms is not None else '-- ms'
        rate = '%.0f/s' % t.heartbeat_hz
        x = right - c.width(rate)
        c.text(x, top + 82, rate, theme.TEXT if t.live else theme.OFF)
        x -= c.width('  ·  ')
        c.text(x, top + 82, '  ·  ', theme.LINE)
        x -= c.width(words)
        c.text(x, top + 82, words, theme.BRIGHT if t.live else theme.OFF, bold=True, glow=1.0 if t.live else 0.0)
        x -= c.width('HEARTBEAT ') + 4
        c.text(x, top + 82, 'HEARTBEAT', theme.DIM)
        level = self.beat.level(c.now) if t.live else 0.0
        c.p.setPen(Qt.NoPen)
        c.p.setBrush(theme.faded(colour, 0.22 * level))
        c.p.drawEllipse(QPointF(x - 16, top + 77), 6 + 7 * level, 6 + 7 * level)
        c.p.setBrush(theme.mix(theme.LINE, colour, 0.35 + 0.65 * level) if t.live else theme.OFF)
        c.p.drawEllipse(QPointF(x - 16, top + 77), 5, 5)
        self.paint_trace(c, QRectF(right - 300, top + 40, 300, 22), t)

        c.rule(left, right, rect.bottom())

    def paint_trace(self, c, box, t):
        """The round trip over the last seconds, newest on the right."""
        points = self.trace.points(c.now)
        c.p.setPen(QPen(theme.faded(theme.LINE, 0.7), 1.0, Qt.DotLine))
        c.p.drawLine(box.bottomLeft(), box.bottomRight())
        if len(points) < 2:
            return
        top = self.scale.step(max(TRACE_FLOOR_MS, max(value for _, value in points) * 1.15), c.dt)
        line = QPolygonF([QPointF(box.right() - box.width() * min(1.0, age / TRACE_S),
                                  box.bottom() - box.height() * min(1.0, value / top))
                          for age, value in points])
        c.p.setBrush(Qt.NoBrush)
        c.p.setPen(QPen(theme.faded(theme.TEXT, 0.25), 3.5))
        c.p.drawPolyline(line)
        c.p.setPen(QPen(theme.TEXT if t.live else theme.OFF, 1.3))
        c.p.drawPolyline(line)
        c.text(box.left() - 8, box.bottom() + 1, '%.0f ms' % top, theme.DIM, theme.SMALL - 2, align=RIGHT)
