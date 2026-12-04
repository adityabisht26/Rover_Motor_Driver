"""The four wheel motors around a top view of the rover: what each side puts out and what it is asked for.

The panel has a roomy arrangement (camera panel off) and a compact one for the narrow column beside the
camera picture; every measure glides from the one to the other while the camera panel slides.
"""
from PyQt5.QtCore import QPointF, QRectF, Qt
from PyQt5.QtGui import QPainterPath, QPen, QPolygonF

from rover_control.dashboard import theme
from rover_control.dashboard.canvas import CENTRE, LEFT, RIGHT
from rover_control.dashboard.smooth import Eased, blend

ROLL = 46.0                             # how fast the tread marks run at full output (units per second)

# measure: (compact, roomy)
MEASURES = {
    'body_w': (132.0, 224.0), 'body_h': (172.0, 216.0),            # the rover from above, front at the top
    'wheel_w': (20.0, 24.0), 'wheel_h': (56.0, 64.0),
    'inset': (10.0, 14.0),              # from the front and the rear end of the body to the wheels
    'wheel_gap': (6.0, 8.0),            # between body and wheel
    'text_gap': (10.0, 22.0),           # between wheel and its words
    'name': (16.0, 18.0), 'percent': (20.0, 22.0), 'word': (13.0, 15.0),         # type sizes
    'line_1': (10.0, 12.0), 'line_2': (32.0, 37.0), 'line_3': (49.0, 57.0), 'line_4': (65.0, 76.0),
    'bar_at': (73.0, 86.0), 'bar_max': (96.0, 230.0),
    'mid_label': (11.0, 13.0), 'mid_v': (18.0, 22.0), 'mid_w': (13.0, 15.0), 'mid_state': (12.0, 13.0),
    'mid_1': (-30.0, -34.0), 'mid_3': (18.0, 22.0), 'mid_4': (44.0, 52.0),
}


def percent(fraction):
    if fraction is None:
        return '---'
    value = int(round(100.0 * fraction))
    return '%+d%%' % value if value else '0%'


class Wheel:
    """What one wheel needs between two pictures."""

    def __init__(self):
        self.output, self.target = Eased(0.0, 0.16), Eased(0.0, 0.16)
        self.phase = 0.0                # where the tread marks are
        self.known = Eased(0.0, 0.25)   # 1 while telemetry of the wheel is there


class MotorsPanel:
    def __init__(self):
        self.wheels = {}
        self.v, self.w = Eased(0.0, 0.2), Eased(0.0, 0.2)
        self.march = 0.0                # the dashes of the outline creep while the rover is armed

    def paint(self, c, rect, t):
        roomy = 1.0 - c.view.camera
        m = {name: blend(compact, wide, roomy) for name, (compact, wide) in MEASURES.items()}
        centre = rect.center()
        body = QRectF(centre.x() - m['body_w'] / 2, centre.y() - m['body_h'] / 2 + 6, m['body_w'], m['body_h'])
        self.march = (self.march + (14.0 if t.armed else 0.0) * c.dt) % 12.0
        pen = QPen(theme.TEXT if t.armed else theme.LINE, 1.3, Qt.CustomDashLine)
        pen.setDashPattern([6.0, 6.0])
        pen.setDashOffset(-self.march)
        c.p.setPen(pen)
        c.p.setBrush(Qt.NoBrush)
        c.p.drawRoundedRect(body, 10, 10)
        front = QPolygonF([QPointF(centre.x(), body.top() - 12), QPointF(centre.x() - 9, body.top() - 1),
                           QPointF(centre.x() + 9, body.top() - 1)])
        c.p.setPen(Qt.NoPen)
        c.p.setBrush(theme.TEXT if t.armed else theme.LINE)
        c.p.drawPolygon(front)

        for wheel in t.wheels:
            self.paint_wheel(c, rect, body, wheel, m, c.view.camera >= 0.5)

        # in the middle: what the Teensy drives at
        if t.v is None:
            c.text(centre.x(), centre.y() - 2, 'NO TELEMETRY', theme.OFF, m['mid_w'], align=CENTRE)
            c.text(centre.x(), centre.y() + 20, 'TARGET = KEYS', theme.OFF, m['mid_label'], align=CENTRE)
            return
        v, w = self.v.step(t.v, c.dt), self.w.step(t.w, c.dt)
        moving = abs(v) > 0.005 or abs(w) > 0.005
        c.text(centre.x(), centre.y() + m['mid_1'], 'DRIVE OUTPUT', theme.DIM, m['mid_label'], align=CENTRE)
        c.text(centre.x(), centre.y() - 4, '%+.2f m/s' % (v + 0.0), theme.BRIGHT if moving else theme.TEXT,
               m['mid_v'], True, CENTRE, glow=1.0 if moving else 0.0)
        c.text(centre.x(), centre.y() + m['mid_3'], '%+.2f rad/s' % (w + 0.0), theme.TEXT, m['mid_w'], align=CENTRE)
        c.text(centre.x(), centre.y() + m['mid_4'], t.state, theme.ACCENT if t.state == 'RUN' else theme.DIM,
               m['mid_state'], True, CENTRE)

    def paint_wheel(self, c, rect, body, wheel, m, compact):
        state = self.wheels.setdefault(wheel.name, Wheel())
        known = state.known.step(1.0 if wheel.output is not None else 0.0, c.dt)
        output = state.output.step(wheel.output if wheel.output is not None else 0.0, c.dt)
        target = state.target.step(wheel.target, c.dt)
        left_side = wheel.side == 0
        wide, high = m['wheel_w'], m['wheel_h']
        y = body.top() + m['inset'] + wheel.row * (body.height() - high - 2 * m['inset'])
        x = body.left() - wide - m['wheel_gap'] if left_side else body.right() + m['wheel_gap']
        tyre = QRectF(x, y, wide, high)

        # the tyre: filled from its middle towards the way it turns, with tread marks that run that way
        c.p.setPen(QPen(theme.mix(theme.LINE, theme.TEXT, known), 1.2))
        c.p.setBrush(theme.BAND)
        c.p.drawRoundedRect(tyre, 5, 5)
        clip = QPainterPath()
        clip.addRoundedRect(tyre.adjusted(1.5, 1.5, -1.5, -1.5), 4, 4)
        c.p.save()
        c.p.setClipPath(clip)
        reach = (high / 2.0) * min(1.0, abs(output))
        if reach > 0.3:
            c.p.setPen(Qt.NoPen)
            c.p.setBrush(theme.faded(theme.ACCENT, 0.30 + 0.45 * min(1.0, abs(output))))
            middle = tyre.center().y()
            c.p.drawRect(QRectF(tyre.left(), middle - reach if output > 0 else middle, wide, reach))
        state.phase = (state.phase - output * ROLL * c.dt) % 10.0       # forward = marks run up the screen
        c.p.setPen(QPen(theme.faded(theme.BRIGHT, 0.20 + 0.55 * min(1.0, abs(output))), 1.2))
        mark = tyre.top() - 10.0 + state.phase
        while mark < tyre.bottom() + 10.0:
            c.p.drawLine(QPointF(tyre.left() + 4, mark + 3), QPointF(tyre.center().x(), mark))
            c.p.drawLine(QPointF(tyre.center().x(), mark), QPointF(tyre.right() - 4, mark + 3))
            mark += 10.0
        c.p.restore()

        # the words beside it, as on the reference screen: name, output, direction, target
        align = RIGHT if left_side else LEFT
        edge = x - m['text_gap'] if left_side else x + wide + m['text_gap']
        active = wheel.output is not None and abs(output) > 0.005
        c.text(edge, y + m['line_1'], wheel.name, theme.BRIGHT, m['name'], True, align)
        c.text(edge, y + m['line_2'], percent(output if wheel.output is not None else None),
               theme.BRIGHT if active else theme.TEXT if wheel.output is not None else theme.OFF, m['percent'], True,
               align, glow=1.0 if active else 0.0)
        c.text(edge, y + m['line_3'], wheel.word, theme.ACCENT if active else theme.DIM, m['word'], False, align)
        c.text(edge, y + m['line_4'], '%s %s' % ('TGT' if compact else 'TARGET', percent(target)), theme.DIM,
               m['word'], False, align)
        room = rect.left() + 2 if left_side else rect.right() - 2
        length = min(m['bar_max'], abs(edge - room))
        bar = QRectF(edge - length if left_side else edge, y + m['bar_at'], length, 5)
        c.bar(bar, output if wheel.output is not None else None, target)
