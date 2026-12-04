"""What the driver asks for and whether the motors may run: command, motor safety, speed level, uptime.

Two arrangements: columns across the screen (camera panel off) and a list for the narrow column beside the
camera picture. While the camera panel slides, the one fades out and the other in.
"""
from PyQt5.QtCore import QRectF, Qt
from PyQt5.QtGui import QPen

from rover_control.dashboard import model, theme
from rover_control.dashboard.canvas import RIGHT
from rover_control.dashboard.smooth import Eased


class CommandPanel:
    def __init__(self):
        self.armed = Eased(0.0, 0.25)
        self.level = Eased(model.LEVELS, 0.2)

    def paint(self, c, rect, t):
        compact, opacity = c.arrangement()
        c.rule(rect.left(), rect.right(), rect.top())
        glow = self.armed.step(1.0 if t.armed else 0.0, c.dt)
        level = self.level.step(t.speed_level, c.dt)
        c.p.setOpacity(opacity)
        if compact:
            self.paint_list(c, rect, t, glow, level)
        else:
            self.paint_columns(c, rect, t, glow, level)
        c.p.setOpacity(1.0)

    def pips(self, c, x, y, level):
        """One mark per speed level, filling smoothly; x, y is the left end of the row's baseline."""
        for pip in range(model.LEVELS):
            share = min(1.0, max(0.0, level - pip))
            box = QRectF(x + pip * 17, y - 13, 11, 14)
            c.p.setPen(QPen(theme.LINE, 1.0))
            c.p.setBrush(theme.BAND)
            c.p.drawRect(box)
            if share > 0.0:
                c.p.setPen(Qt.NoPen)
                c.p.setBrush(theme.faded(theme.ACCENT, share))
                c.p.drawRect(box.adjusted(1, 1, -1, -1))
        return model.LEVELS * 17 - 6

    def paint_columns(self, c, rect, t, glow, level):
        left, top, wide = rect.left(), rect.top(), rect.width()
        second, third = left + wide * 0.36, left + wide * 0.68
        idle = t.command.startswith('NONE')
        c.text(left, top + 30, 'COMMAND', theme.DIM, theme.SMALL)
        c.text(left, top + 54, t.command, theme.TEXT if idle else theme.BRIGHT, theme.VALUE, True,
               glow=0.0 if idle else 1.0)
        c.text(left, top + 88, 'MOTOR SAFETY', theme.DIM, theme.SMALL)
        box = c.badge(left, top + 116, 'ARMED' if t.armed else 'DISARMED', theme.ACCENT if t.armed else theme.WARN,
                      theme.VALUE, filled=t.armed, glow=glow)
        if t.notice:
            c.text(box.right() + 16, top + 116, t.notice.upper(), theme.WARN, theme.SMALL)
        elif not t.armed:
            c.text(box.right() + 16, top + 116, 'R TO ARM', theme.DIM, theme.SMALL)

        c.text(second, top + 30, 'SPEED LEVEL', theme.DIM, theme.SMALL)
        used = c.text(second, top + 54, '%d%%' % t.speed_percent, theme.BRIGHT, theme.VALUE, True)
        used += c.text(second + used, top + 54, '  ·  ', theme.LINE, theme.VALUE)
        used += c.text(second + used, top + 54, 'LEVEL %d' % t.speed_level, theme.BRIGHT, theme.VALUE, True)
        self.pips(c, second + used + 22, top + 54, level)
        c.text(second, top + 88, 'UPTIME', theme.DIM, theme.SMALL)
        c.text(second, top + 114, model.clock(t.uptime_s), theme.BRIGHT if t.live else theme.OFF, theme.VALUE, True)

        c.text(third, top + 30, 'TEENSY STATE', theme.DIM, theme.SMALL)
        c.text(third, top + 54, t.state or 'NO TELEMETRY', theme.BRIGHT if t.state == 'RUN' else
               theme.TEXT if t.state else theme.OFF, theme.VALUE, True, glow=1.0 if t.state == 'RUN' else 0.0)
        c.text(third, top + 88, 'LINK', theme.DIM, theme.SMALL)
        c.text(third, top + 114, t.link, theme.LEVEL[t.link_level], theme.VALUE, True)

    def paint_list(self, c, rect, t, glow, level):
        left, right, top = rect.left(), rect.right(), rect.top()
        size = theme.BODY + 1
        idle = t.command.startswith('NONE')
        c.text(left, top + 32, 'COMMAND', theme.DIM, theme.SMALL)
        c.text(right, top + 32, t.command, theme.TEXT if idle else theme.BRIGHT, size, True, RIGHT,
               glow=0.0 if idle else 1.0)
        if t.notice:                            # for these three seconds the notice takes the label's place
            c.text(left, top + 64, t.notice.upper(), theme.WARN, theme.SMALL - 1)
        else:
            c.text(left, top + 64, 'MOTOR SAFETY', theme.DIM, theme.SMALL)
        c.badge(right, top + 64, 'ARMED' if t.armed else 'DISARMED', theme.ACCENT if t.armed else theme.WARN,
                size, filled=t.armed, align=RIGHT, glow=glow)
        c.text(left, top + 96, 'SPEED LEVEL', theme.DIM, theme.SMALL)
        wide = model.LEVELS * 17 - 6
        self.pips(c, right - wide, top + 96, level)
        c.text(right - wide - 14, top + 96, '%d%%  ·  LEVEL %d' % (t.speed_percent, t.speed_level), theme.BRIGHT,
               size, True, RIGHT)
        c.text(left, top + 128, 'UPTIME', theme.DIM, theme.SMALL)
        c.text(right, top + 128, model.clock(t.uptime_s), theme.BRIGHT if t.live else theme.OFF, size, True, RIGHT)
