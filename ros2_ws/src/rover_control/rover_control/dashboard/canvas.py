"""The drawing strokes all panels share. A panel gets a Canvas and a rectangle and draws with these."""
from PyQt5.QtCore import QPointF, QRectF, Qt
from PyQt5.QtGui import QFontMetricsF, QPainter, QPen

from rover_control.dashboard import theme

LEFT, CENTRE, RIGHT = 0, 1, 2
_metrics = {}


def metrics(size, bold=False):
    key = (int(size), bool(bold))
    if key not in _metrics:
        _metrics[key] = QFontMetricsF(theme.font(size, bold))
    return _metrics[key]


class View:
    """What the window itself is doing, for the panels that show it."""

    def __init__(self):
        self.camera_on = True       # as the driver switched it
        self.camera = 1.0           # 0 .. 1: how far the camera panel has slid in
        self.full_screen = False


class Canvas:
    def __init__(self, painter, now, dt, view):
        self.p = painter
        self.now = now              # time.monotonic() of this picture
        self.dt = dt                # seconds since the picture before
        self.view = view
        painter.setRenderHint(QPainter.Antialiasing)
        painter.setRenderHint(QPainter.TextAntialiasing)

    def arrangement(self):
        """For a panel with two arrangements, roomy (camera panel off) and compact (beside the camera
        picture): (compact, opacity). While the camera panel slides, the old one fades out, then the new in."""
        return self.view.camera >= 0.5, abs(2.0 * self.view.camera - 1.0)

    def width(self, words, size=theme.BODY, bold=False):
        return metrics(size, bold).horizontalAdvance(words)

    def text(self, x, y, words, colour=theme.TEXT, size=theme.BODY, bold=False, align=LEFT, glow=0.0):
        """Words with their baseline at y, starting at x (LEFT), ending there (RIGHT) or centred on it.
        Returns the width that was drawn."""
        wide = self.width(words, size, bold)
        if align == RIGHT:
            x -= wide
        elif align == CENTRE:
            x -= wide / 2.0
        self.p.setFont(theme.font(size, bold))
        if glow > 0.0:                          # a soft halo: the same words, faint, a little to each side
            self.p.setPen(theme.faded(colour, 0.16 * glow))
            for dx, dy in ((-1.3, 0.0), (1.3, 0.0), (0.0, -1.3), (0.0, 1.3)):
                self.p.drawText(QPointF(x + dx, y + dy), words)
        self.p.setPen(colour)
        self.p.drawText(QPointF(x, y), words)
        return wide

    def pairs(self, x, y, items, size=theme.BODY, gap='  ·  '):
        """A row of "LABEL value" pairs: items = [(label, value, colour of the value), ...]."""
        for index, (label, value, colour) in enumerate(items):
            if index:
                x += self.text(x, y, gap, theme.LINE, size)
            if label:
                x += self.text(x, y, label + ' ', theme.DIM, size)
            x += self.text(x, y, value, colour, size)
        return x

    def badge(self, x, y, words, colour, size=theme.BODY, filled=True, align=LEFT, glow=0.0):
        """Words in a box: filled (dark words on the colour) or only outlined. y is the baseline."""
        m = metrics(size, True)
        wide, pad = m.horizontalAdvance(words), size * 0.55
        left = x - (wide + 2 * pad if align == RIGHT else (wide + 2 * pad) / 2.0 if align == CENTRE else 0.0)
        box = QRectF(left, y - m.ascent() - 3.0, wide + 2 * pad, m.ascent() + m.descent() + 6.0)
        if glow > 0.0:
            self.p.setPen(Qt.NoPen)
            self.p.setBrush(theme.faded(colour, 0.14 * glow))
            self.p.drawRoundedRect(box.adjusted(-4, -4, 4, 4), 5, 5)
        self.p.setPen(QPen(colour, 1.2))
        self.p.setBrush(colour if filled else Qt.NoBrush)
        self.p.drawRoundedRect(box, 2.5, 2.5)
        self.p.setFont(theme.font(size, True))
        self.p.setPen(theme.INK if filled else colour)
        self.p.drawText(QPointF(left + pad, y), words)
        return box

    def rule(self, x1, x2, y, colour=theme.LINE, width=1.0):
        self.p.setPen(QPen(colour, width))
        self.p.drawLine(QPointF(x1, y), QPointF(x2, y))

    def bar(self, rect, value, target=None, colour=theme.ACCENT):
        """A bar with zero in the middle: value and target are -1 .. 1; the target is a mark on the bar."""
        self.p.setPen(Qt.NoPen)
        self.p.setBrush(theme.BAND)
        self.p.drawRect(rect)
        middle, half = rect.center().x(), rect.width() / 2.0
        if value is not None and abs(value) > 0.002:
            reach = half * min(1.0, abs(value))
            self.p.setBrush(colour)
            self.p.drawRect(QRectF(middle if value > 0 else middle - reach, rect.top(), reach, rect.height()))
        self.p.setPen(QPen(theme.LINE, 1.0))
        self.p.drawLine(QPointF(middle, rect.top() - 2), QPointF(middle, rect.bottom() + 2))
        if target is not None:
            x = middle + half * min(1.0, max(-1.0, target))
            self.p.setPen(QPen(theme.BRIGHT, 1.6))
            self.p.drawLine(QPointF(x, rect.top() - 3), QPointF(x, rect.bottom() + 3))
