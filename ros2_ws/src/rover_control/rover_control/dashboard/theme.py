"""The look of the dashboard: every colour and type size is here. Sizes are in units of the drawing
surface, which is 1280 x 720 whatever the size of the window."""
from PyQt5.QtGui import QColor, QFont

from rover_control.dashboard import model

SURFACE = (1280, 720)

BACK = QColor(4, 13, 17)                # the screen
BAND = QColor(9, 26, 31)                # a slightly lighter band behind a panel
LINE = QColor(36, 88, 94)               # rules and frames
DIM = QColor(44, 126, 124)              # labels
TEXT = QColor(72, 212, 196)             # ordinary text
BRIGHT = QColor(214, 255, 250)          # the values the eye should find first
ACCENT = QColor(47, 214, 194)           # filled badges, bars
INK = QColor(3, 26, 26)                 # text on a filled badge
WARN = QColor(255, 186, 80)
BAD = QColor(255, 98, 98)
OFF = QColor(92, 112, 118)
LEVEL = {model.GOOD: ACCENT, model.WARN: WARN, model.BAD: BAD, model.OFF: OFF}

FAMILIES = ['JetBrains Mono', 'DejaVu Sans Mono', 'Ubuntu Mono', 'Noto Sans Mono', 'Liberation Mono']
SMALL, BODY, VALUE, LARGE, TITLE = 13, 15, 18, 22, 24


def font(size, bold=False):
    result = QFont()
    result.setFamilies(FAMILIES)
    result.setStyleHint(QFont.Monospace)
    result.setPixelSize(int(size))
    result.setBold(bold)
    result.setLetterSpacing(QFont.AbsoluteSpacing, 0.6)
    return result


def mix(a, b, share):
    """The colour a share of the way from a to b."""
    share = min(1.0, max(0.0, share))
    return QColor(*(int(round(x + (y - x) * share)) for x, y in zip(a.getRgb(), b.getRgb())))


def faded(colour, alpha):
    """The same colour, see-through: alpha 0 .. 1."""
    result = QColor(colour)
    result.setAlphaF(min(1.0, max(0.0, alpha)) * colour.alphaF())
    return result
