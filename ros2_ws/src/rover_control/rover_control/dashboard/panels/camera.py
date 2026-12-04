"""The live picture of the camera topic."""
from PyQt5.QtCore import QPointF, QRectF, Qt
from PyQt5.QtGui import QImage, QPainter, QPen

from rover_control.dashboard import theme
from rover_control.dashboard.canvas import CENTRE, RIGHT

STALE_S = 1.0                           # a picture older than this is not live


class CameraPanel:
    def __init__(self, feed):
        self.feed = feed                # rover_control.video_feed.VideoFeed
        self.image = None
        self.image_time = None

    def picture(self):
        """The newest picture as a QImage; decoded once per picture."""
        feed = self.feed
        if feed.frame is not None and feed.frame_time != self.image_time:
            frame, self.image_time = feed.frame, feed.frame_time
            if frame.kind == 'encoded':
                image = QImage.fromData(frame.data)
            else:                       # the copy keeps the pixels alive after the frame is replaced
                image = QImage(frame.data, frame.width, frame.height, 3 * frame.width, QImage.Format_RGB888).copy()
            if image.isNull():
                feed.note = 'a picture arrived that cannot be decoded'
            else:
                self.image = image
        return self.image

    def paint(self, c, rect, t):
        if c.view.camera < 0.01:
            return
        c.p.setOpacity(c.view.camera)
        feed, image = self.feed, self.picture()
        live = image is not None and feed.age() < STALE_S
        c.text(rect.left(), rect.top() + 14, 'CAM', theme.DIM, theme.SMALL)
        c.text(rect.left() + 38, rect.top() + 14, feed.topic, theme.TEXT, theme.SMALL)
        c.text(rect.right(), rect.top() + 14,
               '%d x %d  ·  %.0f fps' % (image.width(), image.height(), feed.rate()) if live else 'NO SIGNAL',
               theme.BRIGHT if live else theme.OFF, theme.SMALL, True, RIGHT)
        screen = QRectF(rect.left(), rect.top() + 26, rect.width(), rect.height() - 26)
        c.p.setPen(Qt.NoPen)
        c.p.setBrush(theme.BAND)
        c.p.drawRect(screen)
        if image is not None:           # as large as fits, in its own proportions
            scale = min(screen.width() / image.width(), screen.height() / image.height())
            wide, high = image.width() * scale, image.height() * scale
            c.p.setRenderHint(QPainter.SmoothPixmapTransform)
            c.p.drawImage(QRectF(screen.center().x() - wide / 2, screen.center().y() - high / 2, wide, high), image)
        if not live:
            centre = screen.center()
            if image is not None:       # an old picture must not pass for a live one
                c.p.fillRect(screen, theme.faded(theme.BACK, 0.82))
                c.text(centre.x(), centre.y(), 'SIGNAL LOST  %.0f s' % min(999.0, feed.age()), theme.WARN, theme.VALUE,
                       True, CENTRE)
            else:
                c.text(centre.x(), centre.y() - 8, 'NO PICTURE ON THIS TOPIC', theme.OFF, theme.BODY, align=CENTRE)
                c.text(centre.x(), centre.y() + 16, (feed.note or 'ros2 run rover_control webcam_stream'),
                       theme.OFF, theme.SMALL, align=CENTRE)
        # corner marks instead of a full frame
        c.p.setPen(QPen(theme.TEXT if live else theme.LINE, 1.6))
        for corner, dx, dy in ((screen.topLeft(), 1, 1), (screen.topRight(), -1, 1),
                               (screen.bottomLeft(), 1, -1), (screen.bottomRight(), -1, -1)):
            c.p.drawLine(corner, QPointF(corner.x() + 18 * dx, corner.y()))
            c.p.drawLine(corner, QPointF(corner.x(), corner.y() + 18 * dy))
        c.p.setOpacity(1.0)
