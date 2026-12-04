"""Bottom of the screen: how fresh the commands are, and the keys. Across the screen while the camera
panel is off, as a list in the narrow column while it is on."""
from rover_control.dashboard import model, theme
from rover_control.dashboard.canvas import RIGHT


class FooterPanel:
    def paint(self, c, rect, t):
        compact, opacity = c.arrangement()
        left, right, top = rect.left(), rect.right(), rect.top()
        c.rule(left, right, top)
        stale = t.command_age_s is not None and t.command_age_s > 0.5
        command_colour = theme.WARN if stale and t.armed else theme.TEXT
        keys = [('W A S D', 'DRIVE'), ('Q/E', 'SPEED'), ('R', 'DISARM' if t.armed else 'ARM'), ('SPACE', 'DISARM'),
                ('F', 'CAM [%s]' % ('ON' if c.view.camera_on else 'OFF')),
                ('F11', 'WINDOW' if c.view.full_screen else 'FULL SCREEN'), ('X', 'QUIT')]
        c.p.setOpacity(opacity)
        if compact:
            c.text(left, top + 28, 'LAST MOTOR CMD', theme.DIM, theme.SMALL)
            c.text(right, top + 28, model.age(t.command_age_s), command_colour, theme.BODY, True, RIGHT)
            c.text(left, top + 52, 'KEYBOARD ACTIVE', theme.DIM, theme.SMALL)
            c.text(right, top + 52, model.age(t.keyboard_s), theme.TEXT, theme.BODY, True, RIGHT)
            self.keys(c, keys, left, right, top + 84, theme.SMALL - 1, 20.0)
        else:
            c.pairs(left, top + 30, [('LAST MOTOR CMD', model.age(t.command_age_s), command_colour),
                                     ('KEYBOARD ACTIVE', model.age(t.keyboard_s), theme.TEXT)])
            self.keys(c, keys, left, right, top + 60, theme.SMALL, 22.0)
        c.p.setOpacity(1.0)

    @staticmethod
    def keys(c, keys, left, right, y, size, pitch):
        """The key hints, going on in the next line where the row is full."""
        x = left
        for key, what in keys:
            wide = c.width(key + ' ', size, True) + c.width(what, size)
            gap = c.width('  ·  ', size)
            if x > left and x + gap + wide > right:
                x, y = left, y + pitch
            if x > left:
                x += c.text(x, y, '  ·  ', theme.LINE, size)
            x += c.text(x, y, key + ' ', theme.TEXT, size, True)
            x += c.text(x, y, what, theme.DIM, size)
