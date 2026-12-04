"""Numbers that glide instead of jumping. No Qt and no ROS in this file.

Telemetry arrives ten times a second and the screen is drawn sixty times a second. Shown as it arrives, a
bar would move in steps; these helpers fill in the pictures in between.
"""
import collections
import math


class Eased:
    """A number that follows its target: in equal times it closes the same share of the gap, so it starts
    quickly and lands softly, without overshooting."""

    def __init__(self, value=0.0, settle_s=0.18):
        self.value = float(value)
        self.settle_s = settle_s                # after this long, 95 % of a step is done

    def step(self, target, dt):
        """Advance by dt seconds towards target (None = hold) and return the new value."""
        if target is None or not math.isfinite(target):
            return self.value
        if dt <= 0.0:
            return self.value
        share = 1.0 - math.exp(-3.0 * dt / self.settle_s) if self.settle_s > 0.0 else 1.0
        self.value += (target - self.value) * share
        if abs(target - self.value) < 1e-4:
            self.value = float(target)
        return self.value

    def jump(self, value):
        self.value = float(value)
        return self.value


class Pulse:
    """1 at the moment something happens, fading to 0 over `fade_s`."""

    def __init__(self, fade_s=0.35):
        self.fade_s = fade_s
        self.at = -1e9

    def fire(self, now):
        self.at = now

    def level(self, now):
        age = now - self.at
        if age < 0.0 or age >= self.fade_s:
            return 0.0
        return (1.0 - age / self.fade_s) ** 2


class History:
    """The recent values of one measurement, for a trace across the screen."""

    def __init__(self, span_s=20.0):
        self.span_s = span_s
        self.items = collections.deque()        # (when, value)

    def add(self, now, value):
        self.items.append((now, float(value)))
        self.trim(now)

    def trim(self, now):
        while self.items and now - self.items[0][0] > self.span_s:
            self.items.popleft()

    def points(self, now):
        """(age in seconds, value) of what is still inside the span, oldest first."""
        self.trim(now)
        return [(now - when, value) for when, value in self.items]


def blend(a, b, share):
    """The point a share of the way from a to b; share is held inside 0 .. 1."""
    share = min(1.0, max(0.0, share))
    return a + (b - a) * share
