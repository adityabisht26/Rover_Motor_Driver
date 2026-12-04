"""Makes the keyboard drive the rover like a vehicle: a throttle, a brake and a steering wheel.

    forward / reverse held    the speed builds up at `accel`; released, the rover rolls to a stop at `coast`
    the opposite key          brakes at `brake`; kept down, it then drives the other way
    left / right held         the steering wheel turns to full lock in `steer_time` and returns to the
                              middle in `centre_time` when the key is released
    boost held                full motor speed instead of the top speed that is set

The rover steers by running its two sides at different speeds, so turning costs forward speed. With the
wheel at full lock (steer = 1) and the speed built up (f = 1, as a fraction of the top speed):

    v = speed * (1 - curve * |steer|)
    w = steer * top yaw rate * (1 - (1 - curve) * f)

Standing still (f = 0) that is a turn on the spot at the full yaw rate; at top speed a share `curve` of the
motor speed goes into the turn and the radius is the same for every top-speed setting; in between the
turn tightens as the rover slows. With the default curve = 0.65 the outer side runs at +100 % and the
inner side at -30 %: both sides are driven, so no wheel is parked at zero and dragged along. The sum
never asks more of the motors than they have (drive_limits).
In reverse the steering acts like a car's: steering left swings the rear to the left.

Plain Python without ROS or a clock - the caller passes the time step - so it can be tested.
"""

REVERSE_BLEND = 0.15        # below this fraction of full speed the steering changes over to "reverse"


def _towards(value, target, step):
    return target if abs(target - value) <= step else value + (step if target > value else -step)


class Controls:
    """What the driver is doing: throttle 1 / 0 / -1, steer 1 (left) / 0 / -1, boost."""

    def __init__(self, throttle=0, steer=0, boost=False):
        self.throttle = throttle
        self.steer = steer
        self.boost = boost

    @classmethod
    def from_keys(cls, held):
        """held: the names of the keys that are down, out of forward, reverse, left, right, boost."""
        return cls(('forward' in held) - ('reverse' in held), ('left' in held) - ('right' in held), 'boost' in held)


class Vehicle:
    def __init__(self, limits, top=1.0, curve=0.65, accel=0.6, coast=0.5, brake=1.6, steer_time=0.5,
                 centre_time=0.4):
        self.limits = limits
        self.top = min(1.0, max(0.05, top))                    # top speed as a fraction of full motor speed
        self.limit = self.top                                  # the same, or 1 while boost is held
        self.curve = min(0.9, max(0.1, curve))
        self.accel = min(accel, limits.max_linear_accel)       # m/s^2
        self.coast = coast
        self.brake = brake
        # the steering may not ask for a faster change of yaw rate than drive.yaml allows
        self.steer_time = max(steer_time, limits.max_angular / limits.max_angular_accel)
        self.centre_time = centre_time
        self.speed = 0.0            # m/s along the rover, before the turn takes its share
        self.steer = 0.0            # steering wheel, -1 (full right) .. 1 (full left)

    def update(self, controls, dt):
        """Advance by dt seconds with the given Controls; returns the (v, w) to send."""
        self.limit = 1.0 if controls.boost else self.top
        wanted = controls.throttle * self.limit * self.limits.max_linear
        if wanted * self.speed < 0.0:                           # the key against the motion is the brake
            target, rate = 0.0, self.brake
        elif not controls.throttle:
            target, rate = 0.0, self.coast
        else:                                                   # faster than a lowered top speed: roll down
            target, rate = wanted, self.accel if abs(self.speed) < abs(wanted) else self.coast
        self.speed = _towards(self.speed, target, rate * dt)

        wheel = float(controls.steer)
        turning_in = wheel != 0.0 and wheel * self.steer >= 0.0
        # straightening up gives the turn's share of the speed back: not faster than the rover may speed up
        centre_time = max(self.centre_time, self.curve * abs(self.speed) / self.limits.max_linear_accel)
        self.steer = _towards(self.steer, wheel, dt / (self.steer_time if turning_in else centre_time))
        return self.command()

    def command(self):
        full = self.limits.max_linear
        built_up = min(1.0, abs(self.speed) / (self.limit * full))
        car = 1.0 if self.speed >= 0.0 else 1.0 - 2.0 * min(1.0, -self.speed / (REVERSE_BLEND * full))
        v = self.speed * (1.0 - self.curve * abs(self.steer))
        w = car * self.steer * self.limit * self.limits.max_angular * (1.0 - (1.0 - self.curve) * built_up)
        return self.limits.clamp(v, w)

    def stop(self):
        self.speed = self.steer = 0.0


class HeldKeys:
    """Which keys are down, for a terminal, which reports presses but never a release.

    A held key repeats: the first press counts for `repeat_delay` (the pause before the repeat starts),
    every repeat for `release_gap`. Only the last key pressed repeats. So that the rover can be steered
    while it drives, a steering key that repeats keeps forward / reverse down as well; nothing else is
    kept down by another key. Pressing a key lets go of its opposite.
    """

    OPPOSITE = {'forward': 'reverse', 'reverse': 'forward', 'left': 'right', 'right': 'left'}
    THROTTLE = ('forward', 'reverse')
    STEERING = ('left', 'right')

    def __init__(self, repeat_delay=0.75, release_gap=0.25):
        self.repeat_delay = repeat_delay
        self.release_gap = release_gap
        self.until = {}

    def press(self, names, now):
        """A key event from the terminal: the drive keys it stands for (none for a settings key)."""
        fresh = not names or any(self.until.get(name, 0.0) <= now for name in names)
        keep = now + (self.repeat_delay if fresh else self.release_gap)     # a new key repeats only after a pause
        if not names:
            carried = tuple(self.until)                                     # a settings key interrupts nothing
        else:
            carried = self.THROTTLE if all(name in self.STEERING for name in names) else ()
        for name in carried:
            if self.until.get(name, 0.0) > now:
                self.until[name] = max(self.until[name], keep)
        for name in names:
            down = self.until.get(name, 0.0) > now
            self.until[name] = max(self.until[name], now + self.release_gap) if down else now + self.repeat_delay
            self.until.pop(self.OPPOSITE.get(name), None)

    def held(self, now):
        return {name for name, until in self.until.items() if until > now}

    def release(self, name):
        self.until.pop(name, None)
