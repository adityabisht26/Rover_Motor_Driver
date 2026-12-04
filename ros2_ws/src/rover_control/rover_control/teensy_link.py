"""The lines that travel between the Teensy, the bridge and the driving window, as data. No ROS in this file.

On the topic teensy/status there are two kinds of line that matter to the window:

    T <state> <v> <w> <left %> <right %> <uptime ms> <last H number> <target left %> <target right %>
      <command age ms>                                                   from the Teensy, 10 x per second
    B <link> <heartbeats per second> <round trip ms> <port>              from the bridge, 5 x per second

The Teensy's "T" line is its heartbeat. The bridge sends "H <number>" to the Teensy, which answers at once
with "P <number>" and repeats the number in its "T" lines: then the Teensy is not only talking, it also
hears the PC, and the time from "H" to "P" is the round trip of the link (-1 in the "B" line while it is not
known). The bridge sums the link up in <link>:

    CLOSED   the serial port cannot be opened (cable, power, wrong port)
    SILENT   the port is open and nothing comes from the Teensy
    DEAF     the Teensy sends its heartbeat and does not answer the PC's
    OK       heartbeats in both directions
"""
import collections

FIRMWARE = '2.1'                # the firmware version whose lines this file reads
CLOSED, SILENT, DEAF, OK = 'CLOSED', 'SILENT', 'DEAF', 'OK'
STATES = ('DISARMED', 'ARMED', 'RUN')
ALIVE_S = 1.0                   # a heartbeat older than this counts as missing
PING_PERIOD_S = 0.2

# left, right: PWM on each side now; target_left, target_right: what the last command asks of each side;
# all four as fractions -1 .. 1. command_age_s: since the Teensy got its last drive command, None before one.
Status = collections.namedtuple(
    'Status', 'state v w left right uptime_s ack target_left target_right command_age_s')
Report = collections.namedtuple('Report', 'link rate round_trip_ms port')     # round_trip_ms: None = not known


def parse_status(line):
    """A "T" line as Status, or None if it is not a valid one."""
    part = line.split()
    if len(part) != 11 or part[0] != 'T' or part[1] not in STATES:
        return None
    try:
        v, w, left, right = (float(x) for x in part[2:6])
        uptime, ack = int(part[6]) / 1000.0, int(part[7])
        target_left, target_right, age = float(part[8]), float(part[9]), int(part[10])
    except ValueError:
        return None
    return Status(part[1], v, w, left / 100.0, right / 100.0, uptime, ack, target_left / 100.0,
                  target_right / 100.0, None if age < 0 else age / 1000.0)


def parse_pong(line):
    """The number in a "P <number>" line (the Teensy's answer to a heartbeat of the PC), or None."""
    part = line.split()
    if len(part) != 2 or part[0] != 'P' or not part[1].isdigit():
        return None
    return int(part[1])


def parse_report(line):
    """A "B" line as Report, or None."""
    part = line.split(None, 4)
    if len(part) < 4 or part[0] != 'B' or part[1] not in (CLOSED, SILENT, DEAF, OK):
        return None
    try:
        rate, round_trip = float(part[2]), float(part[3])
    except ValueError:
        return None
    return Report(part[1], rate, None if round_trip < 0.0 else round_trip, part[4] if len(part) > 4 else '')


def report_line(link, rate, round_trip_ms, port):
    return 'B %s %.1f %.1f %s' % (link, rate, -1.0 if round_trip_ms is None else round_trip_ms, port)


def armed(status):
    """True when the Teensy says that it will drive the motors on command."""
    return status is not None and status.state in ('ARMED', 'RUN')


class Heartbeat:
    """The bridge's view of the link: numbers its own heartbeats and watches for the Teensy's.

    Every time is a number of seconds from any steady clock; the caller passes it in.
    """

    def __init__(self):
        self.number = 0
        self.sent = collections.OrderedDict()   # number -> when it was sent
        self.heard = collections.deque()        # when the Teensy's last heartbeats arrived
        self.answered = None                    # when the newest of our heartbeats that came back was sent
        self.round_trip = None                  # (seconds, when measured) of the newest answered heartbeat

    def reset(self):
        """The port was opened anew: nothing of what was is still true."""
        self.sent.clear()
        self.heard.clear()
        self.answered = None
        self.round_trip = None

    def due(self, now):
        """True when it is time to send the next heartbeat."""
        return not self.sent or now - next(reversed(self.sent.values())) >= PING_PERIOD_S

    def next_line(self, now):
        """The heartbeat line to send now."""
        self.number = self.number % 1000000 + 1
        self.sent[self.number] = now
        while len(self.sent) > 50:
            self.sent.popitem(last=False)
        return ('H %d\n' % self.number).encode('ascii')

    def on_status(self, status, now):
        """A "T" line arrived."""
        self.heard.append(now)
        while self.heard and now - self.heard[0] > 2.0:
            self.heard.popleft()
        when = self.sent.get(status.ack)
        if when is not None and (self.answered is None or when > self.answered):
            self.answered = when

    def on_pong(self, number, arrived):
        """A "P <number>" line arrived at the time `arrived`: the round trip of that heartbeat."""
        when = self.sent.get(number)
        if when is None or arrived < when:
            return
        self.round_trip = (arrived - when, arrived)
        if self.answered is None or when > self.answered:
            self.answered = when

    def round_trip_ms(self, now):
        """Round trip of the newest answered heartbeat in milliseconds, None when there is no fresh one."""
        if self.round_trip is None or now - self.round_trip[1] > ALIVE_S + PING_PERIOD_S:
            return None
        return self.round_trip[0] * 1e3

    def rate(self, now):
        """Heartbeats of the Teensy per second, over the last two seconds."""
        return sum(now - t <= 2.0 for t in self.heard) / 2.0

    def link(self, now, port_open):
        if not port_open:
            return CLOSED
        if not self.heard or now - self.heard[-1] > ALIVE_S:
            return SILENT
        if self.answered is None or now - self.answered > ALIVE_S + PING_PERIOD_S:
            return DEAF
        return OK
