"""Mapping of the ROS clock to the simulated UTC epoch.

time_offset_s != 0: epoch = ROS time + time_offset_s (e.g. to replay with the ephemerides of another day).
time_offset_s == 0 (default): epoch = ROS time when it is a real date (wall clock, bag replay); when it is not
(Gazebo sim time starts at 0, i.e. 1970) the offset is set once to wall clock - ROS time, so the simulation runs
"now" with today's ephemerides. Each node computes it at its first epoch: nodes started a few seconds apart differ
by those seconds (irrelevant for the RTK behaviour model, which uses the corrections' arrival, not their epoch).
start_utc (the configuration's session.start_utc, 'YYYY-MM-DDTHH:MM:SSZ', written by gnss_sim_tools.webconfig) and
time_offset_s == 0: the first ROS time seen is that instant, whatever the ROS clock says (a planned session).
"""
import calendar
import time

REAL_DATE = 1.0e9          # 2001-09-09: anything earlier is not a GNSS epoch of interest


def parse_utc(text):
    """'YYYY-MM-DDTHH:MM[:SS][Z]' -> POSIX seconds; None for an empty value."""
    if not text:
        return None
    s = str(text).strip().rstrip('Z').replace(' ', 'T')
    for fmt in ('%Y-%m-%dT%H:%M:%S', '%Y-%m-%dT%H:%M'):
        try:
            return float(calendar.timegm(time.strptime(s, fmt)))
        except ValueError:
            continue
    raise ValueError('session.start_utc: cannot parse %r' % text)


class SimClock:
    def __init__(self, node, offset_s=0.0, start_utc=None):
        self.node = node
        self.param = float(offset_s)
        self.start = parse_utc(start_utc)
        self.offset = None

    def unix(self, ros_seconds):
        if self.offset is None:
            if self.param != 0.0:
                self.offset = self.param
            elif self.start is not None:
                self.offset = self.start - ros_seconds
                self.node.get_logger().info('session.start_utc: simulating from UTC %s' % time.strftime(
                    '%Y-%m-%d %H:%M:%S', time.gmtime(self.start)))
            elif ros_seconds < REAL_DATE:
                self.offset = time.time() - ros_seconds
                self.node.get_logger().info('ROS clock is not a date (sim time %.1f s): simulating from now, UTC %s'
                                            % (ros_seconds, time.strftime('%Y-%m-%d %H:%M:%S', time.gmtime())))
            else:
                self.offset = 0.0
        return ros_seconds + self.offset
