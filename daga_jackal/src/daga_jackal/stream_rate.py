"""stream_rate.py - when to ask the Pixhawk for a faster telemetry stream (no ROS).

The navigation stack stops the rover when the Pixhawk pose is older than 0.5 s, and ArduRover's
own default is 1 message per second. Two MAVLink streams feed the pose:
  POSITION  LOCAL_POSITION_NED, GLOBAL_POSITION_INT   (/mavros/local_position/pose, .../global)
  EXTRA1    ATTITUDE                                  (heading of the pose, /mavros/imu/data)
A stream is asked for only while it is slower than it should be; a faster one is never lowered.
"""
POSITION, EXTRA1 = 6, 10                    # mavros_msgs/StreamRate stream ids
NAMES = {POSITION: 'position', EXTRA1: 'attitude'}


class StreamRateKeeper(object):
    def __init__(self, want_hz=10.0, low_ratio=0.7, max_tries=5):
        self.want = float(want_hz)
        self.low = float(low_ratio) * self.want
        self.max_tries = int(max_tries)
        self.tries = 0
        self.state = None                   # None | 'ok' | 'asking' | 'failed'

    def update(self, connected, rates):
        """rates: {stream id: measured Hz}, one measuring window. Returns (ids to ask for, text to
        log or '', True when the text is a warning)."""
        if not connected:
            self.tries, self.state = 0, None
            return [], '', False
        seen = ', '.join('%s %.1f Hz' % (NAMES[i], rates[i]) for i in sorted(rates))
        slow = [i for i in sorted(rates) if rates[i] < self.low]
        if not slow:
            new = self.state != 'ok'
            self.tries, self.state = 0, 'ok'
            return [], 'Pixhawk data rate OK: %s' % seen if new else '', False
        if self.tries < self.max_tries:
            self.tries += 1
            self.state = 'asking'
            return slow, 'Pixhawk data too slow (%s): asking for %.0f Hz (%d/%d)' % (
                seen, self.want, self.tries, self.max_tries), self.tries > 1
        new = self.state != 'failed'
        self.state = 'failed'
        return [], ('Pixhawk data STILL too slow (%s, wanted %.0f Hz): do not drive, the rover would stop again and '
                    'again. Check the link and SR<n>_POSITION / SR<n>_EXTRA1.' % (seen, self.want)) if new else '', True
