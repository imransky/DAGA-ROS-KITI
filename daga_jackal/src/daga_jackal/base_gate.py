"""base_gate.py - operator enable and command gating for the Jackal base (no ROS).

On the Pixhawk rover (KITI) the operator's permission to drive was "armed AND in GUIDED mode".
A Jackal has no such switch: its Pixhawk is a sensor only (never armed, drives no motor) and the
DWA command goes straight to the Jackal's wheel controller. This module is the replacement:

  EnableGate    who may let the navigation drive, and when that permission ends
  limit_command the same checks the Pixhawk bridge made before sending a command

Nothing here plans or steers: it only lets the DWA command through, or not.

Enable modes
  'auto'   always enabled. SIMULATION ONLY (stands in for sim_guided_starter of the KITI sim).
  'latch'  enabled after an explicit "on" (service, topic or joystick button), until "off", the
           stop button, an e-stop, the operator driving by hand (teleop), or the end of the mission.
  'hold'   dead-man: enabled only while the joystick enable button is held down and the joystick
           is heard. Releasing the button stops the robot.
In every mode the operator's own driving wins: while a teleop command is heard the gate is
closed (the Jackal's twist_mux gives the joystick priority anyway; closing the gate also pauses
the supervisor's timers, so it does not ask DAGA for a reroute meanwhile).
"""
import math

MODES = ('auto', 'latch', 'hold')
TERMINAL = ('GOAL_REACHED', 'GOAL_BLOCKED', 'ALREADY_AT_GOAL', 'FAILED')


class EnableGate(object):
    def __init__(self, mode='latch', joy_enable_button=-1, joy_stop_button=-1, joy_timeout_s=0.5,
                 teleop_pause_s=1.0, teleop_cancels_latch=True, drop_at_mission_end=True):
        mode = str(mode).strip().lower()
        if mode not in MODES:
            raise ValueError('enable_mode must be one of %s, not %r' % (', '.join(MODES), mode))
        if mode == 'hold' and int(joy_enable_button) < 0:
            raise ValueError("enable_mode 'hold' needs joy_enable_button >= 0")
        self.mode = mode
        self.enable_button = int(joy_enable_button)
        self.stop_button = int(joy_stop_button)
        self.joy_timeout = float(joy_timeout_s)
        self.teleop_pause = float(teleop_pause_s)
        self.teleop_cancels_latch = bool(teleop_cancels_latch)
        self.drop_at_end = bool(drop_at_mission_end)
        self.latched = False
        self.held = False
        self.joy_recv = None
        self.prev_enable_pressed = False
        self.teleop_recv = None
        self.estop = False
        self.goal_status = None
        self.events = []            # text lines for the log, taken by the node

    # ------------------------------------------------------------------ inputs
    def _note(self, text):
        self.events.append(text)

    def set(self, on, source='request'):
        """Explicit on / off (service or topic). Returns (accepted, message)."""
        on = bool(on)
        if self.mode == 'auto':
            return (on, 'enable_mode auto: always enabled (simulation)')
        if self.mode == 'hold':
            return (False, "enable_mode hold: hold the joystick enable button instead")
        if on and self.estop:
            return (False, 'e-stop is active')
        if on != self.latched:
            self._note('ENABLE %s by %s' % ('ON' if on else 'OFF', source))
        self.latched = on
        return (True, 'enabled' if on else 'disabled')

    def joy(self, buttons, now):
        """A sensor_msgs/Joy message: buttons = list of 0/1."""
        self.joy_recv = now

        def pressed(i):
            return 0 <= i < len(buttons) and bool(buttons[i])

        if pressed(self.stop_button):
            if self.latched:
                self._note('ENABLE OFF by joystick stop button')
            self.latched = False
            self.held = False
            self.prev_enable_pressed = pressed(self.enable_button)
            return
        en = pressed(self.enable_button)
        if self.mode == 'hold':
            if en != self.held:
                self._note('ENABLE %s (joystick button %s)' % ('ON' if en else 'OFF', 'held' if en else 'released'))
            self.held = en
        elif self.mode == 'latch' and en and not self.prev_enable_pressed and not self.estop:
            if not self.latched:
                self._note('ENABLE ON by joystick button')
            self.latched = True
        self.prev_enable_pressed = en

    def teleop(self, now):
        """The operator drives by hand (a teleop command was heard)."""
        self.teleop_recv = now
        if self.mode == 'latch' and self.latched and self.teleop_cancels_latch:
            self.latched = False
            self._note('ENABLE OFF: the operator drives by hand (enable again to continue)')

    def set_estop(self, on):
        on = bool(on)
        if on and not self.estop:
            if self.latched:
                self._note('ENABLE OFF: e-stop')
            self.latched = False
        self.estop = on

    def mission_status(self, text):
        """The supervisor's goal status: a mission that ENDS drops a latched enable, so the next
        route does not start to move by itself (like HOLD at the end on the Pixhawk rover)."""
        word = str(text).split(' ')[0] if text else ''
        old = self.goal_status
        self.goal_status = word
        if old is None or word == old or word not in TERMINAL:
            return
        if self.mode == 'latch' and self.latched and self.drop_at_end:
            self.latched = False
            self._note('ENABLE OFF: mission ended (%s); enable again for the next mission' % word)

    # ------------------------------------------------------------------ output
    def state(self, now):
        """(enabled, reason). reason is '' when enabled."""
        if self.estop:
            return False, 'e-stop'
        if self.teleop_recv is not None and now - self.teleop_recv <= self.teleop_pause:
            return False, 'operator drives by hand'
        if self.mode == 'auto':
            return True, ''
        if self.mode == 'latch':
            return (True, '') if self.latched else (False, 'not enabled')
        if self.joy_recv is None or now - self.joy_recv > self.joy_timeout:
            if self.held:
                self.held = False
                self._note('ENABLE OFF: joystick not heard for %.1f s' % self.joy_timeout)
            return False, 'joystick not heard'
        return (True, '') if self.held else (False, 'enable button not held')


def limit_command(now, cmd, cmd_recv, drive, drive_recv, pose_recv, fcu_connected,
                  cmd_timeout=0.5, drive_timeout=0.5, pose_timeout=0.5, v_min=0.0, v_max=0.5, w_max=1.0):
    """(v, w, reason-for-zero or ''). cmd = (v, w) of the collision monitor, or None.

    Zero speed unless: the Pixhawk (the position sensor) is connected and its pose is fresh, the
    supervisor allows driving, and the command is fresh and finite. Then v is kept inside
    [v_min, v_max] (no reverse by default) and |w| <= w_max."""
    if not fcu_connected:
        return 0.0, 0.0, 'Pixhawk (position) not connected'
    if pose_recv is None or now - pose_recv > pose_timeout:
        return 0.0, 0.0, 'pose stale'
    if not drive or drive_recv is None or now - drive_recv > drive_timeout:
        return 0.0, 0.0, 'supervisor does not allow driving'
    if cmd is None or cmd_recv is None or now - cmd_recv > cmd_timeout:
        return 0.0, 0.0, 'no fresh command'
    v, w = float(cmd[0]), float(cmd[1])
    if not (math.isfinite(v) and math.isfinite(w)):
        return 0.0, 0.0, 'command not finite'
    return min(max(v, v_min), v_max), min(max(w, -w_max), w_max), ''


def map_to_odom(map_base, odom_base):
    """2-D transform map -> odom such that map -> base equals map_base, given odom -> base.

    Each pose is (x, y, yaw). Used with tf_mode 'map_to_odom', when the Jackal's own EKF already
    publishes odom -> base_link: T_map_odom = T_map_base * inverse(T_odom_base)."""
    xm, ym, thm = map_base
    xo, yo, tho = odom_base
    th = thm - tho
    c, s = math.cos(th), math.sin(th)
    return xm - (c * xo - s * yo), ym - (s * xo + c * yo), math.atan2(math.sin(th), math.cos(th))
