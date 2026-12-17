#!/usr/bin/env python3
"""
keyboard_teleop_rc.py - drive the SITL rover with the keyboard (SIMULATION TOOL), like an RC
transmitter: MANUAL mode + /mavros/rc/override (steering = RC1, throttle = RC3, ArduRover
defaults RCMAP_ROLL=1 / RCMAP_THROTTLE=3), sent at 20 Hz.

    w / s   throttle up / down (steps of ~step_pwm)     a / d   steer left / right
    space   stop (throttle + steering neutral)           c       centre steering only
    m       mark a waypoint here (/field_recorder/mark)  r       arm (asks y/n)
    t       disarm (asks y/n, only when stopped)         n       switch to MANUAL again
    q       quit: neutral, release the override

Override is only sent while the FCU is in MANUAL; in any other mode (e.g. AUTO replay) it
is released so the autopilot is not disturbed. Throttle is limited to +-max_throttle_pwm
around 1500 (default 250 -> about 0.6-1 m/s in the Gazebo rover).

ArduPilot only accepts RC override from SYSID_MYGCS: MAVROS uses system id 1, so the
simulation params (config/rover_sitl.params) set SYSID_MYGCS 1. For the REAL rover use the
real RC transmitter instead.
"""
import select
import sys
import termios
import threading
import tty

import rospy
from mavros_msgs.msg import OverrideRCIn, State
from mavros_msgs.srv import CommandBool, SetMode
from std_srvs.srv import Trigger
from geometry_msgs.msg import TwistStamped

NEUTRAL = 1500
IGNORE = 65535   # MAVLink RC_CHANNELS_OVERRIDE: UINT16_MAX = ignore this channel
RELEASE = 0      # 0 = release the channel back to the RC radio


class Teleop(object):
    def __init__(self):
        rospy.init_node('keyboard_teleop_rc', anonymous=True)
        self.steer_ch = int(rospy.get_param('~steer_channel', 1))
        self.thr_ch = int(rospy.get_param('~throttle_channel', 3))
        self.step = int(rospy.get_param('~step_pwm', 50))
        self.max_thr = int(rospy.get_param('~max_throttle_pwm', 250))
        self.max_steer = int(rospy.get_param('~max_steer_pwm', 400))
        self.thr = 0
        self.steer = 0
        self.state = State()
        self.speed = 0.0
        self.msg = ''
        self.pub = rospy.Publisher('/mavros/rc/override', OverrideRCIn, queue_size=1)
        rospy.Subscriber('/mavros/state', State, lambda m: setattr(self, 'state', m), queue_size=1)
        rospy.Subscriber('/mavros/local_position/velocity_local', TwistStamped,
                         lambda m: setattr(self, 'speed', (m.twist.linear.x ** 2 + m.twist.linear.y ** 2) ** 0.5),
                         queue_size=1)
        self.set_mode = rospy.ServiceProxy('/mavros/set_mode', SetMode)
        self.arm = rospy.ServiceProxy('/mavros/cmd/arming', CommandBool)
        self.mark = rospy.ServiceProxy('/field_recorder/mark', Trigger)
        self.lock = threading.Lock()

    def channels(self, release=False):
        ch = [IGNORE] * 18
        if release:
            ch[self.steer_ch - 1] = RELEASE
            ch[self.thr_ch - 1] = RELEASE
        else:
            ch[self.steer_ch - 1] = NEUTRAL + self.steer
            ch[self.thr_ch - 1] = NEUTRAL + self.thr
        return ch

    def sender(self):
        r = rospy.Rate(20)
        released = False
        while not rospy.is_shutdown() and not self.quit:
            with self.lock:
                if self.state.mode == 'MANUAL':
                    self.pub.publish(OverrideRCIn(channels=self.channels()))
                    released = False
                elif not released:
                    self.pub.publish(OverrideRCIn(channels=self.channels(release=True)))
                    released = True
            r.sleep()

    def to_manual(self):
        try:
            ok = self.set_mode(custom_mode='MANUAL').mode_sent
            self.msg = 'MANUAL requested' if ok else 'set_mode MANUAL refused'
        except rospy.ServiceException as e:
            self.msg = 'set_mode failed: %s' % e

    def ask(self, question):
        sys.stdout.write('\r\n%s [y/N] ' % question)
        sys.stdout.flush()
        return sys.stdin.read(1).lower() == 'y'

    def status(self):
        st = self.state
        line = ('\r mode %-8s %-9s | throttle %+4d | steer %+4d | speed %.2f m/s | %s' %
                (st.mode or '-', 'ARMED' if st.armed else 'disarmed', self.thr, self.steer, self.speed,
                 self.msg))
        sys.stdout.write(line[:150].ljust(150))
        sys.stdout.flush()

    def run(self):
        print(__doc__.split('ArduPilot only')[0])
        rospy.wait_for_service('/mavros/set_mode', timeout=30)
        self.quit = False
        self.to_manual()
        threading.Thread(target=self.sender, daemon=True).start()
        old = termios.tcgetattr(sys.stdin)
        tty.setcbreak(sys.stdin.fileno())
        try:
            while not rospy.is_shutdown():
                self.status()
                if not select.select([sys.stdin], [], [], 0.2)[0]:
                    continue
                k = sys.stdin.read(1)
                with self.lock:
                    if k == 'w':
                        self.thr = min(self.max_thr, self.thr + self.step)
                    elif k == 's':
                        self.thr = max(-self.max_thr, self.thr - self.step)
                    elif k == 'a':
                        self.steer = max(-self.max_steer, self.steer - self.step)
                    elif k == 'd':
                        self.steer = min(self.max_steer, self.steer + self.step)
                    elif k == ' ':
                        self.thr, self.steer = 0, 0
                    elif k == 'c':
                        self.steer = 0
                if k == 'm':
                    try:
                        self.msg = 'mark: ' + self.mark().message
                    except rospy.ServiceException:
                        self.msg = 'mark failed (field_route_recorder running?)'
                elif k == 'r':
                    if self.ask('ARM the rover?'):
                        try:
                            self.msg = 'arm: %s' % self.arm(True).success
                        except rospy.ServiceException as e:
                            self.msg = 'arm failed: %s' % e
                elif k == 't':
                    if self.thr == 0 and self.ask('DISARM the rover?'):
                        self.msg = 'disarm: %s' % self.arm(False).success
                elif k == 'n':
                    self.to_manual()
                elif k == 'q':
                    break
        finally:
            termios.tcsetattr(sys.stdin, termios.TCSADRAIN, old)
            with self.lock:
                self.thr, self.steer = 0, 0
                self.quit = True
            for _ in range(5):                    # neutral, then hand the channels back
                self.pub.publish(OverrideRCIn(channels=self.channels()))
                rospy.sleep(0.05)
            for _ in range(5):
                self.pub.publish(OverrideRCIn(channels=self.channels(release=True)))
                rospy.sleep(0.05)
            print('\nteleop stopped, RC override released')


if __name__ == '__main__':
    Teleop().run()
