#!/usr/bin/env python3
"""
sim_guided_starter.py - SIMULATION ONLY: arm + GUIDED after the follower accepted a route.

Replaces the operator's "arm and switch to GUIDED" step for unattended SITL runs of
guided_follower_sim.launch (it is the GUIDED twin of daga_simulation/sim_auto_starter.py,
which selects AUTO and is therefore not used here). Never run it on the real rover.

For EVERY new INITIAL_UPLOADED_<id> on /daga/initial/status (goal-only missions: one
launch, many MATLAB goals):
  (~wait_for_reroute_subscriber) wait until a reroute planner (MATLAB reroute server or
      the mock bridge) subscribes to /daga/reroute/request (daga_simulation.reroute_gate)
  wait for MAVROS connected + a valid global position
  arm via /mavros/cmd/arming (retry), then set GUIDED (retry until /mavros/state says so)
"""
import rospy
from mavros_msgs.msg import State
from mavros_msgs.srv import CommandBool, SetMode
from sensor_msgs.msg import NavSatFix
from std_msgs.msg import String

try:
    from daga_simulation.reroute_gate import reroute_planner_subscribers
except ImportError:          # daga_simulation not built: no gate
    reroute_planner_subscribers = None


class GuidedStarter(object):
    def __init__(self):
        rospy.init_node('sim_guided_starter')
        self.delay = float(rospy.get_param('~delay_after_upload', 3.0))
        self.wait_planner = bool(rospy.get_param('~wait_for_reroute_subscriber', True))
        self.uploads = 0
        self.handled = 0
        self.state = None
        self.fix = None
        rospy.Subscriber('/daga/initial/status', String, self.status_cb)
        rospy.Subscriber('/mavros/state', State, lambda m: setattr(self, 'state', m))
        rospy.Subscriber('/mavros/global_position/global', NavSatFix, lambda m: setattr(self, 'fix', m))
        self.ev = rospy.Publisher('/daga_sim/events', String, queue_size=10)

    def status_cb(self, m):
        if m.data.startswith('INITIAL_UPLOADED_'):
            self.uploads += 1

    def run(self):
        while not rospy.is_shutdown():
            rospy.logwarn('[SIM ONLY] sim_guided_starter waiting for INITIAL_UPLOADED (mission %d) ...',
                          self.handled + 1)
            while not rospy.is_shutdown() and self.uploads <= self.handled:
                rospy.sleep(0.2)
            if rospy.is_shutdown():
                break
            self.handled = self.uploads
            self.start_one()

    def start_one(self):
        if self.wait_planner and reroute_planner_subscribers is not None:
            t_log = 0.0
            while not rospy.is_shutdown():
                subs = reroute_planner_subscribers()
                if subs:
                    rospy.logwarn('[SIM ONLY] reroute planner subscribed (%s)', ', '.join(subs))
                    break
                if rospy.get_time() - t_log > 10.0:
                    rospy.logwarn('[SIM ONLY] route accepted; waiting for the MATLAB reroute server '
                                  '(daga_ros_reroute_server_integrated) on /daga/reroute/request ...')
                    t_log = rospy.get_time()
                rospy.sleep(1.0)
        rospy.sleep(self.delay)
        arm = rospy.ServiceProxy('/mavros/cmd/arming', CommandBool)
        mode = rospy.ServiceProxy('/mavros/set_mode', SetMode)
        while not rospy.is_shutdown():
            if self.state and self.state.connected and self.fix is not None:
                if self.state.armed:
                    break
                try:
                    rospy.loginfo('arming: success=%s', arm(True).success)
                except rospy.ServiceException as e:
                    rospy.logwarn('arming failed: %s', e)
            rospy.sleep(2.0)
        self.ev.publish(String(data='SIM_ARMED'))
        while not rospy.is_shutdown():
            try:
                mode(base_mode=0, custom_mode='GUIDED')
            except rospy.ServiceException as e:
                rospy.logwarn('set GUIDED failed: %s', e)
            rospy.sleep(1.0)
            if self.state and self.state.mode == 'GUIDED':
                break
        rospy.logwarn('[SIM ONLY] rover armed and in GUIDED; the Jetson follower drives mission %d.', self.handled)
        self.ev.publish(String(data='SIM_GUIDED_STARTED'))


if __name__ == '__main__':
    GuidedStarter().run()
