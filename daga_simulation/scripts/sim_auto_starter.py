#!/usr/bin/env python3
"""
sim_auto_starter.py - SIMULATION-ONLY opt-in helper: arm + AUTO after the
initial DAGA mission has been uploaded.

daga_mission_manager.py keeps its safe default (auto_start_initial=false,
never arms). This helper replaces the human operator's "arm and switch to
AUTO" step for unattended SITL tests. It is only started when the launch
argument  sim_auto_start:=true  is given. Never use it on the real rover.

Sequence:
  wait /daga/initial/status == INITIAL_UPLOADED_<id>_N_<n>
  (~follow_route_start) move the Gazebo rover to the FIRST waypoint of the
      received /daga/initial/route (the START clicked in MATLAB), facing the
      second waypoint, and wait until MAVROS/EKF reports that position
  (~wait_for_reroute_subscriber) wait until a reroute planner (MATLAB reroute
      server or mock bridge) subscribes to /daga/reroute/request
  wait /mavros/state connected, EKF/GPS ready (global fix valid)
  arm via /mavros/cmd/arming (retry)
  set AUTO via /mavros/set_mode
Repeats for EVERY new INITIAL_UPLOADED_ message (goal-only missions: one launch,
many MATLAB goals; the mission id may repeat). Already armed -> only AUTO.
"""
import math

import rospy
from gazebo_msgs.msg import ModelState
from gazebo_msgs.srv import SetModelState
from std_msgs.msg import Float64MultiArray, String
from mavros_msgs.msg import State
from mavros_msgs.srv import CommandBool, SetMode
from sensor_msgs.msg import NavSatFix

from daga_simulation import daga_geo as geo
from daga_simulation.reroute_gate import reroute_planner_subscribers


class Starter:
    def __init__(self):
        rospy.init_node('sim_auto_starter')
        self.delay = float(rospy.get_param('~delay_after_upload', 3.0))
        self.wait_planner = bool(rospy.get_param('~wait_for_reroute_subscriber', False))
        self.follow_start = bool(rospy.get_param('~follow_route_start', False))
        self.map_id = int(rospy.get_param('~map_id', 1))
        self.rover = rospy.get_param('~rover_model', 'kiti_rover_sim')
        self.start_tol = float(rospy.get_param('~start_tolerance_m', 0.5))
        self.route = None
        self.route_seq = 0
        rospy.Subscriber('/daga/initial/route', Float64MultiArray, self.route_cb)
        self.uploads = 0
        self.handled = 0
        self.state = None
        self.fix = None
        rospy.Subscriber('/daga/initial/status', String, self.status_cb)
        rospy.Subscriber('/mavros/state', State, self.state_cb)
        rospy.Subscriber('/mavros/global_position/global', NavSatFix, self.fix_cb)
        self.ev = rospy.Publisher('/daga_sim/events', String, queue_size=10, latch=False)

    def status_cb(self, m):
        if m.data.startswith('INITIAL_UPLOADED_'):
            self.uploads += 1

    def route_cb(self, m):
        d = list(m.data)
        if len(d) >= 6:
            self.route = d
            self.route_seq += 1

    def move_to_route_start(self):
        """Teleport the rover to the route's first waypoint (MATLAB START)."""
        d = self.route
        cfg = geo.map_config(self.map_id)
        lat0, lon0, lat1, lon1 = d[2], d[3], d[4], d[5]
        x0, y0 = geo.gps_to_gazebo(lat0, lon0, cfg)
        x1, y1 = geo.gps_to_gazebo(lat1, lon1, cfg)
        yaw = math.atan2(y1 - y0, x1 - x0)
        st = ModelState()
        st.model_name = self.rover
        st.reference_frame = 'world'
        st.pose.position.x, st.pose.position.y, st.pose.position.z = x0, y0, 0.05
        st.pose.orientation.z, st.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        rospy.wait_for_service('/gazebo/set_model_state')
        resp = rospy.ServiceProxy('/gazebo/set_model_state', SetModelState)(st)
        rospy.logwarn('[SIM ONLY] rover moved to MATLAB START %.9f, %.9f -> gazebo (%.2f, %.2f) '
                      'compass %.1f deg (%s)', lat0, lon0, x0, y0,
                      geo.compass_from_gazebo_yaw(yaw), resp.status_message)
        # wait until the autopilot's own GPS/EKF position agrees and is steady
        t0, steady_since = rospy.get_time(), None
        while not rospy.is_shutdown():
            if self.fix is not None:
                err = geo.gps_distance(self.fix.latitude, self.fix.longitude, lat0, lon0)
                if err < self.start_tol:
                    steady_since = steady_since or rospy.get_time()
                    if rospy.get_time() - steady_since > 5.0:
                        rospy.logwarn('[SIM ONLY] MAVROS position at START (err %.2f m)', err)
                        self.ev.publish(String(data='SIM_AT_ROUTE_START err=%.2f' % err))
                        return True
                else:
                    steady_since = None
                if rospy.get_time() - t0 > 120.0:
                    rospy.logerr('[SIM ONLY] MAVROS position still %.2f m from START after 120 s', err)
                    self.ev.publish(String(data='SIM_START_TIMEOUT err=%.2f' % err))
                    return False
            rospy.sleep(0.5)

    def state_cb(self, m):
        self.state = m

    def fix_cb(self, m):
        self.fix = m

    def run(self):
        while not rospy.is_shutdown():
            rospy.logwarn('[SIM ONLY] sim_auto_starter waiting for INITIAL_UPLOADED (mission %d) ...',
                          self.handled + 1)
            while not rospy.is_shutdown() and self.uploads <= self.handled:
                rospy.sleep(0.2)
            if rospy.is_shutdown():
                break
            self.handled = self.uploads
            self.start_one()

    def start_one(self):
        if self.wait_planner:
            t_log = 0.0
            while not rospy.is_shutdown():
                subs = reroute_planner_subscribers()
                if subs:
                    rospy.logwarn('[SIM ONLY] reroute server subscribed (%s); arming.', ', '.join(subs))
                    self.ev.publish(String(data='SIM_REROUTE_SERVER_READY'))
                    break
                if rospy.get_time() - t_log > 10.0:
                    rospy.logwarn('[SIM ONLY] initial mission uploaded; waiting for MATLAB reroute '
                                  'server (daga_ros_reroute_server_integrated) on /daga/reroute/request ...')
                    t_log = rospy.get_time()
                rospy.sleep(1.0)
        if self.follow_start:
            while not rospy.is_shutdown() and self.route is None:
                rospy.sleep(0.2)
            self.move_to_route_start()
        rospy.sleep(self.delay)
        arm = rospy.ServiceProxy('/mavros/cmd/arming', CommandBool)
        mode = rospy.ServiceProxy('/mavros/set_mode', SetMode)
        while not rospy.is_shutdown():
            if self.state and self.state.connected and self.fix is not None:
                if not self.state.armed:
                    try:
                        resp = arm(True)
                        rospy.loginfo('arming request sent: success=%s', resp.success)
                    except rospy.ServiceException as e:
                        rospy.logwarn('arming failed: %s', e)
                else:
                    break
            rospy.sleep(2.0)
        self.ev.publish(String(data='SIM_ARMED'))
        while not rospy.is_shutdown():
            try:
                mode(base_mode=0, custom_mode='AUTO')
            except rospy.ServiceException as e:
                rospy.logwarn('set AUTO failed: %s', e)
            rospy.sleep(1.0)
            if self.state and self.state.mode == 'AUTO':
                break
        rospy.logwarn('[SIM ONLY] rover armed and AUTO requested; mission %d running.', self.handled)
        self.ev.publish(String(data='SIM_AUTO_STARTED'))

if __name__ == '__main__':
    Starter().run()
