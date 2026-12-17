#!/usr/bin/env python3
"""
sim_fake_fcu.py - TEST ONLY: kinematic stand-in for Pixhawk + MAVROS + LiDAR.

No Gazebo and no ArduRover SITL: a unicycle with first-order speed / turn-rate lag answers
/mavros/setpoint_raw/local like ArduRover GUIDED does (speed clamp WP_SPEED, 3 s target
timeout, HOLD stops), and a ray-cast LiDAR publishes /scan. It lets the whole navigation
stack (move_base + DWA + DagaPathPlanner + supervisor + collision monitor + bridge) run in a
few seconds on a spare ROS master. It is NOT a replacement for the Gazebo / SITL test: there
is no wheel slip, no EKF and no real ArduRover controller.

Publishes  /mavros/state, /mavros/local_position/pose, /mavros/local_position/odom,
           /mavros/global_position/global, /mavros/global_position/compass_hdg,
           /mavros/global_position/gp_origin, /scan,
           ~clearance (Float64: distance footprint <-> nearest obstacle, < 0 = it drove INTO it),
           ~obstacle (String, when the test obstacle appears)
Services   /mavros/cmd/arming, /mavros/set_mode, /mavros/cmd/command
Obstacles  the static DAGA map (1 m cells of ~map_id, if daga_simulation is in the workspace),
           ~obstacles [[east, north, size_x, size_y, yaw_deg], ...], and one test box
           ~obstacle_ahead_m ahead of the rover after ~obstacle_trigger_travel_m in GUIDED.
"""
import math
import threading

import numpy as np
import rospy
from geographic_msgs.msg import GeoPointStamped
from geometry_msgs.msg import PoseStamped
from mavros_msgs.msg import PositionTarget, State
from mavros_msgs.srv import (CommandBool, CommandBoolResponse, CommandLong, CommandLongResponse, SetMode,
                             SetModeResponse)
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan, NavSatFix
from std_msgs.msg import Float64, String

from daga_guided_follower import geo
from daga_guided_follower.simworld import Rover, World, add_daga_map

MAP1_REF = (23.876776053, 90.320386733)       # map 1 reference cell (49,11) since 2026-12-16 21:17


class FakeFcu(object):
    def __init__(self):
        rospy.init_node('sim_fake_fcu')
        g = rospy.get_param
        self.origin = (float(g('~origin_lat', MAP1_REF[0])), float(g('~origin_lon', MAP1_REF[1])))
        hdg = float(g('~start_heading_deg', 20.0))                 # compass degrees
        self.rover = Rover(float(g('~start_east', 0.0)), float(g('~start_north', 0.0)),
                           math.radians(90.0 - hdg), tau_v=float(g('~tau_v', 0.4)), tau_w=float(g('~tau_w', 0.15)),
                           acc=float(g('~accel_max', 1.0)), wacc=float(g('~yaw_accel_max', 3.0)))
        self.wp_speed = float(g('~wp_speed', 0.5))
        self.rate_max = math.radians(float(g('~turn_rate_max_deg', 120.0)))
        self.pose_rate = float(g('~pose_rate', 10.0))
        self.pose_delay = float(g('~pose_delay_s', 0.0))           # latency of pose / odom / fix (a slow link)
        self.pose_buf = []
        self.scan_rate = float(g('~scan_rate', 10.0))
        self.beams = int(g('~scan_beams', 720))
        self.rmax = float(g('~scan_range_max_m', 8.0))
        self.rmin = float(g('~scan_range_min_m', 0.2))
        self.noise = float(g('~scan_noise_m', 0.01))
        self.laser_x = float(g('~laser_x_m', 0.10))
        self.scan_frame = g('~scan_frame', 'laser_link')
        self.scan_stamp = g('~scan_stamp', 'sim')                  # sim (like Gazebo) | wall
        self.ob_ahead = float(g('~obstacle_ahead_m', 3.0))         # 0 = no test obstacle
        self.ob_travel = float(g('~obstacle_trigger_travel_m', 2.0))
        self.ob_size = float(g('~obstacle_size_m', 0.6))
        self.ob_width = float(g('~obstacle_width_m', self.ob_size))
        self.ob_lateral = float(g('~obstacle_lateral_m', 0.0))

        self.world = World()
        if bool(g('~use_map', True)):
            ok = add_daga_map(self.world, int(g('~map_id', 1)))
            rospy.loginfo('[sim_fake_fcu] static DAGA map: %s (%d boxes)', 'loaded' if ok else 'NOT available',
                          len(self.world.boxes))
        for o in g('~obstacles', []):
            self.world.add_box(float(o[0]), float(o[1]), 0.5 * float(o[2]), 0.5 * float(o[3]),
                               math.radians(float(o[4]) if len(o) > 4 else 0.0))

        self.lock = threading.Lock()
        self.armed = False
        self.mode = 'MANUAL'
        self.sp = None
        self.sp_recv = 0.0
        self.travel = 0.0
        self.spawned = False
        self.min_clear = float('inf')
        self.t0 = rospy.get_time()
        self.rng = np.random.RandomState(1)

        self.state_pub = rospy.Publisher('/mavros/state', State, queue_size=5, latch=True)
        self.pose_pub = rospy.Publisher('/mavros/local_position/pose', PoseStamped, queue_size=1)
        self.odom_pub = rospy.Publisher('/mavros/local_position/odom', Odometry, queue_size=1)
        self.fix_pub = rospy.Publisher('/mavros/global_position/global', NavSatFix, queue_size=1)
        self.hdg_pub = rospy.Publisher('/mavros/global_position/compass_hdg', Float64, queue_size=1)
        self.org_pub = rospy.Publisher('/mavros/global_position/gp_origin', GeoPointStamped, queue_size=1, latch=True)
        self.scan_pub = rospy.Publisher('/scan', LaserScan, queue_size=1)
        self.clear_pub = rospy.Publisher('~clearance', Float64, queue_size=1)
        self.ob_pub = rospy.Publisher('~obstacle', String, queue_size=1, latch=True)
        rospy.Subscriber('/mavros/setpoint_raw/local', PositionTarget, self.sp_cb, queue_size=1)
        rospy.Service('/mavros/cmd/arming', CommandBool, self.arm_srv)
        rospy.Service('/mavros/set_mode', SetMode, self.mode_srv)
        rospy.Service('/mavros/cmd/command', CommandLong, self.cmd_srv)
        rospy.on_shutdown(self.report)

    # ---------------------------------------------------------------- MAVROS-like interface
    def sp_cb(self, m):
        self.sp, self.sp_recv = m, rospy.get_time()

    def arm_srv(self, req):
        with self.lock:
            self.armed = bool(req.value)
        self.pub_state()
        return CommandBoolResponse(success=True, result=0)

    def mode_srv(self, req):
        with self.lock:
            self.mode = req.custom_mode
            self.sp = None
        self.pub_state()
        return SetModeResponse(mode_sent=True)

    def cmd_srv(self, req):
        if int(req.command) == 512 and int(round(req.param1)) == 49:
            self.pub_origin()
        return CommandLongResponse(success=True, result=0)

    def pub_state(self):
        s = State()
        s.header.stamp = rospy.Time.now()
        s.connected, s.armed, s.guided, s.mode = True, self.armed, self.mode == 'GUIDED', self.mode
        self.state_pub.publish(s)

    def pub_origin(self):
        o = GeoPointStamped()
        o.header.stamp = rospy.Time.now()
        o.position.latitude, o.position.longitude = self.origin
        self.org_pub.publish(o)

    # ---------------------------------------------------------------- physics
    def physics(self, dt):
        now = rospy.get_time()
        v = w = 0.0
        sp = self.sp
        if self.armed and self.mode == 'GUIDED' and sp is not None and now - self.sp_recv <= 3.0:
            v = min(max(float(sp.velocity.x), -self.wp_speed), self.wp_speed)
            w = min(max(float(sp.yaw_rate), -self.rate_max), self.rate_max)
        r = self.rover
        x0, y0 = r.x, r.y
        r.step(v, w, dt)
        if self.armed and self.mode == 'GUIDED':
            self.travel += math.hypot(r.x - x0, r.y - y0)
        if self.ob_ahead > 0.0 and not self.spawned and self.travel >= self.ob_travel:
            self.spawned = True
            c, s = math.cos(r.yaw), math.sin(r.yaw)
            ox = r.x + c * self.ob_ahead - s * self.ob_lateral
            oy = r.y + s * self.ob_ahead + c * self.ob_lateral
            self.world.add_box(ox, oy, 0.5 * self.ob_size, 0.5 * self.ob_width, r.yaw)
            lat, lon = geo.enu_to_ll_ap(self.origin[0], self.origin[1], ox, oy)
            text = 'box %.2f x %.2f m at east=%.2f north=%.2f (%.8f, %.8f), %.1f m ahead' % (
                self.ob_size, self.ob_width, ox, oy, lat, lon, self.ob_ahead)
            self.ob_pub.publish(String(data=text))
            rospy.logwarn('[sim_fake_fcu] TEST OBSTACLE %s', text)
        d = self.world.min_body_distance(r.x, r.y, r.yaw)
        self.min_clear = min(self.min_clear, d)
        if d < 0.0:
            rospy.logerr_throttle(2, '[sim_fake_fcu] COLLISION: the footprint is %.2f m inside an obstacle' % -d)

    def pub_pose(self):
        r = self.rover
        now = rospy.Time.now()
        self.clear_pub.publish(Float64(data=float(self.world.min_body_distance(r.x, r.y, r.yaw))))
        # what the stack sees is the state ~pose_delay_s ago, stamped with its sample time
        self.pose_buf.append((now, r.x, r.y, r.yaw, r.v, r.w))
        while len(self.pose_buf) > 1 and (now - self.pose_buf[1][0]).to_sec() >= self.pose_delay:
            self.pose_buf.pop(0)
        stamp, x, y, yaw, v, w = self.pose_buf[0]
        if (now - stamp).to_sec() < self.pose_delay - 1e-6:
            return                                                 # nothing old enough yet
        qz, qw = math.sin(0.5 * yaw), math.cos(0.5 * yaw)
        p = PoseStamped()
        p.header.stamp, p.header.frame_id = stamp, 'map'
        p.pose.position.x, p.pose.position.y = x, y
        p.pose.orientation.z, p.pose.orientation.w = qz, qw
        self.pose_pub.publish(p)
        o = Odometry()
        o.header, o.child_frame_id = p.header, 'base_link'
        o.pose.pose = p.pose
        o.twist.twist.linear.x, o.twist.twist.angular.z = v, w
        self.odom_pub.publish(o)
        f = NavSatFix()
        f.header.stamp, f.header.frame_id = stamp, 'base_link'
        f.status.status = 0
        # like ArduPilot / SITL: the lat/lon of a position in metres, with ArduPilot's conversion
        f.latitude, f.longitude = geo.enu_to_ll_ap(self.origin[0], self.origin[1], x, y)
        self.fix_pub.publish(f)
        self.hdg_pub.publish(Float64(data=(90.0 - math.degrees(yaw)) % 360.0))

    def pub_scan(self):
        r = self.rover
        ang = -math.pi + 2.0 * math.pi * np.arange(self.beams) / self.beams
        ox, oy = r.x + self.laser_x * math.cos(r.yaw), r.y + self.laser_x * math.sin(r.yaw)
        rg = self.world.raycast(ox, oy, ang + r.yaw, self.rmax)
        rg = rg + self.rng.normal(0.0, self.noise, len(rg))
        rg[~np.isfinite(rg) | (rg < self.rmin) | (rg > self.rmax)] = np.inf
        m = LaserScan()
        m.header.frame_id = self.scan_frame
        m.header.stamp = rospy.Time.from_sec(rospy.get_time() - self.t0) if self.scan_stamp == 'sim' \
            else rospy.Time.now()
        m.angle_min, m.angle_max = -math.pi, math.pi - 2.0 * math.pi / self.beams
        m.angle_increment = 2.0 * math.pi / self.beams
        m.scan_time = 1.0 / self.scan_rate
        m.range_min, m.range_max = self.rmin, 25.0
        m.ranges = rg.tolist()
        self.scan_pub.publish(m)

    def report(self):
        r = self.rover
        print('[sim_fake_fcu] final east=%.2f north=%.2f, travelled %.1f m in GUIDED, minimum footprint '
              'clearance %.2f m%s' % (r.x, r.y, self.travel, self.min_clear,
                                      '  <-- COLLISION' if self.min_clear < 0 else ''))

    def run(self):
        hz = 50.0
        rate = rospy.Rate(hz)
        self.pub_state()
        self.pub_origin()
        rospy.logwarn('[sim_fake_fcu] TEST ONLY: kinematic Pixhawk + MAVROS + LiDAR stand-in (no Gazebo, no SITL)')
        # The loop can run slower than hz (ray casting in Python), so the physics uses the time
        # that really passed and the publishers are scheduled by time, not by loop count.
        last = rospy.get_time()
        t_pose = t_scan = t_state = last
        while not rospy.is_shutdown():
            now = rospy.get_time()
            self.physics(min(max(now - last, 0.0), 0.2))
            last = now
            if now >= t_pose:
                t_pose = max(t_pose + 1.0 / self.pose_rate, now)
                self.pub_pose()
            if now >= t_scan:
                t_scan = max(t_scan + 1.0 / self.scan_rate, now)
                self.pub_scan()
            if now >= t_state:
                t_state = now + 1.0
                self.pub_state()
            try:
                rate.sleep()
            except rospy.ROSInterruptException:
                break


if __name__ == '__main__':
    FakeFcu().run()
