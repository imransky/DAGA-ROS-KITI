#!/usr/bin/env python3
"""
spawn_blocking_obstacle.py - put a PHYSICAL static obstacle on the active
DAGA route in front of the moving rover (Stage 8 automatic test).

Modes (~mode):
  ahead_on_route (default)
      Wait until the rover is armed, in AUTO and has travelled
      ~trigger_travel_m. Then, on the CURRENT mission leg (from
      /mavros/mission/waypoints, i.e. what ArduRover is actually executing),
      place a box ~ahead_m in front of the rover's projection on that leg,
      provided at least ~min_leg_remaining_m of the leg remains after it.
  grid      : spawn at grid cell ~grid_rc immediately
  xy        : spawn at Gazebo ~xy immediately

The obstacle is static (cannot be pushed) and collides with the rover, so
the rover physically stops against it; LiDAR sees it on /scan.

Publishes the obstacle ground truth on /daga_sim/obstacle (latched JSON).
"""
import json
import math

import rospy
from gazebo_msgs.msg import ModelStates
from gazebo_msgs.srv import DeleteModel, SpawnModel
from geometry_msgs.msg import Pose
from mavros_msgs.msg import State, WaypointList
from std_msgs.msg import String

from daga_simulation import daga_geo as geo
from daga_simulation.reroute_gate import reroute_planner_subscribers

SDF = """<?xml version="1.0"?>
<sdf version="1.6"><model name="{name}"><static>true</static>
<link name="link"><collision name="c"><geometry><box><size>{s} {w} 1.0</size></box></geometry>
<surface><contact><ode><kp>100000</kp><kd>1000</kd><max_vel>0.01</max_vel><min_depth>0.002</min_depth></ode></contact></surface></collision>
<visual name="v"><geometry><box><size>{s} {w} 1.0</size></box></geometry>
<material><ambient>0.9 0.05 0.05 1</ambient><diffuse>0.9 0.05 0.05 1</diffuse></material></visual>
</link></model></sdf>"""


U_SDF = """<?xml version="1.0"?>
<sdf version="1.6"><model name="{name}"><static>true</static>
<link name="link">{parts}</link></model></sdf>"""
U_PART = """<collision name="c{i}"><pose>{x} {y} 0.5 0 0 0</pose><geometry><box><size>{sx} {sy} 1.0</size></box></geometry></collision>
<visual name="v{i}"><pose>{x} {y} 0.5 0 0 0</pose><geometry><box><size>{sx} {sy} 1.0</size></box></geometry>
<material><ambient>0.9 0.05 0.05 1</ambient><diffuse>0.9 0.05 0.05 1</diffuse></material></visual>"""


def u_trap_sdf(name, inner_w, depth, t):
    """U-shaped trap, model origin = centre of the footprint, open toward -x."""
    parts = []
    # back wall (far end, +x), side walls (+-y)
    parts.append(U_PART.format(i=0, x=depth / 2 + t / 2, y=0, sx=t, sy=inner_w + 2 * t))
    parts.append(U_PART.format(i=1, x=0, y=inner_w / 2 + t / 2, sx=depth, sy=t))
    parts.append(U_PART.format(i=2, x=0, y=-(inner_w / 2 + t / 2), sx=depth, sy=t))
    return U_SDF.format(name=name, parts=''.join(parts))


CYL_SDF = """<?xml version="1.0"?>
<sdf version="1.6"><model name="{name}"><static>true</static>
<link name="link"><collision name="c"><pose>0 0 0.5 0 0 0</pose><geometry><cylinder><radius>{r}</radius><length>1.0</length></cylinder></geometry></collision>
<visual name="v"><pose>0 0 0.5 0 0 0</pose><geometry><cylinder><radius>{r}</radius><length>1.0</length></cylinder></geometry>
<material><ambient>0.9 0.05 0.05 1</ambient><diffuse>0.9 0.05 0.05 1</diffuse></material></visual>
</link></model></sdf>"""


def slalom_sdf(name, size, gap, off):
    """Two boxes, staggered: first (near) one left of the leg, second right."""
    parts = [U_PART.format(i=0, x=-gap / 2, y=off, sx=size, sy=size),
             U_PART.format(i=1, x=gap / 2, y=-off, sx=size, sy=size)]
    return U_SDF.format(name=name, parts=''.join(parts))


def gap_pair_sdf(name, size, gap):
    """Two boxes side by side across the leg with a free gap of `gap` m on the leg."""
    off = gap / 2 + size / 2
    parts = [U_PART.format(i=0, x=0, y=off, sx=size, sy=size),
             U_PART.format(i=1, x=0, y=-off, sx=size, sy=size)]
    return U_SDF.format(name=name, parts=''.join(parts))


class Spawner:
    def __init__(self):
        rospy.init_node('spawn_blocking_obstacle')
        self.mode = rospy.get_param('~mode', 'ahead_on_route')
        self.map_id = int(rospy.get_param('~map_id', 1))
        self.ahead = float(rospy.get_param('~ahead_m', 3.0))
        self.trigger_travel = float(rospy.get_param('~trigger_travel_m', 2.0))
        self.min_leg_remaining = float(rospy.get_param('~min_leg_remaining_m', 1.0))
        self.size = float(rospy.get_param('~size_m', 0.6))
        # lateral extent (across the leg); > size_m makes a barrier across the corridor
        self.width = float(rospy.get_param('~width_m', self.size))
        # shape: box (default) | u_trap (open toward the rover, classic local-minimum test)
        self.shape = rospy.get_param('~shape', 'box')
        self.u_inner = float(rospy.get_param('~u_inner_width_m', 1.4))
        self.u_depth = float(rospy.get_param('~u_depth_m', 1.0))
        self.u_wall = float(rospy.get_param('~u_wall_m', 0.1))
        self.lateral = float(rospy.get_param('~lateral_offset_m', 0.0))
        self.slalom_gap = float(rospy.get_param('~slalom_gap_m', 3.0))
        self.slalom_off = float(rospy.get_param('~slalom_offset_m', 0.5))
        self.pair_gap = float(rospy.get_param('~pair_gap_m', 1.0))
        self.passage = float(rospy.get_param('~passage_m', 1.0))      # shape: passage
        self.cross_speed = float(rospy.get_param('~cross_speed', 0.3))  # shape: crossing
        self.cross_from = float(rospy.get_param('~cross_from_m', -2.0))
        self.cross_to = float(rospy.get_param('~cross_to_m', 2.0))
        if self.shape == 'slalom':
            self.size_part = self.size
        if self.shape == 'u_trap':
            # footprint used by cell_clear / validator clearance
            self.size = self.u_depth + self.u_wall
            self.width = self.u_inner + 2 * self.u_wall
        self.name = rospy.get_param('~name', 'daga_blocking_obstacle')
        self.rover = rospy.get_param('~rover_model', 'kiti_rover_sim')
        # SIM ONLY: do not spawn before a reroute planner listens on /daga/reroute/request
        self.wait_planner = bool(rospy.get_param('~wait_for_reroute_subscriber', False))
        self.settle = float(rospy.get_param('~settle_after_subscriber_s', 2.0))
        self.cfg = geo.map_config(self.map_id)
        self.cal = geo.compute_calibration(self.cfg)
        self.G = geo.load_binary_map(self.cfg)
        self.pose = None
        self.start_xy = None
        self.state = None
        self.wps = None
        rospy.Subscriber('/gazebo/model_states', ModelStates, self.ms_cb, queue_size=1)
        rospy.Subscriber('/mavros/state', State, self.st_cb)
        rospy.Subscriber('/mavros/mission/waypoints', WaypointList, self.wp_cb)
        self.pub = rospy.Publisher('/daga_sim/obstacle', String, queue_size=1, latch=True)
        self.each_mission = bool(rospy.get_param('~obstacle_each_mission', False))
        # '' = off; <k> = ON the k-th mission item (FCU seq, 1 = first after home); 'goal' = last item
        self.at_wp = str(rospy.get_param('~at_waypoint', '')).strip()
        self.n_uploaded = 0
        rospy.Subscriber('/daga/initial/status', String, self.init_status_cb)

    def init_status_cb(self, m):
        if m.data.startswith('INITIAL_UPLOADED_'):
            self.n_uploaded += 1

    def ms_cb(self, m):
        if self.rover in m.name:
            p = m.pose[m.name.index(self.rover)]
            q = p.orientation
            yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
            self.pose = (p.position.x, p.position.y, yaw)

    def st_cb(self, m):
        self.state = m

    def wp_cb(self, m):
        self.wps = m

    def cell_clear(self, x, y):
        """True if the obstacle footprint does not overlap static map obstacles."""
        e, n = geo.gazebo_to_enu(x, y)
        if self.width > self.size or self.shape != 'box':
            # a barrier may overlap the corridor walls; only the centre must be free
            rf, cf = geo.gazebo_to_grid(x, y, self.cfg, self.cal)
            r, c = geo.mround(rf), geo.mround(cf)
            return 1 <= r <= 50 and 1 <= c <= 50 and not self.G[r - 1][c - 1]
        for dx in (-self.size, 0, self.size):
            for dy in (-self.size, 0, self.size):
                rf, cf = geo.gazebo_to_grid(*geo.enu_to_gazebo(e + dx, n + dy), self.cfg, self.cal)
                r, c = geo.mround(rf), geo.mround(cf)
                if not (1 <= r <= 50 and 1 <= c <= 50) or self.G[r - 1][c - 1]:
                    return False
        return True

    def spawn(self, x, y, yaw, info):
        pose = Pose()
        pose.position.x, pose.position.y, pose.position.z = x, y, 0.0
        pose.orientation.z, pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        rospy.wait_for_service('/gazebo/spawn_sdf_model')
        if self.shape == 'u_trap':
            xml = u_trap_sdf(self.name, self.u_inner, self.u_depth, self.u_wall)
        elif self.shape == 'cylinder':
            xml = CYL_SDF.format(name=self.name, r=self.size / 2)
        elif self.shape == 'gap_pair':
            xml = gap_pair_sdf(self.name, self.size, self.pair_gap)
        elif self.shape == 'slalom':
            xml = slalom_sdf(self.name, self.size_part, self.slalom_gap, self.slalom_off)
        else:
            xml = SDF.format(name=self.name, s=self.size, w=self.width)
        resp = rospy.ServiceProxy('/gazebo/spawn_sdf_model', SpawnModel)(
            model_name=self.name, model_xml=xml,
            robot_namespace='', initial_pose=pose, reference_frame='world')
        lat, lon = geo.gazebo_to_gps(x, y, self.cfg)
        rf, cf = geo.gps_to_grid(lat, lon, self.cfg, self.cal)
        info.update(dict(x=x, y=y, yaw=yaw, size_m=self.size, width_m=self.width, shape=self.shape,
                         lateral_offset_m=self.lateral, slalom_gap_m=self.slalom_gap,
                         slalom_offset_m=self.slalom_off, u_inner_width_m=self.u_inner,
                         u_depth_m=self.u_depth, u_wall_m=self.u_wall, lat=lat, lon=lon,
                         grid_rc_float=[rf, cf], t=rospy.Time.now().to_sec(),
                         success=resp.success))
        self.pub.publish(String(data=json.dumps(info)))
        rospy.logwarn('BLOCKING OBSTACLE spawned (%s) at gazebo (%.2f, %.2f) GPS %.9f, %.9f '
                      'grid [%.2f, %.2f]', resp.status_message, x, y, lat, lon, rf, cf)

    def run(self):
        if self.mode == 'grid':
            rc = rospy.get_param('~grid_rc', [25, 28])
            x, y = geo.grid_to_gazebo(rc[0], rc[1], self.cfg, self.cal)
            self.spawn(x, y, geo.grid_axes_gazebo_yaw(self.cal), dict(mode='grid'))
            rospy.spin()
            return
        if self.mode == 'xy':
            xy = rospy.get_param('~xy', [0.0, 0.0])
            self.spawn(xy[0], xy[1], 0.0, dict(mode='xy'))
            rospy.spin()
            return
        if self.at_wp:
            self.spawn_at_waypoint()
            rospy.spin()
            return
        if self.wait_planner:
            t_log = 0.0
            while not rospy.is_shutdown() and not reroute_planner_subscribers():
                if rospy.get_time() - t_log > 10.0:
                    rospy.logwarn('Obstacle spawner waiting for MATLAB reroute server on '
                                  '/daga/reroute/request ...')
                    t_log = rospy.get_time()
                rospy.sleep(1.0)
            rospy.sleep(self.settle)
        while not rospy.is_shutdown():
            r = rospy.Rate(10)
            rospy.loginfo('Obstacle spawner waiting for AUTO + %.1f m travel ...', self.trigger_travel)
            while not rospy.is_shutdown():
                r.sleep()
                if not (self.state and self.state.armed and self.state.mode == 'AUTO'
                        and self.pose and self.wps and self.wps.waypoints):
                    continue
                if self.start_xy is None:
                    # where the rover is when AUTO begins (the rover may have been moved
                    # to the MATLAB START before arming)
                    self.start_xy = self.pose[:2]
                px, py, _ = self.pose
                if math.hypot(px - self.start_xy[0], py - self.start_xy[1]) < self.trigger_travel:
                    continue
                cur = self.wps.current_seq
                wl = self.wps.waypoints
                if cur < 1 or cur >= len(wl):
                    continue
                if cur == 1:
                    # ArduPilot item 0 is HOME, not the DAGA start: the first leg
                    # starts where the rover was when AUTO began.
                    ax, ay = self.start_xy
                else:
                    ax, ay = geo.gps_to_gazebo(wl[cur - 1].x_lat, wl[cur - 1].y_long, self.cfg)
                bx, by = geo.gps_to_gazebo(wl[cur].x_lat, wl[cur].y_long, self.cfg)
                L = math.hypot(bx - ax, by - ay)
                if L < 1e-3:
                    continue
                ux, uy = (bx - ax) / L, (by - ay) / L
                s = (px - ax) * ux + (py - ay) * uy          # rover projection on leg
                sp = s + self.ahead + (self.size / 2 if self.shape == 'u_trap' else 0.0) + \
                    (self.slalom_gap / 2 if self.shape == 'slalom' else 0.0)
                if sp > L - self.min_leg_remaining or s < -0.5:
                    continue
                lat_off = self.lateral
                if self.shape == 'passage':
                    dl = self.free_extent(ax + ux * sp, ay + uy * sp, -uy, ux)   # left
                    dr = self.free_extent(ax + ux * sp, ay + uy * sp, uy, -ux)   # right
                    # the passage is left next to the NEARER static wall; the box fills the rest
                    # (capped at 3 m beyond the leg on the open side)
                    near, far = (dl, dr) if dl <= dr else (dr, dl)
                    far = min(far, 3.0)
                    self.width = near + far - self.passage
                    lat_far_edge = near - self.passage            # box edge facing the passage
                    lat_off = lat_far_edge - self.width / 2 if dl <= dr else -(lat_far_edge - self.width / 2)
                    rospy.logwarn('passage: free left %.2f m, right %.2f m -> box width %.2f, offset %.2f',
                                  dl, dr, self.width, lat_off)
                if self.shape == 'crossing':
                    lat_off = self.cross_from
                ox, oy = ax + ux * sp - uy * lat_off, ay + uy * sp + ux * lat_off
                if self.shape not in ('passage', 'crossing') and not self.cell_clear(ox, oy):
                    continue
                self.spawn(ox, oy, math.atan2(uy, ux),
                           dict(mode='ahead_on_route', leg=[cur - 1, cur], ahead_m=self.ahead,
                                rover_xy=[px, py], leg_dir=[ux, uy],
                                leg_point=[ax + ux * sp, ay + uy * sp], lateral_used_m=lat_off))
                if self.shape == 'crossing':
                    self.move_across(ax + ux * sp, ay + uy * sp, ux, uy)
                break
            if not self.each_mission:
                break
            # SIM ONLY: new obstacle for every new DAGA mission (goal-only missions)
            n0 = self.n_uploaded
            while not rospy.is_shutdown() and self.n_uploaded == n0:
                rospy.sleep(0.5)
            try:
                rospy.ServiceProxy('/gazebo/delete_model', DeleteModel)(model_name=self.name)
            except rospy.ServiceException as e:
                rospy.logwarn('delete old obstacle failed: %s', e)
            self.start_xy = None
            rospy.sleep(3.0)
        rospy.spin()

    def spawn_at_waypoint(self):
        """Obstacle centred exactly ON a mission item, right after the mission upload."""
        rospy.logwarn('Obstacle spawner: waiting for the mission upload, obstacle ON item %s', self.at_wp)
        while not rospy.is_shutdown() and (self.n_uploaded == 0 or not self.wps or len(self.wps.waypoints) < 2):
            rospy.sleep(0.2)
        rospy.sleep(1.0)
        wl = self.wps.waypoints
        k = len(wl) - 1 if self.at_wp == 'goal' else int(self.at_wp)
        k = max(1, min(k, len(wl) - 1))
        x, y = geo.gps_to_gazebo(wl[k].x_lat, wl[k].y_long, self.cfg)
        self.spawn(x, y, 0.0, dict(mode='at_waypoint', item=k, is_goal=(k == len(wl) - 1),
                                   wp_lat=wl[k].x_lat, wp_lon=wl[k].y_long))

    def free_extent(self, x, y, nx, ny, step=0.05, max_d=6.0):
        """Distance from (x,y) along (nx,ny) until a static map cell is hit."""
        d = 0.0
        while d < max_d:
            rf, cf = geo.gazebo_to_grid(x + nx * d, y + ny * d, self.cfg, self.cal)
            r, c = geo.mround(rf), geo.mround(cf)
            if not (1 <= r <= 50 and 1 <= c <= 50) or self.G[r - 1][c - 1]:
                return d
            d += step
        return max_d

    def move_across(self, cx, cy, ux, uy):
        """Moving obstacle: slide the box across the leg at cross_speed (10 Hz)."""
        from gazebo_msgs.msg import ModelState
        from gazebo_msgs.srv import SetModelState
        srv = rospy.ServiceProxy('/gazebo/set_model_state', SetModelState)
        lat, r = self.cross_from, rospy.Rate(10)
        yaw = math.atan2(uy, ux)
        sgn = 1.0 if self.cross_to > self.cross_from else -1.0
        while not rospy.is_shutdown() and (self.cross_to - lat) * sgn > 0:
            lat += sgn * self.cross_speed * 0.1
            st = ModelState()
            st.model_name, st.reference_frame = self.name, 'world'
            st.pose.position.x, st.pose.position.y = cx - uy * lat, cy + ux * lat
            st.pose.orientation.z, st.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
            try:
                srv(st)
            except rospy.ServiceException:
                pass
            r.sleep()
        rospy.logwarn('crossing obstacle finished at lateral %.2f m', lat)


if __name__ == '__main__':
    Spawner().run()
