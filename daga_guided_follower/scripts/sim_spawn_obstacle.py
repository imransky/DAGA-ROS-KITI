#!/usr/bin/env python3
"""
sim_spawn_obstacle.py - SIMULATION ONLY: put a static obstacle on the DAGA route in Gazebo
for guided_follower_sim.launch (daga_simulation/spawn_blocking_obstacle.py waits for AUTO
and reads the Pixhawk mission, neither of which exists in the GUIDED follower mode).

~at = ahead     (default) when the rover is armed, in GUIDED and has travelled ~trigger_travel_m,
                place the obstacle ~ahead_m further along the initial DAGA route, shifted
                ~lateral_m to the left (+) / right (-) of the route
      goal      on the last route point (the DAGA goal)            -> expect GOAL_BLOCKED
      wp:<k>    on route waypoint k (1 = first point of the route)
~shape box | cylinder, ~size_m (along the route), ~width_m (across), height 1 m.
~each_mission  true: a new obstacle for every new initial route (the old one is removed).
Publishes the ground truth on /daga_sim/obstacle (latched JSON). Never run it on the rover.
"""
import json
import math

import rospy
from gazebo_msgs.srv import DeleteModel, SpawnModel
from geometry_msgs.msg import Pose
from mavros_msgs.msg import State
from sensor_msgs.msg import NavSatFix
from std_msgs.msg import Float64MultiArray, String

from daga_guided_follower import geo
from daga_guided_follower.route import Route
from daga_simulation import daga_geo as dgeo

BOX = """<?xml version="1.0"?><sdf version="1.6"><model name="{name}"><static>true</static><link name="link">
<collision name="c"><pose>0 0 0.5 0 0 0</pose><geometry><box><size>{sx} {sy} 1.0</size></box></geometry></collision>
<visual name="v"><pose>0 0 0.5 0 0 0</pose><geometry><box><size>{sx} {sy} 1.0</size></box></geometry>
<material><ambient>0.9 0.05 0.05 1</ambient><diffuse>0.9 0.05 0.05 1</diffuse></material></visual></link></model></sdf>"""
CYL = """<?xml version="1.0"?><sdf version="1.6"><model name="{name}"><static>true</static><link name="link">
<collision name="c"><pose>0 0 0.5 0 0 0</pose><geometry><cylinder><radius>{r}</radius><length>1.0</length></cylinder></geometry></collision>
<visual name="v"><pose>0 0 0.5 0 0 0</pose><geometry><cylinder><radius>{r}</radius><length>1.0</length></cylinder></geometry>
<material><ambient>0.9 0.05 0.05 1</ambient><diffuse>0.9 0.05 0.05 1</diffuse></material></visual></link></model></sdf>"""


class Spawner(object):
    def __init__(self):
        rospy.init_node('sim_spawn_obstacle')
        g = rospy.get_param
        self.cfg = dgeo.map_config(int(g('~map_id', 1)))
        self.ref = self.cfg['refGps']        # = SITL home = Gazebo origin = EKF origin
        # same lat/lon <-> metres conversion as the supervisor, so that the box stands where the
        # rover will drive (SITL turns Gazebo metres into lat/lon with ArduPilot's conversion)
        model = 'ardupilot'
        for name in ('/guided_follower/latlon_model', '/guided_nav/latlon_model', '~latlon_model'):
            model = g(name, model)
        geo.set_model(model)
        self.at = str(g('~at', 'ahead'))
        self.ahead = float(g('~ahead_m', 3.0))
        self.trigger = float(g('~trigger_travel_m', 2.0))
        self.lateral = float(g('~lateral_m', 0.0))
        self.size = float(g('~size_m', 0.6))
        self.width = float(g('~width_m', self.size))
        self.shape = str(g('~shape', 'box'))
        self.each = bool(g('~each_mission', False))
        self.routes = 0
        self.route = None
        self.state = None
        self.fix = None
        self.spawned = []
        self.truth = rospy.Publisher('/daga_sim/obstacle', String, queue_size=1, latch=True)
        rospy.Subscriber('/daga/initial/route', Float64MultiArray, self.route_cb)
        rospy.Subscriber('/mavros/state', State, lambda m: setattr(self, 'state', m))
        rospy.Subscriber('/mavros/global_position/global', NavSatFix, lambda m: setattr(self, 'fix', m))

    def route_cb(self, m):
        d = list(m.data)
        n = int(round(d[1])) if len(d) > 1 else 0
        if n >= 2 and len(d) == 2 + 2 * n:
            self.route = [(d[2 + 2 * i], d[3 + 2 * i]) for i in range(n)]
            self.routes += 1

    def enu(self, lat, lon):
        return geo.ll_to_enu(self.ref[0], self.ref[1], lat, lon)

    def run(self):
        done = 0
        while not rospy.is_shutdown():
            while not rospy.is_shutdown() and self.routes <= done:
                rospy.sleep(0.2)
            if rospy.is_shutdown():
                return
            done = self.routes
            if self.spawned and not self.each:
                continue
            self.place(list(self.route))

    def place(self, route_ll):
        xy = [self.enu(a, b) for a, b in route_ll]
        R = Route(xy)
        if self.at == 'goal':
            s = R.length
        elif self.at.startswith('wp:'):
            k = min(max(int(self.at.split(':')[1]), 1), len(route_ll))
            s = float(R.wp_s[k - 1])
        else:
            rospy.loginfo('obstacle spawner: waiting for armed + GUIDED + %.1f m travel ...', self.trigger)
            p0 = None
            while not rospy.is_shutdown():
                if self.state and self.state.armed and self.state.mode == 'GUIDED' and self.fix is not None:
                    p = self.enu(self.fix.latitude, self.fix.longitude)
                    p0 = p0 or p
                    if math.hypot(p[0] - p0[0], p[1] - p0[1]) >= self.trigger:
                        break
                rospy.sleep(0.1)
            s_r = R.project(p[0], p[1])[0]
            s = min(R.length - 0.5, s_r + self.ahead)
        x, y = R.point_at(s)
        h = R.heading_at(min(s, R.length - 1e-3))
        x -= self.lateral * math.sin(h)
        y += self.lateral * math.cos(h)
        lat, lon = geo.enu_to_ll(self.ref[0], self.ref[1], x, y)
        gx, gy = dgeo.enu_to_gazebo(x, y)    # x, y are metres from the Gazebo origin (see above)
        yaw_g = h - math.pi / 2.0            # ENU heading -> Gazebo (x = North, y = West)
        for name in self.spawned if self.each else []:
            try:
                rospy.ServiceProxy('/gazebo/delete_model', DeleteModel)(name)
            except rospy.ServiceException:
                pass
        name = 'guided_obstacle_%d' % (len(self.spawned) + 1)
        xml = CYL.format(name=name, r=self.size / 2) if self.shape == 'cylinder' else \
            BOX.format(name=name, sx=self.size, sy=self.width)
        pose = Pose()
        pose.position.x, pose.position.y = gx, gy
        pose.orientation.z, pose.orientation.w = math.sin(yaw_g / 2), math.cos(yaw_g / 2)
        rospy.wait_for_service('/gazebo/spawn_sdf_model')
        resp = rospy.ServiceProxy('/gazebo/spawn_sdf_model', SpawnModel)(name, xml, '', pose, 'world')
        self.spawned.append(name)
        info = dict(name=name, lat=lat, lon=lon, gazebo_x=gx, gazebo_y=gy, shape=self.shape, size_m=self.size,
                    width_m=self.width, at=self.at, route_s_m=round(s, 2), lateral_m=self.lateral)
        self.truth.publish(String(data=json.dumps(info)))
        rospy.logwarn('[SIM ONLY] obstacle %s at %.8f,%.8f (route s=%.1f m, %s): %s',
                      name, lat, lon, s, self.at, resp.status_message)


if __name__ == '__main__':
    Spawner().run()
