#!/usr/bin/env python3
"""
daga_mission_manager.py

Unified Jetson Nano ROS1 mission manager for KITI + Pixhawk/ArduRover.

INITIAL MISSION
---------------
MATLAB publishes:
  /daga/initial/route
  std_msgs/Float64MultiArray
  [mission_id, N, lat1, lon1, ..., latN, lonN]

Jetson:
  HOLD -> clear Pixhawk mission -> push waypoints -> set current=0
  -> publish /daga/initial/status

By default, the node DOES NOT arm the robot and DOES NOT automatically
start AUTO after the initial upload. This makes the initial upload safe to
verify before motion.

REROUTING
---------
When KITI is stuck:
  HOLD
  -> estimate blocking obstacle GPS from LiDAR + compass heading
  -> publish /daga/reroute/request to MATLAB
  -> receive /daga/reroute/route
  -> replace mission
  -> return to AUTO (robot must already be armed as appropriate)

Assumptions:
  * /scan angle 0 is robot-forward.
  * LaserScan positive angle is left / counter-clockwise.
  * /mavros/global_position/compass_hdg is heading from North,
    clockwise positive.
"""

import math
import time
import rospy

from sensor_msgs.msg import NavSatFix, LaserScan
from geometry_msgs.msg import TwistStamped
from std_msgs.msg import Float64MultiArray, String, Float64

from mavros_msgs.msg import Waypoint
from mavros_msgs.srv import (
    WaypointPush,
    WaypointClear,
    WaypointSetCurrent,
    SetMode,
)


class DagaMissionManager:
    def __init__(self):
        rospy.init_node("daga_mission_manager")

        # -------------------- Mission parameters ------------------------
        # Goal is learned from the final waypoint of the initial MATLAB route.
        # This supports interactive Start/Goal selection in MATLAB and removes
        # the need to pass fixed ~goal_lat / ~goal_lon parameters at startup.
        self.goal_lat = None
        self.goal_lon = None

        self.wp_accept = float(
            rospy.get_param("~wp_accept_radius", 0.5)
        )

        # false = upload only, stay HOLD
        # true  = request AUTO after initial upload
        # Note: this node does not arm the Rover.
        self.auto_start_initial = bool(
            rospy.get_param("~auto_start_initial", False)
        )

        # -------------------- Reroute parameters ------------------------
        self.obstacle_distance = float(
            rospy.get_param("~obstacle_distance", 1.5)
        )
        self.obstacle_radius = float(
            rospy.get_param("~obstacle_radius", 1.0)
        )
        self.front_sector_deg = float(
            rospy.get_param("~front_sector_deg", 35.0)
        )
        self.lidar_yaw_offset_deg = float(
            rospy.get_param("~lidar_yaw_offset_deg", 0.0)
        )
        # v2.2-sim (opt-in): LiDAR returns the obstacle's NEAR FACE. Place the
        # reported obstacle centre this far beyond the hit (e.g. =
        # obstacle_radius). 0.0 = original v2.2 behaviour (centre = hit point).
        self.obstacle_center_offset = float(
            rospy.get_param("~obstacle_center_offset_m", 0.0)
        )

        self.stuck_speed = float(
            rospy.get_param("~stuck_speed", 0.05)
        )
        self.stuck_time = float(
            rospy.get_param("~stuck_time", 5.0)
        )
        self.cooldown = float(
            rospy.get_param("~cooldown", 10.0)
        )

        # -------------------- Runtime state -----------------------------
        self.fix = None
        self.speed = 0.0
        self.heading = None

        self.front_min = float("inf")
        self.front_angle = 0.0

        self.stuck_since = None
        self.waiting = False
        self.last_reroute = 0.0
        self.req_id = 0
        self.services_ready = False

        # -------------------- ROS publishers ----------------------------
        self.req_pub = rospy.Publisher(
            "/daga/reroute/request",
            Float64MultiArray,
            queue_size=1,
        )

        self.reroute_status_pub = rospy.Publisher(
            "/daga/reroute/jetson_status",
            String,
            queue_size=10,
        )

        self.initial_status_pub = rospy.Publisher(
            "/daga/initial/status",
            String,
            queue_size=10,
            latch=True,
        )

        # -------------------- MAVROS services ---------------------------
        service_names = [
            "/mavros/mission/clear",
            "/mavros/mission/push",
            "/mavros/mission/set_current",
            "/mavros/set_mode",
        ]

        rospy.loginfo("Waiting for MAVROS mission services...")

        for name in service_names:
            rospy.wait_for_service(name)

        self.clear_srv = rospy.ServiceProxy(
            "/mavros/mission/clear",
            WaypointClear,
        )

        self.push_srv = rospy.ServiceProxy(
            "/mavros/mission/push",
            WaypointPush,
        )

        self.current_srv = rospy.ServiceProxy(
            "/mavros/mission/set_current",
            WaypointSetCurrent,
        )

        self.mode_srv = rospy.ServiceProxy(
            "/mavros/set_mode",
            SetMode,
        )

        self.services_ready = True


        # -------------------- ROS subscribers ---------------------------
        rospy.Subscriber(
            "/mavros/global_position/global",
            NavSatFix,
            self.fix_cb,
            queue_size=1,
        )

        rospy.Subscriber(
            "/mavros/local_position/velocity_local",
            TwistStamped,
            self.vel_cb,
            queue_size=1,
        )

        rospy.Subscriber(
            "/mavros/global_position/compass_hdg",
            Float64,
            self.hdg_cb,
            queue_size=1,
        )

        rospy.Subscriber(
            "/scan",
            LaserScan,
            self.scan_cb,
            queue_size=1,
        )

        rospy.Subscriber(
            "/daga/reroute/route",
            Float64MultiArray,
            self.reroute_route_cb,
            queue_size=1,
        )

        rospy.Subscriber(
            "/daga/initial/route",
            Float64MultiArray,
            self.initial_route_cb,
            queue_size=1,
        )

        self.initial_status("JETSON_INITIAL_MISSION_READY")
        self.reroute_status("JETSON_REROUTE_READY")

        rospy.loginfo("DAGA mission manager READY.")

    # ==================================================================
    # Basic sensor callbacks
    # ==================================================================

    def fix_cb(self, msg):
        if (
            math.isfinite(msg.latitude)
            and math.isfinite(msg.longitude)
        ):
            self.fix = msg

    def vel_cb(self, msg):
        self.speed = math.hypot(
            msg.twist.linear.x,
            msg.twist.linear.y,
        )

    def hdg_cb(self, msg):
        self.heading = float(msg.data)

    def scan_cb(self, msg):
        best = float("inf")
        best_ang = 0.0
        sector = math.radians(self.front_sector_deg)

        for i, rng in enumerate(msg.ranges):
            if (
                not math.isfinite(rng)
                or rng < msg.range_min
                or rng > msg.range_max
            ):
                continue

            ang = msg.angle_min + i * msg.angle_increment
            ang = math.atan2(math.sin(ang), math.cos(ang))

            if abs(ang) <= sector and rng < best:
                best = rng
                best_ang = ang

        self.front_min = best
        self.front_angle = best_ang

    # ==================================================================
    # INITIAL mission from MATLAB
    # ==================================================================

    def initial_route_cb(self, msg):
        if not getattr(self, "services_ready", False):
            rospy.logwarn("Ignoring initial route until MAVROS services are ready.")
            return

        data = list(msg.data)

        if len(data) < 2:
            rospy.logerr("Initial route payload is too short.")
            return

        mission_id = int(round(data[0]))
        n = int(round(data[1]))

        expected = 2 + 2 * n

        if n < 2 or len(data) != expected:
            rospy.logerr(
                "Invalid initial route payload: n=%d values=%d expected=%d",
                n,
                len(data),
                expected,
            )
            self.initial_status(
                "INITIAL_UPLOAD_FAILED_%d_INVALID_PAYLOAD" % mission_id
            )
            return

        coords = [
            (
                float(data[2 + 2*i]),
                float(data[3 + 2*i]),
            )
            for i in range(n)
        ]

        # Store the selected mission goal from MATLAB.  The final waypoint
        # is the goal selected interactively on the map and converted to GPS.
        self.goal_lat = coords[-1][0]
        self.goal_lon = coords[-1][1]

        rospy.loginfo(
            "Initial DAGA mission received from MATLAB: ID=%d, N=%d, "
            "goal=(%.10f, %.10f)",
            mission_id,
            n,
            self.goal_lat,
            self.goal_lon,
        )

        self.initial_status(
            "INITIAL_RECEIVED_%d_N_%d" % (mission_id, n)
        )

        # Initial mission upload: HOLD, push mission, remain HOLD by default.
        ok = self.upload_mission(
            coords,
            resume_auto=self.auto_start_initial,
        )

        if ok:
            self.initial_status(
                "INITIAL_UPLOADED_%d_N_%d" % (mission_id, n)
            )

            if self.auto_start_initial:
                rospy.logwarn(
                    "Initial mission uploaded and AUTO mode requested. "
                    "This node does not arm the Rover."
                )
            else:
                rospy.loginfo(
                    "Initial mission uploaded. Rover remains in HOLD for "
                    "operator verification."
                )
        else:
            self.initial_status(
                "INITIAL_UPLOAD_FAILED_%d" % mission_id
            )

    # ==================================================================
    # Reroute obstacle GPS estimation
    # ==================================================================

    def obstacle_gps(self):
        if (
            self.fix is None
            or self.heading is None
            or not math.isfinite(self.front_min)
        ):
            return None

        # Scan +angle is left/CCW.
        # Compass heading is clockwise from North.
        bearing = (
            self.heading
            - math.degrees(self.front_angle)
            + self.lidar_yaw_offset_deg
        ) % 360.0

        rng = self.front_min + self.obstacle_center_offset

        east_m = rng * math.sin(math.radians(bearing))
        north_m = rng * math.cos(math.radians(bearing))

        lat0 = math.radians(self.fix.latitude)

        a = 6378137.0
        f = 1 / 298.257223563
        e2 = f * (2 - f)

        sin_lat = math.sin(lat0)

        nphi = a / math.sqrt(1 - e2 * sin_lat * sin_lat)
        mphi = (
            a * (1 - e2)
            / (1 - e2 * sin_lat * sin_lat) ** 1.5
        )

        lat = self.fix.latitude + math.degrees(north_m / mphi)
        lon = self.fix.longitude + math.degrees(
            east_m / (nphi * math.cos(lat0))
        )

        return lat, lon

    # ==================================================================
    # Rerouting
    # ==================================================================

    def should_reroute(self):
        if self.fix is None or self.waiting:
            return False

        if time.time() - self.last_reroute < self.cooldown:
            return False

        blocked = self.front_min < self.obstacle_distance
        stopped = self.speed < self.stuck_speed

        if blocked and stopped:
            if self.stuck_since is None:
                self.stuck_since = time.time()
                return False

            return (
                time.time() - self.stuck_since
                >= self.stuck_time
            )

        self.stuck_since = None
        return False

    def request_reroute(self):
        if self.goal_lat is None or self.goal_lon is None:
            rospy.logerr(
                "Cannot request reroute: no initial MATLAB route has been "
                "received, so the selected goal is unknown."
            )
            self.waiting = False
            self.stuck_since = None
            return

        self.set_mode("HOLD")

        self.req_id += 1
        self.waiting = True

        obs = self.obstacle_gps()

        if obs is None:
            data = [
                self.req_id,
                self.fix.latitude,
                self.fix.longitude,
                self.goal_lat,
                self.goal_lon,
            ]

            rospy.logwarn(
                "No compass/obstacle GPS available; "
                "sending static-map-only reroute request."
            )
        else:
            data = [
                self.req_id,
                self.fix.latitude,
                self.fix.longitude,
                self.goal_lat,
                self.goal_lon,
                obs[0],
                obs[1],
                self.obstacle_radius,
            ]

            rospy.logwarn(
                "Reroute %d current=(%.9f,%.9f) "
                "obstacle=(%.9f,%.9f)",
                self.req_id,
                self.fix.latitude,
                self.fix.longitude,
                obs[0],
                obs[1],
            )

        self.req_pub.publish(
            Float64MultiArray(data=data)
        )

        self.reroute_status(
            "REROUTE_REQUEST_%d" % self.req_id
        )

    def reroute_route_cb(self, msg):
        if not getattr(self, "services_ready", False):
            rospy.logwarn("Ignoring reroute route until MAVROS services are ready.")
            return

        data = list(msg.data)

        if len(data) < 2:
            return

        rid = int(round(data[0]))
        n = int(round(data[1]))

        if rid != self.req_id:
            rospy.logwarn(
                "Ignoring stale reroute ID=%d; current=%d",
                rid,
                self.req_id,
            )
            return

        if n < 2 or len(data) != 2 + 2*n:
            rospy.logerr("Invalid reroute payload.")
            self.waiting = False
            return

        coords = [
            (
                float(data[2 + 2*i]),
                float(data[3 + 2*i]),
            )
            for i in range(n)
        ]

        self.reroute_status(
            "REROUTE_RECEIVED_%d_N_%d" % (rid, n)
        )

        ok = self.upload_mission(
            coords,
            resume_auto=True,
        )

        self.waiting = False
        self.stuck_since = None

        if ok:
            self.last_reroute = time.time()
            self.reroute_status(
                "REROUTE_ACTIVE_%d" % rid
            )
        else:
            self.reroute_status(
                "REROUTE_UPLOAD_FAILED_%d" % rid
            )

    # ==================================================================
    # Shared mission upload
    # ==================================================================

    def upload_mission(self, coords, resume_auto):
        try:
            # Hold motion while replacing the mission.
            self.set_mode("HOLD")
            rospy.sleep(0.5)

            clear_resp = self.clear_srv()

            if not clear_resp.success:
                rospy.logerr("MAVROS mission clear failed.")
                return False

            waypoints = []

            for i, (lat, lon) in enumerate(coords):
                wp = Waypoint()

                wp.frame = Waypoint.FRAME_GLOBAL_REL_ALT
                wp.command = 16  # MAV_CMD_NAV_WAYPOINT

                wp.is_current = (i == 0)
                wp.autocontinue = True

                wp.param1 = 0.0
                wp.param2 = self.wp_accept
                wp.param3 = 0.0
                wp.param4 = float("nan")

                wp.x_lat = lat
                wp.y_long = lon
                wp.z_alt = 0.0

                waypoints.append(wp)

            push_resp = self.push_srv(
                start_index=0,
                waypoints=waypoints,
            )

            if not push_resp.success:
                rospy.logerr(
                    "MAVROS mission push failed. transferred=%d",
                    push_resp.wp_transfered,
                )
                return False

            rospy.loginfo(
                "Pixhawk mission upload complete: %d waypoints.",
                push_resp.wp_transfered,
            )

            current_resp = self.current_srv(wp_seq=0)

            if not current_resp.success:
                rospy.logwarn(
                    "Could not set mission current waypoint to 0."
                )

            rospy.sleep(0.5)

            if resume_auto:
                return self.set_mode("AUTO")

            # Keep Rover in HOLD after initial upload.
            return self.set_mode("HOLD")

        except rospy.ServiceException as exc:
            rospy.logerr(
                "MAVROS mission service error: %s",
                exc,
            )
            return False

    # ==================================================================
    # Helpers
    # ==================================================================

    def set_mode(self, mode):
        try:
            resp = self.mode_srv(
                base_mode=0,
                custom_mode=mode,
            )

            if not resp.mode_sent:
                rospy.logwarn(
                    "Mode request rejected: %s",
                    mode,
                )

            return bool(resp.mode_sent)

        except rospy.ServiceException as exc:
            rospy.logerr(
                "SetMode failed: %s",
                exc,
            )
            return False

    def initial_status(self, text):
        self.initial_status_pub.publish(
            String(data=text)
        )

    def reroute_status(self, text):
        self.reroute_status_pub.publish(
            String(data=text)
        )

    def spin(self):
        rate = rospy.Rate(10)

        while not rospy.is_shutdown():
            if self.should_reroute():
                self.request_reroute()

            rate.sleep()


if __name__ == "__main__":
    DagaMissionManager().spin()
