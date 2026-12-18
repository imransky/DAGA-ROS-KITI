#!/usr/bin/env python3
"""
sim_jackal_glue.py - SIMULATION ONLY: two things the simulated Jackal base cannot do by itself
because Gazebo runs here WITHOUT ROS sim time (ArduRover SITL and MAVROS run on the wall clock,
so /use_sim_time stays false, as in the Pixhawk-rover simulation).

1. Command timeout. The Jackal's wheel controller (diff_drive_controller) stops 0.25 s after
   the last command. In Gazebo it compares the command's wall-clock stamp with Gazebo's own
   time, so that timeout never fires and the last command would be driven for ever. This node
   sits between the twist_mux and the controller and sends zero speed when the mux has been
   silent for ~cmd_vel_timeout_s:
       ~cmd_in  (default /jackal_sim/cmd_vel_mux)  ->  ~cmd_out (/jackal_velocity_controller/cmd_vel)
2. Wheel joint stamps. /joint_states from Gazebo carries Gazebo time; it is passed on with the
   wall-clock time on ~joint_states_out (/jackal_sim/joint_states) for robot_state_publisher, so
   that RViz can draw the wheels.

It never changes a speed: a command is passed on as it is, or replaced by zero when it is old.
Not used on the real robot (its controller has the timeout itself).
"""
import rospy
from geometry_msgs.msg import Twist
from sensor_msgs.msg import JointState


class Glue(object):
    def __init__(self):
        rospy.init_node('sim_jackal_glue')
        g = rospy.get_param
        self.timeout = float(g('~cmd_vel_timeout_s', 0.25))
        self.last = None
        self.zeroed = True
        self.cmd_pub = rospy.Publisher(g('~cmd_out', '/jackal_velocity_controller/cmd_vel'), Twist, queue_size=1)
        self.js_pub = rospy.Publisher(g('~joint_states_out', '/jackal_sim/joint_states'), JointState, queue_size=5)
        rospy.Subscriber(g('~cmd_in', '/jackal_sim/cmd_vel_mux'), Twist, self.cmd_cb, queue_size=1)
        rospy.Subscriber(g('~joint_states_in', '/joint_states'), JointState, self.js_cb, queue_size=5)
        rospy.Timer(rospy.Duration(0.05), self.tick)

    def cmd_cb(self, m):
        self.last = rospy.get_time()
        self.zeroed = False
        self.cmd_pub.publish(m)

    def js_cb(self, m):
        m.header.stamp = rospy.Time.now()
        self.js_pub.publish(m)

    def tick(self, _evt):
        now = rospy.get_time()
        if self.last is None or now - self.last > self.timeout:
            if not self.zeroed:
                rospy.loginfo('[sim_jackal_glue] no command for %.2f s: wheels stopped', self.timeout)
            self.zeroed = True
            self.cmd_pub.publish(Twist())          # repeated: a lost message cannot leave the wheels turning


if __name__ == '__main__':
    Glue()
    rospy.spin()
