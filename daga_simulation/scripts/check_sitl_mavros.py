#!/usr/bin/env python3
"""
check_sitl_mavros.py - Stage 2 acceptance check (MAVROS <-> ArduRover SITL).

Verifies, from real topic/service output:
  /mavros/state connected=true
  /mavros/global_position/global, /compass_hdg, /local_position/velocity_local update
  /mavros/mission/{clear,push,set_current} and /mavros/set_mode exist
  a HOLD mode change is accepted by the autopilot
Exit code 0 = pass.
"""
import sys
import rospy
import rosservice
from mavros_msgs.msg import State
from mavros_msgs.srv import SetMode
from sensor_msgs.msg import NavSatFix
from geometry_msgs.msg import TwistStamped
from std_msgs.msg import Float64


def main():
    rospy.init_node('check_sitl_mavros', anonymous=True)
    timeout = rospy.get_param('~timeout', 90.0)
    ok = True
    res = []

    def wait(topic, typ, cond=lambda m: True, label=None):
        t0 = rospy.Time.now()
        while not rospy.is_shutdown() and (rospy.Time.now() - t0).to_sec() < timeout:
            try:
                m = rospy.wait_for_message(topic, typ, timeout=5.0)
            except rospy.ROSException:
                continue
            if cond(m):
                return m
        return None

    st = wait('/mavros/state', State, lambda m: m.connected)
    res.append(('/mavros/state connected', st is not None, st.mode if st else '-'))
    fix = wait('/mavros/global_position/global', NavSatFix,
               lambda m: abs(m.latitude) > 1e-6)
    res.append(('/mavros/global_position/global', fix is not None,
                '%.9f, %.9f' % (fix.latitude, fix.longitude) if fix else '-'))
    hdg = wait('/mavros/global_position/compass_hdg', Float64)
    res.append(('/mavros/global_position/compass_hdg', hdg is not None,
                '%.2f deg' % hdg.data if hdg else '-'))
    vel = wait('/mavros/local_position/velocity_local', TwistStamped)
    res.append(('/mavros/local_position/velocity_local', vel is not None,
                '%.3f %.3f' % (vel.twist.linear.x, vel.twist.linear.y) if vel else '-'))

    services = rosservice.get_service_list()
    for s in ['/mavros/mission/clear', '/mavros/mission/push',
              '/mavros/mission/set_current', '/mavros/set_mode']:
        res.append((s, s in services, ''))

    try:
        r = rospy.ServiceProxy('/mavros/set_mode', SetMode)(base_mode=0, custom_mode='HOLD')
        rospy.sleep(2.0)
        st2 = rospy.wait_for_message('/mavros/state', State, timeout=5.0)
        res.append(('set_mode HOLD accepted', bool(r.mode_sent) and st2.mode == 'HOLD', st2.mode))
    except Exception as e:  # noqa
        res.append(('set_mode HOLD accepted', False, str(e)))

    for name, passed, info in res:
        print('%-45s %s  %s' % (name, 'PASS' if passed else 'FAIL', info))
        ok = ok and passed
    print('STAGE2 RESULT: %s' % ('PASS' if ok else 'FAIL'))
    sys.exit(0 if ok else 1)


if __name__ == '__main__':
    main()
