"""reroute_gate.py - SIMULATION-ONLY helper: detect whether a reroute planner
(MATLAB daga_ros_reroute_server_integrated, or the mock bridge) is subscribed
to /daga/reroute/request.

A reroute request published before the planner subscribes is lost, so in
Mode B (real MATLAB) the simulation helpers wait for this before arming /
spawning the obstacle. Not used by DAGA or by daga_mission_manager.py.
"""
import rosgraph

REQUEST_TOPIC = '/daga/reroute/request'

# Simulation-side listeners that are NOT a reroute planner.
_NOT_PLANNER_PREFIXES = ('/validate_simulation', '/record', '/rostopic', '/rosbag',
                         '/daga_sim', '/sim_auto_starter', '/spawn_blocking_obstacle',
                         # read-only observers that also listen to the request topic
                         '/goal_monitor', '/mission_recorder', '/live_map')


def reroute_planner_subscribers(topic=REQUEST_TOPIC):
    """Return the node names subscribed to `topic` that look like a planner."""
    try:
        _pubs, subs, _srvs = rosgraph.Master('/reroute_gate').getSystemState()
    except Exception:  # master not reachable yet
        return []
    for name, nodes in subs:
        if name == topic:
            return [n for n in nodes if not n.startswith(_NOT_PLANNER_PREFIXES)]
    return []
