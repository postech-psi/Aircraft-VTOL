"""Use ROS simulation time for simulation state/ages; preserve wall time on hardware."""
import time

def node_time_s(node):
    try:
        simulated = bool(node.get_parameter('use_sim_time').value)
    except (KeyError, AttributeError):
        simulated = False
    if simulated:
        return node.get_clock().now().nanoseconds / 1e9
    return time.monotonic()
