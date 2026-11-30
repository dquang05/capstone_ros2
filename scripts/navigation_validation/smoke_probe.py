"""Short no-motion integration probe. Not a thesis experiment."""

import sys
import json
import time
from pathlib import Path
import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from lifecycle_msgs.srv import GetState
from run_benchmark import Recorder
from argparse import Namespace


def main():
    d = Path(sys.argv[1])
    rclpy.init()
    a = Namespace(world_to_map=None, align_initial_pose=False, path_threshold=0.3, hold=5)
    n = Recorder(a, d)
    result = {}
    try:
        deadline = time.monotonic() + 15
        while "/clock" not in n.latest and time.monotonic() < deadline:
            n.spin()
        # An arbitrary operator-like initial estimate for smoke only; no GT injected into AMCL.
        pub = n.create_publisher(PoseWithCovarianceStamped, "/initialpose", 10)
        m = PoseWithCovarianceStamped()
        m.header.frame_id = "map"
        m.header.stamp = n.get_clock().now().to_msg()
        m.pose.pose.orientation.w = 1.0
        m.pose.covariance[0] = 0.25
        m.pose.covariance[7] = 0.25
        m.pose.covariance[35] = 0.1
        until = time.monotonic() + 5
        next_pub = 0
        while time.monotonic() < until:
            if time.monotonic() > next_pub:
                m.header.stamp = n.get_clock().now().to_msg()
                pub.publish(m)
                next_pub = time.monotonic() + 0.5
            n.spin()
        result["parameters"] = n.parameters()
        for name in [
            "map_server",
            "amcl",
            "controller_server",
            "planner_server",
            "bt_navigator",
            "collision_monitor",
        ]:
            result[name] = n.service(
                GetState, "/" + name + "/get_state", GetState.Request()
            ).current_state.label
        result["graph"] = n.graph_check()
        result["limiter_input_subscribers"] = [
            p.node_name for p in n.get_subscriptions_info_by_topic("/benchmark/owned_cmd_vel")
        ]
        result["ready"] = n.ready()
        result["counts"] = n.counts
    except Exception as e:
        result["error"] = str(e)
    finally:
        n.close()
        n.destroy_node()
        rclpy.try_shutdown()
        (d / "probe.json").write_text(json.dumps(result, indent=2))
        print(json.dumps(result, indent=2)[-3500:])


if __name__ == "__main__":
    main()
