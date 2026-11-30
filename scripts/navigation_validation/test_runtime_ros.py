"""Isolated mock-action integration, no Gazebo and no physical motion."""

import json
import time
import threading
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient, ActionServer
from rclpy.executors import MultiThreadedExecutor
from nav2_msgs.action import NavigateToPose
from std_srvs.srv import SetBool
from runtime import Runtime


def main():
    rclpy.init()
    runtime = Runtime()
    mock = Node("mock_nav2")

    async def execute(goal):
        f = NavigateToPose.Feedback()
        f.distance_remaining = 0.0
        goal.publish_feedback(f)
        goal.succeed()
        return NavigateToPose.Result(error_code=0)

    server = ActionServer(mock, NavigateToPose, "/navigate_to_pose", execute)
    client = ActionClient(mock, NavigateToPose, "/benchmark/navigate_to_pose")
    ex = MultiThreadedExecutor(num_threads=4)
    ex.add_node(runtime)
    ex.add_node(mock)
    thread = threading.Thread(target=ex.spin, daemon=True)
    thread.start()

    def wait(f):
        deadline = time.monotonic() + 10
        while not f.done() and time.monotonic() < deadline:
            time.sleep(0.02)
        assert f.done(), "future timeout"
        return f.result()

    try:
        assert client.wait_for_server(timeout_sec=5)
        deadline = time.monotonic() + 5
        while not runtime.client.server_is_ready() and time.monotonic() < deadline:
            time.sleep(0.05)
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = "map"
        goal.pose.pose.orientation.w = 1.0
        handle = wait(client.send_goal_async(goal))
        assert handle.accepted
        result = wait(handle.get_result_async())
        assert result.status == 4 and result.result.error_code == 0
        svc = mock.create_client(SetBool, "/benchmark/recovery_mode")
        assert svc.wait_for_service(timeout_sec=5)
        assert wait(svc.call_async(SetBool.Request(data=True))).success
        assert not wait(client.send_goal_async(goal)).accepted
        print(
            json.dumps(
                {
                    "proxy_goal_feedback_result": "PASS mock upstream succeeded",
                    "recovery_rejects_goals": "PASS",
                    "hardware_motion": "NONE",
                }
            )
        )
    finally:
        ex.shutdown()
        thread.join(timeout=3)
        runtime.destroy_node()
        mock.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
