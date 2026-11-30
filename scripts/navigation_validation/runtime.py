#!/usr/bin/env python3
"""Fail-closed command gate and observable NavigateToPose proxy; no ground truth input."""

import json
import threading
import time
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient, ActionServer, GoalResponse, CancelResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from geometry_msgs.msg import Twist, PoseStamped
from nav2_msgs.action import NavigateToPose
from std_msgs.msg import String
from std_srvs.srv import SetBool


class Runtime(Node):
    """Own the benchmark command gate and proxy one NavigateToPose goal at a time."""

    def __init__(self):
        super().__init__(
            "benchmark_runtime",
            parameter_overrides=[rclpy.parameter.Parameter("use_sim_time", value=True)],
        )
        self.recovery = False
        self.nav = (Twist(), 0)
        self.rec = (Twist(), 0)
        self.lock = threading.Lock()
        self.busy = False
        self.upstream = None
        group = ReentrantCallbackGroup()
        self.output = self.create_publisher(Twist, "/benchmark/owned_cmd_vel", 10)
        self.events = self.create_publisher(String, "/benchmark/action_events", 50)
        self.goals = self.create_publisher(PoseStamped, "/benchmark/goal", 10)
        self.create_subscription(
            Twist,
            "/benchmark/nav_cmd_vel",
            lambda m: setattr(self, "nav", (m, time.monotonic())),
            10,
        )
        self.create_subscription(
            Twist,
            "/benchmark/recovery_cmd_vel",
            lambda m: setattr(self, "rec", (m, time.monotonic())),
            10,
        )
        self.create_service(SetBool, "/benchmark/recovery_mode", self.mode, callback_group=group)
        self.client = ActionClient(self, NavigateToPose, "/navigate_to_pose", callback_group=group)
        self.server = ActionServer(
            self,
            NavigateToPose,
            "/benchmark/navigate_to_pose",
            self.execute,
            goal_callback=self.accept,
            cancel_callback=self.cancel,
            callback_group=group,
        )
        self.create_timer(0.05, self.tick)

    def event(self, kind, **data):
        data.update(kind=kind, sim_s=self.get_clock().now().nanoseconds * 1e-9)
        self.events.publish(String(data=json.dumps(data)))

    def mode(self, req, res):
        self.recovery = req.data
        self.nav = (Twist(), 0)
        self.rec = (Twist(), 0)
        res.success = True
        res.message = "recovery" if self.recovery else "navigation"
        self.event("ownership", mode=res.message)
        return res

    def tick(self):
        """Forward only the selected fresh command; conflicts produce zero output."""
        msg, t = self.rec if self.recovery else self.nav
        # Reject competing direct publishers, and stale commands, in either mode.
        other = [
            p.node_name
            for p in self.get_publishers_info_by_topic("/benchmark/owned_cmd_vel")
            if p.node_name != self.get_name()
        ]
        # A second recovery writer must fail closed, not alternate commands with the owner.
        if (
            self.recovery
            and len(self.get_publishers_info_by_topic("/benchmark/recovery_cmd_vel")) != 1
        ):
            other.append("ambiguous recovery command ownership")
        self.output.publish(msg if not other and time.monotonic() - t < 0.35 else Twist())

    def accept(self, request):
        with self.lock:
            if self.recovery or self.busy or not self.client.server_is_ready():
                return GoalResponse.REJECT
            self.busy = True
        return GoalResponse.ACCEPT

    def cancel(self, goal):
        if self.upstream:
            self.upstream.cancel_goal_async()
        return CancelResponse.ACCEPT

    async def execute(self, goal):
        """Relay goal feedback/results and publish UUID-bound lifecycle events."""
        uid = bytes(goal.goal_id.uuid).hex()
        self.goals.publish(goal.request.pose)
        p = goal.request.pose.pose
        q = p.orientation
        import math

        self.event(
            "accepted",
            uuid=uid,
            requested_goal={
                "frame": goal.request.pose.header.frame_id,
                "stamp_s": goal.request.pose.header.stamp.sec
                + goal.request.pose.header.stamp.nanosec * 1e-9,
                "x": p.position.x,
                "y": p.position.y,
                "yaw": math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)),
            },
        )
        try:

            def feedback(msg):
                f = msg.feedback
                goal.publish_feedback(f)
                self.event(
                    "feedback",
                    uuid=uid,
                    distance_remaining=f.distance_remaining,
                    recoveries=f.number_of_recoveries,
                    navigation_s=f.navigation_time.sec + f.navigation_time.nanosec * 1e-9,
                )

            upstream = await self.client.send_goal_async(goal.request, feedback_callback=feedback)
            self.upstream = upstream
            if not upstream.accepted:
                raise RuntimeError("Nav2 rejected goal")
            if goal.is_cancel_requested:
                await upstream.cancel_goal_async()
            result = await upstream.get_result_async()
            self.event(
                "result",
                uuid=uid,
                status=result.status,
                error_code=result.result.error_code,
                error_msg=result.result.error_msg,
            )
            if result.status == 4:
                goal.succeed()
            elif result.status == 5:
                goal.canceled()
            else:
                goal.abort()
            return result.result
        except Exception as exc:
            goal.abort()
            self.event("proxy_error", uuid=uid, error=str(exc))
            return NavigateToPose.Result(error_code=1, error_msg=str(exc))
        finally:
            self.upstream = None
            self.busy = False


def main():
    rclpy.init()
    n = Runtime()
    e = MultiThreadedExecutor(num_threads=4)
    e.add_node(n)
    try:
        e.spin()
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            n.output.publish(Twist())
        e.shutdown()
        n.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
