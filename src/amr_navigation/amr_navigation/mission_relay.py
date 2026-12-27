"""Preserve a NavigateToPose request across a Nav2 lifecycle reset."""

from copy import deepcopy
import time

from action_msgs.msg import GoalStatus
from lifecycle_msgs.msg import State, TransitionEvent
from nav2_msgs.action import NavigateToPose
import rclpy
from rclpy.action import ActionClient, ActionServer, CancelResponse
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.task import Future
from rclpy.time import Time
from std_msgs.msg import Header
from std_srvs.srv import Trigger


class MissionRelay(Node):
    """Keep the public action alive while the internal navigator restarts."""

    def __init__(self):
        super().__init__('mission_relay')
        self.current = None
        self.executing = None
        self.generation = 0
        self.active = None
        self.permit = 0
        self.waiters = []
        self.create_subscription(Header, 'localization_permit', self.permission, 1)
        self.create_subscription(
            TransitionEvent, 'bt_navigator/transition_event', self.transition, 10)
        self.manager = self.create_client(Trigger, 'lifecycle_manager_navigation/is_active')
        self.nav = ActionClient(self, NavigateToPose, 'nav2_internal/navigate_to_pose')
        self.server = ActionServer(
            self, NavigateToPose, 'navigate_to_pose', self.execute,
            handle_accepted_callback=self.accept,
            cancel_callback=lambda _: CancelResponse.ACCEPT)
        # Cancellation must work even while the Gazebo clock is paused.
        self.create_timer(0.05, self.wake, clock=Clock(clock_type=ClockType.STEADY_TIME))

    def wake(self):
        """Resume pending operations without blocking action or lifecycle callbacks."""
        waiters, self.waiters = self.waiters, []
        for waiter in waiters:
            waiter.set_result(None)

    def step(self):
        """Wait until the next polling cycle."""
        future = Future()
        self.waiters.append(future)
        return future

    def permission(self, msg):
        """Cache the same short-lived permission used by the behavior tree."""
        self.permit = Time.from_msg(msg.stamp).nanoseconds

    def ready(self):
        """Require a fresh localization heartbeat after reactivation."""
        age = (self.get_clock().now().nanoseconds - self.permit) * 1e-9
        return (self.active is not False and self.permit > 0
                and -0.1 <= age <= 0.5 and self.nav.server_is_ready())

    def transition(self, event):
        """Distinguish lifecycle interruptions from ordinary navigation failures."""
        state = event.goal_state.id
        if state == State.TRANSITION_STATE_DEACTIVATING:
            self.generation += 1
        self.active = state == State.PRIMARY_STATE_ACTIVE
        self.permit = 0

    def accept(self, goal):
        """Replace the prior mission even during reactivation."""
        self.current = goal
        goal.execute()

    def wanted(self, goal):
        """Check identity and cancellation before every dispatch."""
        return self.current is goal and not goal.is_cancel_requested

    async def wait_ready(self, goal):
        """Wait for the lifecycle manager, controller stack and localization."""
        while self.wanted(goal):
            if self.ready() and self.manager.service_is_ready():
                generation = self.generation
                check = self.manager.call_async(Trigger.Request())
                while (not check.done() and self.wanted(goal)
                       and generation == self.generation):
                    await self.step()
                if not check.done():
                    self.manager.remove_pending_request(check)
                    continue
                if (self.wanted(goal) and check.result().success and self.ready()
                        and generation == self.generation):
                    return True
            await self.step()
        return False

    async def execute(self, goal):
        """Forward feedback and terminal results, retrying only on deactivation."""
        # Nav2 can abort a pending replacement when it processes the previous
        # cancellation. Serialize handoff until the old action is terminal.
        while self.executing is not None and self.wanted(goal):
            await self.step()
        if not self.wanted(goal):
            return self.discard(goal)
        self.executing = goal
        try:
            return await self.forward(goal)
        finally:
            self.executing = None
            if self.current is goal:
                self.current = None

    def discard(self, goal):
        """Terminate a canceled or superseded public request."""
        if goal.is_cancel_requested:
            self.get_logger().info('Mission canceled. Discarding saved goal.')
            goal.canceled()
        else:
            goal.abort()
        if self.current is goal:
            self.current = None
        return NavigateToPose.Result()

    async def forward(self, goal):
        """Send one attempt per active navigator generation."""
        request = deepcopy(goal.request)
        result = NavigateToPose.Result()
        while await self.wait_ready(goal):
            generation = self.generation
            if request.pose.header.frame_id == 'map':
                request.pose.header.stamp = self.get_clock().now().to_msg()

            def feedback(msg):
                if goal.is_active and self.wanted(goal):
                    goal.publish_feedback(msg.feedback)

            p = request.pose.pose.position
            self.get_logger().info(f'Sending Nav2 goal ({p.x:.2f}, {p.y:.2f})')
            sending = self.nav.send_goal_async(request, feedback_callback=feedback)
            while not sending.done() and generation == self.generation:
                await self.step()
            if sending.done() and (child := sending.result()).accepted:
                response = child.get_result_async()
                cancel_sent = False
                while not response.done() and generation == self.generation:
                    if not self.wanted(goal) and not cancel_sent:
                        child.cancel_goal_async()
                        cancel_sent = True
                    await self.step()
                # A success may race the lifecycle event. Never replay a completed goal.
                deadline = time.monotonic() + 0.5
                while not response.done() and self.wanted(goal) and time.monotonic() < deadline:
                    await self.step()
                if not self.wanted(goal):
                    break
                if response.done():
                    reply = response.result()
                    result = reply.result
                    if reply.status == GoalStatus.STATUS_SUCCEEDED:
                        goal.succeed()
                        return result
            # Action results and lifecycle transitions travel on different DDS channels.
            deadline = time.monotonic() + 0.5
            while (self.wanted(goal) and generation == self.generation
                   and time.monotonic() < deadline):
                await self.step()
            if not self.wanted(goal):
                break
            if generation == self.generation or request.pose.header.frame_id != 'map':
                goal.abort()
                return result
            self.get_logger().warn('Nav2 deactivated. Retaining map goal until ready.')
        return self.discard(goal)


def main(args=None):
    """Run the relay with serialized callbacks."""
    rclpy.init(args=args)
    node = MissionRelay()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.server.destroy()
        node.destroy_node()
        rclpy.try_shutdown()
