"""Exercise the mission relay without a running ROS graph."""

import asyncio
from types import SimpleNamespace
from unittest.mock import Mock

from action_msgs.msg import GoalStatus
from amr_navigation.mission_relay import MissionRelay
from lifecycle_msgs.msg import State, TransitionEvent
from nav2_msgs.action import NavigateToPose
from rclpy.task import Future
from rclpy.time import Time


def completed(value):
    """Provide an already completed ROS future."""
    future = Future()
    future.set_result(value)
    return future


def scenario():
    """Create a relay with synthetic action and lifecycle endpoints."""
    relay = MissionRelay.__new__(MissionRelay)
    relay.executing = None
    relay.generation = 0
    relay.active = True
    relay.permit = 1000000000
    relay.get_clock = Mock()
    relay.get_clock().now.return_value = Time(seconds=1)
    relay.get_logger = Mock()
    relay.manager = Mock()
    relay.manager.call_async.return_value = completed(SimpleNamespace(success=True))
    relay.nav = Mock()
    goal = Mock(request=NavigateToPose.Goal(), is_cancel_requested=False)
    goal.request.pose.header.frame_id = 'map'
    goal.request.pose.pose.position.x = 2.0
    relay.current = goal
    return relay, goal


def child(status):
    """Return a child action with a known terminal result."""
    handle = Mock(accepted=True)
    handle.get_result_async.return_value = completed(
        SimpleNamespace(status=status, result=NavigateToPose.Result()))
    return completed(handle)


def test_replay_after_reset():
    """Resume only after Nav2 reactivation and a new localization permit."""
    relay, goal = scenario()
    relay.nav.send_goal_async.side_effect = [
        child(GoalStatus.STATUS_ABORTED), child(GoalStatus.STATUS_SUCCEEDED)]
    states = iter([State.TRANSITION_STATE_DEACTIVATING, State.PRIMARY_STATE_ACTIVE, None])

    async def advance():
        assert relay.nav.send_goal_async.call_count == 1
        state = next(states)
        if state is None:
            relay.permit = 1000000000
        else:
            relay.transition(TransitionEvent(goal_state=State(id=state)))

    relay.step = advance
    asyncio.run(relay.execute(goal))
    goal.succeed.assert_called_once()
    assert relay.nav.send_goal_async.call_count == 2
    assert relay.nav.send_goal_async.call_args.args[0].pose.pose.position.x == 2.0
    assert relay.current is None


def test_cancel_during_reset():
    """Cancel a retained mission without sending another request."""
    relay, goal = scenario()
    relay.active = False

    async def cancel():
        goal.is_cancel_requested = True

    relay.step = cancel
    asyncio.run(relay.execute(goal))
    goal.canceled.assert_called_once()
    relay.nav.send_goal_async.assert_not_called()
    assert relay.current is None


def test_replacement_discards_old_goal():
    """Never replay a superseded destination."""
    relay, goal = scenario()
    replacement = Mock()
    relay.accept(replacement)
    asyncio.run(relay.execute(goal))
    goal.abort.assert_called_once()
    assert relay.current is replacement
    relay.nav.send_goal_async.assert_not_called()


def test_no_retry_on_navigation_failure(monkeypatch):
    """Pass ordinary navigation failures through to the dispatcher."""
    relay, goal = scenario()
    relay.nav.send_goal_async.return_value = child(GoalStatus.STATUS_ABORTED)
    clock = Mock()
    clock.monotonic.side_effect = [0, 0, 1]
    monkeypatch.setattr('amr_navigation.mission_relay.time', clock)
    asyncio.run(relay.execute(goal))
    goal.abort.assert_called_once()
    relay.nav.send_goal_async.assert_called_once()


def test_wait_for_internal_cancellation():
    """Keep a replacement out of Nav2 until cancellation is complete."""
    relay, goal = scenario()
    handle = Mock(accepted=True)
    terminal = Future()
    handle.get_result_async.return_value = terminal
    relay.nav.send_goal_async.return_value = completed(handle)

    async def advance():
        assert relay.executing is goal
        if not goal.is_cancel_requested:
            goal.is_cancel_requested = True
        else:
            handle.cancel_goal_async.assert_called_once()
            goal.canceled.assert_not_called()
            terminal.set_result(SimpleNamespace(status=GoalStatus.STATUS_CANCELED))

    relay.step = advance
    asyncio.run(relay.execute(goal))
    goal.canceled.assert_called_once()
    assert relay.executing is None
