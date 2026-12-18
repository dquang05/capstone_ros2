"""Verify customer confirmation gates completion of a table delivery."""

from unittest.mock import Mock

from amr_navigation import dispatch_table
from nav2_simple_commander.robot_navigator import TaskResult
import pytest


@pytest.fixture
def dispatcher(monkeypatch):
    """Use real mission control flow with a stub navigator and table catalog."""
    catalog = {
        'settings': {'home_table_id': 0},
        'tables': {0: {'name': 'Kitchen'}, 1: {'name': 'One', 'fallback_table_ids': [2]},
                   2: {'name': 'Two'}},
    }
    monkeypatch.setattr(dispatch_table, 'load_tables_config', lambda _: (catalog, 'test.yaml'))
    monkeypatch.setattr(dispatch_table, 'rclpy', Mock())
    monkeypatch.setattr(dispatch_table, 'BasicNavigator', Mock())
    navigate = Mock(return_value=TaskResult.SUCCEEDED)
    monkeypatch.setattr(dispatch_table, 'navigate_to_single_pose', navigate)
    timeline = Mock()
    monkeypatch.setattr('builtins.input', timeline.confirm)
    monkeypatch.setattr(dispatch_table.time, 'sleep', timeline.sleep)
    return navigate, timeline


def test_fallback_requires_confirmation_before_delay(dispatcher, capsys):
    """Wait for a valid response at the actual fallback table before returning success."""
    navigate, timeline = dispatcher
    navigate.side_effect = [TaskResult.FAILED, TaskResult.SUCCEEDED]
    timeline.confirm.side_effect = ['x', ' S ']
    assert dispatch_table.main(['1']) == 0
    assert [call.kwargs['target_id'] for call in navigate.call_args_list] == [1, 2]
    assert [call[0] for call in timeline.mock_calls] == ['confirm', 'confirm', 'sleep']
    timeline.sleep.assert_called_once_with(3)
    output = capsys.readouterr().out
    assert '[ARRIVED] Robot is waiting at Table 2' in output
    assert output.index('Customer confirmed') < output.index('[FALLBACK DELIVERY SUCCEEDED]')


@pytest.mark.parametrize('args', [['--home'], ['0']])
def test_home_completes_without_confirmation(dispatcher, args):
    """Neither CLI form for home waits for a customer or a departure delay."""
    _, timeline = dispatcher
    assert dispatch_table.main(args) == 0
    assert timeline.mock_calls == []


@pytest.mark.parametrize('error,code', [(EOFError, 1), (KeyboardInterrupt, 130)])
def test_unconfirmed_delivery_returns_failure(dispatcher, error, code):
    """A shell command chain must not continue without customer confirmation."""
    _, timeline = dispatcher
    timeline.confirm.side_effect = error
    assert dispatch_table.main(['1']) == code
    timeline.sleep.assert_not_called()
    dispatch_table.BasicNavigator.return_value.cancelTask.assert_not_called()
