"""Regression checks for world-qualified simulation clocks and launch overrides."""

from pathlib import Path

from amr_gazebo.world_clock import world_clock_topic, WorldClockTopic
from launch import LaunchContext
from launch.substitutions import LaunchConfiguration
import pytest


@pytest.mark.parametrize('filename,world', [
    ('restaurant_blueprint.world', 'restaurant_blueprint_world'),
    ('restaurant.world', 'restaurant_world'),
])
def test_shipped_world_names(filename, world):
    """Use the SDF world name rather than the filename or global /clock alias."""
    path = Path(__file__).resolve().parents[1] / 'worlds' / filename
    assert world_clock_topic(path) == '/world/' + world + '/clock'


def test_custom_world_argument(tmp_path, monkeypatch):
    """Resolve the actual selected world after launch configuration overrides."""
    path = tmp_path / 'different_filename.sdf'
    path.write_text('<sdf version="1.9"><world name="custom_world"/></sdf>')
    monkeypatch.setenv('ROS_LOG_DIR', str(tmp_path / 'logs'))
    context = LaunchContext()
    context.launch_configurations['world'] = str(path)
    assert WorldClockTopic(LaunchConfiguration('world')).perform(context) == (
        '/world/custom_world/clock'
    )


@pytest.mark.parametrize('content', ['<sdf/>', '<sdf><world/></sdf>'])
def test_invalid_world_rejected(tmp_path, content):
    """Fail explicitly rather than silently listening on a nonexistent clock."""
    path = tmp_path / 'invalid.sdf'
    path.write_text(content)
    with pytest.raises(ValueError, match='named SDF world'):
        world_clock_topic(path)
