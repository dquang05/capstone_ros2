"""Resolve the selected SDF world's clock independently of Gazebo's global alias."""

from pathlib import Path
import xml.etree.ElementTree as ET

from launch import Substitution
from launch.utilities import normalize_to_list_of_substitutions, perform_substitutions


def world_clock_topic(world_path):
    """Read the actual world name; the filename need not match its SDF name."""
    worlds = ET.parse(Path(world_path).expanduser()).getroot().findall('world')
    if len(worlds) != 1 or not worlds[0].get('name', '').strip():
        raise ValueError('Expected one named SDF world: ' + str(world_path))
    return '/world/' + worlds[0].get('name') + '/clock'


class WorldClockTopic(Substitution):
    """Resolve a world-file launch substitution into its Gazebo clock topic."""

    def __init__(self, world_path):
        super().__init__()
        self.world_path = normalize_to_list_of_substitutions(world_path)

    def perform(self, context):
        """Resolve after launch arguments, including a custom world override."""
        return world_clock_topic(perform_substitutions(context, self.world_path))

    def describe(self):
        """Describe the deferred world-clock lookup."""
        return 'clock topic for the selected SDF world'
