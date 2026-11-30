# amr_navigation

Mapping, saved-map navigation, and restaurant table missions.

- `config/nav2_params.yaml`: AMCL, costmaps, Smac Planner 2D, DWB, and Nav2 auxiliary nodes.
- `config/slam_toolbox.yaml`: asynchronous SLAM configuration.
- `config/restaurant_tables.yaml`: map-frame table poses, groups, and fallback IDs.
- `maps/`: occupancy-grid images and their YAML metadata.
- `amr_navigation/dispatch_table.py`: installed mission dispatcher implementation.
- `scripts/dispatch_table.py`: source-tree convenience wrapper, not another controller.

```bash
ros2 run amr_navigation dispatch_table --list
ros2 run amr_navigation dispatch_table 12
ros2 run amr_navigation dispatch_table --home
```

Navigation must already be active. The dispatcher sends Nav2 goals and tries
configured alternatives when a destination fails. Home is a navigation goal,
not physical charging. Keep table poses paired with their surveyed map.

The standalone `navigation.launch.py` defaults to `restaurant.yaml`;
integrated bringup prefers `restaurant_main.yaml`. Use `map:=<absolute-path>`
to select explicitly. Start `slam.launch.py` separately from AMCL navigation.

See the [workspace README](../../README.md) and [architecture](../../docs/ARCHITECTURE.md).
