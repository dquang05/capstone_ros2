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

## Optional automatic relocalization

Build the workspace including `amr_bt_nodes`, source the overlay, then run

```bash
ros2 launch amr_bringup amr_navigation.launch.py auto_relocalization:=true
```

Use the usual RViz Nav2 Goal or table dispatcher. The option defaults to
false. It wraps both default Nav2 trees. Client-supplied custom trees bypass
the planning guard. Use only in simulation with a clear swept area since the
front LiDAR cannot see behind the robot.

One second of poor scan agreement (below 40%, or 55% with high covariance
or a recent TF jump) pauses planning and path following while retaining the
goal. The supervisor waits for a stop and three clear observations, requests
global AMCL localization and commands up to 0.20 rad/s through the collision
monitor and wheel limiter. Stale observations inhibit motion.

Resumption requires at least five coherent observations spanning one second,
stable map-to-odom, at least 70% endpoint agreement, 90% particle mass near
the estimate, planar spread sqrt(var_x + var_y) below 0.20 m and yaw standard
deviation below 10 degrees. These are confidence checks, not guarantees of
absolute accuracy. Both costmaps must acknowledge clearing before replanning.
After two unsuccessful attempts, 120 simulation seconds or two accumulated
turns, use RViz **2D Pose Estimate** to assist, or cancel the goal. The
dedicated kidnapped benchmark keeps its original convergence settings.

### Goal retention during a Nav2 reset

With automatic relocalization enabled, `mission_relay` owns the public
`/navigate_to_pose` action. RViz and the table dispatcher use it unchanged.
The relay keeps the current request in memory and forwards feedback and
results from `/nav2_internal/navigate_to_pose`. Leave that action for Nav2.

During ordinary localization recovery the behavior tree keeps the goal.
If the navigator deactivates mid-mission, the relay waits for the navigation
lifecycle manager to report active and for fresh localization permission
before resending the map-frame destination. Cancel discards the request,
including while Nav2 is offline. A newer goal supersedes the old one.
Ordinary planning failures still reach the client for normal fallback.

This covers single-pose actions during managed lifecycle resets. Restarting
the relay or the entire launch clears its memory. Multi-pose actions and
direct topic commands do not have this reset protection.
