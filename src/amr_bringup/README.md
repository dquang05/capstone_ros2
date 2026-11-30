# amr_bringup

Top-level composition of simulation, state estimation, mapping/navigation, and RViz.

```bash
ros2 launch amr_bringup amr_navigation.launch.py gui:=false
# Alternative session: mapping rather than AMCL navigation
ros2 launch amr_bringup amr_slam.launch.py gui:=false
```

Run one mode at a time. Both launches accept `world_type`, `gui`, `rviz`, and
`use_sim_time`; navigation also accepts `map`.

- `world_type:=main`: main restaurant blueprint (default).
- `world_type:=test`: simplified world; select a matching navigation map separately.
- `gui:=false`: disable the Gazebo window while keeping the simulation server.
- `rviz:=false`: disable RViz independently.
- `rviz/nav2.rviz` and `rviz/slam.rviz`: integrated visualization layouts.

Lower-level configuration belongs to the owning package; this package selects
and combines launches. Use `--show-args` to inspect an entry point's arguments.

See the [workspace README](../../README.md) and [architecture](../../docs/ARCHITECTURE.md).
