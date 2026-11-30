# amr_gazebo

Gazebo Harmonic worlds, robot spawning, ROS–Gazebo bridging, and command limiting.

- `worlds/restaurant_blueprint.world`: main restaurant environment.
- `worlds/restaurant.world`: simplified test environment.
- `launch/restaurant_{main,test}.launch.py`: world selection and integration.
- `amr_gazebo/wheel_limiter.py`: ROS-independent wheel-space calculation.
- `amr_gazebo/wheel_limiter_node.py`: ROS-clock timer and Twist adapter.
- `test/test_wheel_limiter.py`: numerical regression tests.

```bash
ros2 launch amr_gazebo restaurant_main.launch.py gui:=false
ros2 launch amr_gazebo restaurant_main.launch.py spawn_robot:=false
```

The first command runs simulation without the Gazebo GUI. The second inspects
the world without spawning the robot/bridge. Run alternatives separately.
Use `amr_bringup` when EKF and navigation or mapping are also required.

The limiter publishes `/cmd_vel_limited`; the bridge forwards this to Gazebo.
Its defaults are Python constructor values, not declared ROS parameters.
A stale command ramps to zero rather than performing an emergency stop.

See the [workspace README](../../README.md) and [architecture](../../docs/ARCHITECTURE.md).
