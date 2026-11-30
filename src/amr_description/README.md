# amr_description

Robot geometry, inertia, materials, sensor definitions, and TF structure.

- `urdf/amr.urdf.xacro`: active model, composed from small Xacro modules.
- `urdf/properties.xacro`: dimensions, masses, and drive calibration constants.
- `meshes/visual/`: CAD-derived appearance; collision shapes are URDF primitives.
- `config/view_robot.rviz`: robot-only RViz configuration.
- `model.sdf`: legacy empty model-browser placeholder, not the spawned robot.

```bash
ros2 launch amr_description display.launch.py
```

This inspection launch uses a joint-state GUI without Gazebo. Simulation uses
Gazebo joint states instead; avoid running both joint-state sources together.
Keep mesh origins, collision geometry, and frame transforms consistent.

See the [workspace README](../../README.md) and [architecture](../../docs/ARCHITECTURE.md).
