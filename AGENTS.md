# Repository Guidelines

## Project Structure & Module Organization

This ROS 2 Jazzy / Gazebo Harmonic workspace simulates a food-delivery AMR. Six packages live under `src/`. Five use `ament_python` and `amr_bt_nodes` uses `ament_cmake`.

- `amr_description`: URDF/Xacro, meshes, and robot visualization.
- `amr_gazebo`: worlds, models, simulation launches, and wheel limiting.
- `amr_localization`: EKF configuration and localization launches.
- `amr_navigation`: Nav2 and SLAM configuration, maps, table dispatch, and optional localization supervision.
- `amr_bt_nodes`: C++ localization guard for Nav2 behavior trees.
- `amr_bringup`: integrated launches and RViz configurations.

Package tests live in `src/<package>/test/`. Tracked validation tools are under `scripts/{ekf,mechanical,navigation,slam,wheel_track}_validation/`. Engineering references are in `docs/`. Generated `build/`, `install/`, `log/`, `benchmark/`, and `report/` directories are ignored.

## Build, Test, and Development Commands

Run from the repository root; source the underlay before building and the overlay before launching:

```bash
source /opt/ros/jazzy/setup.bash
colcon build --base-paths src --symlink-install
source install/setup.bash
ros2 launch amr_bringup amr_navigation.launch.py
```

- Add `--packages-select amr_gazebo` to build only that package.
- `ros2 launch amr_bringup amr_slam.launch.py` starts mapping.
- `colcon test --base-paths src` runs package tests; `colcon test-result --verbose` reports failures.
- `PYTHONPATH=src/amr_gazebo python3 -m pytest src/amr_gazebo/test/test_wheel_limiter.py -q` runs ROS-independent wheel-limiter tests. Run each script suite in a separate Python process; see `scripts/README.md`.

Register new assets and executables in the owning package's `setup.py` or `CMakeLists.txt`, declare dependencies in `package.xml`, and rebuild.

## Coding Style & Naming Conventions

Scripts use Black with a 99-character line target. Write comments and documentation in English. Use four-space Python indentation, `snake_case` functions/modules, and `PascalCase` classes. Package checks use `ament_flake8` and `ament_pep257`. Keep package names prefixed with `amr_` and launch filenames ending in `.launch.py`. ROS nodes should inherit from `Node`, use ROS logging, and clean up on shutdown.

Follow SI units and the `map → odom → base_footprint → base_link` frame hierarchy. Use simple collision geometry and analytical inertia macros. See `CONTRIBUTING.md` and `docs/SOLIDWORKS_TO_ROS2_IMPORT_GUIDE.md` for modeling rules.

## Testing Guidelines

Name tests `test_*.py`; package tests use pytest, while validation suites also use unittest. Add regression checks for changed calculations or control behavior. No numerical coverage threshold is configured. For simulation changes, record the world, map, parameters, and observed results; distinguish synthetic checks from Gazebo validation.

## Commit & Pull Request Guidelines

Recent history favors Conventional Commits: `feat(navigation): ...`, `fix(localization): ...`, or `docs: ...`. Keep commits focused. PRs should explain behavior changes, link relevant issues, list validation commands/results, and include RViz/Gazebo screenshots when geometry or navigation behavior changes. Keep generated outputs out of commits and update affected documentation.
