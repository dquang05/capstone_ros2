# Contributing

## Package ownership

Keep geometry and frames in `amr_description`, simulation integration in
`amr_gazebo`, EKF configuration in `amr_localization`, navigation and mission
configuration in `amr_navigation`, and composition/RViz in `amr_bringup`.
Use the package READMEs and [architecture](docs/ARCHITECTURE.md) before editing.

## Build and configuration

Run from the workspace root:

```bash
source /opt/ros/jazzy/setup.bash
colcon build --base-paths src --symlink-install
source install/setup.bash
```

Source both environments in each new terminal. Keep discovery limited to `src/`:
colcon does not read Git ignore rules and can otherwise discover reference
packages in generated reports. Register assets and executables in the owning
`setup.py`, and direct runtime dependencies in `package.xml`. Analysis-only
dependencies are listed in [scripts/README.md](scripts/README.md).

Rebuild after changing package metadata, executables, or installed assets, and
restart affected nodes to reload configuration. Symlink installation does not
replace those steps.

## Style and review

- Write documentation, comments, and runtime messages in English.
- Use four-space Python indentation, `snake_case` functions, and `PascalCase` classes.
- Use SI units; state whether a limit applies to the body or individual wheels.
- Explain non-obvious frame, timestamp, and command-ownership assumptions.
- Preserve launch filenames and topic names unless explicitly changing their public interface.
- Track validation code under `scripts/`; keep generated output in ignored `benchmark/` and `report/` directories.

Package checks use `ament_flake8` and `ament_pep257`; script tools use Black
with a 99-character line target. Prefer focused docstrings explaining units,
clock alignment, ownership, and failure conditions over comments narrating
assignments. Keep pure calculations separate from ROS adapters. Changes to
guards, timeouts, callbacks, or thresholds require explicit behavior review.

Keep shared dimensions and drive calibration in `properties.xacro`, visual
meshes separate from analytical collision primitives and inertia, and check
mesh origins and SI scaling. Follow the [frame ownership](docs/ARCHITECTURE.md)
and [CAD maintenance](docs/SOLIDWORKS_TO_ROS2_IMPORT_GUIDE.md) guides.

## Validation

For prose-only edits, check links and command names against actual files.
For Python changes, run the affected package tests. For wheel-command changes:

```bash
PYTHONPATH=src/amr_gazebo python3 -m pytest \
  src/amr_gazebo/test/test_wheel_limiter.py -q -p no:cacheprovider
```

Format source-tree tools with `python3 -m black scripts` (99-character target),
and run their separate-process suites from [scripts/README.md](scripts/README.md).

Run `colcon test --base-paths src` and `colcon test-result --verbose` after a build. Report
failures explicitly, including existing lint/license failures. For changes
to geometry, sensors, or navigation, also record simulation results with
the exact world, map, profile, and configuration. Distinguish calculations,
unit tests, and measured simulation results.

## Commits and pull requests

Use focused Conventional Commits, for example `docs: clarify simulation setup`
or `fix(navigation): describe the corrected behavior`. Explain the problem,
changed behavior, and checks performed. Include RViz/Gazebo images when they
help assess geometry or motion, and link relevant issues. Do not publish
private logs, credentials, or generated benchmark bags.

Original contributions follow the project's [MIT License](LICENSE). Preserve
existing third-party copyright and license notices; record imported code or
assets and their terms in [THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md).
The author-created STL designs are included under MIT. Package manifests list
MIT and Apache-2.0 because the inherited ROS/ament tests retain Apache-2.0.
When updating licensing, keep package license texts, notices, and setup metadata
consistent. Package versions currently remain `0.0.0`; update versions and tags
deliberately when preparing a release.
