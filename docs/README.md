# Documentation

Start with the [project README](../README.md). These guides describe the source
configuration and supported entry points. YAML/Xacro plus the selected launch
profile define the configuration; documentation does not replace runtime inspection.

## Run and develop

| Guide | Purpose |
|---|---|
| [Launch and operation](LAUNCH_COMMANDS_GUIDE.md) | Navigation, table dispatch, mapping, diagnostics |
| [Architecture](ARCHITECTURE.md) | Package ownership, topics, TF, command interfaces, and profile boundaries |
| [Contributor guide](../CONTRIBUTING.md) | Build, style, modeling, tests, and pull requests |
| [CAD maintenance](SOLIDWORKS_TO_ROS2_IMPORT_GUIDE.md) | Existing mesh/Xacro conventions and model checks |

## Implementation references

| Guide | Purpose |
|---|---|
| [Simulation specifications](AMR_SIMULATION_SPECIFICATIONS.md) | Current geometry, sensor, motion, and navigation settings with sources |
| [Navigation algorithms](AMR_ALGORITHM.md) | EKF, SLAM, AMCL, Smac, DWB, and interpretation limits |
| [Motion limits](MOTION_LIMITS.md) | Drive conversion, limiter behavior, and coupled body acceleration |

## Validation and recorded evidence

The [tracked script tools](../scripts/README.md) provide experiment entry
points and tests. Generated runs and reports are stored locally under
`benchmark/` and `report/`.

- [Graduation thesis simulation results](simulation_results.md) — trial tables, methodology, and configuration differences.
- [Navigation measurement guide](../scripts/navigation_validation/README.md)
- [EKF measurement guide](../scripts/ekf_validation/README.md)
- [SLAM measurement guide](../scripts/slam_validation/README.md)
- [Kidnapped recovery](AMCL_KIDNAPPED_RECOVERY.md): active policy and acceptance criteria.
- [Wheel-track record](WHEEL_TRACK_VALIDATION.md): recorded calibration results and limits.
- [Map evaluation record](MAP_ACCURACY_REPORT.md): method and historical numeric example.

Historical results describe their recorded setup, not an automatic new
validation of every checkout. Re-run tools with recorded input hashes when
changing geometry, maps, registration, or tuning.
