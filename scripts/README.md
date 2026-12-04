# Validation tools

Source the Jazzy underlay and the built workspace overlay before using ROS tools:

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
```

Run commands from the repository root. These are source-tree tools, not
installed `ros2 run` executables. The package implementations and active
configuration remain under `src/`.

| Directory | Purpose | Entry point | Command authority |
|---|---|---|---|
| [ekf_validation](ekf_validation/README.md) | Synchronized wheel/EKF/ground-truth comparison | `run_test.py` | Publishes trial commands; optional isolated EKF comparison processes |
| [navigation_validation](navigation_validation/README.md) | Per-goal speed and causal global/local tracking errors | `run_benchmark.py navigation` | Recorder observes; `runtime.py` proxies goals and gates commands |
| [navigation_validation](../docs/AMCL_KIDNAPPED_RECOVERY.md) | Bounded relocalization after manual kidnapping | `run_kidnapped.py` | Acquires recovery gate and publishes rotation commands |
| [slam_validation](slam_validation/README.md) | Manual mapping capture and offline map geometry evaluation | `run_mapping.py`, `evaluate_map.py` | Mapping runner owns teleoperation; evaluator reads saved inputs |
| [wheel_track_validation](wheel_track_validation/README.md) | Effective wheel separation calibration | `run_test.py` | Starts an isolated Gazebo trial and sends direct drive commands |
| [mechanical_validation](mechanical_validation/README.md) | Longitudinal braking and circular-motion attitude measurements | `run_test.py` | Steps an isolated flat-floor trial with the source wheel limiter; no Nav2 |

Live trials must have a single command owner. Navigation recording is distinct
from kidnapped recovery: exiting the navigation recorder does not stop the robot.
See each workflow before selecting a command.

## Dependencies

In addition to dependencies declared by the ROS packages, analysis tools use
NumPy, SciPy, Pillow, PyYAML, and Matplotlib. On Ubuntu these are available as
`python3-numpy python3-scipy python3-pil python3-yaml python3-matplotlib`.
ROS-aware tools also use `rclpy`, ROS messages/services, `rosbag2_py`, TF,
Xacro, and the installed Nav2/SLAM packages. The mapping runner needs
`teleop_twist_keyboard`.

## Regression tests

Run each suite in a separate Python process; directories have local modules
with overlapping names such as `run_test.py`:

```bash
for suite in ekf_validation navigation_validation slam_validation wheel_track_validation mechanical_validation; do
  python3 -m unittest discover -s "scripts/$suite" -p 'test_*.py' || break
done
```

`test_runtime_ros.py` is a separately invoked mock-action integration probe,
not a discovered unittest test case. Run it in an isolated ROS domain with
no production benchmark runtime, since it creates nodes and action endpoints.

## Style and output

Python uses Black formatting with a 99-character line target and four-space
indentation. Keep comments, docstrings, CLI text, and generated reports in English.
Use explicit SI units and distinguish simulation timestamps from wall-clock time.
Preserve command ownership, freshness checks, and evaluation thresholds when editing.

```bash
python3 -m black --check scripts
```

Generated captures belong in `benchmark/`; derived reports belong in `report/`.
Both stay ignored. Configuration files such as `world_to_map.json` are tracked
because their hashes and coordinate conventions are part of reproducibility.
Do not replace a stale survey hash without verifying the referenced geometry.
