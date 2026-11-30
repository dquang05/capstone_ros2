# EKF validation

`run_test.py` records an existing robot and evaluates synchronized wheel,
EKF, and ground-truth trajectories. It does not start the main Gazebo/EKF
launch. Defaults match the main world and spawn `(8.85, -3.80, 3.14159)`.
Commands are refused when data, clock, frames, geometry, or scans fail checks.

## Workflow

Terminal 1, from the workspace root after sourcing underlay and overlay:

```bash
ros2 launch amr_gazebo restaurant_main.launch.py gui:=false
```

For the standard filter, start `ros2 launch amr_localization ekf.launch.py`
in another sourced terminal. Then run:

```bash
python3 scripts/ekf_validation/run_test.py --world main
```

Alternatively, `--compare-no-yaw` starts isolated baseline/no-yaw EKF instances
with TF output disabled and compares the same sensor stream and time window.
The only measurement-selection difference between them is direct IMU yaw.

Default trial commands are `v=0.04 m/s`, `omega=±0.5 rad/s`: nominal radius
0.08 m and each turn approximately 12.57 s. Body/caster slip and limiter/physics
lag mean the measured trajectory need not be an ideal figure eight. Commands
use `/cmd_vel` through the wheel limiter; run this trial without competing
navigation or teleoperation publishers.

`--world test` selects `restaurant.world` and spawn `(2.6, 3.5, -pi/2)` for its
prechecks. Select the same world in the launch and recorder.

## Output and interpretation

Runs create a new `benchmark/ekf/run_*/` directory without overwriting. `COMPLETE`
requires the sequence to finish and GT to show both rotation directions.
Errors, interruption, or insufficient evaluation data produce `INCOMPLETE`.
Raw tables are flushed continuously; forced process termination can prevent
final metadata/summary creation. `/clock` defines measurement time; wall time
is used for timeouts and directory naming.

`.txt` files are UTF-8 TSV with headers and units in column names. `imu.txt`
contains row-major orientation (rad²), angular-velocity ((rad/s)²), and linear-
acceleration ((m/s²)²) covariance matrices. `command.txt` contains limited
commands, not measured motion. `metadata.yaml` records frames and settings.
Raw values are retained after trial start without an outlier gate.

Evaluation uses GT timestamps in the common interval, interpolates poses,
unwraps yaw, and rejects interpolation gaps above 0.15 s. GT is expressed
relative to its first pose; both wheel and EKF estimates use the **same**
initial wheel frame. No independent trajectory fitting is performed, but
initial offsets are removed, so this is relative error rather than absolute
map-frame accuracy. Yaw errors are wrapped to ±pi. `gt_distance_m` is travelled
distance, not percentage error. Commands and alternate streams are never used
as fallback ground truth. No automatic RMSE PASS/FAIL threshold is imposed.

```matlab
T = readtable('benchmark/ekf/run_YYYYMMDD_HHMMSS/trajectory_aligned.txt', 'FileType','text','Delimiter','\t');
E = readtable('benchmark/ekf/run_YYYYMMDD_HHMMSS/errors.txt', 'FileType','text','Delimiter','\t');
```

Use the actual output path printed by the script. Regression tests:

```bash
python3 -m unittest discover -s scripts/ekf_validation -p 'test_*.py'
```
