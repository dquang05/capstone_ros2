# amr_localization

Local state estimation with `robot_localization` EKF.

- `config/ekf.yaml`: base sensor selection, frames, and covariance matrices.
- `config/ekf_no_yaw.yaml`: validation overlay disabling direct IMU yaw fusion.
- `launch/ekf.launch.py`: EKF launch with `use_sim_time` and `ekf_config_file` arguments.

```bash
ros2 launch amr_localization ekf.launch.py
```

The default launch loads `ekf.yaml` only. An overlay is not a complete
replacement configuration; tracked validation tooling applies it after the base YAML.

Inputs are `/wheel/odom` and `/imu/data`; output is `/odometry/filtered` and
TF `odom → base_footprint`. AMCL or SLAM owns `map → odom`. Ground-truth
odometry is reserved for evaluation, not fused into the estimator.

See the [workspace README](../../README.md) and [architecture](../../docs/ARCHITECTURE.md).
