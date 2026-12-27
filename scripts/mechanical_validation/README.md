# Mechanical motion and attitude validation

Two isolated flat-floor Gazebo Harmonic trials use the source robot and
`WheelLimiter`, independently of Nav2. Source Xacro, world configuration,
control parameters, and existing validation tools are read-only inputs.

## Run and regenerate figures

From the workspace root, with ROS 2 Jazzy and Gazebo Harmonic installed:

```bash
source /opt/ros/jazzy/setup.bash
python3 scripts/mechanical_validation/run_test.py \
  --output benchmark/mechanical/run_$(date +%Y%m%d_%H%M%S)
```

The output directory must be new. `--scenario longitudinal` or `--scenario lateral`
runs one trial; `--step 0.001` explicitly selects a timestep sensitivity trial
instead of the default 0.004 s. Both scenarios use separate processes and
unique `GZ_PARTITION` values. No ROS bridge, GUI, Nav2, AMCL, or EKF is started.
The scripts require the Gazebo Python Transport 13 / Messages 10 bindings,
Xacro, NumPy, SciPy and Matplotlib already used by the existing validation tools.

```bash
python3 scripts/mechanical_validation/plot_results.py \
  --input benchmark/mechanical/<run>
python3 -m unittest discover -s scripts/mechanical_validation -p 'test_*.py'
python3 -m black --check scripts/mechanical_validation
```

## Model identity

`model.py` calls the existing wheel-track flat-floor builder. It retains
collisions, joints, inertia and DiffDrive settings, omits visuals/sensors,
and changes only the generated observation plugin to `dimensions=3` at 50 Hz.
SDF fixed-joint lumping is audited independently against the URDF mass/COM.
Both are recorded before Gazebo starts; no extra payload is added.

The source sums to 65 kg. Each tray link already has 5 kg, totalling 15 kg;
the model does not separately represent an empty tray and its food payload.
Nominal COM in `base_footprint` is approximately (0.000775, 0, 0.312880) m.
This differs from the supplied SolidWorks height 0.28 m and conservative
calculation height 0.50 m. The 80 kg sizing case is not the tested mass.

Gravity remains 9.8 m/s² from the reused flat world. Thesis reference thresholds
are retained as supplied: longitudinal tipping 3.345 m/s², lateral tipping
3.973 m/s², lateral adhesion 2.888 m/s². These are comparison references under
the thesis assumptions, not thresholds identified by these two trials.

## Phases and timing

Gazebo starts paused. After an observation warmup, the controller publishes
commands, advances five 0.004 s physics iterations via the world control
service, then waits for a new pose. Commands and phase changes use simulation
stamps; wall time supplies only transport waits and a bounded failure watchdog.

- Wait at least 3 s, including a stationary 1 s baseline.
- Longitudinal: request 1.0 m/s, zero yaw rate. The source limiter bounds each
  wheel to 1.0 m/s and 0.50 m/s². Detect actual speed within 0.01 m/s of target
  for 0.2 s, hold another 1 s, then request zero and record 2 s after stopping.
- Lateral: request 0.75 m/s and 0.80 rad/s. Wheel targets are 0.53/0.97 m/s;
  shared wheel increment limiting preserves their ratio during ramps.
  Detect actual velocities within 2% of targets for 0.5 s, then integrate
  measured unwrapped yaw until the lap covers at least 2π.
- If lateral target tracking has not settled within 10 s, explicitly log that
  failure and still record a diagnostic full lap under constant commands.
  `lap_start` exists for that window; `steady_start` is absent unless the
  measured target condition was met. The entire lap must stay within the 2%
  tolerances to set `steady_lap_verified=true`. Never relabel a failed lap as
  a steady target lap merely because its total yaw exceeds 2π.
- Stop detection requires actual forward speed/yaw rate below 0.005 m/s and
  0.005 rad/s for 0.5 s, with limiter wheel commands already zero.

`COMPLETE` indicates acquisition and motion acceptance succeeded.
`MOTION_REQUIREMENTS_NOT_MET` retains complete recorded data and figures but
identifies unmet target conditions. Startup, missing data, or timeout failures
produce `INCOMPLETE` and a nonzero exit. Raw data and logs are saved on failures.

## Measurement and interpretation

`ground_truth.csv` preserves positions, all quaternion components, and raw
plugin body twists. Reported forward/lateral speed comes from central
finite differences of world positions rotated into the body frame. Yaw rate
comes from differentiated unwrapped pose yaw. This avoids silently relying
on the plugin's internal velocity averaging. `wheel_odom.csv` separately
preserves DiffDrive output for diagnosing command-to-body differences.

Longitudinal acceleration is differentiated forward velocity. Raw maxima are
primary; a local five-sample linear velocity slope is stored separately
(0.08 s between endpoints at 50 Hz). Endpoint derivatives are one-sided;
measurement windows exclude initial settling. Pose gaps over 0.041 s and
non-monotonic stamps are rejected. Commands are joined causally, never from
a future timestamp. Roll/pitch change subtracts the median stationary baseline.

The lap radius is a least-squares fit to the measured XY path; radial RMSE,
velocity ranges, standard deviations, yaw sweep and target errors accompany it.
`abs(vω)` is the requested kinematic lateral metric, not measured contact force.
If target tracking fails, the lap fit still describes the actual trajectory.

Only body pose is used for overturn observations (recorded absolute roll/pitch
below π/4 plus final stationarity are explicitly checked). Individual wheel
lift/load and suspension compression remain `UNVERIFIED`. Rigid spherical
casters can produce attitudes near numerical precision; such small angles do
not establish the behavior of a compliant real robot. No critical-threshold
search, payload shift, slope, or uneven-floor trial is performed here.

## Outputs

Each scenario saves `robot.urdf`, `world.sdf`, `conversion.log`, raw
`ground_truth.csv`, `wheel_odom.csv`, `commands.csv`, derived `measurements.csv`,
`metadata.json`, `events.json`, `summary.json`, `run_log.txt`, and `server.log`.
Metadata includes commit, working-tree state, source/generated-world hashes,
model parameters, partition, versions, clocks, acceptance tolerances and warnings.
`run_log.txt` records phase timestamps, final metrics and unmet conditions;
`server.log` is raw Gazebo stdout/stderr at verbosity 4.

The parent run directory contains `summary.csv`, `summary.json`, `RESULTS.md`,
and two figures exported as 300 dpi PNG and vector PDF for Word. Generated
results remain in ignored `benchmark/`; the reusable scripts are versioned.

## Lateral-only 200 rpm shaft-speed trial

```bash
source /opt/ros/jazzy/setup.bash
python3 scripts/mechanical_validation/run_test.py --scenario lateral \
  --outer-wheel-rpm 200 --output benchmark/mechanical/<new_lateral_run>
```

This opt-in profile requests body forward speed 1.0 m/s and computes the
wheel bound as `2*pi*rpm/60*0.075`, then yaw rate as
`2*(wheel_bound-1.0)/0.55`. At 200 rpm the bound is 1.570796327 m/s,
the yaw target is 2.075623007 rad/s and the inner wheel target is
0.429203673 m/s. Acceleration remains 0.50 m/s² per wheel. Source Gazebo,
Nav2, physical inertia/contact settings and the longitudinal profile stay unchanged.

The raw Gazebo `/joint_states` Model message provides joint position and
velocity in `joint_states.csv`. Existing `measurements.csv` columns retain
their names; commanded rpm, measured joint rad/s and measured joint rpm
are appended. Joint joins are causal and samples older than 0.008 s become
NaN, with lap coverage reported explicitly. Missing joint data never counts
as a measured 200 rpm result. Command attainment, body tracking within 2%
throughout the lap and complete measured yaw sweep are separate checks.

For this faster-turning profile only, the online phase detector uses a
0.04 s pose window instead of 0.20 s to reduce chord-projection bias. Final
metrics still use the same pose derivatives as the previous run.

`figure2_lateral.png/.pdf` shows the actual path, abs(v*omega), and roll.
`wheel_and_body_tracking.png/.pdf` shows body commands/measurements and joint
speeds. `summary.csv`, `summary.json` and `RESULTS.md` accompany them.

```bash
python3 scripts/mechanical_validation/plot_lateral.py \
  --input benchmark/mechanical/<new_lateral_run>
```

The 200 rpm profile runs the server continuously at configured RTF=1 and
updates commands on new 50 Hz pose simulation timestamps. This avoids paused
JointStatePublisher traffic interfering with synchronous world-control service
requests. This changes observation/scheduling only, not mass, contacts, physics
step or wheel acceleration. The original profiles keep synchronous stepping.

To calibrate circular motion independently of the production configuration:

```bash
python3 scripts/mechanical_validation/run_test.py --scenario lateral \
  --outer-wheel-rpm 200 --effective-track 0.50 \
  --output benchmark/mechanical/<new_track050_run>
```

The override changes only DiffDrive in the generated trial SDF and the trial
WheelLimiter. It does not move wheel joints or modify the source Xacro/Nav2.
The source URDF snapshot retains its original plugin value; world.sdf and
metadata.json record the effective override actually used. With outer speed
200 rpm and v=1.0 m/s, a 0.50 m track gives omega=2.283185307 rad/s. Wheel
speed targets stay identical to the 0.55 m trial; the body yaw target changes.

### Pivot about the inner wheel

```bash
python3 scripts/mechanical_validation/run_test.py --scenario lateral \
  --pivot --outer-wheel-rpm 200 --effective-track 0.50 \
  --output benchmark/mechanical/pivot_0_200rpm
```

The left wheel receives zero rpm throughout. The right wheel ramps at
0.50 m/s² to 200 rpm. The lap starts after both measured shaft speeds stay
within 0.1 rpm of their targets for 0.5 simulation seconds. Braking starts
at the first pose sample covering at least 360° of accumulated yaw.
`pivot_lap_verified` checks wheel tracking and lap completion. The separate
2% body tracking check reports deviations from ideal differential kinematics.
