# AMCL kidnapped-recovery workflow

The dedicated [run_kidnapped.py](../scripts/navigation_validation/run_kidnapped.py)
runner performs bounded rotation after an operator moves the whole robot.
Its [policy](../scripts/navigation_validation/kidnapped_policy.py) uses robot
observations only. Ground truth is reserved for independent final evaluation.
The runner cancels active navigation goals and ends with a stopped robot
under the recovery gate. See the [architecture guide](ARCHITECTURE.md#optional-automatic-relocalization)
for the optional runtime supervisor that can retain a delivery goal.

## Launch profile and sequence

Terminal 1, from the workspace root with Jazzy and the overlay sourced:

```bash
ros2 launch "$PWD/scripts/navigation_validation/unified.launch.py" kidnapped_profile:=true
```

Terminal 2, with the same environment:

```bash
python3 scripts/navigation_validation/run_kidnapped.py --rotation-clearance-confirmed
```

Only provide the clearance flag after checking the full swept region.
The runner takes the recovery gate, requests navigation cancellation, and
confirms the robot has stopped. After `GATE HELD`, pause Gazebo, move the whole
`amr_robot` model to a clear position with correct height, resume, and enter
`k`. Do not move individual links or inject `/initialpose` after kidnapping.
Global localization is initialized uniformly through AMCL's native service.

Both standard navigation and the benchmark use 500–3000 AMCL particles.
The benchmark explicitly sets these bounds and disables direct IMU yaw
fusion in the EKF. Other AMCL settings come from the base Nav2 YAML.

## Command ownership and budgets

The benchmark runtime forwards either navigation or recovery commands to the
wheel limiter. Recovery commands rotate at 0.2 rad/s; autonomous translation
is not part of this policy. The runner checks command/map publisher ownership,
frame identity, scan freshness, and the runtime map.

| Setting | Default |
|---|---:|
| Recovery simulation-time budget | 120 s |
| Wall-time guard during recovery | 2 × configured timeout |
| Total accumulated EKF rotation budget | 4 pi rad (2 turns, both directions counted) |
| Additional reseeds after initial initialization | At most 1 |
| Minimum observed rotation per attempt before hold/convergence | pi rad |
| Candidate observation span before hold | 2 s |
| Maximum candidate hold / retry cooldown | 8 / 5 s |
| Commanded rotation speed | 0.2 rad/s |
| Safe-scan minimum finite rays / consecutive scans | 60 / 3 |
| Required clearance about `base_footprint` | 0.575 m |

Missing or unsafe scans command zero and reset convergence evidence, not an
immediate reseed. Valid safety scans with missing localization evidence allow
rotation to obtain new updates. Clock rollback aborts recovery; clock stalls,
invalid experiment inputs, interruption, and failed stop confirmation produce
incomplete sessions.

## Internal convergence

Fresh/coherent AMCL pose, particle cloud, scan, and timestamped TF evidence must
meet all these conditions for a default 5 s history with at least 5 observations:

| Evidence | Criterion |
|---|---|
| AMCL X/Y standard deviation | Each ≤0.25 m |
| AMCL yaw standard deviation | ≤10° |
| Particle hypothesis mass | ≥0.90 within 0.5 m and 15° of the estimate |
| Scan endpoint agreement | ≥0.70 within 0.20 m of occupied map cells |
| `map → odom` variation from window reference | ≤0.10 m and ≤5° |
| Observed turn in the current attempt | ≥pi rad |

Scan endpoints are subsampled every third valid ray. Unknown/out-of-map
endpoints count as nonmatches. This diagnostic is not AMCL's likelihood
function. Particle mass is not effective sample size or proof of correct pose.

A promising candidate triggers a confirmed stationary hold with no-motion
updates every 0.5 simulation seconds. During this bounded hold, a cached cloud
can be retained for up to 8 s while fresh AMCL/scans and stable TF are checked.
Evidence degradation lasting 1.5 s or an 8 s candidate timeout resumes rotation.
An improving hypothesis is not discarded merely because a full turn has elapsed.

Reseeding requires at least 20 s in the attempt and either persistent degraded
fit without progress after at least pi/2 rotation, or a full 2*pi observation
turn with poor evidence for 3 s. Stagnation uses an 8 s window and a diagnostic
quality improvement of 0.08. Total time/angle budgets are retained across attempts.
See `Policy.decide` for the exact transition order.

## Independent post-stop validation

`INTERNAL_CONVERGED` ends recovery motion; it does not itself mean success.
After a confirmed stop, the runner collects a **new stationary** AMCL window
with at least 5 distinct samples spanning the configured hold (default 5 s),
with maximum sample gaps of 1.5 s. GT is interpolated at AMCL timestamps with
a maximum bracketing gap of 0.10 s and no extrapolation across discontinuities.
The fixed world-to-map survey must validate against the input hashes.

Every evaluated sample must satisfy both strict inequalities:

```text
position_error < 0.05 m
abs(wrapped_yaw_error) < 5 degrees
```

Internal covariance, map-to-odom stability, Nav2 goal tolerance, and this
independent accuracy test are different quantities. Registration uncertainty
contributes to measured error and is not subtracted to improve a result.

| Final status | Meaning |
|---|---|
| `SUCCESS` | Internal convergence and a complete accurate post-stop window |
| `FAILURE` | Time/rotation budget exhausted, clock rollback, or complete evaluation exceeds an accuracy limit |
| `UNVERIFIED` | Missing survey, GT compatibility, or sufficient post-stop coverage |
| `INCOMPLETE` | Interruption, invalid data/ownership, clock stall, or stop failure |

The runner retains recovery ownership with zero commands after ending. Start
a fresh unified navigation session before returning to ordinary navigation.
Use Ctrl+C during a run; `q` + Enter also exits before the kidnapping marker.

## Outputs and legacy mode

New runs create `benchmark/kidnapped/run_*/` with raw bag/TXT, events,
`recovery_observations.txt`, `recovery_validation.txt`, runtime snapshots,
`metadata.json`, and `summary.txt`. Controller-decision time, confirmed-stop
time, and independent-evaluation time are separate fields.

The legacy `run_benchmark.py kidnapped` mode is still implemented. It uses
stability/covariance convergence and checks a historical window around that
point at **≤0.25 m / ≤10°**. It does not provide the dedicated runner's new
stationary 0.05 m / 5° validation window. Do not compare the two status labels
without recording which entry point and criteria were used.

Regression checks are included in the navigation-validation unittest suite.
The separate mock runtime probe is documented in [scripts/README.md](../scripts/README.md).
