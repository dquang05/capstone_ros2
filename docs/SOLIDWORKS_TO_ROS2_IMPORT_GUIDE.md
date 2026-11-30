# CAD assets and robot-description maintenance

The repository already contains an integrated robot description. This guide
explains how to maintain it when replacing CAD exports; it is not a request
to create another package or replace the current coordinate conventions.

## Asset ownership

The STL meshes are original designs by the project author, quangtran, and are
included under the [MIT License](../LICENSE). See
[licensing notices](../THIRD_PARTY_NOTICES.md) before importing other assets.

- [meshes/visual](../src/amr_description/meshes/visual/): CAD-derived STL appearance.
- [amr.urdf.xacro](../src/amr_description/urdf/amr.urdf.xacro): active model composition.
- [properties.xacro](../src/amr_description/urdf/properties.xacro): dimensions, masses,
  offsets, and drive calibration.
- [macros_inertia.xacro](../src/amr_description/urdf/macros_inertia.xacro): analytical
  box, cylinder, and sphere inertia helpers.
- Link-specific Xacro files: visual origins, collision shapes, joints, and sensors.

`model.sdf` is an empty legacy descriptor. The Gazebo launch expands Xacro
and spawns its robot description; editing that SDF does not update the active robot.

## Export and placement

Export each rigid component separately. Preserve asset filenames unless
updating all references and the package installer. Check mesh dimensions and
unit conversion explicitly; STL coordinates do not carry a reliable unit label.
The existing model uses SI units, visual placement offsets, and primitive
collisions rather than importing a detailed CAD mesh as collision geometry.

Keep `base_footprint` at the nominal ground reference and `base_link` at the
wheel axle, 0.075 m above it. In the robot frame, X points forward, Y left,
and Z up. Joint transforms define the mechanical placement; visual origins
only position appearance within each link.

## Current modeling conventions

| Feature | Implementation |
|---|---|
| Drive wheels | Continuous joints at Y=±0.250 m; radius 0.075 m, width 0.050 m |
| Drive calibration | 0.50 m geometric track ×1.10 gives 0.55 m effective track |
| Casters | Four fixed-joint, frictionless spheres of radius 0.025 m |
| Chassis/housing | 0.60 × 0.60 m base envelope with primitive collisions |
| LiDAR | Front `laser_frame`, forward 150° field of view |
| IMU | Fixed `imu_link`, centered in XY |

Do not move wheel joints to reproduce the effective calibrated track.
A true swivel caster, suspension, or modified sensor window would be a modeling
change requiring separate implementation and validation.

## Inertia and collision review

Use the mass and dimensions of each link with its inertia macro. Verify the
inertial origin and orientation, not only the diagonal values. Summed model
mass is currently 65.0 kg; it is not a payload or load-capacity specification.

Keep collisions simple and inspect clearance around windows, trays, wheels,
and the floor. CAD appearance need not match every collision detail. Contact
and friction behavior depends on the active physics backend, so avoid deriving
runtime performance solely from URDF stiffness/damping tags.

## Verification workflow

From the workspace root:

```bash
source /opt/ros/jazzy/setup.bash
colcon build --base-paths src --symlink-install --packages-select amr_description amr_gazebo
source install/setup.bash
mkdir -p report/model_checks
xacro src/amr_description/urdf/amr.urdf.xacro > report/model_checks/amr.urdf
check_urdf report/model_checks/amr.urdf
ros2 launch amr_description display.launch.py
```

After geometry changes, recheck the [motion-limit](MOTION_LIMITS.md) assumptions,
[wheel calibration](WHEEL_TRACK_VALIDATION.md), sensor mounting, costmap footprint,
and map survey. Register new visual files in `setup.py` when the installation
pattern does not already include them. Record evidence using a new output
folder rather than overwriting shipped maps or earlier experiments.
