# Manual head pitch on the G1

If your G1/EDU head is in the stock position, keep the default `neck_pitch` of `0.0`. No extra command is needed.

If you tilt the head by hand, set `neck_pitch` to the observed angle in radians. This keeps the head in RViz, its collision geometry in MoveIt, and the D435 and Mid-360 frames aligned. The setting updates the model only. There is no neck motor command or encoder feedback.

See the [Unitree manual](https://marketing.unitree.com/article/en/G1/User_Manual.html) for the head sensors and [BrainCo's integration notes](https://github.com/BrainCoTech/unitree-g1-brainco-hand/blob/main/tutorials/README_01_pre_setup_en.md#securing-the-head-camera) for the passive joint. The [two-axis G1+](https://github.com/unitreerobotics/unitree_ros/blob/42af0795621533717003885bdcbe1c88266a1ce4/robots/g1_description/README.md#g1-31-dof) uses a different assembly.

## Try the fake robot

These RViz views use the Inspire DFQ demo with `torso_link` fixed. The axes at the pivot, D435 and Mid-360 rotate together while the collar stays on the torso.

| Looking up (−0.60 rad) | Stock pose (0.00 rad) | Looking down (+0.10 rad) |
| --- | --- | --- |
| [![Head tilted up in RViz](images/neck-up.png)](images/neck-up.png) | [![Stock head pose in RViz](images/neck-zero.png)](images/neck-zero.png) | [![Head tilted down in RViz](images/neck-down.png)](images/neck-down.png) |

After [building the workspace](../README.md#setup), source `install/setup.bash` and use the same isolated ROS domain in both shells. Pick an unused domain.

```bash
export ROS_DOMAIN_ID=87 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
cal="$HOME/.config/g1_ros/neck.yaml"
mkdir -p "$(dirname "$cal")"
cp -n "$(ros2 pkg prefix --share g1_hardware)/config/neck.yaml" "$cal"
ros2 launch g1_moveit_config demo.launch.py hand_type:=inspire_dfq neck_config:="$cal"
```

In the second shell, change the angle while viewing the MoveIt scene. Use `torso_link` as RViz's fixed frame. Add Axes for `neck_moving_link` (same orientation as `head_link`), `d435_link` and `mid360_link`.

```bash
export ROS_DOMAIN_ID=87 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
ros2 param set /g1_neck_model neck_pitch 0.10
ros2 param get /g1_neck_model neck_pitch
ros2 run tf2_ros tf2_echo torso_link d435_link
# Stop each echo with Ctrl+C. Compare against 0.0 and -0.60 rad.
ros2 param set /g1_neck_model neck_pitch -0.60
ros2 run tf2_ros tf2_echo head_link d435_link
ros2 run tf2_ros tf2_echo torso_link livox_frame
```

Only transforms relative to the torso should change. Sensor poses relative to the head stay constant. The examples exercise the model only. To persist a change, put the result of `ros2 param get --hide-type /g1_neck_model neck_pitch` in the existing `neck_pitch` field of the private YAML and restart with the same file. A dump of the node alone omits the structural calibration.

## Calibration

`neck_config` is a launch argument containing the absolute path to [neck.yaml](../g1_hardware/config/neck.yaml). Keep the YAML hierarchy and use doubles throughout. Pass the same file to the chosen entry point (`g1_bringup.launch.py`, `hardware.launch.py` or `demo.launch.py`). For separate RSP and MoveIt launches, pass it to both. Use one stack per robot. With a simulated clock, set `use_sim_time:=true` throughout and supply `/clock`.

| YAML entry | Default | Meaning and when it applies |
| --- | --- | --- |
| `neck_pitch` | `0.0` rad | Initial and live ROS parameter. Zero is the stock URDF pose. Positive rotation about +Y points +X down. ±π/4 is a software input guard. Physical stops are unknown. |
| `neck_pivot_xyz.rev_1_0` | `[0.0, 0.0, 0.31]` m | Estimated point on the hinge axis in `torso_link` for DFQ, FTP and rev 1.0. Restart. |
| `neck_pivot_xyz.original` | `[0.0, 0.0, 0.30]` m | Legacy no-hand and with-hand models place the same mesh 0.010 m lower. Restart. |
| `neck_axis` | `[0.0, 1.0, 0.0]` | Unit vector in the torso-aligned neck base, inferred from lateral pitch. Restart. |
| `head_offset_xyz` | `[0.0, 0.0, 0.0]` m | Additive translation of the moving head mount in `neck_moving_link`. Zero preserves the original placement. Restart. |

Two side-view pairs of a manually tilted G1 gave roughly −0.60 rad of relative rotation. Registering moving landmarks against a fixed collar feature and scaling to the stock silhouette put the axis near x = 0, z = 0.31 m in the rev 1.0 torso. This is a starting estimate subject to perspective and pose error. For accurate calibration, measure the hinge line relative to a known torso datum and measure pitch relative to the stock pose. Check clearance again after changing the geometry.

## Model and TF ownership

The original [description package](https://github.com/mqcmd196/unitree_ros/tree/7518fdd86de309ae67ba336717740d58d5cc7d85/robots/g1_description) fixes the head, D435 and Mid-360 independently to the torso. During the build, [prepare_neck.py](../g1_hardware/scripts/prepare_neck.py) adapts these plain URDFs into the build tree. The real and fake xacros include the generated files and [one neck macro](../g1_hardware/config/neck.xacro). Rebuild after updating the dependency. Editing a private calibration only requires a restart.

```text
torso_link
├── imu_in_torso, logo_link, shoulders and arms (unchanged)
└── neck_base_link                   fixed collar at p
    └── neck_moving_link             passive neck_pitch_joint
        └── head_link                moving shell and chin
            ├── d435_link            RealSense owns its internal and optical TFs
            └── mid360_link
                └── livox_frame      original fixed X flip
```

For the stock torso-aligned head origin `h`, pivot `p` and correction `d`,
`T_torso_head(q) = Trans(p) Rot(axis,q) Trans(h - p + d)`.
The collar mesh stays at `p + (h - p) = h`. Each fixed sensor mount is `inverse(T_torso_head_stock) T_torso_sensor_stock`. Preserve the dependency's mount rotations. Do not apply pitch again to optical or LiDAR data. External calibrations saved relative to the torso must be expressed in `head_link` at their known calibration pitch before reuse.

In the demo and hardware launch, the neck node publishes one partial `JointState` on receipt of body feedback, at up to 20 Hz on ROS time. If the joint state broadcaster stops, neck updates stop with it. The standalone `rsp.launch.py` uses a 20 Hz timer because it has no controller. [robot_state_publisher](https://index.ros.org/p/robot_state_publisher/#jazzy) owns the URDF edges. MoveIt monitors the joint as passive and it has no controller interface. SONIC keeps the torso and wrist targets. The independent MJCF and learned policy are unchanged.

## Mesh provenance and regeneration

Both visual and collision use the same split. The original aggregate inertia remains on `head_link` once. The new frames have no separate masses. This approximation is for kinematics and collision checking. The bearing surface and mass distribution have not been measured.

[Unitree head_link.STL](https://github.com/mqcmd196/unitree_ros/blob/7518fdd86de309ae67ba336717740d58d5cc7d85/robots/g1_description/meshes/head_link.STL) and its two derivatives are covered by the [Unitree BSD 3-Clause license](../g1_hardware/meshes/LICENSE). Both STLs retain metre units, original vertices and local origin. An approximate 0.039 m radius arc about the nominal hinge splits the flared collar from the moving shell and minimizes overlap when tilted back. No additional camera meshes are required. Blender 4.0.2 is only needed to regenerate the checked-in STLs. Run from the repository root with the description package sourced.

```bash
blender -b --factory-startup --python-exit-code 1 \
  -P g1_hardware/scripts/split_neck.py -- \
  "$(ros2 pkg prefix --share g1_description)/meshes/head_link.STL"
git diff -- g1_hardware/meshes
```
