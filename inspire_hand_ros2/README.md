# Inspire Hand ROS 2

ROS 2 Jazzy driver for one physical Inspire RH56DFX hand per serial port (default 115200 baud, device ID 1). The driver exposes six actuated joints in radians through ros2_control.

## Build

Place this directory under a colcon workspace's `src` directory. From the workspace root:

```bash
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src/inspire_hand_ros2 --ignore-src -r -y
colcon build --symlink-install --packages-up-to inspire_hand_driver
source install/setup.bash
```

## Run one hand

Stop any process using the serial port and make sure the user running the launch
command has read/write access to that port. Then run:

```bash
ros2 launch inspire_hand_driver rh56dfx.launch.py device:=/dev/ttyUSB0 side:=right
```

For a fixed device name instead of `/dev/ttyUSB0`, see [USB device naming](#usb-device-naming).

If your hand uses a different baud rate or device ID, add launch arguments such as
`baudrate:=57600 hand_id:=2` to match it. See [Serial settings](#serial-settings)
for supported values and how to change the hand's settings.

Add `use_rviz:=true` to view the selected hand and its measured motion in RViz.
The standalone model comes from [inspire_hand_description](inspire_hand_description/NOTICE.md).
TF topics are scoped to the hand namespace. Frame and joint names start with `L_` for a left hand and `R_` for a right hand.

Use `side:=left` for a left hand and replace `R_` with `L_` in the trajectory below. To run two standalone hands, launch each with its own `device` and `namespace` (default `inspire_hand`).

In another terminal, open the hand over two seconds and read its measured positions:

```bash
ros2 action send_goal /inspire_hand/position_joint_trajectory_controller/follow_joint_trajectory \
  control_msgs/action/FollowJointTrajectory '{
    trajectory: {
      joint_names: [R_pinky_proximal_joint, R_ring_proximal_joint, R_middle_proximal_joint,
                    R_index_proximal_joint, R_thumb_proximal_pitch_joint, R_thumb_proximal_yaw_joint],
      points: [{positions: [0, 0, 0, 0, 0, 0], time_from_start: {sec: 2}}]
    }
  }'
ros2 topic echo --once /inspire_hand/joint_states
```

To move the hand with sliders instead, run the rqt plugin (install
`ros-jazzy-rqt-joint-trajectory-controller` if needed):

```bash
ros2 run rqt_joint_trajectory_controller rqt_joint_trajectory_controller \
  --ros-args -r robot_description:=/inspire_hand/robot_description
```

Replace `/inspire_hand` with your hand's namespace if you changed it. In rqt, select
`/inspire_hand/controller_manager` (or the manager in your hand's namespace) and
`position_joint_trajectory_controller`, then enable the sliders.

The driver clears errors once on activation and starts from measured joint positions.
When you stop `rh56dfx.launch.py` with Ctrl-C, the driver first commands all six axes
open to help prevent the fingers from colliding as they close. After the hand
acknowledges the open command, the driver waits 0.8 s and sends the closing pose.
It does not wait for the closing motion to finish. SIGKILL and power loss cannot
run this sequence. To skip both movements, launch with
`close_hand_on_deactivate:=false`.

If the USB hand is missing or unplugged, the standalone launch restarts the
controller manager after 3 s and loads fresh controllers. Previous trajectories
are not resumed. Set `exit_on_disconnect:=false` to keep the driver running
instead. In that mode, stop any active trajectory
and reactivate the hand hardware or relaunch after reconnecting USB.

## Fingertip forces

Set the closing force thresholds and read the index finger's estimated fingertip force:

```bash
hand=/inspire_hand
ros2 action send_goal "$hand/set_force" inspire_hand_interfaces/action/SetForce \
  '{thresholds: [1.0, 1.0, 1.0, 1.0, 1.0, 1.0]}'
ros2 topic echo "$hand/index/wrench" --qos-reliability best_effort
```

**Closing force thresholds.** A closing force threshold is the amount of force
at which a finger stops closing when it grips an object. Use the `set_force`
action to change the thresholds.
The six values are in newtons (0 to 9.80665 N), in order: pinky, ring, middle,
index, thumb bend, thumb rotation. A successful
result means the hand acknowledged the write, not that it reached the specified
force. To restore the default thresholds, use
`thresholds: [4.903, 4.903, 4.903, 4.903, 4.903, 2.540]`.

**Fingertip force estimates.** Estimates of the forces acting on the fingers
are based on readings from the hand's actuator-side force sensors, not direct
measurements at the fingertips.
Each successful serial sampling cycle publishes six `geometry_msgs/msg/WrenchStamped`
samples with the same timestamp on `$hand/{pinky,ring,middle,index,thumb,thumb_rotation}/wrench`.
Each finger has a fixed pad frame on the contact side of its distal mesh
(for example, `L_index_pad` or `R_index_pad`). Positive sensor readings are
published along the inward pad normal (-Z), except on `thumb_rotation/wrench`,
where they are published along the thumb pad's negative tangent (-X),
corresponding to a load toward decreasing thumb yaw. These axes are conventions,
not measured force directions.
All other force and torque components are set to zero because they are not measured.

The [RH56 manual](https://en.inspire-robots.com/wp-content/uploads/2026/09/INSPIRE-ROBOTS-THE-DEXTEROUS-HAND-RH56-SERIES-USER-MANUAL.pdf)
suggests that both the force thresholds and the published force estimates are
intended to represent force at the fingertip. It also notes that gripping force
depends on where the finger makes contact.
The experiments by [Tan et al.](https://arxiv.org/abs/2603.08988) suggest treating
the published wrench values as approximate force readings rather than calibrated
contact forces. They also report that force can overshoot the configured
threshold at higher closing speeds, so the threshold should not be treated as a
guaranteed upper limit.

## Hand maintenance

If a joint stops responding to commands, first check the communication light on the affected hand's USB adapter.

1. If the light does not show normal activity, stop the current trajectory, make sure the USB adapter is firmly plugged in, and restart the launch.
2. If the light still does not show normal activity, stop the launch, unplug and reconnect the USB adapter, then start the launch again and recheck the light.

If the light shows normal activity but the joint still does not move, stop the current trajectory and clear the hand's errors. Set `hand` to the affected driver's namespace.

```bash
hand=/inspire_hand
ros2 action send_goal "$hand/clear_error" inspire_hand_interfaces/action/HandMaintenance '{}'
```

Retry the motion. If the joint still does not respond, stop trajectories again and calibrate the force sensors. The fingers move during calibration. Remove any grasped object and keep all fingers unloaded and clear of contact throughout the operation.

```bash
ros2 action send_goal "$hand/calibrate" inspire_hand_interfaces/action/HandMaintenance '{}'
```

Wait for the action to report success before retrying the motion.

## USB device naming

Run this on the host with the adapter attached and the ROS 2 environment sourced:

```bash
udevadm info --name=/dev/ttyUSB0 --attribute-walk
ros2 run inspire_hand_driver setup_inspire_udev 1-2.2.3 inspire_hand 1a86 7523
```

Copy `KERNELS`, `ATTRS{idVendor}`, and `ATTRS{idProduct}` from the same USB
adapter parent block. The example uses a CH340 adapter and creates
`/dev/inspire_hand`; pass it as `device:=/dev/inspire_hand` at launch.
The name follows the USB port and hub path. Rerun the script if that path or
the adapter's USB IDs change. The rule sets the matching serial device to
`0666`, allowing any local user to read and write it.

## Serial settings

Set `baudrate` and `hand_id` on launch to match the connected hand. Supported rates are 115200, 57600 and 19200 baud, and IDs range from 1 to 254.

To change the hand itself, stop the driver or DDS bridge and connect one hand to the port. Pass its **current** connection settings and either or both new values. With no new values the command only reads the settings.

```bash
ros2 run inspire_hand_driver configure_rh56dfx --device /dev/ttyUSB0 \
  --baudrate 115200 --hand-id 1 --new-baudrate 57600 --new-hand-id 2
```

The new ID takes effect immediately. The tool saves the hand's current parameters to flash and waits for confirmation. Power-cycle the hand after a baud rate change, then check and launch with the new settings:

```bash
ros2 run inspire_hand_driver configure_rh56dfx --device /dev/ttyUSB0 --baudrate 57600 --hand-id 2
ros2 launch inspire_hand_driver rh56dfx.launch.py device:=/dev/ttyUSB0 baudrate:=57600 hand_id:=2
```

See the [RH56 manual, sections 2.4 and 3](https://inspire-robots.com/d/file/p/2023/11-17/%E5%9B%A0%E6%97%B6%E6%9C%BA%E5%99%A8%E4%BA%BA%E4%BB%BF%E4%BA%BA%E4%BA%94%E6%8C%87%E7%81%B5%E5%B7%A7%E6%89%8B--RH56%E7%94%A8%E6%88%B7%E6%89%8B%E5%86%8CV1.09cn%20.pdf) for the serial register definitions.
