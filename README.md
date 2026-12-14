# The ROS driver for Unitree Robotics G1 Humanoid

## Setup

Please install ROS 2 and some development tools like rosdep, vcs2l at first.

Then build the packages.

```shell
source /opt/ros/<ROS DISTRO>/setup.bash
mkdir -p <colcon workspace>/src
cd <colcon workspace>/src
wget https://raw.githubusercontent.com/jsk-ros-pkg/g1_ros/refs/heads/master/jazzy.repos.yaml -O- | vcs import
sudo apt update && rosdep update && rosdep install -iqry --from-paths .
cd ..
colcon build --symlink-install --packages-up-to g1_bringup
```

## Execute

Please connect your computer to the robot following [official instruction](https://support.unitree.com/home/en/G1_developer/quick_development#heading-7). Please check the network interface name.

Then launch the nodes.

```shell
source <colcon workspace>/install/setup.bash
export FASTDDS_BUILTIN_TRANSPORTS=LARGE_DATA # This requires for publishing/subscribing large data like PointCloud
ros2 launch g1_bringup g1_bringup.launch.py network_interface:=<network interface name> use_d435i:=true # if you want to use d435i on the G1
```

To activate the upper-body controller:

```shell
ros2 control set_controller_state upper_body_controller active
```

### Inspire RH56DFX hands

The G1 bringup above can also control Inspire RH56DFX hands once their USB device names are configured.

#### Preparation

On the host connected to the hands' USB serial adapters, [find the adapters' `KERNELS` values](inspire_hand_ros2/README.md#usb-device-naming)
and run this from the `g1_ros` checkout, with the right-hand path first:

```shell
./etc/udev/setup_g1_udev_for_unique_device_names.sh 1-2.2.3 1-2.2.4
```

This configures `/dev/inspire_right` and `/dev/inspire_left`.
The two-argument form assumes CH340 adapters (`1a86:7523`). For other adapters,
append the USB IDs in this order: right `idVendor`, right `idProduct`,
left `idVendor`, left `idProduct`.

#### Execution

By default, the driver communicates directly with the hands over USB serial. On the computer connected to the hand adapters, stop any running [DDS bridge](#dds-bridge) to release the ports, then run the G1 launch command from above with `hand_type:=inspire_dfq`:

```shell
ros2 launch g1_bringup g1_bringup.launch.py network_interface:=<network interface name> hand_type:=inspire_dfq
```

For a hand with custom serial settings, add e.g. `inspire_right_baudrate:=57600 inspire_right_hand_id:=2` (use `inspire_left_baudrate` and `inspire_left_hand_id` for the left hand).

In another terminal, run the hand motion demo:

```shell
ros2 run g1_bringup inspire_dfx_hand_open_close_demo --ros-args -p hand:=both
```

To change the closing force thresholds or view fingertip force estimates during direct serial control, see [fingertip forces](inspire_hand_ros2/README.md#fingertip-forces). Use `/right_hand` or `/left_hand` for the hand you want to control or monitor.

If a hand joint stops responding to motion commands during direct serial control, follow the [hand maintenance procedure](inspire_hand_ros2/README.md#hand-maintenance). Use `/right_hand` or `/left_hand` for the affected hand.

When the hand hardware is deactivated (for example, by stopping `g1_bringup.launch.py`
with Ctrl-C), the driver commands the hands to close.
Add `close_hand_on_deactivate:=false` to skip the closing command.

#### DDS bridge

`inspire_g1` connects the hand USB adapters to Unitree DDS. To use it, start it on the robot in a separate terminal and leave it running:

```shell
ssh unitree@192.168.123.164
cd ~/dfx_inspire_service/build
sudo ./inspire_g1 -k -u
```

`-u` selects `/dev/inspire_left` and `/dev/inspire_right`, configured above.
`-k` skips any hand whose port cannot be opened. See the
[bridge setup instructions](https://github.com/pazeshun/dfx_inspire_service/tree/pazeshun-devel) for the build.

Then add `inspire_transport:=dds` to the hand bringup command above.

## Motor temperatures

Hardware bringup publishes G1 motor temperatures at 1 Hz as `sensor_msgs/msg/Temperature`
(degrees Celsius), including while SONIC controls the robot. Per-joint topics are
`/motor_temperatures/<joint_name>/casing` and `/motor_temperatures/<joint_name>/winding`.
The readings use the joint's child TF frame and are stamped on receipt of `rt/lowstate`.
Publication stops when no new state arrives; Inspire hand motors are not included.

```shell
ros2 topic echo /motor_temperatures/left_knee_joint/winding
```

Both RViz configurations include **Winding Temperature** and **Casing Temperature**,
disabled by default. Enable either display to show motor temperatures as colored points
at their TF positions.

## Audio playback and TTS

```shell
# Speak English using Unitree TTS (volume: 0.0–1.0).
ros2 topic pub --once /robotsound sound_play_msgs/msg/SoundRequest "{sound: -3, command: 1, volume: 1.0, arg: 'Hello from G1'}"

# Play a WAV/OGG/MP3 file on the driver host.
ros2 topic pub --once /robotsound sound_play_msgs/msg/SoundRequest "{sound: -2, command: 1, volume: 1.0, arg: '/absolute/path/audio.wav'}"

# Send a 16000 Hz mono 16-bit PCM WAV from another computer.
ros2 run g1_hardware play_audio.py audio.wav
```

## Microphone

USB microphone capture is a temporary workaround for [unitreerobotics/unitree_sdk2_python#143](https://github.com/unitreerobotics/unitree_sdk2_python/issues/143), where the Unitree SDK's built-in microphone stream on G1 PC2 returns only zeros. The launch file below captures the USB microphone directly via ALSA; `ros-usb-microphone.service` runs it in a separate container with ALSA access. Once that issue is fixed and the built-in microphone receiver delivers real audio, this USB capture and service will no longer be needed.

```shell
ros2 launch g1_hardware usb_microphone.launch.py
# Pick the device explicitly (see `arecord -L`)
ros2 launch g1_hardware usb_microphone.launch.py device:=plughw:CARD=<card name>,DEV=0
```

## gear_sonic (SONIC) locomotion

`g1_hardware` provides `gear_sonic_interface`, a bridge that sends locomotion, VR 3-point upper-body and SMPL-motion commands to the [GR00T-WholeBodyControl](https://github.com/NVlabs/GR00T-WholeBodyControl) (SONIC) deploy stack over ZMQ, and `gear_sonic_controller`, a `FollowJointTrajectory` action server that lets MoveIt execute trajectories through SONIC (FK → VR 3-point targets). Enable both with `use_gear_sonic:=true` on `hardware.launch.py` or `g1_bringup.launch.py`.

`zmq_host` is the address the interface **binds** its ZMQ XPUB socket to; the deploy stack connects to it. The default `127.0.0.1` only accepts a deploy stack running on the same machine (simulation). For the real robot, set `zmq_host:=0.0.0.0`.

> [!IMPORTANT]
> Run **all** ROS 2 nodes and CLI commands with a non-zero `ROS_DOMAIN_ID` (e.g. `export ROS_DOMAIN_ID=1`). unitree DDS (the sim / deploy stack / g1_hardware) is fixed to domain 0 and shares the RTPS port range with ROS 2 domain 0; with MoveIt + RViz running, domain 0 runs out of participant slots and the hardware interface fails with `Failed to find a free participant index`.

### Simulation (MuJoCo)

The MuJoCo simulator of GR00T-WholeBodyControl publishes the same DDS topics as the real robot (`rt/lowstate` etc.) on the loopback interface, so the ros2_control stack (`/joint_states`, TF) works unmodified with `network_interface:=lo`.

```shell
# Terminal 1: MuJoCo simulator (in GR00T-WholeBodyControl, .venv_sim)
python gear_sonic/scripts/run_sim_loop.py
# Terminal 2: SONIC controller (in gear_sonic_deploy)
./deploy.sh --input-type zmq_manager sim
# Terminal 3: ROS driver only
ros2 launch g1_hardware hardware.launch.py network_interface:=lo use_gear_sonic:=true
# ... or the full stack with MoveIt + RViz
ros2 launch g1_bringup g1_bringup.launch.py network_interface:=lo use_gear_sonic:=true
```

### Real robot

```shell
# On this computer
ros2 launch g1_bringup g1_bringup.launch.py network_interface:=<network interface name> hand_type:=inspire_dfq use_gear_sonic:=true zmq_host:=0.0.0.0
# On the robot (in gear_sonic_deploy)
./deploy.sh --input-type zmq_manager --zmq-host <this computer's IP> real
```

### Commanding the robot

Once the deploy stack has connected (see the `gear_sonic_interface` log), enable control and send velocity commands:

```shell
ros2 service call /gear_sonic_interface/enable_control std_srvs/srv/SetBool "{data: true}"
ros2 topic pub /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.5}}" -r 10
```

Locomotion modes (`~/mode/*` services), VR 3-point upper-body targets, base height (`~/target_height`) and full-body SMPL streaming are also available. See the header comment of `g1_hardware/include/g1_hardware/gear_sonic_interface.hpp` for the full interface. Pose targets are interpreted as URDF link poses (the `vr_3point_body_offset` keypoint offset is applied internally) and are tracked stiffly by default (`left_wrist_compliance` / `right_wrist_compliance` / `head_compliance` launch arguments, 0.0-1.0 each, 0.0 = exact tracking); targets are released when their topic stops for `pose_timeout` (0.5 s).

### Live joint gains

The optional `/gear_sonic_interface/gains` node exposes absolute Kp and Kd for the 29 body joints. It reads the running policy's targets on connection and uses that process's startup gains for resets. Opening rqt or reconnecting sends no edits.

The bundled patch targets [GR00T-WholeBodyControl 4f5e118](https://github.com/NVlabs/GR00T-WholeBodyControl/tree/4f5e118). Apply it once in a separate checkout of this revision, then rebuild. For a standalone `gear_sonic_deploy` checkout, add `-p2` to both `git apply` commands. Leave out `--gain-endpoint` to keep the tuning server disabled.

```shell
patch="$(ros2 pkg prefix --share g1_hardware)/patches/sonic_joint_gains.patch"
git apply --check "$patch" && git apply "$patch"
cd gear_sonic_deploy
./deploy.sh --input-type zmq_manager --gain-endpoint tcp://127.0.0.1:5561 sim
```

Start MuJoCo and the motion bridge as above. For a real G1, add the same `--gain-endpoint` argument to the usual real-robot deploy command. When ROS runs on another computer, forward the loopback endpoint with `ssh -N -o ExitOnForwardFailure=yes -L 127.0.0.1:5561:127.0.0.1:5561 user@g1-host`. Limit discovery for the gain bridge and GUI to localhost in a separate ROS domain. Any local client with access to either interface can request changes. Test in simulation before hardware. Use a support rig and keep an operator at the physical emergency stop.

```shell
# Run the exports in both sourced terminals, then run one command per terminal.
unset ROS_STATIC_PEERS ROS_LOCALHOST_ONLY ROS_DISCOVERY_SERVER
export ROS_DOMAIN_ID=91 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
ros2 run g1_hardware sonic_joint_gains.py
ros2 run rqt_reconfigure rqt_reconfigure /gear_sonic_interface/gains
```

Filter by a URDF joint name. Release a slider or enter a number and press Enter to change the target. Edits require active policy control and ramp at up to twice the nominal gain per second. The software accepts zero to four times the nominal gain. This range does not establish safe hardware limits. INIT and stop retain their own commands.

Closing the GUI or SSH tunnel leaves the current targets in effect. Reset while the policy is active and confirm the applied gains match the startup values before disconnecting.

```shell
node=/gear_sonic_interface/gains
ros2 param get "$node" right_elbow_joint.kd
ros2 param set "$node" right_elbow_joint.kd 0.9  # simulation example
ros2 service call "$node/reset" gear_sonic_interfaces/srv/ResetJointGains "{joint_name: right_elbow_joint}"
ros2 service call "$node/reset" gear_sonic_interfaces/srv/ResetJointGains "{}"  # all joints
ros2 run rqt_plot rqt_plot "$node/state/target_kd[25]" "$node/state/applied_kd[25]"
```

The 20 Hz state topic includes startup values, targets, the Kp/Kd and position in the last successfully published LowCmd, and its timestamp on the deploy host. Index 25 is the right elbow. For tracking, plot `commanded_position[25]` alongside the same joint's `/joint_states/position`, using its index in `/joint_states/name`.

Use `ros2 param dump "$node" > gains.yaml` to save targets. Keep the desired `*_joint` entries under `ros__parameters`, then run `ros2 param load "$node" gains.yaml` to apply them explicitly. Jazzy's CLI loads parameters individually. Use the standard `$node/set_parameters_atomically` service to submit a Kp/Kd pair or several joints in one update.

### MoveIt

With `use_gear_sonic:=true`, `g1_bringup.launch.py` routes MoveIt trajectory execution to `gear_sonic_controller` instead of the ros2_control `upper_body_controller`. Plan & Execute in RViz works as usual; only the wrist / torso poses are reproduced — the RL policy chooses its own whole-body joint angles.

The MoveIt model additionally gains a virtual prismatic joint `pelvis_height_joint` (world → pelvis), so IK can lower the whole body. Select the **`left_arm_with_waist`** or **`right_arm_with_waist`** planning group in RViz and drag the goal below the standing workspace: the plan uses the lift joint and, on execution, `gear_sonic_controller` converts it to the SONIC base-height command with an automatic `idle_squat`/`default` mode switch — the robot squats to reach, and stands back up when the goal returns high. Notes:

- `both_arms_with_waist` has no IK solver (two-tip group); its RViz markers fall back to the arm-only subgroups and cannot go low. Use it for joint-space goals only.
- The reachable wrist height is about 0.5 m below the standing pelvis (full lift + waist pitch limit).
- The RViz robot display keeps the legs straight while squatting (the lift joint is a planning-only dummy; the real legs are driven by the policy).

> [!WARNING]
> Do **not** activate `upper_body_controller` while SONIC is in control — its arm commands conflict with the whole-body policy. The Inspire hand controllers use the hand serial ports and can be used together with SONIC.

## Running as systemd services (on the robot)

The `etc/` directory mirrors the layout under `/etc` on the robot. `etc/systemd/` holds the unit files that run the stack as services:

| Unit | What it runs | Autostart |
|---|---|---|
| `inspire-g1.service` | Legacy RH56DFX serial-to-DDS bridge (`inspire_g1`) | manual |
| `gear-sonic.service` | SONIC deploy stack (`gear_sonic_deploy/deploy.sh`) | disabled (pulled in by the bringup) |
| `pico-manager.service` | Official PICO manager with optical-hand export | manual / pulled in by PICO teleop |
| `pico-hand-track-teleop.service` | Starts the manager, ROS bringup and hand adapter via rocker | manual |
| `ros2-g1-gear-sonic-bringup.service` | `g1_bringup` in the `ghcr.io/jsk-ros-pkg/g1_ros:latest` container via `rocker` | manual |
| `ros-usb-microphone.service` | `g1_hardware/usb_microphone.launch.py` (USB mic → `/microphone/audio`) in a separate container with ALSA access | disabled (pulled in by the bringup) |

`etc/sysctl/` holds kernel tuning the DDS middleware needs:

| File | What it sets |
|---|---|
| `99-ros2-dds.conf` | large UDP socket buffers and netdev backlog (avoids dropped DDS packets, e.g. sensor data) |

### Install

An Ansible playbook installs both as **symlinks** back to the files in this repository (so editing a file here and reloading is enough — no copy to keep in sync): the units into `/etc/systemd/system` followed by `systemctl daemon-reload`, and the sysctl drop-ins into `/etc/sysctl.d` followed by `sysctl --system`.

Run on the robot itself:

```shell
ansible-playbook --ask-become-pass etc/install.yml
```

Or from another control node (override with the repo's absolute path **on the robot**):

```shell
ansible-playbook -i <robot-host>, -u unitree --become \
    -e g1_ros_dir=/home/unitree/ros/colcon_ws/src/g1_ros \
    etc/install.yml
```

No unit autostarts at boot. `ros2-g1-gear-sonic-bringup.service` pulls in `gear-sonic.service` via `Requires=`, and `ros-usb-microphone.service` via `Wants=`, so starting the bringup starts all three.

### Start / stop

```shell
# Start SONIC + USB microphone + the ROS bringup (including the serial hand driver)
sudo systemctl start ros2-g1-gear-sonic-bringup
# Stop
sudo systemctl stop ros2-g1-gear-sonic-bringup gear-sonic
# Follow logs
journalctl -u ros2-g1-gear-sonic-bringup -f
journalctl -u gear-sonic -f
journalctl -u ros-usb-microphone -f
```

> [!NOTE]
> `ros2-g1-gear-sonic-bringup.service` runs the `ghcr.io/jsk-ros-pkg/g1_ros:latest` container image (built from `master`) by default, not your local workspace. After CI publishes an updated image from `master`, run `docker pull ghcr.io/jsk-ros-pkg/g1_ros:latest` before starting the service to pick up those changes.
>
> To test a branch in your fork, enable GitHub Actions and push the branch (or run CI manually). CI publishes ARM64 images to `ghcr.io/<owner>/g1_ros` (lowercase owner): `master` uses `latest`; other branches use the sanitized branch name and the full commit SHA. Same-repository PRs also publish branch and SHA tags.
>
> Run `docker pull ghcr.io/<owner>/g1_ros:<sha>`, replace the image in the installed service's `ExecStart`, and run `sudo systemctl daemon-reload`. New GHCR packages are private by default; make the package public to pull without logging in.
>
> At startup, the bringup service passes only the Inspire USB serial ports that are available on the host. If a port was missing at startup, connect the adapter and restart the bringup service to make that port available in the container.

### PICO hand teleoperation

Apply the optical-hand export patch once (pending [upstream PR #292](https://github.com/NVlabs/GR00T-WholeBodyControl/pull/292)):

With ROS bringup stopped and the robot supported, start the services below.
Connect PICO and finish calibration; the manager activates its virtual environment
and opens ports 5556/5560 before ROS bringup starts. ROS retains joint states and
hand control while the official manager controls the body.

```shell
sudo systemctl start --no-block pico-hand-track-teleop.service
journalctl -fu pico-manager.service
# Enable hand following from a sourced ROS shell with ROS_DOMAIN_ID=164.
ros2 service call /pico_hand_adapter/enable std_srvs/srv/SetBool '{data: true}'
```

G1 bringup activates both hand controllers; following starts disabled and requires
both hands tracked and fresh hand joint states. Tracking timeout or manager restart
requires enabling again. Keep `upper_body_controller` inactive.

```shell
ros2 service call /pico_hand_adapter/enable std_srvs/srv/SetBool '{data: false}'
sudo systemctl stop pico-hand-track-teleop.service
```

This leaves the manager, ROS bringup and SONIC running. To end the session, support
the robot and stop those services too. To return to ROS body control, stop the
manager and restart ROS bringup.

## Contribution

### Prerequisite

```shell
sudo apt install black isort libxml2-utils pre-commit
```

### Pre-commit

Make sure `pre-commit` is run before commit.

If you want to execute `pre-commit` automatically in every `git commit` :

```shell
cd g1_ros
pre-commit install
```

If you want to execute `pre-commit` manually:

```shell
pre-commit run --all-files
```
