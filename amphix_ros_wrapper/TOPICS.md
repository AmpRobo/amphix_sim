# ASR-SDM ROS 2 topics

[Install and launch](../README.md#running-the-simulator) · [Controller and gamepad guide](../amphix_scenarios/README.md#head-following) · [Dynamics and hydrodynamics](../amphix_scenarios/DYNAMICS.md)

The [ASR-SDM scenes](../amphix_scenarios/README.md#asr_sdm) use absolute topic names, independent of the wrapper's service namespace.

## Topics by publisher and subscriber

| Topic | ROS 2 type | Publisher → subscriber | When / rate |
|---|---|---|---|
| `/clock` | `rosgraph_msgs/msg/Clock` | Simulator → nodes with `use_sim_time:=true` | Each completed physics step (default 100 Hz) |
| `/asr_sdm/servo_setpoints` | `sensor_msgs/msg/JointState` | External controller, direct gamepad or head follower → simulator | Always subscribed; use **one** source. Head follower sends at 50 Hz. |
| `/asr_sdm/joint_states` | `sensor_msgs/msg/JointState` | Simulator → head follower and observers | Each physics step (default 100 Hz) |
| `/asr_sdm/odometry` | `nav_msgs/msg/Odometry` | Simulator → head follower and observers | Sensor configured at 100 Hz |
| `/asr_sdm/imu` | `sensor_msgs/msg/Imu` | Simulator → observers | Sensor configured at 100 Hz |
| `/asr_sdm/cmd_vel` | `geometry_msgs/msg/Twist` | External publisher or gamepad → head follower | `head_following:=true`; publish continuously, e.g. 20 Hz |
| `/asr_sdm/joy` | `sensor_msgs/msg/Joy` | `joy/game_controller_node` → `asr_sdm_gamepad` | `gamepad:=true`; events with 20 Hz autorepeat, best-effort subscriber |

## Simulation time

`/clock` reports elapsed physics time, starting at the first step (0.01 s at 100 Hz). Physics advances independently of ROS time. Restarting the simulator resets the clock.

Odometry, IMU, joint states and TF use the completed step's timestamp. `scenario.launch.py` sets `use_sim_time` for the ASR-SDM head follower and gamepad mapper. The head follower's 20 ms control timer follows ROS time, not the rendering frame rate. It stops ticking if `/clock` stops. ROS callbacks are asynchronous, not locked to individual physics steps.

```bash
ros2 topic echo /clock --once
ros2 topic hz /clock --wall-time
ros2 param get /asr_sdm/asr_sdm_head_following use_sim_time  # with head_following:=true
rviz2 --ros-args -p use_sim_time:=true
```

`ros2 topic hz --wall-time` measures arrivals per wall second. If physics runs slower than real time, the observed rate may be lower than `simulation_rate`. Set `use_sim_time:=true` on other consumers that compare timestamps or look up TF.

## Check feedback

Run in a second [sourced terminal](../README.md#running-the-simulator):

```bash
ros2 topic list -t | grep /asr_sdm/
ros2 topic echo /asr_sdm/odometry nav_msgs/msg/Odometry --field twist.twist.linear.x --once
ros2 topic echo /asr_sdm/imu sensor_msgs/msg/Imu --once
ros2 topic echo /asr_sdm/joint_states --field velocity --once
ros2 topic echo /asr_sdm/servo_setpoints sensor_msgs/msg/JointState --once
ros2 topic info /asr_sdm/servo_setpoints --verbose
```

- **Odometry:** `pose.pose` is the head pose in `world_ned` (+X north, +Y east, +Z down). `twist.twist` is expressed in the body-aligned sensor frame (`child_frame_id: asr_sdm/odometry`), not the world frame. Linear units are m and m/s; angular rates are rad/s.
- **IMU:** `asr_sdm/imu` reports orientation as a quaternion, angular velocity in rad/s and linear acceleration in m/s². Both sensors are mounted at the `base_link` origin with zero relative rotation.
- **Joints:** match the 14 measured positions (rad), rates (rad/s) and motor torques (N·m) by `name`. Rotor positions accumulate revolutions. These are measurements, not the requested setpoints.

## RGB-D and TF

The [cameras](../amphix_scenarios/README.md#head-camera) require graphical mode. Both target 10 Hz; actual rates depend on GPU load.

| Topic | Type | Content |
|---|---|---|
| `/asr_sdm/camera/image_color` | `sensor_msgs/msg/Image`, `rgb8` | 640×480 colour image, 80° horizontal field of view |
| `/asr_sdm/camera/camera_info` | `sensor_msgs/msg/CameraInfo` | pinhole without distortion: fx = fy = 381.36, cx = 320, cy = 240 |
| `/asr_sdm/depth/image_depth` | `sensor_msgs/msg/Image`, `32FC1` | depth along the optical axis (m, not the ray length), same pose and intrinsics as the colour image; 0 where nothing lies within 0.05–10 m |
| `/asr_sdm/depth/camera_info` | `sensor_msgs/msg/CameraInfo` | same intrinsics |

Image frame `asr_sdm/camera_optical` has +X right, +Y down, +Z forward. Camera info uses `asr_sdm/camera` and `asr_sdm/depth_camera` instead. Compose `T_world_camera = T_world_base · T_base_camera` using noise-free odometry or the published `world_ned` → `asr_sdm/base_link` TF. Publish the missing optical transform separately (metres, fixed-axis RPY in radians, `Rz·Ry·Rx`):

```bash
ros2 run tf2_ros static_transform_publisher --x 0.097856 --y 0.000171 --z -0.001101 --roll -1.570796327 --yaw -1.570796327 --frame-id asr_sdm/base_link --child-frame-id asr_sdm/camera_optical
```

**Image latency:** images and camera info use the latest completed physics step at GPU read-back, not the render pose. For reconstruction, stop before capture or estimate the delay on your hardware. In a wreck run with the previous camera mount, median mesh error was 2.3 mm at rest (99th percentile 6 mm). Turning at 6°/s, using odometry 0.15 s earlier reduced the median from 24 to 9 mm. This offset is not universal.

## Head velocity

**Terminal 1:** [source the workspace](../README.md#running-the-simulator) and launch any ASR-SDM scene with head following and no gamepad:

```bash
ros2 launch amphix_scenarios scenario.launch.py scenario:=asr_sdm_wreck.scn head_following:=true
```

**Terminal 2:** publish one command continuously, not with `--once`. Press Ctrl+C before switching commands.

```bash
# Straight ahead
ros2 topic pub -r 20 /asr_sdm/cmd_vel geometry_msgs/msg/Twist '{linear: {x: 0.20}}'

# Turn left while moving forward
ros2 topic pub -r 20 /asr_sdm/cmd_vel geometry_msgs/msg/Twist '{linear: {x: 0.15}, angular: {z: 0.15}}'

# Turn right
ros2 topic pub -r 20 /asr_sdm/cmd_vel geometry_msgs/msg/Twist '{linear: {x: 0.15}, angular: {z: -0.15}}'

# Pitch up
ros2 topic pub -r 20 /asr_sdm/cmd_vel geometry_msgs/msg/Twist '{linear: {x: 0.15}, angular: {y: -0.10}}'

# Pitch down
ros2 topic pub -r 20 /asr_sdm/cmd_vel geometry_msgs/msg/Twist '{linear: {x: 0.15}, angular: {y: 0.10}}'
```

**Stopping:** on each control tick, if commands, odometry or joint feedback are at least 0.3 s old (monotonic wall time), the controller brakes all rotors and holds the current bend.

**Terminal 3:** [compare setpoints and feedback](#check-feedback).

The head frame is +X forward, +Y left, +Z up. Omitted fields default to zero.

| `Twist` field | Request | Direction and limits |
|---|---|---|
| `linear.x` | Forward speed (m/s) | 0–0.25. Nonpositive speed stops the drives; no reverse or in-place turns. |
| `angular.y` | Pitch rate (rad/s) | Positive pitches down, negative pitches up. This does not set depth. |
| `angular.z` | Yaw rate (rad/s) | Positive turns left, negative turns right. |

The controller ignores other fields and limits the combined pitch and yaw rate to 0.35 rad/s and curvature to 3.5 m⁻¹. Zero angular inputs request straight travel. Contact, slip and water forces can prevent exact tracking.

A planner can replace the terminal. Only the [head follower](../amphix_scenarios/README.md#head-following) consumes `cmd_vel`; do not send joint targets in parallel.

## Direct joint commands

Start with **both** `head_following` and `gamepad` off. Use full names including `asr_sdm/`. Provide either `position` (body angles) or `velocity` (body or screw speeds), with one value per name. Send separate messages for different modes: [the subscriber](src/amphix_ros_wrapper/ROS2SimulationManager.cpp) processes `position` first and ignores `velocity` if both are present. Effort commands are unsupported.

Set the first yaw joint to 0.2 rad. Repeat with `0.0` to straighten it.

```bash
ros2 topic pub --once /asr_sdm/servo_setpoints sensor_msgs/msg/JointState \
  '{name: [asr_sdm/joint_joint_unit_a__joint_unit_cross__0], position: [0.2]}'
```

**Direct targets persist.** Omitted joints keep their previous targets. Stopping a publisher does not cancel a speed. The following Bash example drives all four pairs forward, then explicitly brakes them. Reverse both signs for reverse travel.

```bash
rotors='[asr_sdm/joint_screwdrive_segment_0__screw_rotor_left_0__0, asr_sdm/joint_screwdrive_segment_0__screw_rotor_right_0__0,
         asr_sdm/joint_screwdrive_segment_0__screw_rotor_left_0__1, asr_sdm/joint_screwdrive_segment_0__screw_rotor_right_0__1,
         asr_sdm/joint_screwdrive_segment_0__screw_rotor_left_0__2, asr_sdm/joint_screwdrive_segment_0__screw_rotor_right_0__2,
         asr_sdm/joint_screwdrive_segment_0__screw_rotor_left_0__3, asr_sdm/joint_screwdrive_segment_0__screw_rotor_right_0__3]'
ros2 topic pub --once /asr_sdm/servo_setpoints sensor_msgs/msg/JointState \
  "{name: $rotors, velocity: [10, -10, 10, -10, 10, -10, 10, -10]}"
sleep 2
ros2 topic pub --once /asr_sdm/servo_setpoints sensor_msgs/msg/JointState \
  "{name: $rotors, velocity: [0, 0, 0, 0, 0, 0, 0, 0]}"
```

## Joint names

Segment 0 is fixed to `base_link`; segment 3 is the tail. Each segment carries two continuous rotors about its local Z axis. Between segments, A is fixed to the front and B to the rear; the two orthogonal revolute joints form a universal joint.

| Index | Joint (after the `asr_sdm/` prefix) | Meaning | Control |
|---|---|---|---|
| 0 | `joint_joint_unit_a__joint_unit_cross__0` | Segment 0–1, yaw (A→Cross) | position or velocity |
| 1 | `joint_joint_unit_cross__joint_unit_b__0` | Segment 0–1, pitch (Cross→B) | position or velocity |
| 2 | `joint_joint_unit_a__joint_unit_cross__1` | Segment 1–2, yaw | position or velocity |
| 3 | `joint_joint_unit_cross__joint_unit_b__1` | Segment 1–2, pitch | position or velocity |
| 4 | `joint_joint_unit_a__joint_unit_cross__2` | Segment 2–3, yaw | position or velocity |
| 5 | `joint_joint_unit_cross__joint_unit_b__2` | Segment 2–3, pitch | position or velocity |
| 6 | `joint_screwdrive_segment_0__screw_rotor_left_0__0` | Segment 0 (head), left rotor | velocity |
| 7 | `joint_screwdrive_segment_0__screw_rotor_right_0__0` | Segment 0 (head), right rotor | velocity |
| 8 | `joint_screwdrive_segment_0__screw_rotor_left_0__1` | Segment 1, left rotor | velocity |
| 9 | `joint_screwdrive_segment_0__screw_rotor_right_0__1` | Segment 1, right rotor | velocity |
| 10 | `joint_screwdrive_segment_0__screw_rotor_left_0__2` | Segment 2, left rotor | velocity |
| 11 | `joint_screwdrive_segment_0__screw_rotor_right_0__2` | Segment 2, right rotor | velocity |
| 12 | `joint_screwdrive_segment_0__screw_rotor_left_0__3` | Segment 3 (tail), left rotor | velocity |
| 13 | `joint_screwdrive_segment_0__screw_rotor_right_0__3` | Segment 3 (tail), right rotor | velocity |

The trailing `__N` is the segment (or joint group) index; the `segment_0`/`_0` in the middle of the names is left over from the CAD naming and is the same for every segment.

Match by name, not by index; generator order may change. See [joint and rotor limits](../amphix_scenarios/DYNAMICS.md#rigid-body-and-joint-parameters).
