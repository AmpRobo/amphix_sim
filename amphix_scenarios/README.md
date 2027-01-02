# amphix_scenarios

Example AmphiX scenarios with their meshes and textures, taken from [bvibhav/stonefish_bluerov2](https://github.com/bvibhav/stonefish_bluerov2) by Vibhav Bharti (Apache-2.0).

| Scenario | Contents |
|---|---|
| `bluerov2_tank.scn` | BlueROV2 in a wave tank (default) |
| `bluerov2_test.scn` | BlueROV2 test scene |
| `bluerov2_farm.scn` | BlueROV2 in a wind farm (uses `turbine1.scn`) |
| `bluerov2_turbine.scn` | BlueROV2 next to a wind turbine |
| `bluesim.scn` | BlueROV2 and BlueBoat together |
| `blueboat_sea.scn` | Sonobot surface vehicle at sea |
| `asr_sdm_test.scn` | asr_sdm screw-drive snake robot on dry ground |
| `asr_sdm_water.scn` | asr_sdm on a seabed 3 m below the surface |
| `asr_sdm_wreck.scn` | asr_sdm next to a fishing-boat wreck 15 m deep, for 3D reconstruction (see [Wreck site](#wreck-site)) |

`bluerov2.scn`, `blueboat.scn`, `sonobot.scn`, `turbine1.scn`, `turbine2.scn` and `asr_sdm.scn` are vehicle and object definitions included by the scenes above; they cannot be launched on their own.

## Usage

```bash
ros2 launch amphix_scenarios scenario.launch.py scenario:=bluerov2_tank.scn
```

Launch arguments: `scenario`, `simulation_rate`, `window_res_x`, `window_res_y`, `rendering_quality`, `max_frame_rate` (default `30.0`, `0` = unlimited).

Paths in the scenarios are resolved with `$(find amphix_scenarios)`, and mesh paths are relative to `data/`.

## Changes from the original

- `stonefish_bluerov2` package references were renamed to `amphix_scenarios`.
- The original launch files and the ArduSub SITL bridge (`ardusim_patch.py`) were not included; `scenario.launch.py` starts the AmphiX simulator only.
- Ported from the Stonefish v1.3 syntax to AmphiX (Stonefish 1.6):
  - Thrusters: `<specs thrust_coeff torque_coeff max_rpm inverted>` became `<specs max_setpoint inverted_setpoint normalized_setpoint>` with `max_setpoint` in rad/s, plus `<rotor_dynamics type="zero_order"/>` and a `fluid_dynamics` thrust model using the original coefficients. Setpoints stay normalized to [-1, 1].
  - The `ins` sensor in `bluerov2.scn` is commented out, because the 1.6 parser has no INS sensor. The `/bluerov2/INS` topic is no longer published.
  - `mtllib`/`usemtl` lines that pointed to missing `.mtl` files were commented out in 7 OBJ files under `data/`, because the 1.6 OBJ loader aborts on a missing material library.

All six top-level scenes load and run in `amphix_simulator`. The `*_nogpu` simulator cannot load them, because they contain cameras.

## asr_sdm

`asr_sdm.scn` and the meshes the simulator uses are generated at build time and are not in the source tree: `colcon build` writes them to the build directory and installs them, so edit the CAD files, the URDF or the scripts, not the generated files.

All visual meshes come from CAD. Each `data/asr_sdm/cad/<stem>.stp` (Inventor exports of the v400 design, renamed after the mesh the URDF uses: `screwdrive_segment.stp` became `screwdrive_segment_0.stp`, and the screw rotors `screw_rotor_left/right.stp` became `screw_rotor_left/right_0.stp`; `head_unit.stp` kept its name) is tessellated by `tools/step2obj.py` into `meshes/<stem>.obj`, a colour texture `meshes/<stem>.png` and `meshes/<stem>.stl` for the URDF (RViz, where it is drawn in the URDF colour). The texture is a palette of the part colours stored in the STEP file, so the parts keep their CAD colours in the simulator. The joint unit STEP models are not in their URDF link frames: `data/asr_sdm/cad/frames.txt` gives their poses, fitted to the STL meshes they replaced (0.06-0.11 mm mean deviation); add a line there for any new model that is not in its link frame. `data/asr_sdm/cad/hidden_parts.txt` can list parts hidden inside a model, to leave them out of its mesh; it is empty now, since `head_unit.stp` is exported without the electronics inside its cabin (the file keeps, commented out, the list that was used for the full export). `tools/asr_sdm_urdf2scn.py` then writes the low-poly physical meshes under `meshes/physical/` (the URDF collision cylinders, or the convex hull of the visual mesh) and `asr_sdm.scn`, with one textured look per mesh. An STL placed in `data/asr_sdm/meshes/` is still converted, with the plain gray look. The build needs `xacro`, `python3-numpy`, `python3-scipy` and the gmsh Python module (`sudo apt install python3-gmsh`, done by `setup-dev-env.sh`; rosdep has no key for it); to use another interpreter for `step2obj.py`, pass `--cmake-args -DASR_SDM_GMSH_PYTHON=<python with gmsh and numpy>`. Ubuntu 24.04's gmsh 4.12 reads part colours but not colours set on single faces, so with it the two yellow faces on each rotor blade come out black; gmsh 5.0 (`pip install gmsh`) reads both. The tessellation settings are at the top of `step2obj.py`; the defaults give 15,000 triangles for the head unit, 16,000-25,000 per joint unit part, 66,000 per rotor and 91,000 for the segment. The whole package builds in a few seconds; the models are only tessellated again when their STEP file, `frames.txt`, `hidden_parts.txt` or `step2obj.py` changes.

- 4 segments, 6 body joints and 8 screw rotors, with the URDF's masses, inertias, joint limits, efforts and velocities.
- The head unit (`head_unit` link, v400 `head_unit.stp`: a sealed cabin with a RealSense D405 and an LED at the front) is fixed to the front face of segment 0 by `screwdrive_segment_0_to_head_unit`, its axis on the body axis and its LED above the camera. Its mass, 0.20 kg, is an estimate (CAD volumes of the cabin and covers at 1.2 g/cm³, plus about 60 g for the D405 and some for the electronics): replace it with the measured value in `asr_sdm.urdf.xacro`. Its collision cylinder (r 0.029 m, 0.0968 m long) also gives it ~0.26 kg of buoyancy.
- Mass properties in the copied URDF were replaced (2026-12-09): 1.7 kg per segment (body + 2 rotors, split by cylinder volume) and 0.5 kg per joint group (A + cross + B, split 0.105:0.020:0.105), 8.3 kg in total; with the head unit (added 2026-12-19) 8.5 kg. Inertias are those of solid uniform cylinders of each part's size; centres of mass are the original CAD values. `asr_sdm_robo` itself still has the old values.
- Command the robot with `amphix_control_msgs/ActuatorCmd` on `/robot/asr_sdm/actuator_cmd`, the topic and message of the real robot (see [Commands](#commands)). The names of the joint states carry the robot prefix, e.g. `asr_sdm/joint_joint_unit_a__joint_unit_cross__0`. Joint states are published on `/robot/asr_sdm/joint_states`; odometry and IMU on `/robot/asr_sdm/odometry` and `/robot/asr_sdm/imu`.
- Each `screw_drive` uses the rotor's actual speed and local flow for water thrust and shaft torque. The blades also generate traction on static surfaces, the same way under water, across the waterline and on dry ground. `screw_drive` switches off the ordinary friction of the rotor's collision cylinder on static bodies and applies blade friction instead, with the friction table's row for the blade material (the scene's `material` argument, Aluminium) and the surface. A scene needs that one row per ground material, and no separate rotor material; without it the engine uses its default of 1.0. Against moving bodies the rotors are still plain cylinders.
- To drive forward after settling, command positive left and negative right speeds (try +10 and −10 rad/s). Reverse both signs to back up. `SCREW_LEAD` in `tools/asr_sdm_urdf2scn.py` is the travel per turn measured on the CAD blades, not the spacing between adjacent blades. The thrust and the drag of each screw-drive unit are fitted to the tow-tank data in the ASR-SDM paper (see the comments there). The shaft torque, the contact parameters, the added mass and the drag of the joint and head units are not measured. At the default 100 Hz this drag is unstable for a segment thrown at more than about 10 m/s, so do not spawn the robot deep inside the seabed.
- In water it is stable since a fix to multibody link velocities in `amphix_core` (2026-12-10; before it, moving joints made the robot diverge). It sinks and rests on the seabed (8.5 kg mass, ~3.19 kg displaced seawater with the head unit). `asr_sdm_water.scn` starts it 2.5 m deep, above a seabed at 3 m; `asr_sdm_test.scn` has no ocean.
- The body servos are limited to 4 N·m (XM430-W350). With the current masses that is not enough to lift the rear of the body, so joints that bend against gravity stop short of their setpoint.
- The head carries an RGB camera, a depth camera and a light (see [Head camera](#head-camera)), so the asr_sdm scenes no longer load in `amphix_simulator_nogpu`, which supports neither cameras nor lights.

```bash
ros2 launch amphix_scenarios scenario.launch.py scenario:=asr_sdm_test.scn
```

```bash
ros2 launch amphix_scenarios scenario.launch.py scenario:=asr_sdm_water.scn
```

```bash
ros2 launch amphix_scenarios scenario.launch.py scenario:=asr_sdm_wreck.scn
```

### Commands

The simulated robot takes the same commands as `asr_sdm_hardware` in [`amphix_robo`](https://github.com/AmpRobo/amphix_robo): `amphix_control_msgs/ActuatorCmd` on `/robot/asr_sdm/actuator_cmd`. It has one `UnitCmd` per unit, `unit_id` 0 (head) to 3 (tail):

| Field | Content |
|---|---|
| `screw_velocities` | left, right rotor [rad/s] |
| `joint_positions` | yaw, pitch of the joint behind the unit [rad]; empty for the tail |

- An empty array is no command, and so is a unit that is left out. **The simulator holds the last command after the publisher exits.** Send zeros to stop the rotors.
- Positive yaw turns the unit in front of the joint to the left, positive pitch turns it down. The URDF joints turn the other way, so `/robot/asr_sdm/joint_states` shows the negative of the command.
- **The real robot listens on the same topic.** Use another `ROS_DOMAIN_ID` than the robot, or it moves along with the simulation.

The message is in [`amphix_control_msgs`](../amphix_control_msgs), a copy of the package in `amphix_robo`. Keep the two the same.

To drive with the gamepad, start the simulator and then, in another terminal with the `amphix_robo` workspace sourced:

```bash
ros2 launch asr_sdm_teleop asr_sdm_actuator_teleop.launch.py
```

Or let the controller drive, with `publish_control_cmd: true` in `asr_sdm_control_manager.yaml`. Only one node may publish on the topic.

### Test the screw drive

After building the workspace, open three terminals at the workspace root.

#### Terminal 1 — Start the simulator

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch amphix_scenarios scenario.launch.py scenario:=asr_sdm_wreck.scn
```

Leave the simulator running and wait for the robot to settle on the seabed.

#### Terminal 2 — Send commands

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
```

Run one command at a time in this terminal. Check the feedback in Terminal 3 before sending the next command.

```bash
# Forward
ros2 topic pub --once /robot/asr_sdm/actuator_cmd amphix_control_msgs/msg/ActuatorCmd \
  "{units_cmd: [{unit_id: 0, screw_velocities: [10, -10]}, {unit_id: 1, screw_velocities: [10, -10]}, {unit_id: 2, screw_velocities: [10, -10]}, {unit_id: 3, screw_velocities: [10, -10]}]}"
```

```bash
# Reverse
ros2 topic pub --once /robot/asr_sdm/actuator_cmd amphix_control_msgs/msg/ActuatorCmd \
  "{units_cmd: [{unit_id: 0, screw_velocities: [-10, 10]}, {unit_id: 1, screw_velocities: [-10, 10]}, {unit_id: 2, screw_velocities: [-10, 10]}, {unit_id: 3, screw_velocities: [-10, 10]}]}"
```

```bash
# Stop all rotors
ros2 topic pub --once /robot/asr_sdm/actuator_cmd amphix_control_msgs/msg/ActuatorCmd \
  "{units_cmd: [{unit_id: 0, screw_velocities: [0, 0]}, {unit_id: 1, screw_velocities: [0, 0]}, {unit_id: 2, screw_velocities: [0, 0]}, {unit_id: 3, screw_velocities: [0, 0]}]}"
```

To update just one unit, send only that one. This example runs the head pair for about 5 seconds and sends a stop command on exit, including Ctrl+C. The other units keep their previous commands.

```bash
(
  trap 'ros2 topic pub --once /robot/asr_sdm/actuator_cmd amphix_control_msgs/msg/ActuatorCmd "{units_cmd: [{unit_id: 0, screw_velocities: [0, 0]}]}"' EXIT
  ros2 topic pub --once /robot/asr_sdm/actuator_cmd amphix_control_msgs/msg/ActuatorCmd \
    "{units_cmd: [{unit_id: 0, screw_velocities: [10, -10]}]}" && sleep 5
)
```

Bend the first joint, 0.2 rad in yaw (use `[0.0, 0.0]` to straighten it). The rotors keep their speed:

```bash
ros2 topic pub --once /robot/asr_sdm/actuator_cmd amphix_control_msgs/msg/ActuatorCmd \
  "{units_cmd: [{unit_id: 0, joint_positions: [0.2, 0.0]}]}"
```

#### Terminal 3 — Check joint feedback

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 topic echo /robot/asr_sdm/joint_states --once
```

Repeat the `ros2 topic echo` command after each command in Terminal 2. Match `velocity` and `position` to the corresponding joint in `name` (see [Joints](#joints)). For forward motion, expect each left rotor near +10 rad/s and each right rotor near −10 rad/s. The signs swap in reverse. After stopping, all eight rotor speeds should be near zero.

### Joints

Segments are numbered 0–3 from head to tail; segment 0 is fixed to `base_link`, head facing +X. Each segment has a body and two screw rotors (`continuous` joints about the segment's local z axis). Between consecutive segments sits a joint group A → Cross → B: A is fixed to the front segment, A→Cross and Cross→B are two servo-driven `revolute` joints with orthogonal axes (a universal joint), and B is fixed to the rear segment.

`/robot/asr_sdm/joint_states` is a `sensor_msgs/JointState` with all 14 joints. For each one, `position` is the joint angle (rad; accumulated angle for rotors), `velocity` the measured angular velocity (rad/s, not the setpoint) and `effort` the motor torque (N·m). The arrays follow the actuator order in the generated `asr_sdm.scn`:

| Index | Joint (after the `asr_sdm/` prefix) | Meaning | Control |
|---|---|---|---|
| 0 | `joint_joint_unit_a__joint_unit_cross__0` | Segment 0–1, servo 1 (A→Cross) | position |
| 1 | `joint_joint_unit_cross__joint_unit_b__0` | Segment 0–1, servo 2 (Cross→B) | position |
| 2 | `joint_joint_unit_a__joint_unit_cross__1` | Segment 1–2, servo 1 | position |
| 3 | `joint_joint_unit_cross__joint_unit_b__1` | Segment 1–2, servo 2 | position |
| 4 | `joint_joint_unit_a__joint_unit_cross__2` | Segment 2–3, servo 1 | position |
| 5 | `joint_joint_unit_cross__joint_unit_b__2` | Segment 2–3, servo 2 | position |
| 6 | `joint_screwdrive_segment_0__screw_rotor_left_0__0` | Segment 0 (head), left rotor | velocity |
| 7 | `joint_screwdrive_segment_0__screw_rotor_right_0__0` | Segment 0 (head), right rotor | velocity |
| 8 | `joint_screwdrive_segment_0__screw_rotor_left_0__1` | Segment 1, left rotor | velocity |
| 9 | `joint_screwdrive_segment_0__screw_rotor_right_0__1` | Segment 1, right rotor | velocity |
| 10 | `joint_screwdrive_segment_0__screw_rotor_left_0__2` | Segment 2, left rotor | velocity |
| 11 | `joint_screwdrive_segment_0__screw_rotor_right_0__2` | Segment 2, right rotor | velocity |
| 12 | `joint_screwdrive_segment_0__screw_rotor_left_0__3` | Segment 3 (tail), left rotor | velocity |
| 13 | `joint_screwdrive_segment_0__screw_rotor_right_0__3` | Segment 3 (tail), right rotor | velocity |

The trailing `__N` is the segment (or joint group) index; the `segment_0`/`_0` in the middle of the names is left over from the CAD naming and is the same for every segment.

| Joints | Limits |
|---|---|
| Body servos (0–5), XM430-W350 | ±1 rad, 4 N·m, 4.82 rad/s |
| Screw rotors (6–13) | 20.94 rad/s (200 rpm), 0.1 N·m — placeholder values, no motor model yet |

Match joints by `name`, not by index: the order changes if the generator emits actuators in a different order. Servo 1 (A→Cross) is the yaw and servo 2 (Cross→B) the pitch of `joint_positions`.

### Head camera

`tools/asr_sdm_urdf2scn.py` mounts a camera rig on the head segment (`base_link`) where the head unit carries its RealSense D405 and LED: the camera 0.5 mm ahead of the D405 lens cover, 0.098 m ahead of `base_link` and looking straight ahead (3.7 mm ahead of the D405 itself: AmphiX's colour camera draws geometry nearer than its near plane, so behind the opaque cover its image was a uniform blue) (the D405 sits 1.1 mm off the cabin axis by design, so the camera is 1.1 mm below the body axis and 0.17 mm to its left; `head_unit` in `data/asr_sdm/cad/frames.txt` and `HEAD_D405_OFFSET` in the script hold that offset) (the D405 is fixed in the head; before the head unit was added, the rig sat at x = 0.01 m, tilted up 15°), and the light just ahead of the lens cover, 13 mm above the axis like the LED. The optical centre is about 5 cm above the ground when the robot rests on its rotors. The camera keeps the specifications below, not the D405's. The constants (`CAM_*`, `DEPTH_RANGE`, `HEADLIGHT_LM`) are at the top of the script.

| Topic | Type | Content |
|---|---|---|
| `/robot/asr_sdm/camera/image_color` | `sensor_msgs/Image`, `rgb8` | 640×480 colour image, 10 Hz, 80° horizontal field of view |
| `/robot/asr_sdm/camera/camera_info` | `sensor_msgs/CameraInfo` | pinhole without distortion: fx = fy = 381.36, cx = 320, cy = 240 |
| `/robot/asr_sdm/depth/image_depth` | `sensor_msgs/Image`, `32FC1` | depth along the optical axis (m, not the ray length), same pose and intrinsics as the colour image; 0 where nothing lies within 0.05–10 m |
| `/robot/asr_sdm/depth/camera_info` | `sensor_msgs/CameraInfo` | same intrinsics |

- Compressed variants: the colour image also on `/compressed` (JPEG), `/theora` and `/zstd`, the depth image on `/compressedDepth` (PNG, 32FC1 kept) and `/zstd`. The plugins that cannot encode an image type are not published for it (`amphix_ros_wrapper` sets image_transport's `enable_pub_plugins`), so e.g. `/robot/asr_sdm/depth/image_depth/compressed` does not exist. In `rqt_image_view`, pick the base topic (`/robot/asr_sdm/camera/image_color`), not a `/compressed` entry: with a transport topic saved as its topic, `rqt` aborted at start-up with `invalid allocator`.
- Both images carry `frame_id` `asr_sdm/camera_optical` (x right, y down, z forward). Its pose in `base_link` is xyz (0.097856, 0.000171, −0.001101), rpy (−1.570796, 0, −1.570796) (URDF convention: fixed axes, R = Rz·Ry·Rx). The `camera_info` messages carry the sensor names (`asr_sdm/camera`, `asr_sdm/depth_camera`) instead; the ROS wrapper sets their frame that way.
- The camera pose in the world is T_world_base · T_base_cam. T_world_base comes from `/robot/asr_sdm/odometry` (frame `world_ned`, no noise) or from TF `world_ned` → `asr_sdm/base_link`, which the robot now publishes. The camera frame itself is not on TF; publish it with:

  ```bash
  ros2 run tf2_ros static_transform_publisher --x 0.097856 --y 0.000171 --z -0.001101 --roll -1.570796327 --yaw -1.570796327 --frame-id asr_sdm/base_link --child-frame-id asr_sdm/camera_optical
  ```

- A spot light (`headlight`, 100° cone, 20 000 lm) shines parallel to the optical axis. AmphiX calls the value `illuminance`, but uses it as luminous flux. In daylight 15 m deep it mainly brings back colour within 1–2 m and lights the inside of the wreck.
- Checked in `asr_sdm_wreck.scn` with the robot at rest, with the earlier rig pose (x = 0.01 m, tilted 15°): depth pixels back-projected with the odometry pose and the extrinsics above lie a median 2.3 mm (99th percentile 6 mm) from the ground-truth meshes.
- Image stamps are taken when the rendered image reaches the ROS wrapper, after the GPU read-back, so they lag the pose the image was rendered at. On the test machine (Intel integrated GPU), images of a moving robot matched the odometry about 0.15 s before their stamp: median 9 mm from the ground truth, against 24 mm with the pose at the stamp itself, while the robot turned about 6°/s. The delay depends on the GPU and the rendering load. For exact poses, take images while the robot is still, or estimate the delay on your machine the same way.

## Wreck site

`asr_sdm_wreck.scn` puts asr_sdm next to a fishing-boat wreck, as a test scene for 3D reconstruction. The wreck site under `data/wreck/` is generated at build time by `tools/wreck_gen.py` (about 20 s; it also needs `python3-pil`) and is not in the source tree. Everything is seeded, so every build gives the same site.

- A 12 m × 4 m steel fishing boat with a wheelhouse, stern gantry, trawl winch and fish hold. Its bow points north and it is centred on the world origin, on a sandy seabed 15 m deep (NED z = 15). It is listed 18° to port and 2.5° bow down, with the keel 0.75 m in the sand, a sediment berm along the port side and scour pits at the bow and stern.
- Damage: a torn breach in the starboard bilge, with plates bent inwards; a collapsed deck next to it; an open fish hold and engine hatch; a wheelhouse with missing windows, a caved-in roof and its door lying on deck; broken bulwarks and rust-through holes.
- Clutter: a fallen mast with its crosstree lying off the port side, a boom from the deck to the seabed, tyre fenders on the starboard side, oil drums, planks, fish crates, rocks and net floats.
- Textures are non-repeating on the hull, deck and wheelhouse (about 3 mm per pixel). On the seabed, rocks and debris they tile every 2–4 m. The hull has plate seams, rust, marine growth, barnacles and painted names: "SD-27" on the bows, "KAIYO MARU" on the transom.
- The robot starts at NED (1.6, 4.6), off the starboard side, facing west towards the breach about 2–3 m away.
- Water: `jerlov="0.2"`, no current, marine snow on (`<particles enabled="true"/>`, as in `asr_sdm_water.scn`). The flecks follow the robot (about 5000 in a 3 m radius) and show only in the RGB image. The depth image and the ground truth do not contain them, so they act as noise for photometric reconstruction. Set `enabled="false"` for clean images.

| File under `data/wreck/` | Content |
|---|---|
| `meshes/*.obj` | One mesh per look: `seabed`, `hull`, `paint` (wheelhouse and transom), `deck` (with planks and crates), `metal`, `rocks`, `tyres`, `floats`. Each one is both the visual and the physical mesh. |
| `textures/*.jpg` | Procedural albedo textures |
| `ground_truth/wreck.ply` | All wreck and debris meshes merged (binary PLY) |
| `ground_truth/seabed.ply` | The 60 × 60 m seabed mesh |
| `ground_truth/site.json` | Seabed depth, ship pose `T_world_ship`, robot start, mesh sizes |

All vertices are in the world NED frame (metres), and the scene places every mesh with an identity transform. So the meshes are the ground truth: a reconstruction expressed in `world_ned` (camera poses from odometry, as above) can be compared with them directly, for example as cloud-to-mesh distance in CloudCompare or Open3D. Only the infinite plane 0.55 m below the nominal seabed, outside the 60 × 60 m mesh, is not in the ground truth.

To change the site, edit the constants at the top of `tools/wreck_gen.py` (depth, list, trim, heading, burial) and rebuild. If you move the wreck or change the depth, update the robot `position` in `asr_sdm_wreck.scn` too; `SPAWN_W` in the script only keeps debris away from that spot.
