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
| `asr_sdm_shore.scn` | asr_sdm crossing the shoreline (see [Shore crossing](#shore-crossing)) |
| `asr_sdm_wreck.scn` | asr_sdm next to a fishing-boat wreck 15 m deep, for 3D reconstruction (see [Wreck site](#wreck-site)) |

`bluerov2.scn`, `blueboat.scn`, `sonobot.scn`, `turbine1.scn`, `turbine2.scn` and `asr_sdm.scn` are vehicle and object definitions included by the scenes above; they cannot be launched on their own.

## Usage

The six BlueROV2-derived examples require external OBJ files such as `data/wavetank.obj` and `data/bluerov2/bluerov2_phy.obj`. Supply the missing meshes before building, or use the [ASR-SDM scenes](#asr_sdm).

```bash
ros2 launch amphix_scenarios scenario.launch.py scenario:=bluerov2_tank.scn
```

Launch arguments: `scenario`, `simulation_rate`, `window_res_x`, `window_res_y`, `rendering_quality`.

Paths in the scenarios are resolved with `$(find amphix_scenarios)`, and mesh paths are relative to `data/`.

## Changes from the original

- `stonefish_bluerov2` package references were renamed to `amphix_scenarios`.
- The original launch files and the ArduSub SITL bridge (`ardusim_patch.py`) were not included; `scenario.launch.py` starts only the simulator by default.
- Ported from the Stonefish v1.3 syntax to AmphiX (Stonefish 1.6):
  - Thrusters: `<specs thrust_coeff torque_coeff max_rpm inverted>` became `<specs max_setpoint inverted_setpoint normalized_setpoint>` with `max_setpoint` in rad/s, plus `<rotor_dynamics type="zero_order"/>` and a `fluid_dynamics` thrust model using the original coefficients. Setpoints stay normalized to [-1, 1].
  - The `ins` sensor in `bluerov2.scn` is commented out, because the 1.6 parser has no INS sensor. The `/bluerov2/INS` topic is no longer published.
  - `mtllib`/`usemtl` lines that pointed to missing `.mtl` files were commented out in 7 OBJ files under `data/`, because the 1.6 OBJ loader aborts on a missing material library.

With the required meshes, the six BlueROV2-derived scenes run in `amphix_simulator`. The `*_nogpu` simulator cannot load them, because they contain cameras.

## asr_sdm

`asr_sdm.scn` and the meshes the simulator uses are generated at build time and are not in the source tree: `colcon build` writes them to the build directory and installs them, so edit the CAD files, the URDF or the scripts, not the generated files.

All visual meshes come from CAD. Each `data/asr_sdm/cad/<stem>.stp` (Inventor exports of the v400 design, renamed after the mesh the URDF uses: `screwdrive_segment.stp` became `screwdrive_segment_0.stp`, and the screw rotors `screw_rotor_left/right.stp` became `screw_rotor_left/right_0.stp`; `head_unit.stp` kept its name) is tessellated by `tools/step2obj.py` into `meshes/<stem>.obj`, a colour texture `meshes/<stem>.png` and `meshes/<stem>.stl` for the URDF (RViz, where it is drawn in the URDF colour). The texture is a palette of the part colours stored in the STEP file, so the parts keep their CAD colours in the simulator. The joint unit STEP models are not in their URDF link frames: `data/asr_sdm/cad/frames.txt` gives their poses, fitted to the STL meshes they replaced (0.06-0.11 mm mean deviation); add a line there for any new model that is not in its link frame. `data/asr_sdm/cad/hidden_parts.txt` can list parts hidden inside a model, to leave them out of its mesh; it is empty now, since `head_unit.stp` is exported without the electronics inside its cabin (the file keeps, commented out, the list that was used for the full export). `tools/asr_sdm_urdf2scn.py` then writes the low-poly physical meshes under `meshes/physical/` (the URDF collision cylinders, or the convex hull of the visual mesh) and `asr_sdm.scn`, with one textured look per mesh. An STL placed in `data/asr_sdm/meshes/` is still converted, with the plain gray look. The build needs `xacro`, `python3-numpy`, `python3-scipy` and the gmsh Python module (`sudo apt install python3-gmsh`, done by `setup-dev-env.sh`; rosdep has no key for it); to use another interpreter for `step2obj.py`, pass `--cmake-args -DASR_SDM_GMSH_PYTHON=<python with gmsh and numpy>`. Ubuntu 24.04's gmsh 4.12 reads part colours but not colours set on single faces, so with it the two yellow faces on each rotor blade come out black; gmsh 5.0 (`pip install gmsh`) reads both. The tessellation settings are at the top of `step2obj.py`; the defaults give 15,000 triangles for the head unit, 16,000-25,000 per joint unit part, 66,000 per rotor and 91,000 for the segment. The whole package builds in a few seconds; the models are only tessellated again when their STEP file, `frames.txt`, `hidden_parts.txt` or `step2obj.py` changes.

- 4 segments, 6 body joints and 8 screw rotors, with the URDF's masses, inertias, joint limits, efforts and velocities.
- The head unit (`head_unit` link, v400 `head_unit.stp`: a sealed cabin with a RealSense D405 and an LED at the front) is fixed to the front face of segment 0 by `screwdrive_segment_0_to_head_unit`, its axis on the body axis and its LED above the camera. Its mass, 0.20 kg, is an estimate (CAD volumes of the cabin and covers at 1.2 g/cm³, plus about 60 g for the D405 and some for the electronics): replace it with the measured value in `asr_sdm.urdf.xacro`. Its collision cylinder (r 0.029 m, 0.0968 m long) also gives it ~0.26 kg of buoyancy.
- Mass properties in the copied URDF were replaced (2026-12-09): 1.7 kg per segment (body + 2 rotors, split by cylinder volume) and 0.5 kg per joint group (A + cross + B, split 0.105:0.020:0.105), 8.3 kg in total; with the head unit (added 2026-12-19) 8.5 kg. Inertias are those of solid uniform cylinders of each part's size; the housing centres of mass are offset 10 mm below the shaft. `asr_sdm_robo` itself still has the old values.
- Command the joints with `sensor_msgs/JointState` on `/asr_sdm/servo_setpoints`: `position` or `velocity` for body joints, `velocity` for rotors. Joint names carry the robot prefix, e.g. `asr_sdm/joint_joint_unit_a__joint_unit_cross__0`. Joint states are published on `/asr_sdm/joint_states`; odometry and IMU on `/asr_sdm/odometry` and `/asr_sdm/imu`.
- The [ScrewDrive plugin](plugins/README.md#screwdrive) models ground traction and water thrust from measured rotor motion. See [dynamics and trim](DYNAMICS.md) and [ROS 2 topics](../amphix_ros_wrapper/TOPICS.md).
- In water it is stable since a fix to multibody link velocities in `amphix_core` (2026-12-10; before it, moving joints made the robot diverge). Without trim it sinks and rests on the seabed (8.5 kg mass, ~3.19 kg displaced seawater with the head unit). `asr_sdm_water.scn` starts it 2.5 m deep, above a seabed at 3 m; `asr_sdm_test.scn` has no ocean.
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

With `ballast_ratio:=auto`, only water and wreck with head following use neutral buoyancy. Otherwise native buoyancy applies. See [trim overrides](DYNAMICS.md#underwater-trim) and [currents](DYNAMICS.md#environment-and-currents).

### Head following

Launch with `head_following:=true` and send [head velocity](../amphix_ros_wrapper/TOPICS.md#head-velocity) from a terminal, planner or gamepad. The [controller](scripts/asr_sdm_head_following) adapts `FrontUnitFollowingController3D` from `asr_sdm_head_following_control`, without offline pose integration or trajectory MPC. It commands motor rates, not robot poses.

1. Propagate desired and measured motion from head to tail using odometry and joint feedback. Joint pairs are modelled at their midpoints: 0.235 m behind the head origin, then 0.301 m apart.
2. Solve for yaw and pitch rates by damped least squares to minimise transverse speed at the next segment midpoint. Commands are limited to ±2 rad/s and ±1 rad.
3. Divide each segment's target axial speed plus half its speed error by the screw lead. Drive the rotors in opposite directions; a bounded common offset counters roll and roll rate without reversing either rotor.

Straight commands hold the initial horizontal line using heading and cross-track error with a 0.65 m lookahead. Stopping, timing out, turning or pitching clears the line. Without pitch input, the chain can straighten on a ramp. On a supported body, pitch input may cause roll instead of a depth change. This is not waypoint or depth control.

### Gamepad control

Run `ros2 run joy joy_enumerate_devices` and select `gamepad_device_id:=<index>` if needed. If `joy` is missing, install `ros-jazzy-joy`. The [SDL mapping](https://github.com/ros-drivers/joystick_drivers/blob/ros2/joy/README.md) depends on the [controller mode](../README.md#scenario-launch-arguments):

| Input | Head following + gamepad | Direct gamepad |
|---|---|---|
| L2 / R2 (LT / RT) | Average depression sets forward speed; one full trigger gives half speed. Hold a trigger to steer. | Left / right rotors independently, 0–20 rad/s in opposite directions |
| Left stick horizontal | Turn left / right | Bend all three yaw joints up to ±1 rad |
| Right stick vertical | Nose up / down | Bend all three pitch joints up to ±1 rad |
| Both triggers released | Brake and hold the bend | Stop both sides; sticks still set angles |
| Invalid input or 0.3 s without messages | Send zero `Twist` | Stop and recenter |

Direct mode has no steering feedback. Example:

```bash
ros2 launch amphix_scenarios scenario.launch.py scenario:=asr_sdm_test.scn gamepad:=true
```

### Shore crossing

```bash
ros2 launch amphix_scenarios scenario.launch.py scenario:=asr_sdm_shore.scn head_following:=true
```

In a second [sourced terminal](../README.md#running-the-simulator), send the [straight command](../amphix_ros_wrapper/TOPICS.md#head-velocity) at 0.20 m/s. The robot crosses the waterline near x = 0.66 and 5.34 m in one continuous scene. Add `ballast_ratio:=0.98 cb_height:=0.005` for positive buoyancy and passive righting.

### Joints

Segments are numbered 0–3 from head to tail; segment 0 is fixed to `base_link`, head facing +X. Each segment has a body and two screw rotors (`continuous` joints about the segment's local z axis). Between consecutive segments sits a joint group A → Cross → B: A is fixed to the front segment, A→Cross and Cross→B are two servo-driven `revolute` joints with orthogonal axes (a universal joint), and B is fixed to the rear segment.

`/asr_sdm/joint_states` is a `sensor_msgs/JointState` with all 14 joints. For each one, `position` is the joint angle (rad; accumulated angle for rotors), `velocity` the measured angular velocity (rad/s, not the setpoint) and `effort` the motor torque (N·m). The arrays follow the actuator order in the generated `asr_sdm.scn`:

| Index | Joint (after the `asr_sdm/` prefix) | Meaning | Control |
|---|---|---|---|
| 0 | `joint_joint_unit_a__joint_unit_cross__0` | Segment 0–1, servo 1 (A→Cross) | position or velocity |
| 1 | `joint_joint_unit_cross__joint_unit_b__0` | Segment 0–1, servo 2 (Cross→B) | position or velocity |
| 2 | `joint_joint_unit_a__joint_unit_cross__1` | Segment 1–2, servo 1 | position or velocity |
| 3 | `joint_joint_unit_cross__joint_unit_b__1` | Segment 1–2, servo 2 | position or velocity |
| 4 | `joint_joint_unit_a__joint_unit_cross__2` | Segment 2–3, servo 1 | position or velocity |
| 5 | `joint_joint_unit_cross__joint_unit_b__2` | Segment 2–3, servo 2 | position or velocity |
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
| Screw rotors (6–13) | 20.94 rad/s (200 rpm), 0.1 N·m — provisional servo limits, not a measured motor curve |

Match joints by `name`, not by index: the order changes if the generator emits actuators in a different order. Which servo of a group is pitch and which is yaw depends on the `origin rpy` of the two revolute joints in the URDF and is not stated here.

### Head camera

`tools/asr_sdm_urdf2scn.py` mounts a camera rig on the head segment (`base_link`) where the head unit carries its RealSense D405 and LED: the camera 0.5 mm ahead of the D405 lens cover, 0.098 m ahead of `base_link` and looking straight ahead (3.7 mm ahead of the D405 itself: AmphiX's colour camera draws geometry nearer than its near plane, so behind the opaque cover its image was a uniform blue) (the D405 sits 1.1 mm off the cabin axis by design, so the camera is 1.1 mm below the body axis and 0.17 mm to its left; `head_unit` in `data/asr_sdm/cad/frames.txt` and `HEAD_D405_OFFSET` in the script hold that offset) (the D405 is fixed in the head; before the head unit was added, the rig sat at x = 0.01 m, tilted up 15°), and the light just ahead of the lens cover, 13 mm above the axis like the LED. The optical centre is about 5 cm above the ground when the robot rests on its rotors. The camera keeps the specifications below, not the D405's. The constants (`CAM_*`, `DEPTH_RANGE`, `HEADLIGHT_LM`) are at the top of the script.

| Topic | Type | Content |
|---|---|---|
| `/asr_sdm/camera/image_color` | `sensor_msgs/Image`, `rgb8` | 640×480 colour image, 10 Hz, 80° horizontal field of view |
| `/asr_sdm/camera/camera_info` | `sensor_msgs/CameraInfo` | pinhole without distortion: fx = fy = 381.36, cx = 320, cy = 240 |
| `/asr_sdm/depth/image_depth` | `sensor_msgs/Image`, `32FC1` | depth along the optical axis (m, not the ray length), same pose and intrinsics as the colour image; 0 where nothing lies within 0.05–10 m |
| `/asr_sdm/depth/camera_info` | `sensor_msgs/CameraInfo` | same intrinsics |

- Compressed variants: the colour image also on `/compressed` (JPEG), `/theora` and `/zstd`, the depth image on `/compressedDepth` (PNG, 32FC1 kept) and `/zstd`. The plugins that cannot encode an image type are not published for it (`amphix_ros_wrapper` sets image_transport's `enable_pub_plugins`), so e.g. `/asr_sdm/depth/image_depth/compressed` does not exist. In `rqt_image_view`, pick the base topic (`/asr_sdm/camera/image_color`), not a `/compressed` entry: with a transport topic saved as its topic, `rqt` aborted at start-up with `invalid allocator`.
- Both images carry `frame_id` `asr_sdm/camera_optical` (x right, y down, z forward). Its pose in `base_link` is xyz (0.097856, 0.000171, −0.001101), rpy (−1.570796, 0, −1.570796) (URDF convention: fixed axes, R = Rz·Ry·Rx). The `camera_info` messages carry the sensor names (`asr_sdm/camera`, `asr_sdm/depth_camera`) instead; the ROS wrapper sets their frame that way.
- The camera pose in the world is T_world_base · T_base_cam. T_world_base comes from `/asr_sdm/odometry` (frame `world_ned`, no noise) or from TF `world_ned` → `asr_sdm/base_link`, which the robot now publishes. The camera frame itself is not on TF; publish it with:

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
- Water: `jerlov="0.2"`, no current, marine snow on (`<particles enabled="true" type="floc" count="2000"/>`). The flecks follow the robot and show only in the RGB image. The depth image and the ground truth do not contain them, so they act as noise for photometric reconstruction. Set `enabled="false"` for clean images.

| File under `data/wreck/` | Content |
|---|---|
| `meshes/*.obj` | One mesh per look: `seabed`, `hull`, `paint` (wheelhouse and transom), `deck` (with planks and crates), `metal`, `rocks`, `tyres`, `floats`. Each one is both the visual and the physical mesh. |
| `textures/*.jpg` | Procedural albedo textures |
| `ground_truth/wreck.ply` | All wreck and debris meshes merged (binary PLY) |
| `ground_truth/seabed.ply` | The 60 × 60 m seabed mesh |
| `ground_truth/site.json` | Seabed depth, ship pose `T_world_ship`, robot start, mesh sizes |

All vertices are in the world NED frame (metres), and the scene places every mesh with an identity transform. So the meshes are the ground truth: a reconstruction expressed in `world_ned` (camera poses from odometry, as above) can be compared with them directly, for example as cloud-to-mesh distance in CloudCompare or Open3D. Only the infinite plane 0.55 m below the nominal seabed, outside the 60 × 60 m mesh, is not in the ground truth.

To change the site, edit the constants at the top of `tools/wreck_gen.py` (depth, list, trim, heading, burial) and rebuild. If you move the wreck or change the depth, update the robot `position` in `asr_sdm_wreck.scn` too; `SPAWN_W` in the script only keeps debris away from that spot.
