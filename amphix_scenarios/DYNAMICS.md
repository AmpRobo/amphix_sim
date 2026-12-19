# ASR-SDM dynamics and hydrodynamics

[Install and launch](../README.md#running-the-simulator) · [ROS 2 topics](../amphix_ros_wrapper/TOPICS.md)

## Where to change a setting

| Edit | Settings |
|---|---|
| [Launch arguments](../README.md#scenario-launch-arguments) | Physics rate and trim. Restart only. |
| [Robot Xacro](data/asr_sdm/urdf/asr_sdm.urdf.xacro) | Mass, inertia, CG, collision dimensions, joint limits and damping |
| [Model generator](tools/asr_sdm_urdf2scn.py) | Screw parameters, servo gains, hydrodynamics, buoyancy flags and camera rig |
| [Scene files](README.md#asr_sdm) | Terrain, friction, spawn pose, water, waves and currents |
| [Actuator plugins](plugins/README.md) | Contact, blade load and buoyancy equations |

The build expands the Xacro, converts [STEP models](README.md#asr_sdm) to textured OBJs and RViz STLs and generates separate low-poly physical meshes (collision cylinders or convex hulls). The original URDF and meshes remain usable in RViz. Edit sources, not `build/amphix_scenarios/asr_sdm_gen/` or the installed `asr_sdm.scn`.

After source changes, rebuild from the workspace root and restart. Use `--packages-up-to` instead of `--packages-select` for the first build or changes to the core or wrapper.

```bash
colcon build --packages-select amphix_scenarios
source install/setup.bash
```

## Rigid body and joint parameters

Four segments and three universal joint groups weigh about 8.3 kg, or **8.5 kg** including the fixed head. The Xacro specifies masses, inertial origins and inertia tensors explicitly. Changing a collision radius or material density alone does not update them.

| Xacro field or part | Value | Interpretation |
|---|---|---|
| Head unit | 0.20 kg; radius 0.029 m, length 0.0968 m | Estimated mass of the sealed camera and LED assembly, fixed to segment 0. |
| Housing | 1.015 kg; radius 0.030 m, length 0.1855 m | CG offset 10 mm below the shaft (local −X, merged base −Z) provides passive roll stability. |
| Left / right rotor | 0.3425 kg each; radius 0.047 m, length 0.0255 m | Housing plus two rotors = 1.7 kg per segment. |
| A / Cross / B | 0.2283 / 0.0435 / 0.2283 kg | About 0.5 kg per joint group. |
| `SERVO_LOWER`, `SERVO_UPPER` | −1, +1 rad | Six yaw/pitch joints. |
| `SERVO_EFFORT`, `SERVO_VELOCITY` | 4 N·m, 4.82 rad/s | XM430-W350 model limits. Lifting the rear against gravity can saturate the drive before the joint reaches its target. |
| `SERVO_DAMPING` | 0.06 N·m·s/rad | Assumed viscous loss. No separate Coulomb friction term. |
| `ROTOR_EFFORT`, `ROTOR_VELOCITY` | 0.10 N·m, 20.944 rad/s (200 rpm) | Provisional limits on eight continuous drives, not a measured motor curve. |

The inertia approximation is a uniform solid cylinder: `I_axis = m r² / 2`, `I_transverse = m (3r² + L²) / 12`. Keep the inertias consistent when changing mass or dimensions. The generator sets `velocity_gain` to 1.0 for all servos. Body joints use `position_gain=1.0`; continuous rotors use `position_gain=0.0` so braking does not rewind the rotor. These are solver gains, not spring constants. The head follower sets its own command limits; see the [controller](scripts/asr_sdm_head_following).

## Screw drive and contact

Positive left and negative right rates drive forward. See [ScrewDrive](plugins/README.md#screwdrive) for XML and force equations.

| Generator constant → XML attribute | Default | Effect |
|---|---|---|
| `SCREW_LEAD` → `lead` | −0.012566 left, +0.012566 right (m/rad) | Signed advance per radian, about 78.95 mm/rev from the six-start STL helix. Keep `LEAD` in the head follower equal to its magnitude. |
| `GROUND_THRUST_GAIN` → `ground_gain` | 40 N/(m/s) | Force per axial slip speed. Zero disables both ground forces. |
| `GROUND_LATERAL_GAIN` → `lateral_gain` | 20 N/(m/s) | Resistance to lateral motion of the rotor center. |
| Scene Rock–ScrewProxy friction | 0 | Suppresses ordinary rolling traction on the cylindrical proxy, not its support or the screw friction limit. |
| Twice the collision radius → `water_diameter` | 0.094 m | Diameter `D` in the blade model. |
| `WATER_KT` → `water_kt` | 2.5 | Dimensionless thrust coefficient. |
| `WATER_KQ` → `water_kq` | 0.60 | Dimensionless reaction torque coefficient, including spin losses. |

**Ground.** Each scene sets Rock–Aluminium friction to static 0.6 and dynamic 0.4 in `<friction_table>`. The convex hull of a 64-sided cylinder supplies normal support. Its native `<contact>` uses 50,000 N/m stiffness and 200 N·s/m damping to reduce contact impulses as individual facets roll into contact (about 0.2 mm compression at 10 N per contact). The plugin uses the original `material` argument (Aluminium) rather than the frictionless ScrewProxy for the traction limit. Apply the same proxy rule to Steel at the wreck.

**Calibration.** Both ground gains and both water coefficients are provisional, not measured. Keep `KT ≥ 0` and `D KQ ≥ abs(lead) KT` so spin losses cannot supply power. Subtract smooth-body drag from measured loads before fitting blade coefficients. Check forward and reverse spin, multiple speeds and nonzero advance.

## Environment and currents

Set `position` and `orientation` on the robot `<include>` for the [initial pose](README.md#asr_sdm). A roll of π places the +Z-up robot upright in NED. Set each terrain plane's `<world_transform>` independently.

The water and shore scenes use a density of 1031 kg/m³ and the wreck uses 1025 kg/m³. All three have `<waves height="0.0"/>` and a zero uniform current. To test a 0.1 m/s flow along world +X, set `<velocity xyz="0.1 0 0"/>` inside `<current type="uniform">`, rebuild and relaunch. Then enable currents in a sourced terminal:

```bash
ros2 service call /amphix_ros_wrapper/enable_currents std_srvs/srv/Trigger '{}'
```

Use `/amphix_ros_wrapper/disable_currents` to turn them off. With direct `ros2 run` and no namespace, the services are `/enable_currents` and `/disable_currents`. Enabling a zero current does not change the flow.

## Underwater trim

`ballast_ratio` is weight divided by full-immersion buoyancy. A positive value below 1 makes the robot rise, 1 is neutral and above 1 it sinks. At 1031 kg/m³, neutral trim requires about 8.24 L displacement. **Neutral buoyancy does not hold depth.**

- `auto`: use the [scene defaults](README.md#asr_sdm). `off`: always keep native mesh buoyancy, with non-buoyant rotor proxies.
- Numeric ratios require water. Nonzero `cb_height` requires active trim. A positive offset shifts buoyancy upwards on the four housings only (+Z on the merged base, +X on other housings), providing a restoring moment.

Neutral buoyancy and a 5 mm offset, using the scenario launcher:

```bash
ros2 launch amphix_scenarios scenario.launch.py scenario:=asr_sdm_water.scn ballast_ratio:=1.0 cb_height:=0.005
```

Or run the graphical simulator directly. The [Trim plugin](plugins/README.md#trim) accepts only numeric ROS parameters; omitting them preserves native buoyancy.

```bash
SHARE="$(ros2 pkg prefix --share amphix_scenarios)"
ros2 run amphix_ros_wrapper amphix_simulator "$SHARE/data" "$SHARE/scenarios/asr_sdm_water.scn" 100.0 960 540 low \
  --ros-args -p asr_sdm.ballast_ratio:=1.0 -p asr_sdm.cb_height:=0.005
```

## Added mass and drag

ASR-SDM `submerged` links use the [added mass approximation](../docs/theory.rst) for an enclosing ellipsoid. The inertia stays fixed even on dry parts of the shore scene; trim changes forces and moments only.

The rotor proxies set `viscous_drag` and `quadratic_drag` to zero, leaving their blade loads to the plugin. The other links retain automatic form drag. The housing uses provisional effective viscous coefficients of 0.075 along the shaft and 0.1 across it (shaft X on the base, Z elsewhere) to represent the non-rotating assembly. These are simulation assumptions, not measured drag data. Joint pieces retain the automatic estimate. To override a specific link, emit a `<hydrodynamics>` child in `link_xml()` with three axis values for `viscous_drag` and/or `quadratic_drag` as in the [body settings](../docs/bodies.rst). These are not the blade coefficients.
