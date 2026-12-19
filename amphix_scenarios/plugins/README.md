# ASR-SDM actuator plugins

[Robot parameters](../DYNAMICS.md) · [ROS 2 topics](../../amphix_ros_wrapper/TOPICS.md)

These link actuators run at each physics step. They apply forces and torques, never poses or velocities. Neither needs a separate ROS node or thrust topic.

## Build and load

After [building the model](../DYNAMICS.md#where-to-change-a-setting), verify both libraries and the generated XML (eight drives and one trim actuator):

```bash
prefix="$(ros2 pkg prefix amphix_scenarios)"
ls "$prefix/lib/"libasr_sdm_*.so
grep 'type="plugin"' "$prefix/share/amphix_scenarios/scenarios/asr_sdm.scn"
```

**Declare all 14 servos before any link actuator.** The stock ROS wrapper stops enumerating joint actuators at the first link actuator. Interleaving servos and plugins can silently omit rotors from both `/asr_sdm/servo_setpoints` and `/asr_sdm/joint_states`.

## ScrewDrive

This example attaches the first left drive to its rotor, not to the stationary housing. The origin is at the rotor center and local +Z is the shaft axis, pointing toward the tail.

```xml
<actuator name="drive_joint_screwdrive_segment_0__screw_rotor_left_0__0" type="plugin"
          plugin="$(find amphix_scenarios)/../../lib/libasr_sdm_screw_drive.so">
    <link name="screw_rotor_left_0"/>
    <origin xyz="0 0 0" rpy="0 0 0"/>
    <axial_thrust lead="-0.012566" ground_gain="40" lateral_gain="20"
                  water_diameter="0.094" water_kt="2.5" water_kq="0.60"
                  max_torque="0.1" material="Aluminium"/>
</actuator>
```

All `<axial_thrust>` attributes are required. Use the scene's traction `material`, not the collision proxy, and match positive `max_torque` to the servo limit in N·m. The signed lead `h` must be nonzero, diameter `D` positive and both slip gains nonnegative. See [units, defaults and coefficient constraints](../DYNAMICS.md#screw-drive-and-contact).

The plugin projects the rotor's **world angular velocity** onto its shaft. This signed spin `ω` includes housing roll, unlike the relative joint rate in `joint_states.velocity`. The free advance speed is `u = h ω`. `joint_states.effort` reports motor torque (N·m), not thrust (N) or the environmental torque alone.

### Ground contact

The plugin reads supporting contacts with static bodies from the previous physics step. Each normal impulse divided by the step duration gives a load in newtons. The load-weighted normal defines the support plane. Project the shaft onto that plane to obtain the forward direction; the perpendicular direction in the plane is lateral.

```text
axial slip speed = u − rotor center speed along the projected shaft
axial force      = ground_gain × axial slip speed
lateral force    = −lateral_gain × lateral center speed
```

These are the damping terms. At low speed, elastic shear also builds up so a stopped robot can hold a slope after settling. Rotation renews the contact patch, reducing the friction limit from static toward dynamic. Axial and lateral forces share one friction circle. Breakaway releases stored shear and limits sliding force to the sum of `μ_dynamic × normal load` over the supports. Loss of support clears the shear. A rotor spinning in air produces no propulsion.

### Water and mixed contact

Let `n = ω / (2π)` be shaft speed in rev/s, `p = 2πh` the signed pitch in m/rev, `ρ` the water density in kg/m³ and `f` the wetted fraction of the rotor mesh **area** from the last fluid update. `V` is the rotor center velocity relative to local water flow, projected onto the shaft. Before limiting, the signed axial thrust `T` and shaft torque `Q` are:

```text
T = f ρ D⁴ KT (u |u| − V |V|) / p²
Q = −h T − f ρ D⁴ (D KQ − |h| KT) n |n|
```

At full immersion and zero advance, the magnitudes reduce to `ρ D⁴ KT n²` and `ρ D⁵ KQ n²`. At zero spin, a current can still load the blades. The rotor proxy's native drag is disabled to avoid treating the spinning cylinder as a paddle wheel. This model does not resolve individual blades, wakes, soil deformation or separate lateral blade drag.

On the seabed, ground and water loads act together. Ground traction adds a shaft reaction `−h × axial force`. If the combined shaft torque exceeds `max_torque`, the plugin scales both drive forces and the net torque together. Lateral contact resistance is separate.

## Trim

The generator attaches one trim actuator to the base. Despite the XML tag name, the two `<ros_subscriber>` values below are **startup parameter names**, not topics. The plugin uses the wrapper's node during scene loading and does not create subscriptions.

```xml
<actuator name="trim" type="plugin"
          plugin="$(find amphix_scenarios)/../../lib/libasr_sdm_trim.so">
    <link name="base_link"/>
    <origin xyz="0 0 0" rpy="0 0 0"/>
    <ros_subscriber ballast_ratio="asr_sdm.ballast_ratio" cb_height="asr_sdm.cb_height"/>
</actuator>
```

For a link of mass `m`, the target full-immersion displacement is `m / (ρ × ballast_ratio)`. The plugin applies only the difference between the target buoyancy and what AmphiX already supplies. At the flat waterline it uses the clipped mesh to retain the immersed fraction and the shift of the submerged volume's center. This works even for rotor proxies whose native buoyancy is disabled.

Trim leaves mass, inertia and contact geometry unchanged. See [buoyancy offset and launch examples](../DYNAMICS.md#underwater-trim).

## Adding a link actuator

Derive from `LinkActuator`, return `LinkActuatorType::PLUGIN` and implement `Update(dt)`. Export `getConstructInfo`, `create` and `destroy` with C linkage so the [scenario parser](../../amphix_core/Library/src/core/ScenarioParser.cpp) can read the XML and manage the instance. Build each plugin as a separate CMake `MODULE` because the entry point names are shared. Use [ScrewDrive.cpp](ScrewDrive.cpp) for a physics-only example, or [Trim.cpp](Trim.cpp) if the plugin needs access to the ROS node.
