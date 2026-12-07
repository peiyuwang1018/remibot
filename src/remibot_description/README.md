# remibot_description

URDF and meshes of the six-axis Remibot arm with the servo gripper (`urdf/remibot6.urdf`).

- Kinematics, meshes and masses come from the simulation model on the `sim/il` branch
  (`sim/remibot_sim/model`), built from the simplified Fusion STEP. Total mass 2.51 kg,
  motors included. Regenerate with `tools/import_sim_urdf.py` (usage in the file) instead
  of editing the URDF.
- Joints: `joint1`–`joint6` (revolute), `finger_left` and `finger_right` (prismatic, 0–80 mm
  opening; the right finger mimics the left). `tcp` is a fixed frame between the finger pads.
- Joint limits match `scripts/motor_config_6dof.yaml`: `joint5` ±52.5° (its mechanical stops),
  `joint6` ±180° for now, the others as on the five-axis arm.
- The five-axis description stays in `src/kitchen_arm.SLDASM`.

```bash
ros2 launch remibot_description display.launch.py
```
