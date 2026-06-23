# X5 Worktable Isaac Sim Assets

This folder owns the repeatable Isaac Sim side of step 5:

- `config/x5_worktable.json` is the source of truth for paths, prim names, table
  dimensions, and simple objects.
- `scripts/import_x5_urdf_to_usd.py` imports
  `assets/x5/urdf/x5_2023_real_mesh.urdf` and writes
  `assets/x5/usd/x5_2023.usd`.
- `scripts/create_x5_worktable_scene.py` references that robot USD and writes
  `scenes/x5_worktable.usd`.

Run from the Isaac Sim 5.1 directory:

```bash
./python.sh /home/yanziwei/swy/arx_twin/sim/x5_worktable/scripts/import_x5_urdf_to_usd.py --headless
./python.sh /home/yanziwei/swy/arx_twin/sim/x5_worktable/scripts/create_x5_worktable_scene.py --headless
./python.sh /home/yanziwei/swy/arx_twin/sim/x5_worktable/scripts/add_x5_d435_sensor.py --headless
```

Then open `sim/x5_worktable/scenes/x5_worktable.usd` in Isaac Sim and verify:

- X5 mesh scale and base pose are reasonable.
- `joint1..joint6` axes match the real X5-2023 expectation.
- Zero/home pose is close to the real static pose.
- `joint7` and `joint8` move symmetrically and in the expected visual direction.
- STL visual collision is acceptable for the next milestone, or marked for later
  simplification.

Live mirror note: the normal X5-2023 digital twin applies only `joint1..joint6`.
The simulated gripper joints are left untouched unless
`--enable-gripper-mirror` is explicitly passed for an isolated mapping
experiment.

## Wrist D435

Step 7 adds the mounted RealSense D435 as scene-layer prims under the composed
`link6` prim:

- `x5_d435_mount_link` contains the mount visual built from
  `UMI-3D-Hardware/3d_print_STL/arx/arx_d435_45mm_4height.STL` at `0.001`
  scale. The mount link is rotated `-90 deg` around Z so the panel faces the
  gripper direction instead of the robot side. Its current translation starts
  from mesh hole centers and keeps the visually verified manual adjustment from
  the real mounted frame.
- `x5_d435_body` uses the RealSense `d435.dae` mesh at
  `assets/x5/meshes/realsense/d435.dae`. Its transform is set from the
  inspected real-state pose so the lens faces the gripper ends and the body
  sits on the middle screw-hole pair.
- `x5_d435_color_optical_frame` is calibration-owned when an extrinsics YAML is
  present. Without that YAML, it is derived from the current mount/body visual
  transform plus the official D435 mesh visual origin and color offset.
- `x5_d435_depth_optical_frame` uses the official D435 color-to-depth optical
  offset as the fallback child transform.
- `x5_d435_rgbd_camera` is a USD camera child rotated 180 degrees around X so
  the renderer camera matches the parent ROS optical convention: `+Z`
  forward, `+X` right, `+Y` down.

Before calibration YAMLs exist, `add_x5_d435_sensor.py` computes the fallback
sensor frame from `config/x5_worktable.json` and prints which calibration files
are missing. Once real measurements are saved, rerun:

```bash
./python.sh /home/yanziwei/swy/arx_twin/sim/x5_worktable/scripts/add_x5_d435_sensor.py --headless --require-calibration
```

Expected calibration paths:

```text
data/calibration/x5_d435_intrinsics_latest.yaml
data/calibration/x5_d435_extrinsics_link6_latest.yaml
```
