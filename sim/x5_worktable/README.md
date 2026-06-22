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
