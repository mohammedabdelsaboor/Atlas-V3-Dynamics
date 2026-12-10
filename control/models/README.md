# Models

| File | What it is |
|------|------------|
| `atlas_v3_mjc.urdf` | The Atlas v3 URDF massaged for MuJoCo: `package://` prefixes stripped, visual meshes pointed at `.stl` (MuJoCo can't read Collada `.dae`), and a `<mujoco>` compiler block added. **Fixed base.** Generated from `src/atlas_description/urdf/atlas_v3.urdf`. |
| `make_mjcf.py` | Build script: compiles the URDF, then adds a **floating base** (free joint at `pelvis`), a ground plane, a light, camera framing, a `stand` keyframe, flat **box foot soles**, joint **armature + damping**, and one torque motor per joint sized to the joint's URDF effort limit. |
| `atlas_v3.xml` | **Generated** by `make_mjcf.py` — the floating-base MuJoCo model the Python code loads. Not committed; rebuild it. |

## Build

```bash
source ~/atlas-venv/bin/activate      # your venv with mujoco installed
python control/models/make_mjcf.py    # -> control/models/atlas_v3.xml
```

The script prints a self-check at the end (`nq`, `nv`, `nu`). `nq >= 7` and
`nv >= 6` mean the floating base is present.

## Notes
- Meshes are referenced from `../../src/atlas_description/meshes_v3` (the `meshdir`
  in the `<mujoco>` block) — nothing is copied.
- **Contacts:** only the foot soles touch the ground. Every imported mesh has
  collision turned off (no self-collision), and each foot gets a thin **box**
  sole (`l_foot_sole`, `r_foot_sole`). Box-on-plane gives a clean 4-corner
  support polygon; mesh-on-plane vertices tunnel/jitter at stiff gains. The sole
  size/offset (`SOLE_HALF`, `SOLE_POS`) were measured from the foot mesh AABB in
  the foot body frame.
- **Actuators** are direct torque motors (`gear=1`) whose `ctrlrange` is each
  joint's `<limit effort=...>` from the URDF, so `ctrl` is torque in N·m capped
  at the real hardware limit (knee ~220, hip_py ~260, ankle_py ~700 N·m).
- **Joint armature (0.1) + damping (1.0)** are added so stiff joint-space PD is
  numerically stable at the 2 ms timestep; without them the joints buzz and the
  robot shakes itself over. The free base joint is unaffected.
- If MuJoCo complains about a specific mesh or joint, paste the message — it names
  the offending element.
