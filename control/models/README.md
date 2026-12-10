# Models

| File | What it is |
|------|------------|
| `atlas_v3_mjc.urdf` | The Atlas v3 URDF massaged for MuJoCo: `package://` prefixes stripped, visual meshes pointed at `.stl` (MuJoCo can't read Collada `.dae`), and a `<mujoco>` compiler block added. **Fixed base.** Generated from `src/atlas_description/urdf/atlas_v3.urdf`. |
| `make_mjcf.py` | Build script: compiles the URDF, then adds a **floating base** (free joint at `pelvis`), a ground plane, a light, and one torque motor per joint. |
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
- Visual == collision mesh (both `.stl`) for now; good enough for control/RL.
  Simplify foot collision to boxes later if contacts get noisy.
- If MuJoCo complains about a specific mesh or joint, paste the message — it names
  the offending element.
