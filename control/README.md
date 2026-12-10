# Atlas v3 — Control & Learning (MuJoCo + Pinocchio)

A Python project that takes Atlas v3 from standing → model-based walking → learned
walking. This is the implementation home for [`docs/CONTROL_ROADMAP.md`](../docs/CONTROL_ROADMAP.md).
Separate from the ROS 2 / Gazebo workspace under `../src` — it reuses only the
robot's URDF and meshes.

## Quickstart

```bash
# 1. environment (once)
python3 -m venv ~/atlas-venv && source ~/atlas-venv/bin/activate
pip install -r control/requirements.txt

# 2. build the MuJoCo model (floating base)
python control/models/make_mjcf.py          # -> control/models/atlas_v3.xml

# 3. sanity check both engines
python control/scripts/hello_pinocchio.py    # FK + CoM
python control/scripts/hello_mujoco.py       # falls under gravity (add --view to watch)
```

When both hello scripts pass, run the **Phase 1** milestone:

```bash
python control/scripts/phase1_stand_squat.py          # headless, prints a PASS/FAIL verdict
python control/scripts/phase1_stand_squat.py --view   # watch Atlas stand, squat and sway
```

It balances Atlas with a gravity-compensated joint-space PD plus an ankle-strategy
stabilizer, drives a squat and a lateral weight shift, and cross-checks the
MuJoCo dynamics against Pinocchio (mass, CoM, joint-space gravity all match to
machine precision). It is a **worked reference**; porting its pieces into the
`atlas_control` modules below is the learning exercise.

## Layout

```
control/
├── models/            atlas_v3_mjc.urdf · make_mjcf.py · (atlas_v3.xml, generated)
├── atlas_control/     the library you build, phase by phase
│   ├── model.py       load both engines + conventions          [provided]
│   ├── kinematics.py  FK, foot Jacobians, CoM                   [Phase 1 — stub]
│   ├── dynamics.py    M(q), bias, gravity, centroidal           [Phase 1/2 — stub]
│   ├── ik.py          differential IK: squat + weight shift     [Phase 1 — stub]
│   ├── contacts.py    friction cones, support polygon           [Phase 1/3 — stub]
│   ├── lipm.py        LIPM, ZMP preview, DCM                    [Phase 2 — stub]
│   ├── mpc.py         LIPM QP-MPC                               [Phase 3 — stub]
│   └── wbc.py         whole-body QP                             [Phase 3 — stub]
├── scripts/           hello_* · phase1_stand_squat.py (works) · phase2/3_* (stubs)
└── tests/             test_dynamics_vs_mujoco.py (Phase 1 gate)
```

The `atlas_control` modules are **stubs**: each has the math and the function
signatures in its docstring and raises `NotImplementedError`. Implementing them,
module by module, *is* the project. `model.py` and the `hello_*` scripts are
provided working so you can confirm the setup immediately.

## Status
- [x] MuJoCo-ready URDF + MJCF build script
- [x] Project scaffold, conventions, sanity scripts
- [x] Phase 1 — stand, squat & sway (balancing torque controller) + Pinocchio↔MuJoCo dynamics check
- [ ] Phase 1 (library) — port the controller into kinematics/dynamics/ik/contacts modules
- [ ] Phase 2 — LIPM / ZMP preview / DCM
- [ ] Phase 3 — MPC + whole-body QP walking
- [ ] Phase 4 — RL (PPO + domain randomization)
- [ ] Phase 5 — combine & compare

See [`docs/CONTROL_ROADMAP.md`](../docs/CONTROL_ROADMAP.md) for the full plan, math,
and validation criteria.
