# Control library (MuJoCo + Pinocchio)

`atlas_control` is the model-based control code of the project. Pinocchio
provides the rigid-body algorithms (kinematics, mass matrix, inverse dynamics,
centroidal momentum), and MuJoCo is the physics simulator the controllers run
in. Both load the same URDF, so every model quantity can be checked against the
other engine. The library is separate from the ROS 2 / Gazebo workspace under
`../src` and uses only the robot description from it.

The experiments that use this library live in [`../experiments`](../experiments),
and the derivations behind each module are in
[`../docs/calculations`](../docs/calculations).

## Setup

```bash
python3 -m venv ~/atlas-venv && source ~/atlas-venv/bin/activate
pip install -r control/requirements.txt

python control/models/make_mjcf.py          # writes control/models/atlas_v3.xml
python control/scripts/hello_pinocchio.py    # forward kinematics and CoM
python control/scripts/hello_mujoco.py       # the free robot falls under gravity
cd control && python -m pytest               # Pinocchio against MuJoCo
```

## Layout

```
control/
├── models/          atlas_v3_mjc.urdf, make_mjcf.py, atlas_v3.xml (generated)
├── atlas_control/
│   ├── model.py       both engines, index maps, state conversion, sole frames
│   ├── kinematics.py  frame placements, Jacobians, centre of mass
│   ├── dynamics.py    M(q), h(q, v), inverse dynamics with contact wrenches
│   ├── contacts.py    sole contact forces from MuJoCo, CoP, support polygon
│   ├── ik.py          whole-body inverse kinematics (CoM and soles)
│   ├── lipm.py        cart-table model and ZMP preview control
│   ├── balance.py     ankle pendulum model and DCM balance controller
│   ├── gait.py        footsteps, walking plan, multibody ZMP, CoM correction
│   ├── jump.py        posture family, thrust and landing plans, jump controller
│   ├── wbc.py         whole-body inverse-dynamics QP (OSQP)
│   └── walking.py     closed-loop walking controller built on wbc.py
├── scripts/         hello_mujoco.py, hello_pinocchio.py, phase1_stand_squat.py
└── tests/           test_dynamics_vs_mujoco.py
```

`scripts/phase1_stand_squat.py` is the first standing controller (joint PD with
gravity compensation and an ankle stabiliser, squat and lateral sway). Add
`--view` to watch it in the MuJoCo viewer.

## Conventions

- Pinocchio configuration: `q = [x, y, z, qx, qy, qz, qw, joints]`, base
  velocity in the body frame. MuJoCo: quaternion `w, x, y, z`, base linear
  velocity in the world frame. `AtlasModel.mj_to_pin` and `pin_to_mj_qpos`
  convert between them; the dynamics test covers the velocity transformation.
- Joint order is the Pinocchio order, `AtlasModel.joint_names` (28 joints).
- Contact in MuJoCo is made only by two box soles (0.25 m x 0.12 m); the
  frames `l_sole` and `r_sole` mark the centre of their contact faces.
