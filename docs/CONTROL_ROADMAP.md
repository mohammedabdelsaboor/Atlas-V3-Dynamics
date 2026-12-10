# Atlas v3 — Humanoid Control & Learning Roadmap

A phased, self-study implementation plan that takes the Atlas v3 model from
**standing** to **model-based walking** to **learned walking**, using
**MuJoCo** (physics + ground truth) and **Pinocchio** (rigid-body algorithms).
This is a *plan and specification*: what to build, the math behind it, how to
check each piece, and what "done" looks like. No solution code here — each phase
lists the files you will write and the tests that prove they work.

> Scope & honesty: Phases 1–3 are a few weekends each if the math is new. Phase 4
> (RL) needs a GPU and real compute time. Treat the milestones as the real
> deliverables; treat the "validation" boxes as non-negotiable before moving on.

---

## 0. Foundations (do this once)

### 0.1 Why two libraries
| Tool | Role | Why |
|------|------|-----|
| **Pinocchio** | Analytical rigid-body dynamics: FK, Jacobians, `M(q)`, `C(q,q̇)`, `g(q)`, centroidal momentum | Fast, exact, differentiable-ish; the "model" in model-based control |
| **MuJoCo** | Physics simulation + contacts + your test oracle | Ground truth to validate Pinocchio against, and the plant your controllers drive |

The habit to build: **compute a quantity in Pinocchio, verify it against MuJoCo**
before you trust it. Most humanoid bugs are convention bugs, and this catches them.

### 0.2 Environment
```bash
python3 -m venv ~/atlas-venv && source ~/atlas-venv/bin/activate
pip install mujoco pin numpy scipy matplotlib qpsolvers osqp   # Phases 1–3
# Phase 4 later: torch gymnasium stable-baselines3   (or Isaac Lab / MuJoCo Playground)
```
(`pin` is the PyPI name for Pinocchio.) Pin exact versions in `control/requirements.txt`
once it runs, so results stay reproducible.

### 0.3 Proposed project layout (separate from the ROS/Gazebo workspace)
```
control/
├── README.md
├── requirements.txt
├── models/
│   ├── atlas_v3.xml            # MuJoCo MJCF (the gating artifact, §0.4)
│   └── atlas_v3.urdf           # copy/symlink of the URDF for Pinocchio
├── atlas_control/              # the library you build up, phase by phase
│   ├── model.py                # load both engines; conventions & conversions
│   ├── kinematics.py           # FK, frame Jacobians            (Phase 1)
│   ├── dynamics.py             # M, C, g, centroidal momentum   (Phase 1, 2)
│   ├── ik.py                   # differential IK / squat        (Phase 1)
│   ├── contacts.py             # friction cones, support polygon(Phase 1, 3)
│   ├── lipm.py                 # LIPM, ZMP preview, DCM         (Phase 2)
│   ├── mpc.py                  # LIPM QP-MPC                    (Phase 3)
│   ├── wbc.py                  # whole-body QP                  (Phase 3)
│   └── rl/                     # envs, policy, DR               (Phase 4–5)
├── scripts/                    # runnable demos, one per milestone
│   ├── phase1_stand_squat.py
│   ├── phase2_gait_plan.py
│   └── phase3_walk.py
└── tests/
    └── test_dynamics_vs_mujoco.py
```

### 0.4 The gating artifact: a MuJoCo model (MJCF)
Everything that touches physics needs `models/atlas_v3.xml`. The URDF exists;
MuJoCo prefers a native MJCF. Plan:
1. Add a `<mujoco><compiler meshdir="meshes_v3" .../></mujoco>` block to a URDF copy
   and let MuJoCo's compiler import it, **or** author an MJCF directly.
2. Add a **free joint** at the pelvis for the floating base.
3. Add **collision geoms** for the feet (boxes are enough) and define foot/ground
   contact pairs with a friction coefficient.
4. Add **actuators** (position or torque) per joint; start with torque (`motor`).
5. Sanity test: `mujoco.viewer` shows the robot; it falls under gravity with no
   control; `mj_forward` runs without NaNs.

### 0.5 Conventions — write these down and never guess
- **Units:** SI throughout (m, rad, kg, N, N·m, s).
- **Quaternions:** Pinocchio uses `[x, y, z, w]`; MuJoCo uses `[w, x, y, z]`.
  A conversion helper in `model.py` is the single source of truth.
- **Generalized coords with a floating base:** `nq = 7 + n_joints`
  (3 position + 4 quaternion), `nv = 6 + n_joints` (3 linear + 3 angular + joints).
  `nq ≠ nv` — this trips everyone once.
- **Joint ordering** differs between URDF-import orders; build an explicit
  name→index map for each engine and convert vectors through it.

---

## Phase 1 — Stand & Squat (kinematics & dynamics)

**Goal:** the robot stands and squats + shifts weight side-to-side without falling,
and your analytical dynamics match MuJoCo.

### Concepts & key equations
- **Forward kinematics (FK):** place every frame from joint angles `q`.
  Foot pose is a frame placement `ᵂT_foot(q) ∈ SE(3)`.
- **Frame Jacobian:** maps joint velocity to foot spatial velocity,
  `v_foot = J_foot(q) · v`, with `J_foot ∈ ℝ^{6×nv}`. Use the
  `LOCAL_WORLD_ALIGNED` frame so twists are in world axes at the foot point.
- **Joint-space dynamics:**
  `M(q) q̈ + C(q, q̇) q̇ + g(q) = S^T τ + Σ Jᵢ^T fᵢ`
  - `M(q)` — mass/inertia matrix (Pinocchio `crba`).
  - `C(q,q̇)q̇ + g(q)` — nonlinear effects (Pinocchio `nonLinearEffects`);
    gravity alone via `computeGeneralizedGravity`.
  - `S` — actuation selection (zeros on the 6 floating-base rows → the base is
    **underactuated**, the crux of legged control).
  - `Jᵢ^T fᵢ` — contact wrench mapped to joint torques.
- **Static friction cone (standing):** each contact force `f = (fₓ, f_y, f_z)` in
  the contact frame must satisfy `f_z ≥ 0` and `√(fₓ² + f_y²) ≤ μ f_z`
  (linearize to a 4- or 8-facet pyramid for later QP use).

### Tasks
1. `model.py`: load Atlas in both engines; implement the convention map (§0.5).
2. `kinematics.py`: `foot_pose(q)`, `foot_jacobian(q)` for both feet; `com(q)`.
3. `dynamics.py`: `mass_matrix(q)`, `bias(q, v)` (= C·v + g), `gravity(q)`.
4. `ik.py`: differential IK — drive the CoM height down (squat) and the CoM `y`
   side-to-side while **keeping both feet planted** (foot pose = const task).
   Solve `Δq = J⁺ (x_des − x(q))` with a nullspace posture term, iterate.
5. `contacts.py`: given the standing pose, solve for the two foot wrenches that
   balance gravity and check they lie inside the friction cones.

### Validation (must pass before Phase 2)
- `tests/test_dynamics_vs_mujoco.py`: for random `q, v`, `M_pin ≈ mj_fullM` and
  `bias_pin ≈ data.qfrc_bias` (tolerance ~1e-4 after convention alignment).
- IK squat converges; feet do not move (foot pose error < 1 mm / 0.1°).
- Contact forces stay strictly inside the cones through the whole squat + sway.

### Pitfalls
Quaternion order; `nq` vs `nv`; forgetting `pin.computeJointJacobians` /
`framesForwardKinematics` before reading a Jacobian; MuJoCo `mj_fullM` needs the
dense buffer; sign of gravity.

**📍 Milestone 1:** `scripts/phase1_stand_squat.py` — robot stands, squats, and
sways in MuJoCo; a printed table shows Pinocchio-vs-MuJoCo `M`/bias agreement.

---

## Phase 2 — Plan a Gait (walking models)

**Goal:** turn a list of footsteps into a smooth CoM trajectory whose ZMP stays in
the support polygon, plus a push-recovery signal (DCM).

### Concepts & key equations
- **LIPM (Linear Inverted Pendulum Model):** CoM at constant height `z_c`,
  `ẍ = (g / z_c)(x − p_x)`, where `p` is the ZMP (same for `y`).
- **ZMP ↔ cart-table:** `p = x − (z_c/g) ẍ`. Planning picks a ZMP reference inside
  the support polygon; the model returns the CoM that realizes it.
- **Preview control (Kajita):** discretize the LIPM as a 3-state system
  (`x, ẋ, ẍ`) with jerk input and ZMP output. The optimal preview law is
  `u_k = −G_I Σ(p − p_ref) − G_x s_k − Σ_{j=1}^{N} G_p(j) p_ref_{k+j}`,
  i.e. integral + state feedback + **feed-forward over N future ZMP samples**.
  The preview window is why the CoM leans *before* a step.
- **DCM / capture point:** `ξ = x + ẋ/ω`, `ω = √(g/z_c)`. Dynamics
  `ξ̇ = ω(ξ − p)` (unstable, must be controlled); CoM follows `ẋ = −ω(x − ξ)`
  (stable). The **capture point** is where to step to stop in one move.
- **Centroidal momentum:** `h_G = A_G(q) v` via Pinocchio `ccrba` (`A_G` is the
  centroidal momentum matrix). Linear part ties directly to CoM motion; angular
  part is what you later try to keep near zero.

### Tasks
1. `lipm.py`: footstep list → ZMP reference (piecewise-constant under the stance
   foot) → preview-control CoM trajectory `x(t), ẋ(t)`.
2. Add DCM: compute `ξ(t)`; add a capture-point step adjustment for a lateral push.
3. `dynamics.py`: `centroidal_momentum(q, v)` with `ccrba`; plot `h_G` over a motion.

### Validation
- Plot CoM, ZMP reference, **realized** ZMP, and DCM on one figure; realized ZMP
  stays inside the support polygon for the whole plan.
- Push test (in the planner): a lateral CoM-velocity perturbation produces a
  capture-point-based step that re-stabilizes `ξ`.

### Optional side quest
Hybrid Zero Dynamics on a **5-link planar biped** (not full Atlas): design a stable
limit cycle via virtual constraints. Great for intuition, hard to scale — keep it
as a separate `scripts/hzd_planar.py`, don't block the main line on it.

**📍 Milestone 2:** `scripts/phase2_gait_plan.py` — a smooth CoM + footstep plan
plotted with the ZMP and DCM.

---

## Phase 3 — Walk with Model-Based Control

**Goal:** Atlas walks ~0.3–0.5 m/s in MuJoCo and survives pushes, driven by a QP.

### Concepts & key equations
- **LIPM MPC (replaces preview):** at each tick solve a QP over a horizon that
  minimizes CoM/ZMP tracking + control effort, **subject to** the ZMP staying in
  the (moving) support polygon and CoM continuity. Decision variables: future ZMP
  or CoM jerk. MPC > preview because constraints are explicit and it re-plans.
- **Whole-body QP (the core controller):** solve, every control tick, for
  accelerations and contact forces (an inverse-dynamics QP):
  - variables `x = [q̈, λ]` (and/or `τ`),
  - **dynamics constraint:** `M q̈ + h = S^T τ + J_c^T λ`,
  - **contact constraint (no slip):** `J_c q̈ + J̇_c v = 0`,
  - **friction cones** on `λ` (linearized pyramid),
  - **torque limits** on `τ`,
  - **weighted task costs** (soft): CoM/DCM from the MPC, swing-foot trajectory,
    torso orientation, and a posture regularizer.
  Output `τ` goes to MuJoCo. This is the standard TSID/WBC pattern.
- **State machine:** double-support ↔ single-support with swing-foot timing from
  the Phase 2 plan; swing foot follows a smooth (e.g. cubic/cycloid) arc.

### Tasks
1. `mpc.py`: LIPM QP-MPC → CoM/DCM reference for the current horizon.
2. `wbc.py`: build and solve the whole-body QP with `qpsolvers`/`osqp`; map tasks
   and constraints as above.
3. `scripts/phase3_walk.py`: gait state machine + MPC + WBC + MuJoCo loop (torque
   control at ~1 kHz, MPC at ~50–100 Hz).

### Validation
- Walks ≥ 8 steps at 0.3–0.5 m/s without falling; feet don't slip (check `λ` in cone).
- Recovers from a scripted lateral push (apply `xfrc_applied` in MuJoCo).
- Torque stays within limits; CoM tracks the MPC reference.

### Pitfalls
QP infeasibility (soften task constraints, keep only physics hard); `J̇_c v` term;
contact switching discontinuities; control-rate vs sim-rate mismatch.

**📍 Milestone 3:** robust model-based walking in MuJoCo, with plots of CoM vs
reference and contact forces.

---

## Phase 4 — Walk with RL (learning-based)

**Goal:** a PPO velocity-tracking policy that walks and handles pushes + rough ground.

> Needs a GPU. Use **MuJoCo Playground** (JAX, fast) or **Isaac Lab**. Expect many
> million environment steps.

### Design
- **Observation:** base angular velocity, projected gravity vector, joint pos/vel,
  previous action, and the **velocity command** (vx, vy, yaw-rate).
- **Action:** target joint positions fed to a PD controller (standard, stable),
  not raw torques.
- **Reward:** track commanded velocity (main term) + alive bonus − penalties
  (torque, action rate, orientation, foot slip, joint limits).
- **Domain randomization:** ground friction, link masses, motor strength, control
  **latency**, and an **actuator model** (so sim torques behave like real motors).
- **Terrain:** flat → randomized rough patches as a curriculum.

### Tasks
1. `rl/env.py`: the MuJoCo (MJX) environment with the obs/action/reward above.
2. `rl/randomize.py`: domain randomization + actuator model.
3. `rl/train.py`: PPO (SB3 or Playground's trainer); log reward curves.

### Validation
- Holds commanded velocities (e.g. 0–0.6 m/s) with low tracking error.
- Survives pushes and rough terrain it never saw at those exact parameters.

**📍 Milestone 4:** an RL gait robust to pushes and uneven ground.

---

## Phase 5 — Combine model-based & learned

**Goal:** fuse Phase 3 and Phase 4, then compare honestly.

### Two routes (pick one to start)
- **Imitation / reference tracking:** use Phase 3 trajectories as a motion
  reference the policy imitates (DeepMimic / AMP-style reward). Cleaner gaits,
  faster learning.
- **Residual RL:** the policy outputs a *correction* added on top of the WBC
  torque. The model-based controller guarantees a baseline; RL fixes model error.

### Comparison (the actual learning payoff)
Evaluate all controllers on the **same** tests and tabulate:
| Metric | How to measure |
|--------|----------------|
| Robustness | max survivable push impulse; roughness level before failure |
| Energy | cost of transport = `∫ \|τ·q̇\| dt / (m g · distance)` |
| Naturalness | CoM/ZMP smoothness, foot-contact regularity, angular-momentum size |

**📍 Milestone 5:** a short write-up + plots comparing preview/MPC/WBC vs RL vs
hybrid on robustness, energy, and gait quality.

---

## Learning resources (worth reading alongside)
- **Kajita et al., *Introduction to Humanoid Robotics*** — LIPM, ZMP, preview control (Phases 1–2).
- **Pinocchio docs & examples** — `crba`, `nonLinearEffects`, `computeFrameJacobian`, `ccrba`.
- **Englsberger et al.** — Divergent Component of Motion / DCM walking (Phase 2–3).
- **TSID / `tsid` library** — a reference whole-body QP formulation (Phase 3).
- **Tedrake, *Underactuated Robotics* (MIT 6.832, free online)** — LIPM, ZMP, MPC, HZD.
- **MuJoCo Playground / Isaac Lab locomotion examples** — PPO + domain randomization (Phase 4).
- **Kajita cart-table & preview** and **OSQP docs** — for the QP mechanics.

## Dependency summary
| Phase | New dependencies |
|-------|------------------|
| 1 | `mujoco`, `pin`, `numpy`, `scipy`, `matplotlib` |
| 2 | (same) + `matplotlib` plots |
| 3 | + `qpsolvers`, `osqp` |
| 4 | + `torch`, `gymnasium`, `stable-baselines3` (or Isaac Lab / MuJoCo Playground), GPU |
| 5 | (union of 3 and 4) |

## Suggested order of attack
`0.4 MJCF model` → `Phase 1 dynamics + validation` → `Phase 2 planning` →
`Phase 3 WBC` → `Phase 4 RL` → `Phase 5 fusion`. Do not skip the Phase 1
MuJoCo-vs-Pinocchio check — it is the cheapest bug insurance you will buy.
