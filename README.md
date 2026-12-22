# Atlas V3 Dynamics — A ROS 2 / Gazebo Simulation Study of a 28-DOF Bipedal Humanoid

> A self-contained workspace for kinematic modelling, physics simulation, and
> open-loop gait synthesis of the Boston Dynamics **Atlas v3** humanoid, built on
> **ROS 2 (Jazzy)** and **Gazebo Sim (Harmonic)**.

<table>
  <tr>
    <td align="center" width="50%">
      <img src="assets/atlas_cad_model.png" alt="Atlas v3 3D CAD model" width="100%"><br>
      <sub><b>Fig. 1 — 3D CAD model.</b> Atlas v3 mechanical assembly with iRobot hands (URDF kinematic model, 28 DOF).</sub>
    </td>
    <td align="center" width="50%">
      <img src="assets/atlas_rviz.png" alt="Atlas v3 in RViz2" width="100%"><br>
      <sub><b>Fig. 2 — RViz2 (ROS 2).</b> <code>robot_state_publisher</code> + TF kinematic visualization of the nominal stand posture.</sub>
    </td>
  </tr>
  <tr>
    <td align="center" colspan="2">
      <img src="assets/atlas_gazebo_sim.png" alt="Atlas v3 in Gazebo Sim (Harmonic)" width="70%"><br>
      <sub><b>Fig. 3 — Gazebo Sim (Harmonic).</b> Atlas v3 in the harnessed world under rigid-body physics (gz-physics DART), nominal stand, real-time factor ≈ 1.0.</sub>
    </td>
  </tr>
</table>

---

## Abstract

This repository packages a complete description and simulation environment for the
Atlas v3 humanoid robot and a set of controllers that drive it in a modern physics
engine. The robot is represented by a dual kinematic model — a URDF tree for the ROS
2 / RViz ecosystem and a native SDFormat model for Gazebo Sim — kept consistent so
that visualization, physics, and control all reference the same 28 actuated degrees
of freedom. On top of the model we provide three layers of control: a per-joint
position interface, a whole-body pose/trajectory interface, and a parametric
**open-loop bipedal gait generator** based on quasi-static Zero-Moment-Point (ZMP)
reasoning. The intent is pedagogical: to make the kinematics, the sim/real topic
plumbing, and the mechanics of a walking cycle legible and reproducible, rather than
to deliver a production balance controller.

---

## 1. System Overview

```
                 ┌───────────────────────────────────────────────┐
                 │                 Control Layer                  │
                 │  control_atlas.py   atlas_walk.py   walker_node│
                 └───────┬───────────────────┬───────────────┬────┘
            gz topic /…/cmd_pos      joint_trajectory      /walk_cmd (ROS 2)
                         │                   │                   │
   ┌─────────────────────▼───────────────────▼───────────────────▼─────────────┐
   │                        Gazebo Sim (Harmonic) — physics                     │
   │   System plugins:  JointStatePublisher · JointTrajectoryController ·       │
   │                    JointPositionController · IMU                           │
   └───────────────┬─────────────────────────────────────┬──────────────────────┘
                   │ /model/atlas_v3/joint_states         │ /model/atlas_v3/imu
                   │                                      │
            ┌──────▼──────────────── ros_gz_bridge ───────▼──────┐
            │   /joint_states   /joint_trajectory   /imu  /clock │
            └──────┬─────────────────────────────────────────────┘
                   │ robot_state_publisher (URDF → TF)
                   ▼
                 RViz2  (kinematic visualization)
```

Two independent back-ends consume **the same joint configuration**:

* **Gazebo Sim (Harmonic)** runs rigid-body dynamics, contact, and gravity on the
  SDFormat model and exposes command/state topics through `gz-sim` system plugins.
* **ROS 2 + RViz2** visualizes the kinematic tree; `robot_state_publisher` turns the
  URDF plus incoming joint angles into a TF frame tree.

A thin **`ros_gz_bridge`** maps Gazebo transport topics to ROS 2 messages
(`sensor_msgs/JointState`, `trajectory_msgs/JointTrajectory`, `sensor_msgs/Imu`,
`rosgraph_msgs/Clock`), so either stack can be driven and observed from the other.

---

## 2. Kinematic & Dynamic Model

The robot is a floating-base tree with a **pelvis root link** and **28 actuated
revolute joints**:

| Chain          | Joints (DOF) | Names |
|----------------|:-----------:|-------|
| Torso          | 3           | `back_bkz/bky/bkx` |
| Neck           | 1           | `neck_ry` |
| Each arm (×2)  | 6           | `*_arm_shy/shx/ely/elx/wry/wrx` |
| Each leg (×2)  | 6           | `*_leg_hpz/hpx/hpy/kny/aky/akx` |

Naming convention: `hp` = hip, `kn` = knee, `ak` = ankle, `sh` = shoulder,
`el` = elbow, `wr` = wrist; the trailing `x/y/z` denote the rotation axis
(roll/pitch/yaw in the link frame).

### 2.1 Dual representation

| File | Format | Consumer | Role |
|------|--------|----------|------|
| `src/atlas_description/urdf/atlas_v3.urdf` | URDF | ROS 2 / RViz / MoveIt | kinematic tree, visual + collision meshes |
| `src/atlas_description/sdf/atlas_v3/model.sdf` | SDFormat | Gazebo Sim | inertias, joints, sensors, plugins |
| `src/atlas_description/urdf/atlas_v3_simple_shapes.urdf` | URDF | fast parsers / collision | primitive-geometry approximation |

Visual geometry is drawn from 96 mesh files (`.dae` / `.stl`) in `meshes_v3/`.
Meshes are referenced as `package://atlas_description/…` (URDF) and
`model://atlas_description/…` (SDF); both resolve against the workspace `src/`
directory via `AMENT_PREFIX_PATH` / `GZ_SIM_RESOURCE_PATH`, which the launch
scripts set automatically.

### 2.2 Interchangeable end-effectors

End-effector packages (`robotiq_hand_description`, `irobot_hand_description`,
`sandia_hand_description`), sensor heads (`multisense_sl_description`), and the
collision-filtering model (`atlas_self_filter_description`) are composed onto the
arms through xacro macros under `src/atlas_description/robots/` (e.g.
`atlas_v3_robotiq_hands.urdf.xacro`). This lets a single base model be reconfigured
with different hands or a stump without editing the core description.

---

## 3. Simulation Environments

Three Gazebo worlds support different experimental regimes
(`src/atlas_description/sdf/worlds/`):

| World | Base condition | Intended use |
|-------|----------------|--------------|
| `atlas_world.sdf`       | Free-standing on a ground plane | full dynamics, balance studies |
| `atlas_world_fixed.sdf` | Pelvis held by a fixed harness   | upper-body / manipulation / gait **kinematics** without a balance controller |
| `atlas_world_walk.sdf`  | Walking-oriented ground setup    | locomotion trials |

Because the gait generator in this repository is **open-loop** (§5), the harnessed
world `atlas_world_fixed.sdf` is the recommended default: it isolates the *shape* of
the motion from the *stabilization* problem, letting you verify joint coordination
before attempting free-standing balance.

---

## 4. Control Interfaces

The workspace exposes three progressively higher-level control abstractions.

**(a) Per-joint position commands.** Each joint publishes a Gazebo topic
`/model/atlas_v3/joint/<name>/cmd_pos` (`gz.msgs.Double`). This is the primitive the
Python tools ultimately drive.

**(b) Whole-body poses & trajectories — `scripts/control_atlas.py`.**
A CLI that lists joints and limits, applies named postures
(`stand`, `wave`, `crouch`, `t_pose`, `zero`), sets individual joints, and reports
state:

```bash
python3 src/atlas_description/scripts/control_atlas.py list-joints
python3 src/atlas_description/scripts/control_atlas.py pose stand
python3 src/atlas_description/scripts/control_atlas.py set-joint r_arm_ely 1.2
```

**(c) ROS 2 trajectory interface.** With the bridge running, standard
`trajectory_msgs/JointTrajectory` messages on `/joint_trajectory` are forwarded to
the Gazebo `JointTrajectoryController`, making the robot controllable from any ROS 2
node, MoveIt, or RViz.

See [`docs/GAZEBO_CONTROL_GUIDE.md`](docs/GAZEBO_CONTROL_GUIDE.md) for the exhaustive
command reference.

---

## 5. Bipedal Gait Synthesis

The locomotion controller (`scripts/atlas_walk.py`, and its ROS 2 node form
`atlas_walker_node.py`) generates a cyclic walking pattern analytically, as a
function of a single normalized **gait phase**. It is a *quasi-static, feed-forward*
pattern generator: it encodes the well-known ingredients of a statically-reasoned
biped step rather than solving a dynamic optimization online.

### 5.1 Gait phase

For stride period `T`, time `t` maps to a phase

```
φ(t) = (t mod T) / T  ∈ [0, 1)
```

The first half-cycle `φ ∈ [0, 0.5)` is **right-leg swing / left-leg stance**; the
second half `φ ∈ [0.5, 1)` swaps roles. Within each half, a local sub-phase
`s ∈ [0, 1]` parameterizes that step.

### 5.2 Lateral weight shift (ZMP reasoning)

To keep the Zero-Moment Point inside the support polygon of the stance foot during
single support, the pelvis and ankles roll sinusoidally to shift the Center of Mass
laterally over the loaded foot:

```
Δ_sway(φ) = A_s · sin(2π φ),     A_s = 0.025 rad
hip_roll (hpx)  ← −Δ_sway        ankle_roll (akx) ← +Δ_sway   (both legs)
```

This couples the two roll chains so the torso stays upright while the CoM tracks the
stance foot — the elementary condition for not toppling in the frontal plane.

### 5.3 Swing-foot elevation (cycloid-style clearance)

The swing foot is lifted with a smooth, zero-velocity-at-endpoints profile to avoid
scuffing:

```
lift(s) = h · sin(π s),          h = step height (default 0.04 m)
```

Foot height is then distributed across the sagittal leg joints so the shank folds
and the sole stays roughly level:

```
knee  (kny) ← kny₀ + 3.6 · lift
hip   (hpy) ← hpy₀ − pitch − 1.8 · lift
ankle (aky) ← aky₀ + pitch − 1.8 · lift
```

The `3.6`/`1.8` gains are the kinematic coupling that converts a desired foot
clearance into coordinated knee flexion and hip/ankle compensation.

### 5.4 Sagittal progression (forward walking)

In `walk` mode a forward foot displacement is injected through a phase-shifted
sagittal pitch, with the stance leg given a smaller counter-pitch to drive the body
forward:

```
pitch(s) = 0.5 · L · sin(2π s − π)      (swing leg)
stance_pitch = −0.3 · pitch(s)          (opposite leg)
```

where `L` is the step length. In `step` mode `L = 0`, producing marching in place.

### 5.5 Angular-momentum cancellation (arm counter-swing)

Opposite arms swing in counter-phase to cancel the vertical angular momentum
generated by the legs:

```
Δ_arm(φ) = 0.35 · sin(2π φ)
l_arm_ely ← ely₀ + Δ_arm       r_arm_ely ← ely₀ − Δ_arm
```

### 5.6 Execution modes

`atlas_walk.py` either pre-samples the whole trajectory (default 25 Hz) and ships it
as a single `JointTrajectory`, or streams per-joint `cmd_pos` commands in a live
loop (`--stream`). The ROS 2 node variant additionally subscribes to a `/walk_cmd`
`std_msgs/String` topic accepting `walk` / `step` / `stop` / `reset`, so the gait can
be switched online.

```bash
python3 src/atlas_description/scripts/atlas_walk.py --mode step --steps 8
python3 src/atlas_description/scripts/atlas_walk.py --mode walk --steps 10 --step-length 0.10 --step-height 0.05
```

### 5.7 Scope and limitations

The controller is deliberately **open-loop**: it consumes neither the published
joint states nor the pelvis IMU for feedback. It therefore reproduces the *geometry*
of a walking cycle and is stable under the harnessed world, but it does not close a
balance loop and will not, by itself, keep the free-standing robot upright under
disturbance. The IMU topic (`/model/atlas_v3/imu`) and bridged `/joint_states` are
exposed precisely so that a closed-loop stabilizer (e.g. a preview-control ZMP
tracker or whole-body QP) can be layered on top — a natural next step for study.

---

## 6. Repository Layout

```
Atlas-V3-Dynamics/
├── README.md                     ← this document
├── .gitignore
├── docs/
│   ├── GAZEBO_CONTROL_GUIDE.md   ← full command reference
│   └── UPSTREAM_PROVENANCE.md    ← origin of the model files
├── tools/                        ← dev utilities (lint, URDF helpers, SDF xslt)
└── src/                          ← colcon source space (ament_cmake packages)
    ├── atlas_description/        ← core ROS 2 package: model, worlds, launch, scripts
    │   ├── urdf/  sdf/  meshes_v3/  robots/  rviz/
    │   ├── launch/               ← atlas_bringup (recommended) · atlas_gz · atlas_sim_rviz
    │   └── scripts/              ← control_atlas · atlas_walk · walker_node · launchers
    └── (legacy ROS 1 description packages — COLCON_IGNORE'd, optional variants)
        atlas_self_filter_description/  vigir_atlas_addons_description/
        irobot_hand_description/  robotiq_hand_description/  sandia_hand_description/
        multisense_description_cr/  multisense_sl_description/
```

The generated `build/`, `install/`, and `log/` directories are intentionally
omitted and git-ignored; they are produced by `colcon build`.

---

## 7. Getting Started

### Prerequisites
* ROS 2 **Jazzy**
* Gazebo Sim **Harmonic** (`gz sim`)
* `ros_gz_bridge`, `ros_gz_sim`, `robot_state_publisher`, `rviz2`
  (`sudo apt install ros-jazzy-ros-gz ros-jazzy-robot-state-publisher`)

### Build

```bash
cd "Atlas-V3-Dynamics"
source /opt/ros/jazzy/setup.bash
colcon build          # builds atlas_description (the ROS 2 package)
source install/setup.bash
```

> **Note on the other packages.** Only `atlas_description` is a ROS 2 (`ament_cmake`)
> package. The hand and sensor description packages (`*_hand_description`,
> `multisense_*`, `atlas_self_filter_description`, `vigir_atlas_addons_description`)
> are **legacy ROS 1 (catkin)** packages and carry a `COLCON_IGNORE` file so colcon
> skips them — they are optional model variants and are not required by the core
> simulation. (Their meshes still live on disk for the hand/sensor xacro variants.)

### Run — ROS 2 launch (recommended)

```bash
# Everything: Gazebo + RViz2 (+ bridge if installed), harness world
ros2 launch atlas_description atlas_bringup.launch.py

# Walk forward in the walking world
ros2 launch atlas_description atlas_bringup.launch.py world:=walk walk:=true mode:=walk

# RViz only / Gazebo only
ros2 launch atlas_description atlas_bringup.launch.py gz:=false
ros2 launch atlas_description atlas_bringup.launch.py rviz:=false
```

| Argument | Default | Values |
|---|---|---|
| `world` | `fixed` | `fixed` (pelvis harness), `free` (ground), `walk` (walking rail) |
| `gz`    | `true`  | launch Gazebo Sim |
| `rviz`  | `true`  | launch RViz2 |
| `walk`  | `false` | auto-start the gait controller |
| `mode`  | `step`  | `step` (march in place), `walk` (forward) |

If `ros_gz_bridge` is not installed, the launch file automatically falls back to
`joint_state_publisher` so RViz still receives correctly-timestamped `/joint_states`
and the model renders fully connected.

### Run — shell scripts (no build needed)

```bash
./src/atlas_description/scripts/launch_sim.sh fixed     # Gazebo physics only
./src/atlas_description/scripts/launch_sim_rviz.sh      # Gazebo + RViz2 + walker
./src/atlas_description/scripts/launch_sim_rviz.sh walk # …forward walking
```

> The shell launchers locate the workspace relative to their own path, so they work
> unchanged under this `src/` layout regardless of the current directory.

---

## 8. Provenance & License

The Atlas description files originate from the OSRF **drcsim** project
(`drcsim_4.2_prerelease`) and the **team-vigir** `vigir_atlas_common` collection,
subsequently ported to ROS 2 Jazzy and Gazebo Harmonic. In particular, the base
URDF was taken from
[`team-vigir/vigir_atlas_common` → `atlas_description/urdf/atlas.urdf`](https://github.com/team-vigir/vigir_atlas_common/blob/master/atlas_description/urdf/atlas.urdf)
and then modified for this project. See
[`docs/UPSTREAM_PROVENANCE.md`](docs/UPSTREAM_PROVENANCE.md). Package code is released
under **Apache-2.0** (see individual `package.xml` files); the original model assets
retain their upstream licenses.
