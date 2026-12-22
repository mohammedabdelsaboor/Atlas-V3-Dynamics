# Atlas V3 Dynamics — A ROS 2 / Gazebo Simulation Study of a 28-DOF Bipedal Humanoid

<p align="center">
  <a href="https://mohammedabdelsaboor.github.io/Atlas-V3-Dynamics/"><img alt="Launch the interactive 3D viewer" src="https://img.shields.io/badge/%E2%96%B6%20Launch-Interactive%203D%20Viewer-ffb020?style=for-the-badge&labelColor=1b1f27"></a>
</p>

<p align="center">
  <img alt="ROS 2 Jazzy" src="https://img.shields.io/badge/ROS%202-Jazzy-22314E?logo=ros&logoColor=white">
  <img alt="Gazebo Harmonic" src="https://img.shields.io/badge/Gazebo-Harmonic-F58113">
  <img alt="MuJoCo" src="https://img.shields.io/badge/MuJoCo-physics-0B7285">
  <img alt="Pinocchio" src="https://img.shields.io/badge/Pinocchio-rigid--body%20dynamics-6F42C1">
  <img alt="three.js" src="https://img.shields.io/badge/three.js-WebGL%20viewer-000000?logo=threedotjs&logoColor=white">
  <a href="https://github.com/mohammedabdelsaboor/Atlas-V3-Dynamics/actions/workflows/pages.yml"><img alt="Viewer deployment status" src="https://github.com/mohammedabdelsaboor/Atlas-V3-Dynamics/actions/workflows/pages.yml/badge.svg"></a>
</p>

> A self-contained workspace for kinematic modelling, physics simulation, and
> open-loop gait synthesis of the Boston Dynamics **Atlas v3** humanoid, built on
> **ROS 2 (Jazzy)** and **Gazebo Sim (Harmonic)** — with an
> **[interactive 3D viewer](https://mohammedabdelsaboor.github.io/Atlas-V3-Dynamics/)**
> that runs in the browser.

<p align="center">
  <a href="https://mohammedabdelsaboor.github.io/Atlas-V3-Dynamics/?anim=walk">
    <img src="assets/viewer_demo.gif" alt="The interactive 3D viewer: Atlas v3 walking while the joint sliders, gait phase and centre-of-mass telemetry update live" width="100%">
  </a>
  <br>
  <sub><b>Interactive 3D viewer</b> — this repository's URDF and meshes, rendered with three.js in the browser. <b>Click the animation to open it.</b></sub>
</p>

<p align="center">
  <b>Open the viewer in a pose:</b>
  <a href="https://mohammedabdelsaboor.github.io/Atlas-V3-Dynamics/?pose=stand">Stand</a> ·
  <a href="https://mohammedabdelsaboor.github.io/Atlas-V3-Dynamics/?pose=crouch">Crouch</a> ·
  <a href="https://mohammedabdelsaboor.github.io/Atlas-V3-Dynamics/?pose=wave">Wave</a> ·
  <a href="https://mohammedabdelsaboor.github.io/Atlas-V3-Dynamics/?pose=zero&amp;axes=1">Joint axes</a>
  &nbsp;|&nbsp; <b>or a motion:</b>
  <a href="https://mohammedabdelsaboor.github.io/Atlas-V3-Dynamics/?anim=walk">Walk</a> ·
  <a href="https://mohammedabdelsaboor.github.io/Atlas-V3-Dynamics/?anim=step">Step in place</a> ·
  <a href="https://mohammedabdelsaboor.github.io/Atlas-V3-Dynamics/?anim=phase1">Phase 1 squat</a>
</p>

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

## Interactive 3D Viewer

**[▶ Open the viewer](https://mohammedabdelsaboor.github.io/Atlas-V3-Dynamics/)** — nothing to
install; it runs in any desktop or mobile browser with WebGL.

The viewer loads this repository's own `atlas_v3.urdf` and STL meshes, rebuilds the
kinematic tree in the browser, and drives it with motions ported line-for-line from the
project's scripts:

| You can… | Source in this repository |
|---|---|
| Pose all **28 joints** with sliders bounded by the joint limits, or **drag a limb** directly | `<limit lower/upper>` of each revolute joint in `atlas_v3.urdf` |
| Apply the named poses **Zero, Stand, Crouch, Arms down, Wave** | `PREDEFINED_POSES` in `scripts/control_atlas.py` |
| Replay the **walk** and **step-in-place** gait; tune stride `T`, step length `L`, step height `h` | `compute_gait_angles()` in `scripts/atlas_walk.py` — the equations of §5 |
| Replay the **Phase 1 squat-and-sway** posture schedule | `targets(t)` in `control/scripts/phase1_stand_squat.py` |
| Watch the **centre of mass** against the **support polygon**, with the stability margin | link masses and CoM offsets from the URDF `<inertial>` tags |
| **Mirror** left/right edits, **harness** the pelvis, show **joint axes** or wireframe | — |
| **Copy a pose** as a Python dict, or **share a link** to the exact pose | paste into `control_atlas.py` or the Phase 1 script |

> **Reading the support-polygon overlay.** With the default gait (`T` = 1.2 s,
> `L` = 0.10 m, `h` = 0.04 m) the swing foot clears the viewer's 12 mm contact threshold
> only early in each swing, at roughly φ ≈ 0.1–0.25 and 0.6–0.75. In those
> single-support windows the CoM projection sits about 1 cm outside the stance foot
> (0.6–1.3 cm in the frames of the animation above) and the overlay turns red; with both
> soles down the margin is 9–10 cm. That is §5.7 in numbers: the open-loop gait is only
> quasi-statically reasoned, so it needs the harness (or a closed-loop balance
> controller) to stay upright.

<details>
<summary><b>Controls &amp; keyboard shortcuts</b></summary>

| Input | Action |
|---|---|
| Drag on empty space | Orbit the camera |
| Right-drag / two-finger drag | Pan |
| Scroll / pinch | Zoom |
| Hover a link | Show the link, its parent joint, angle and limits |
| Drag a link | Rotate its parent joint |
| Click a link | Jump to that joint's slider |
| <kbd>Space</kbd> | Play / pause the motion |
| <kbd>R</kbd> | Reset the camera |
| <kbd>H</kbd> | Hide / show the control panel |

</details>

<details>
<summary><b>URL parameters</b> — link straight to a state</summary>

| Parameter | Example | Effect |
|---|---|---|
| `pose` | `?pose=crouch` | start in a named pose: `zero`, `stand`, `crouch`, `t_pose`, `wave` |
| `anim` | `?anim=phase1` | start a motion: `walk`, `step`, `phase1` |
| `T`, `L`, `h` | `?anim=walk&L=0.2&h=0.08` | gait stride time [s], step length [m], step height [m] |
| `speed` | `?anim=walk&speed=0.5` | playback speed |
| `t` | `?anim=walk&t=0.3` | freeze the motion at time *t* [s] |
| `az`, `el`, `dist` | `?az=90&el=10` | camera azimuth / elevation [deg] and distance [m] |
| `axes`, `com` | `?axes=1&com=0` | show the joint axes / hide the CoM overlay |
| `ui` | `?ui=0` | hide every panel for a clean view |
| `#q=…` | made by **Share link** | an exact 28-joint pose |

</details>

<details>
<summary><b>How it works</b> · run it locally</summary>

```mermaid
flowchart LR
  U["atlas_v3.urdf<br/>meshes_v3/*.stl"] --> P["URDF parser<br/>links · joints · inertials"]
  P --> T["three.js kinematic tree<br/>joint origin · axis · limits"]
  M["motions.js<br/>control_atlas.py poses<br/>atlas_walk.py gait<br/>Phase 1 schedule"] --> T
  T --> K["every frame:<br/>plant the feet, CoM,<br/>support polygon"]
  K --> R["WebGL render<br/>+ panel and HUD"]
```

* `viewer/index.html` holds the layout and styling, `viewer/main.js` the URDF parser,
  kinematic tree, picking and CoM/support analysis, and `viewer/motions.js` the poses and
  gait. There is no build step; three.js is loaded from a CDN.
* Joint origins follow the URDF convention `R = Rz(yaw)·Ry(pitch)·Rx(roll)`; the Z-up model
  is rotated into three.js's Y-up frame.
* During gait replay the stance foot is held fixed, so the pelvis travels over it; the feet
  are kept on the floor unless **Harness pelvis** is on. This is kinematics only — there is
  no physics in the browser.
* The CoM is the mass-weighted mean of every link's `<inertial>` origin (150.3 kg in total);
  the support polygon is the convex hull of the soles within 12 mm of the floor.
* Every push that touches `viewer/`, the URDF or the meshes redeploys the site through
  [`.github/workflows/pages.yml`](.github/workflows/pages.yml).
* The animation at the top of this README is recorded from the viewer itself, one
  headless-Firefox screenshot per frame:
  [`tools/viewer_capture/make_readme_media.sh`](tools/viewer_capture/make_readme_media.sh)
  re-records it (and the site's preview image) after the viewer changes.

To run it locally, serve the repository root with any static file server:

```bash
python3 -m http.server 8000
# then open http://localhost:8000/viewer/
```

</details>

---

## 1. System Overview

```mermaid
flowchart TB
  subgraph CL["Control layer"]
    direction LR
    CA["control_atlas.py"]
    AW["atlas_walk.py"]
    WN["atlas_walker_node.py"]
  end
  GZ["<b>Gazebo Sim (Harmonic) — physics</b><br/>System plugins: JointStatePublisher · JointTrajectoryController<br/>JointPositionController · IMU"]
  BR["<b>ros_gz_bridge</b><br/>/joint_states · /joint_trajectory · /imu · /clock"]
  RV["<b>RViz2</b><br/>kinematic visualization"]
  CA -- "gz topic /…/cmd_pos" --> GZ
  AW -- "joint_trajectory" --> GZ
  WN -- "/walk_cmd (ROS 2)" --> GZ
  GZ -- "/model/atlas_v3/joint_states" --> BR
  GZ -- "/model/atlas_v3/imu" --> BR
  BR -- "robot_state_publisher (URDF → TF)" --> RV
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
├── .github/workflows/pages.yml   ← deploys the 3D viewer to GitHub Pages
├── assets/                       ← figures and animations used in this README
├── viewer/                       ← interactive 3D viewer (three.js, no build step)
│   └── index.html · main.js · motions.js
├── control/                      ← MuJoCo + Pinocchio control stack (Phase 1: stand/squat)
├── docs/
│   ├── CONTROL_ROADMAP.md        ← five-phase control plan (LIPM/ZMP → whole-body QP → RL)
│   ├── GAZEBO_CONTROL_GUIDE.md   ← full command reference
│   └── UPSTREAM_PROVENANCE.md    ← origin of the model files
├── tools/                        ← dev utilities (lint, URDF helpers, SDF xslt)
│   └── viewer_capture/           ← re-records the viewer animation and preview in assets/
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
