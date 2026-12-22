# Atlas V3 Dynamics: modelling, simulation and model-based control of a 28-DOF humanoid

<p align="center">
  <a href="https://mohammedabdelsaboor.github.io/Atlas-V3-Dynamics/"><img alt="Open the interactive 3D viewer" src="https://img.shields.io/badge/%E2%96%B6%20Open-Interactive%203D%20Viewer-ffb020?style=for-the-badge&labelColor=1b1f27"></a>
</p>

<p align="center">
  <img alt="ROS 2 Jazzy" src="https://img.shields.io/badge/ROS%202-Jazzy-22314E?logo=ros&logoColor=white">
  <img alt="Gazebo Harmonic" src="https://img.shields.io/badge/Gazebo-Harmonic-F58113">
  <img alt="MuJoCo" src="https://img.shields.io/badge/MuJoCo-physics-0B7285">
  <img alt="Pinocchio" src="https://img.shields.io/badge/Pinocchio-rigid--body%20dynamics-6F42C1">
  <img alt="three.js" src="https://img.shields.io/badge/three.js-WebGL%20viewer-000000?logo=threedotjs&logoColor=white">
  <a href="https://github.com/mohammedabdelsaboor/Atlas-V3-Dynamics/actions/workflows/pages.yml"><img alt="Viewer deployment status" src="https://github.com/mohammedabdelsaboor/Atlas-V3-Dynamics/actions/workflows/pages.yml/badge.svg"></a>
</p>

<table>
  <tr>
    <td align="center" width="33%"><a href="demos/jump.mp4"><img src="demos/jump.gif" alt="Vertical jump in MuJoCo" width="100%"></a><br><sub>(a) Vertical jump</sub></td>
    <td align="center" width="33%"><a href="demos/balance_push.mp4"><img src="demos/balance_push.gif" alt="Push recovery in MuJoCo" width="100%"></a><br><sub>(b) Push recovery</sub></td>
    <td align="center" width="33%"><a href="demos/walk_mujoco.mp4"><img src="demos/walk_mujoco.gif" alt="Closed-loop walking in MuJoCo" width="100%"></a><br><sub>(c) Closed-loop walking</sub></td>
  </tr>
</table>
<p align="center"><sub><b>Figure 1.</b> MuJoCo simulations under torque control at 1 kHz: (a) torque-limited vertical jump,
(b) recovery from a 52 N·s push by the DCM ankle strategy, (c) walking executed by a whole-body QP controller.
Click a panel for the full video (MP4); all videos are listed in <a href="#simulation-videos">Simulation videos</a>.</sub></p>

## Abstract

This repository models the Boston Dynamics Atlas v3 humanoid (150.3 kg,
28 actuated joints) and studies how far its behaviour in simulation can be
predicted from its equations of motion. One URDF description feeds three
engines: Gazebo Harmonic with ROS 2 Jazzy for the complete robot with a head
lidar and depth camera, Pinocchio for every model-based calculation, and MuJoCo
for torque-level control experiments. Before any controller is trusted, the
Pinocchio and MuJoCo models are shown to agree to round-off. Four studies then
compare simulation with prediction: push recovery by the ankle strategy, a
walking plan by ZMP preview control executed in closed loop by a whole-body
QP controller, a torque-limited vertical jump, and the two range sensors
against ray casting. In each case the governing equation is
derived, its parameters are computed from the model, and the simulated result
is compared with it quantitatively. All numbers, figures, videos and the
browser replays are produced by scripts in this repository.

## Results

| Study | Prediction | Simulation | Note |
|---|---|---|---|
| Model: Pinocchio against MuJoCo, 200 random states | identical | $M$, $h$ relative difference $3 \times 10^{-8}$ | [01](docs/calculations/01_model.md), [03](docs/calculations/03_dynamics.md) |
| Quiet stance: sole force | $mg/2$ = 737.2 N | 737.2 N | [01](docs/calculations/01_model.md) |
| Push recovery: critical impulse (ankle pendulum) | 56.9 N·s | 57.2 N·s forward, 57.1 N·s backward | [04](docs/calculations/04_balance_zmp.md) |
| Push recovery: pendulum frequency $\omega^2$ | 7.73 s⁻² (point mass 9.03) | 7.80 ± 0.01 s⁻² | [04](docs/calculations/04_balance_zmp.md) |
| Push recovery: capture-point condition | recover iff $\xi$ behind the CoP limit | 40 of 40 trials | [04](docs/calculations/04_balance_zmp.md) |
| Walking plan: multibody ZMP against reference | 0 | 7.5 mm max, 2.3 mm RMS | [05](docs/calculations/05_gait.md) |
| Walking plan: peak joint torque | below limit | 92 % of the knee limit | [05](docs/calculations/05_gait.md) |
| Closed-loop walk: CoM against the plan | 0 | 0.23 mm max over 9 steps | [08](docs/calculations/08_walking.md) |
| Closed-loop walk: measured ZMP | multibody ZMP of the plan | 2.5 mm RMS | [08](docs/calculations/08_walking.md) |
| Closed-loop walk: knee torque, single support | plan inverse dynamics | 4.3 N·m RMS | [08](docs/calculations/08_walking.md) |
| Jump: apex height | 1.1099 m (from the lift-off state) | 1.1092 m | [06](docs/calculations/06_jump.md) |
| Jump: flight time | 0.183 s | 0.182 s | [06](docs/calculations/06_jump.md) |
| Jump: push impulse | $m\,\Delta v$ = 132.8 N·s | 132.5 N·s | [06](docs/calculations/06_jump.md) |
| Jump: integration drift in flight | $\propto \Delta t$ | halves when $\Delta t$ halves | [06](docs/calculations/06_jump.md) |
| Lidar range error | σ = 10 mm (noise model) | mean −0.4 mm, σ 10.7 mm | [07](docs/calculations/07_sensors.md) |
| Depth error, mean of 10 frames | σ/√10 = 1.58 mm | mean +0.17 mm, σ 1.64 mm | [07](docs/calculations/07_sensors.md) |

The derivations and the discussion of each comparison, including where and why
simulation and model differ, are in [`docs/calculations`](docs/calculations).

## Simulation videos

Every video is rendered by the experiment script named in the table from the
logged simulation state, in the same white figure style as the browser viewer.
The GIFs in this README are short excerpts; click a link for the full MP4.

| Video | Length | Content | Script | Note |
|---|---|---|---|---|
| [Vertical jump](demos/jump.mp4) | 10.4 s | real time, then the push-off, flight and landing at 0.25× speed | `experiments/jump_experiment.py --video` | [06](docs/calculations/06_jump.md) |
| [Push recovery](demos/balance_push.mp4) | 7.4 s | pushes of 90 % of the critical impulse, forward and backward, with the heel-to-toe gauge of CoM, DCM and CoP limits | `experiments/balance_push.py --video` | [04](docs/calculations/04_balance_zmp.md) |
| [Closed-loop walking](demos/walk_mujoco.mp4) | 17.2 s | nine steps (1.6 m) by the whole-body QP controller | `experiments/walk_mujoco.py --video` | [08](docs/calculations/08_walking.md) |
| [Walking plan](demos/gait_plan.mp4) | 16.2 s | kinematic playback of the plan with a top view of ZMP reference, multibody ZMP and CoM (not a dynamic simulation) | `experiments/gait_preview.py --video` | [05](docs/calculations/05_gait.md) |

<p align="center">
  <a href="demos/gait_plan.mp4"><img src="demos/gait_plan.gif" alt="Kinematic playback of the walking plan" width="70%"></a>
  <br>
  <sub><b>Figure 2.</b> Walking plan from ZMP preview control and whole-body IK, played back kinematically.
  The inset shows the ZMP reference (black), the multibody ZMP of the motion (orange) and the CoM (blue).
  Figure 1(c) is the same plan executed in closed loop.</sub>
</p>

## Interactive 3D viewer

The [viewer](https://mohammedabdelsaboor.github.io/Atlas-V3-Dynamics/) runs in
the browser (WebGL, nothing to install). It parses this repository's URDF and
meshes, rebuilds the kinematic tree with three.js, and draws the centre of mass
against the support polygon. The page is laid out like a paper figure:

- Its Figure 1 is the 3D scene, with a world-frame triad, a scale bar and a caption
  that names the source script and the calculation note of what is shown.
- Figure 2a is the ground plane seen from above: soles in contact, support
  polygon, planned footholds and the path of the CoM projection.
- Figure 2b plots one CoM coordinate, or the stability margin *d*, against
  time. For a recorded run it shows the whole run with its phases shaded.
- Table 1 lists the current state in SI units.

<p align="center">
  <a href="https://mohammedabdelsaboor.github.io/Atlas-V3-Dynamics/?anim=jump&amp;speed=0.4">
    <img src="assets/viewer_demo.gif" alt="The interactive 3D viewer replaying the recorded MuJoCo jump in slow motion" width="100%">
  </a>
  <br>
  <sub><b>Figure 3.</b> The viewer replaying the recorded MuJoCo jump at 0.4× speed. Click to open it.</sub>
</p>

- Pose the 28 joints with sliders limited to the URDF joint ranges, or drag a
  limb; copy the pose as a Python dict or share a link to it.
- Play the named poses and the open-loop gait of the ROS scripts (section 4).
- Replay the recorded runs of the experiments: the
  [jump](https://mohammedabdelsaboor.github.io/Atlas-V3-Dynamics/?anim=jump),
  the [push recovery](https://mohammedabdelsaboor.github.io/Atlas-V3-Dynamics/?anim=push),
  the [closed-loop walk](https://mohammedabdelsaboor.github.io/Atlas-V3-Dynamics/?anim=walk_mujoco)
  and the [walking plan](https://mohammedabdelsaboor.github.io/Atlas-V3-Dynamics/?anim=walk_plan).
  The pelvis pose and joint angles are played back exactly as recorded
  (`viewer/replays/*.json`); click or drag the time bar or Figure 2b to seek.

<details>
<summary>Controls and URL parameters</summary>

| Input | Action |
|---|---|
| Drag / right-drag / scroll | orbit / pan / zoom |
| Hover or drag a link | show or rotate its parent joint |
| <kbd>Space</kbd>, <kbd>R</kbd>, <kbd>H</kbd> | play or pause, reset the camera, hide the controls |
| Hover / click Figure 2b | read a value / seek in a recorded run |

| Parameter | Example | Effect |
|---|---|---|
| `pose` | `?pose=crouch` | start in a pose: `zero`, `stand`, `crouch`, `t_pose`, `wave` |
| `anim` | `?anim=jump` | start a motion: `walk`, `step`, `phase1`, or a recorded run: `jump`, `push`, `walk_mujoco`, `walk_plan` |
| `T`, `L`, `h` | `?anim=walk&L=0.2` | gait period [s], step length [m], step height [m] |
| `speed`, `t` | `?anim=jump&speed=0.25` | playback speed; start (frozen) at time *t* [s] |
| `az`, `el`, `dist` | `?az=90&el=10` | camera azimuth and elevation [deg], distance [m] |
| `axes`, `com`, `ui` | `?axes=1&com=0&ui=0` | joint axes, CoM overlay, page around Figure 1 |
| `panel`, `plot` | `?panel=0&plot=d` | hide the controls; quantity of Figure 2b: `cx`, `cy`, `cz`, `d` |

To run it locally: `python3 -m http.server 8000` in the repository root, then
open <http://localhost:8000/viewer/>. The site is redeployed by
[`.github/workflows/pages.yml`](.github/workflows/pages.yml) whenever `viewer/`,
the URDF or the meshes change.

</details>

## 1. Model

<table>
  <tr>
    <td align="center" width="50%"><img src="assets/atlas_cad_model.png" alt="Atlas v3 CAD model" width="100%"><br><sub>(a) CAD model</sub></td>
    <td align="center" width="50%"><img src="assets/atlas_rviz.png" alt="Atlas v3 in RViz2" width="100%"><br><sub>(b) RViz2</sub></td>
  </tr>
</table>
<p align="center"><sub><b>Figure 4.</b> (a) CAD model of Atlas v3 with iRobot hands; (b) the URDF and its TF tree in RViz2.</sub></p>

The robot is a floating base (the pelvis) with 28 revolute joints: back
`back_bkz/bky/bkx`, neck `neck_ry`, and per side the arm
`arm_shy/shx/ely/elx/wry/wrx` and the leg `leg_hpz/hpx/hpy/kny/aky/akx`
(`hp` hip, `kn` knee, `ak` ankle, `sh` shoulder, `el` elbow, `wr` wrist; the
last letter is the rotation axis).

| File | Used by |
|---|---|
| `src/atlas_description/urdf/atlas_v3.urdf` | ROS 2 (`robot_state_publisher`, RViz), Pinocchio, the viewer |
| `src/atlas_description/sdf/atlas_v3/model.sdf` | Gazebo: inertias, joint controllers, IMU, lidar, depth camera |
| `control/models/atlas_v3.xml` (generated by `make_mjcf.py`) | MuJoCo |

The mass properties, the stance geometry and the joint limits that shape the
experiments (the knee is limited to 220 N·m) are tabulated in
[note 1](docs/calculations/01_model.md).

## 2. Simulation environments

<p align="center">
  <img src="assets/atlas_gazebo_sim.png" alt="Atlas v3 in Gazebo Harmonic" width="70%">
  <br>
  <sub><b>Figure 5.</b> Atlas v3 in Gazebo Harmonic, harnessed world (<code>world:=fixed</code>).</sub>
</p>

| Engine | Purpose |
|---|---|
| Gazebo Harmonic + ROS 2 Jazzy | Full robot with sensors and ROS interfaces; position-controlled joints; open-loop gait |
| MuJoCo 4.1 | Torque control at 1 kHz: balance, push recovery, walking, jump |
| Pinocchio 4.1 | Kinematics, dynamics, centroidal momentum, IK, plans; the reference model |
| Isaac Sim 5.1 (PhysX) | The same experiments and a ROS 2 scene; asset built and checked, simulation not run yet (needs an NVIDIA GPU), see [`isaac/`](isaac/README.md) |

The [`isaac/`](isaac/README.md) folder converts the URDF to USD and runs the
MuJoCo controllers unchanged with Isaac Sim as the physics engine. The
controllers read the state from a MuJoCo copy that is never stepped, and only
the physics changes. On the MuJoCo engine this runner gives every published
number exactly. On Isaac Sim it has not been run, because the project machine
has an AMD GPU and Isaac Sim's physics needs CUDA. No result in this README
comes from Isaac Sim. Details and the model checks are in
[note 9](docs/calculations/09_isaac_sim.md).

Gazebo worlds (`src/atlas_description/sdf/worlds/`):

| `world:=` | File | Use |
|---|---|---|
| `fixed` (default) | `atlas_world_fixed.sdf` | pelvis on a harness; joint motion without balance |
| `free` | `atlas_world.sdf` | robot free on the ground |
| `walk` | `atlas_world_walk.sdf` | walking trials |
| `sensors` | `atlas_world_sensors.sdf` | harnessed robot in a room with known targets, for the lidar and camera |

## 3. Sensors

<table>
  <tr>
    <td align="center" width="50%"><img src="demos/sensor_lidar_scan.png" alt="Head lidar scan of the sensor room" width="100%"><br><sub>(a) Head lidar</sub></td>
    <td align="center" width="50%"><img src="demos/sensor_camera_rgb.png" alt="Head camera image" width="100%"><br><sub>(b) Head camera</sub></td>
  </tr>
</table>
<p align="center"><sub><b>Figure 6.</b> The sensor room seen by the head sensors in Gazebo: (a) one 900 × 16 lidar scan; (b) the colour image of the RGB-D camera.</sub></p>

The head carries a 3D lidar (900 × 16 rays, 10 Hz, σ = 10 mm) and an RGB-D
camera (640 × 480, 60° field of view, 15 Hz, σ = 5 mm). The ROS bridge
publishes `/head_lidar/points`, `/head_camera/image`, `/head_camera/depth_image`,
`/head_camera/points` and `/head_camera/camera_info`, and
`rviz/atlas_sensors.rviz` shows them. Their measurements are compared with
ray casting through the room geometry in [note 7](docs/calculations/07_sensors.md).

## 4. Joint control and open-loop gait in Gazebo

Each joint takes position commands on `/model/atlas_v3/joint/<name>/cmd_pos`;
with the bridge running, `trajectory_msgs/JointTrajectory` messages on
`/joint_trajectory` go to Gazebo's trajectory controller.
`scripts/control_atlas.py` applies named poses and single joints:

```bash
python3 src/atlas_description/scripts/control_atlas.py pose stand
python3 src/atlas_description/scripts/control_atlas.py set-joint r_arm_ely 1.2
```

`scripts/atlas_walk.py` (and the ROS 2 node `atlas_walker_node.py`) generates a
periodic gait as a function of the phase $\varphi = (t \bmod T)/T$: a lateral
sway $\pm 0.025\,\sin 2\pi\varphi$ rad on hip and ankle roll, a swing-foot lift
$\ell = h \sin \pi s$ distributed over knee, hip and ankle pitch
($\Delta q_{kn} = 3.6\,\ell$, $\Delta q_{hp} = \Delta q_{ak} = -1.8\,\ell$), a
forward pitch $0.5\,L \sin(2\pi s - \pi)$ for step length $L$, and arm
counter-swing. It is open loop and needs the harness;
the closed-loop work is in the MuJoCo studies. Full command reference:
[GAZEBO_CONTROL_GUIDE](docs/guides/GAZEBO_CONTROL_GUIDE.md).

## 5. Model-based control studies

| Study | Method | Note |
|---|---|---|
| Push recovery | Rigid ankle-pendulum model, DCM controller with saturated CoP, capture-point condition | [04](docs/calculations/04_balance_zmp.md) |
| Walking plan | Footsteps, ZMP preview control (Kajita 2003), whole-body IK, multibody ZMP, second preview stage | [05](docs/calculations/05_gait.md) |
| Vertical jump | Posture family with zero centroidal angular momentum, torque-limited thrust and landing, inverse-dynamics feed-forward | [06](docs/calculations/06_jump.md) |
| Closed-loop walking | Whole-body inverse-dynamics QP (friction, CoP and torque limits) tracking the walking plan at 1 kHz; push tolerance | [08](docs/calculations/08_walking.md) |

The next steps (footstep adjustment after a push, walking in Gazebo, footstep
placement from the lidar) are listed in the [roadmap](docs/guides/CONTROL_ROADMAP.md).

## 6. Repository layout

```
Atlas-V3-Dynamics/              colcon workspace root
├── src/atlas_description/      ROS 2 package: URDF, SDF, meshes, worlds, launch, RViz, scripts
├── control/                    Python control library (Pinocchio + MuJoCo) and tests
├── experiments/                one script per study
├── results/data/               raw numbers (CSV, JSON) written by the experiments
├── results/graphs/             figures
├── demos/                      videos and images
├── docs/calculations/          derivations and comparisons, one note per topic
├── docs/guides/                Gazebo command reference, roadmap, model provenance
├── isaac/                      Isaac Sim: URDF to USD, engine layer, experiment runner, ROS 2 scene
├── viewer/                     browser viewer (three.js) and recorded replays
├── assets/                     images used in this README
└── tools/                      lint and capture utilities
```

The legacy ROS 1 hand and sensor description packages under `src/` carry a
`COLCON_IGNORE` file; only `atlas_description` is built.

## 7. Reproducing the results

ROS 2 workspace:

```bash
source /opt/ros/jazzy/setup.bash
colcon build && source install/setup.bash
ros2 launch atlas_description atlas_bringup.launch.py                 # harness world, Gazebo + RViz
ros2 launch atlas_description atlas_bringup.launch.py world:=sensors  # lidar and depth camera
ros2 launch atlas_description atlas_bringup.launch.py world:=walk walk:=true mode:=walk
```

| Launch argument | Default | Values |
|---|---|---|
| `world` | `fixed` | `fixed`, `free`, `walk`, `sensors` |
| `gz`, `rviz` | `true` | start Gazebo, RViz2 |
| `walk`, `mode` | `false`, `step` | start the open-loop gait, `step` or `walk` |

Control library and experiments:

```bash
python3 -m venv ~/atlas-venv && source ~/atlas-venv/bin/activate
pip install -r control/requirements.txt
python control/models/make_mjcf.py
(cd control && python -m pytest)

python experiments/model_verification.py
python experiments/balance_push.py      # add --video for demos/
python experiments/gait_preview.py
python experiments/jump_experiment.py
python experiments/walk_mujoco.py       # closed-loop walk and push test, ~4 min
python experiments/sensor_validation.py # uses results/data/sensor_capture.npz
```

`experiments/sensor_capture.py` records a new sensor capture from Gazebo with
the system Python of a sourced ROS 2 shell. See
[`experiments/README.md`](experiments/README.md) for details.

Isaac Sim (NVIDIA RTX GPU; setup in [`isaac/README.md`](isaac/README.md)):

```bash
~/isaacsim/python.sh isaac/convert_urdf.py                # URDF -> USD
python isaac/check_usd_model.py                          # USD against URDF
~/isaacsim/python.sh isaac/run.py --engine isaac --task all
~/isaacsim/python.sh isaac/ros2_bridge.py --world sensors --fix-base
python isaac/run.py --engine mujoco --task all           # the runner on MuJoCo, any machine
```

## References

1. S. Kajita, F. Kanehiro, K. Kaneko, K. Fujiwara, K. Harada, K. Yokoi, H. Hirukawa,
   "Biped walking pattern generation by using preview control of zero-moment point",
   IEEE ICRA, 2003.
2. S. Kajita, H. Hirukawa, K. Harada, K. Yokoi, *Introduction to Humanoid Robotics*,
   Springer, 2014.
3. J. Pratt, J. Carff, S. Drakunov, A. Goswami, "Capture point: a step toward humanoid
   push recovery", IEEE-RAS Humanoids, 2006.
4. J. Englsberger, C. Ott, A. Albu-Schäffer, "Three-dimensional bipedal walking control
   based on divergent component of motion", IEEE Transactions on Robotics 31(2), 2015.
5. D. E. Orin, A. Goswami, S.-H. Lee, "Centroidal dynamics of a humanoid robot",
   Autonomous Robots 35, 2013.
6. R. Featherstone, *Rigid Body Dynamics Algorithms*, Springer, 2008.
7. J. Carpentier, G. Saurel, G. Buondonno, J. Mirabel, F. Lamiraux, O. Stasse,
   N. Mansard, "The Pinocchio C++ library", IEEE/SICE SII, 2019.
8. E. Todorov, T. Erez, Y. Tassa, "MuJoCo: A physics engine for model-based control",
   IEEE/RSJ IROS, 2012.
9. Team ViGIR, `vigir_atlas_common`, atlas_description/urdf/atlas.urdf,
   <https://github.com/team-vigir/vigir_atlas_common>.

## Provenance and license

The Atlas description files come from the OSRF drcsim project and the Team ViGIR
`vigir_atlas_common` collection; the base URDF is
[`atlas_description/urdf/atlas.urdf`](https://github.com/team-vigir/vigir_atlas_common/blob/master/atlas_description/urdf/atlas.urdf),
modified here and ported to ROS 2 Jazzy and Gazebo Harmonic (see
[UPSTREAM_PROVENANCE](docs/guides/UPSTREAM_PROVENANCE.md)). Package code is
released under Apache-2.0 (see the `package.xml` files); the original model
assets keep their upstream licenses.
