# Atlas v3 in Isaac Sim

This folder runs the Atlas v3 model in NVIDIA Isaac Sim 5.1. It does three
things:

1. Converts the project URDF to a USD asset and checks the asset against the
   URDF.
2. Runs the MuJoCo experiments (stand, push recovery, jump, walk) with Isaac Sim
   (PhysX) as the physics engine. The controllers are unchanged, and the results
   are compared with the published MuJoCo numbers.
3. Provides a ROS 2 scene with the same topics, frames and sensor room as the
   Gazebo simulation.

## Status

| Part | State |
|---|---|
| URDF to USD conversion (`convert_urdf.py`) | done; run with Isaac Sim 5.1.0 |
| Asset against URDF (`check_usd_model.py`) | done; all differences at float32 round-off (table below) |
| Experiment runner on the MuJoCo engine (`run.py --engine mujoco`) | done; reproduces all published numbers exactly |
| Experiments on Isaac Sim (`run.py --engine isaac`) | **not run yet** |
| ROS 2 scene (`ros2_bridge.py`) | scene set-up tested up to the physics start; topics **not tested yet** |

The project is developed on a laptop with an AMD Radeon GPU. Isaac Sim installs
and imports the URDF on this machine, but its physics (PhysX tensors, the
articulation API) and its RTX renderer need CUDA, so nothing here has been
simulated in Isaac Sim yet. There are no Isaac Sim results in this repository.
Every number quoted in the main README comes from MuJoCo. Running the steps
below on a machine with an NVIDIA RTX GPU produces the Isaac Sim results and
the comparison tables in `results/data/engine_isaac_*.json`.

## Layout

| File | Runs in | Purpose |
|---|---|---|
| `convert_urdf.py` | `~/isaacsim/python.sh` | URDF to `assets/atlas_v3.usd` (box soles only, as the MuJoCo model) |
| `check_usd_model.py` | `~/atlas-venv/bin/python` | mass, CoM, inertia, joint frames, axes, limits of the USD against the URDF |
| `atlas_isaac/engines.py` | both | `MujocoEngine` and `IsaacEngine` behind one interface, plus the state mirror |
| `atlas_isaac/tasks.py` | both | the experiments over an engine, with the comparison against the published results |
| `run.py` | both | command line for the tasks |
| `ros2_bridge.py` | `~/isaacsim/python.sh` | ROS 2 scene: robot, sensor room, joint topics, lidar, camera, IMU |
| `ros2/joint_trajectory_relay.py` | ROS 2 Python | `/joint_trajectory` to `/joint_command` for Gazebo clients |

## How the controllers run on another engine

The controllers in `control/atlas_control` read the robot state from a MuJoCo
`MjData`. On another engine they still do. Each control step:

1. The engine returns the state in MuJoCo's layout: base position, base
   quaternion (w, x, y, z), joint angles; base linear velocity of the pelvis
   origin in world axes, angular velocity in pelvis axes, joint rates.
2. The state is copied into a MuJoCo model that is never stepped (the mirror),
   followed by `mj_forward` and `mj_subtreeVel`. The CoM, its velocity, the
   momentum and the frame positions the controllers need come from there.
3. The contact forces come from the engine (`sole_contacts`).
4. The torques go to the engine, which takes one 1 ms step.

So only the physics changes. With `MujocoEngine` the loop must give the
published numbers, and it does: every compared quantity of the four tasks is
equal to the published value (`results/data/engine_mujoco_*.json`). That tests
the runner, the mirror and the task code on a machine without an NVIDIA GPU.

PhysX reports the root velocity at the centre of mass of the root link, so
`IsaacEngine` converts it to the velocity of the pelvis origin:

$$v_O = v_C - \omega \times (R\,c),$$

where $c$ is the pelvis CoM in the pelvis frame and $R$ the pelvis
orientation. The angular velocity is rotated into pelvis axes, $\omega_b = R^T \omega$.

## Model settings that must match MuJoCo

| Item | MuJoCo (`make_mjcf.py`) | Isaac Sim (`engines.py`) |
|---|---|---|
| Collision | two box soles against the plane | the same boxes (`convert_urdf.py`); other links have no colliders |
| Friction | 0.8 | 0.8 static and dynamic (ground material, bound to the feet) |
| Restitution | none (soft contact) | 0 (the default Isaac ground has 0.8) |
| Joint armature | 0.1 kg m² | 0.1 kg m² |
| Joint damping | 1.0 N m s/rad | drive damping 1.0 with zero stiffness |
| Torque limits | `ctrlrange` = URDF effort | drive max force = URDF effort |
| Velocity limits | none | raised to 1000 rad/s (asset has 12 rad/s) |
| Integrator | semi-implicit Euler, 1 kHz | TGS, 1 kHz, 16 position / 4 velocity iterations |
| Self-collision, sleeping | off | off |

The contact models still differ: MuJoCo uses soft constraints, PhysX rigid
contacts with an offset. Differences in the touchdown force peaks of the jump
and the walk, and in the foot rocking after a push, are expected. Matching the
CoM motion, the critical impulse and the lift-off speed is the test.

## Asset check

`check_usd_model.py` reads the asset back and compares it with the URDF (32
bodies with mass, 28 revolute joints):

| Quantity | Largest difference |
|---|---|
| Total mass | 150.305 kg in both |
| Link mass | 3.7 × 10⁻⁷ kg |
| Link CoM | 1.2 × 10⁻⁸ m |
| Link inertia (relative) | 1.3 × 10⁻⁷ |
| Joint origin | 1.3 × 10⁻⁸ m |
| Joint axis | 3.5 × 10⁻⁷ |
| Joint limits | 2.0 × 10⁻⁷ rad |
| Effort limits | 2.3 × 10⁻⁶ N m |

These are float32 round-off: the importer stores single precision. Full
output: `results/data/isaac_model_check.json`.

## Setup

1. Install Isaac Sim 5.1 (tested with 5.1.0-rc.19 in `~/isaacsim`) on a machine
   with an NVIDIA RTX GPU and driver.
2. Install the control library's dependencies into Isaac Sim's Python, keeping
   Isaac's numpy:

   ```bash
   ~/isaacsim/python.sh -m pip freeze | grep -i "^numpy==" > /tmp/isaac_numpy.txt
   ~/isaacsim/python.sh -m pip install -r isaac/requirements.txt -c /tmp/isaac_numpy.txt
   ```

3. Generate the MuJoCo model the mirror uses (once, any Python with MuJoCo):

   ```bash
   ~/atlas-venv/bin/python control/models/make_mjcf.py
   ```

## Running

From the repository root:

```bash
# 1. asset (no GPU needed), then the check
~/isaacsim/python.sh isaac/convert_urdf.py
~/atlas-venv/bin/python isaac/check_usd_model.py

# 2. experiments in Isaac Sim, all four or a list (pose, push, jump, walk)
~/isaacsim/python.sh isaac/run.py --engine isaac --task all
~/isaacsim/python.sh isaac/run.py --engine isaac --task jump --gui

# the same code on MuJoCo (any machine)
~/atlas-venv/bin/python isaac/run.py --engine mujoco --task all
```

Each task prints its comparison table and writes
`results/data/engine_<engine>_<task>.json`. For Isaac Sim the jump and walk logs
are also written (`engine_isaac_jump_log.csv`, `engine_isaac_walk_log.csv`), in
the column layout of `jump_log.csv` and `walk_log.csv`, so the figures of notes 6
and 8 can be redrawn with both engines. Run times on MuJoCo: pose 1 s, jump 6 s,
push 23 s (bisection on both sides), walk 50 s.

| Task | Controller | Compared with |
|---|---|---|
| `pose` | position drives only (4 × the joint gains, critical damping) | $mg/2$ per foot |
| `push` | `DCMBalance`, 20 ms pushes through the CoM, bisection to 0.1 N s | 57.2 / 57.1 N s |
| `jump` | `JumpController` | lift-off 0.884 m/s, apex 1.109 m, flight 0.182 s |
| `walk` | `WalkingController` (whole-body QP), no push study | 9 touchdowns, CoM error, ZMP error |

## ROS 2 scene

```bash
source /opt/ros/jazzy/setup.bash            # or humble; Isaac Sim also ships its own ROS 2 libraries
~/isaacsim/python.sh isaac/ros2_bridge.py --world sensors --fix-base
python3 isaac/ros2/joint_trajectory_relay.py --ros-args -p use_sim_time:=true
rviz2 -d src/atlas_description/rviz/atlas_sensors.rviz
```

The robot model display in RViz also needs `robot_state_publisher` with the URDF
(as in the Gazebo launch file); the point clouds and images only need `/tf`.

The robot holds the stand posture with position drives. `--fix-base` adds a
harness as in the Gazebo `fixed` and `sensors` worlds. Without it the robot
stands on the drives alone. The room (walls, box, cylinder) is read from
`atlas_world_sensors.sdf`.

| Topic | Type | Notes |
|---|---|---|
| `/clock` | `rosgraph_msgs/Clock` | simulation time |
| `/joint_states` | `sensor_msgs/JointState` | 28 joints, every rendered frame (60 Hz) |
| `/joint_command` | `sensor_msgs/JointState` (in) | position targets by joint name |
| `/tf` | `tf2_msgs/TFMessage` | link poses |
| `/imu` | `sensor_msgs/Imu` | on the pelvis at the `imu_joint` origin, 200 Hz, frame `imu_link` |
| `/head_lidar/points` | `sensor_msgs/PointCloud2` | PhysX lidar: 360° × 30°, 900 × 16 rays, 0.3 to 30 m, 10 Hz, frame `head_lidar_link` |
| `/head_camera/image` | `sensor_msgs/Image` | 640 × 480, 60° horizontal field of view, 15 Hz, frame `head_camera_link` |
| `/head_camera/depth_image` | `sensor_msgs/Image` | 32FC1, metres |
| `/head_camera/points` | `sensor_msgs/PointCloud2` | from the depth image |
| `/head_camera/camera_info` | `sensor_msgs/CameraInfo` | |

The camera is a USD camera under `head_camera_link`, rotated by
q = (0.5, 0.5, −0.5, −0.5) (w, x, y, z), because the link frame looks along +x
with +z up and a USD camera looks along −z with +y up. Its focal length
18.15 mm on the 20.955 mm aperture gives the 60° field of view of the Gazebo
camera. Sensor noise is not added. Gazebo adds σ = 10 mm to the lidar
and 0.005 to the camera.
