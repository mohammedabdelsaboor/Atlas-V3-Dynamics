# Atlas v3 Gazebo Simulation & Control Guide

This folder contains the **Atlas v3** humanoid robot model configured for **Gazebo Sim (Gazebo Harmonic / gz sim)** and **ROS 2 (Jazzy)**.

---

## 1. Summary of Changes

1. **Model Cleanup**:
   - Removed all legacy non-v3 Atlas models (v1, v4, v5 URDFs, transmissions, raw skeleton files, and outdated meshes).
   - Retained all robotic hand packages (`robotiq_hand_description`, `irobot_hand_description`, `sandia_hand_description`) and `multisense_sl_description`.
   - Updated and fixed `atlas_v3.urdf` and `atlas_v3_simple_shapes.urdf` so they are fully valid, self-contained URDFs compatible with modern parsers and `gz sdf`.

2. **Gazebo Sim (Harmonic) Support**:
   - Created native SDFormat model: `atlas_description/sdf/atlas_v3/model.sdf` with `model.config`.
   - Configured Gazebo Harmonic system plugins:
     - `gz-sim-joint-state-publisher-system`: Publishes joint states to `/model/atlas_v3/joint_states`.
     - `gz-sim-joint-trajectory-controller-system`: Subscribes to `/model/atlas_v3/joint_trajectory`.
     - `gz-sim-joint-position-controller-system`: Provides per-joint position control topics `/model/atlas_v3/joint/<joint_name>/cmd_pos`.
     - `gz-sim-imu-system`: Pelvis IMU sensor on `/model/atlas_v3/imu`.

3. **Simulation Worlds**:
   - `atlas_description/sdf/worlds/atlas_world.sdf`: Freestanding robot on a ground plane.
   - `atlas_description/sdf/worlds/atlas_world_fixed.sdf`: Pelvis supported by a fixed harness (ideal for upper-body gesture and manipulation testing without balance controllers).

---

## 2. Launching the Simulation

### Option A: Using the Launcher Script (Recommended)
From the workspace root:

```bash
# Launch with pelvis harness (recommended for upper-body testing)
./atlas_description/scripts/launch_sim.sh fixed

# Launch freestanding on ground plane
./atlas_description/scripts/launch_sim.sh free

# Launch headless server (no GUI window)
./atlas_description/scripts/launch_sim.sh fixed -s
```

### Option B: Using `gz sim` directly
```bash
export SDF_PATH="$(pwd)/atlas_description/sdf:$(pwd):$SDF_PATH"
export GZ_SIM_RESOURCE_PATH="$(pwd)/atlas_description/sdf:$(pwd):$GZ_SIM_RESOURCE_PATH"

gz sim -r atlas_description/sdf/worlds/atlas_world_fixed.sdf
```

---

## 3. Controlling Atlas v3

### Method 1: Using the Python Control CLI (`control_atlas.py`)

A python script is provided in `atlas_description/scripts/control_atlas.py` to command Atlas in real time:

1. **List all 28 joints and their limits**:
   ```bash
   python3 atlas_description/scripts/control_atlas.py list-joints
   ```

2. **Send predefined whole-body poses**:
   ```bash
   # Nominal standing pose (arms at sides, knees slightly bent)
   python3 atlas_description/scripts/control_atlas.py pose stand

   # Wave right hand
   python3 atlas_description/scripts/control_atlas.py pose wave

   # Crouch
   python3 atlas_description/scripts/control_atlas.py pose crouch

   # T-Pose (horizontal arms)
   python3 atlas_description/scripts/control_atlas.py pose t_pose

   # Reset all joints to zero
   python3 atlas_description/scripts/control_atlas.py pose zero
   ```

3. **Control an individual joint**:
   ```bash
   # Syntax: python3 control_atlas.py set-joint <joint_name> <angle_in_radians>
   python3 atlas_description/scripts/control_atlas.py set-joint r_arm_ely 1.2
   python3 atlas_description/scripts/control_atlas.py set-joint neck_ry 0.4
   ```

4. **Inspect current joint states**:
   ```bash
   python3 atlas_description/scripts/control_atlas.py status
   ```

---

### Method 2: Direct Gazebo Sim CLI Commands (`gz topic`)

You can publish commands directly using Gazebo's command-line tool:

- **Command a joint position**:
  ```bash
  gz topic -t "/model/atlas_v3/joint/r_arm_ely/cmd_pos" -m gz.msgs.Double -p "data: 0.8"
  ```

- **Echo joint states**:
  ```bash
  gz topic -e -t "/model/atlas_v3/joint_states"
  ```

- **Echo IMU data**:
  ```bash
  gz topic -e -t "/model/atlas_v3/imu"
  ```

---

### Method 3: ROS 2 (Jazzy) Integration

To control Atlas v3 from ROS 2 nodes, actions, or tools (RViz, MoveIt, custom ROS 2 scripts):

1. **Launch the ROS-GZ Bridge**:
   ```bash
   ros2 run ros_gz_bridge parameter_bridge --ros-args -p config_file:=atlas_description/scripts/ros_gz_bridge.yaml
   ```

   This bridges:
   | Gazebo Topic | ROS 2 Topic | ROS 2 Message Type |
   |---|---|---|
   | `/model/atlas_v3/joint_states` | `/joint_states` | `sensor_msgs/msg/JointState` |
   | `/model/atlas_v3/joint_trajectory` | `/joint_trajectory` | `trajectory_msgs/msg/JointTrajectory` |
   | `/model/atlas_v3/imu` | `/imu` | `sensor_msgs/msg/Imu` |
   | `/clock` | `/clock` | `rosgraph_msgs/msg/Clock` |

2. **Or launch simulation + bridge + robot_state_publisher together**:
   ```bash
   ros2 launch atlas_description/launch/atlas_gz.launch.py fixed:=true
   ```

3. **Publish a joint command via ROS 2**:
   ```bash
   ros2 topic pub --once /joint_trajectory trajectory_msgs/msg/JointTrajectory "{joint_names: ['r_arm_ely'], points: [{positions: [1.0], time_from_start: {sec: 1}}]}"
   ```

---

## 4. Making Atlas Walk (`atlas_walk.py`)

A dedicated bipedal gait controller is provided in `atlas_description/scripts/atlas_walk.py`.

### How Bipedal Walking Works
1. **Lateral Sway (Weight Shift)**: The pelvis rolls laterally to shift the Center of Mass (CoM) over the stance foot during the single support phase, keeping the Zero-Moment Point (ZMP) inside the support polygon.
2. **Cycloidal Foot Elevation**: The swing foot is lifted with a smooth cycloid profile to provide foot clearance and avoid scuffing.
3. **Sagittal Coordination**: Hip pitch, knee pitch, and ankle pitch are coordinated via inverse kinematics so the foot sole remains parallel to the ground while moving forward.
4. **Arm Counter-Swing**: Opposite arms swing forward to balance angular momentum around the vertical axis.

### Running the Walking Controller
Make sure Gazebo Sim is running first:
```bash
./atlas_description/scripts/launch_sim.sh fixed
```

Then, in a second terminal:

- **Step / March in Place** (recommended to test rhythmic stepping and pelvis sway):
  ```bash
  python3 atlas_description/scripts/atlas_walk.py --mode step --steps 8
  ```

- **Forward Walking**:
  ```bash
  python3 atlas_description/scripts/atlas_walk.py --mode walk --steps 10 --step-length 0.10
  ```

- **Continuous Real-Time Streaming** (streams joint positions live until interrupted with Ctrl+C):
  ```bash
  python3 atlas_description/scripts/atlas_walk.py --mode step --stream --steps 0
  ```

- **Customizing Parameters**:
  ```bash
  python3 atlas_description/scripts/atlas_walk.py \
      --mode walk \
      --steps 12 \
      --step-length 0.12 \
      --step-height 0.05 \
      --stride-time 1.0
  ```

---

## 5. All-in-One Launch: Gazebo Sim + RViz2 + Walking Node

You can launch Gazebo Sim, RViz2, robot_state_publisher, the ROS-GZ bridge, and the walking node in a single command.

### Option A: Shell Script (Zero Setup)
```bash
# Launch Gazebo + RViz2 + Walker (stepping in place)
./atlas_description/scripts/launch_sim_rviz.sh

# Launch Gazebo + RViz2 + Walker (forward walking)
./atlas_description/scripts/launch_sim_rviz.sh walk

# Launch Gazebo + RViz2 only (robot idle in stand posture)
./atlas_description/scripts/launch_sim_rviz.sh no-walk
```

### Option B: ROS 2 Launch File
```bash
# Source ROS 2
source /opt/ros/jazzy/setup.bash

# All-in-one launch with stepping
ros2 launch atlas_description/launch/atlas_sim_rviz.launch.py

# With forward walking
ros2 launch atlas_description/launch/atlas_sim_rviz.launch.py mode:=walk

# RViz only or Gazebo only
ros2 launch atlas_description/launch/atlas_sim_rviz.launch.py gz:=false rviz:=true
```

### Controlling the Walker Node via ROS 2 Topics
While the simulation and walker node are running, you can change modes dynamically:
```bash
# Switch to forward walking
ros2 topic pub --once /walk_cmd std_msgs/msg/String "data: 'walk'"

# Switch to stepping in place
ros2 topic pub --once /walk_cmd std_msgs/msg/String "data: 'step'"

# Stop and return to nominal standing posture
ros2 topic pub --once /walk_cmd std_msgs/msg/String "data: 'stop'"

# Reset gait timer
ros2 topic pub --once /walk_cmd std_msgs/msg/String "data: 'reset'"
```


