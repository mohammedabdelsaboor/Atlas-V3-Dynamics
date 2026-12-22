# 2. Kinematics

Code: [`control/atlas_control/kinematics.py`](../../control/atlas_control/kinematics.py),
[`ik.py`](../../control/atlas_control/ik.py).
Tests: [`control/tests/test_dynamics_vs_mujoco.py`](../../control/tests/test_dynamics_vs_mujoco.py).

## 2.1 Configuration

The robot is a floating base (the pelvis) with 28 revolute joints. Pinocchio
stores the configuration as

```math
q = (\,x,\ y,\ z,\ q_x,\ q_y,\ q_z,\ q_w,\ \theta_1, \dots, \theta_{28}\,) \in \mathbb{R}^{35},
```

and the velocity $v \in \mathbb{R}^{34}$ as the pelvis twist in the pelvis frame
followed by the joint rates. MuJoCo stores the quaternion as $(w, x, y, z)$ and
the linear velocity of its free joint in world axes; the conversion is given in
note 3.

## 2.2 Forward kinematics

Each joint $i$ has a fixed placement $T_{\lambda(i), i}^0$ in its parent
(the URDF `<origin>`, with roll-pitch-yaw $R = R_z(\gamma) R_y(\beta) R_x(\alpha)$)
and rotates about its axis $a_i$:

```math
T_{0,i}(q) = T_{0,\lambda(i)}(q)\; T^0_{\lambda(i), i}\; \exp\!\big([a_i]\,\theta_i\big),
\qquad T_{0,\mathrm{pelvis}} = (R(q_{3:7}),\ q_{0:3}).
```

The centre of mass is the mass-weighted mean of the link CoMs,
$c = \frac{1}{m}\sum_k m_k\, T_{0,k}\, c_k$. Pinocchio and MuJoCo give the same
CoM to $4.4 \times 10^{-16}$ m over 200 random configurations (note 3).

The browser viewer in [`viewer/`](../../viewer) builds the same chain from the
URDF in three.js and uses it to draw the CoM and support polygon.

## 2.3 Jacobians

Frame Jacobians are expressed in world axes at the frame origin
(Pinocchio's `LOCAL_WORLD_ALIGNED`):

```math
\begin{bmatrix} \dot p_f \\ \omega_f \end{bmatrix} = J_f(q)\, v, \qquad J_f \in \mathbb{R}^{6 \times 34}, \qquad \dot c = J_G(q)\, v,\ J_G \in \mathbb{R}^{3 \times 34}.
```

The contact wrench $w_f = [f; \mu]$ that the ground applies at a sole frame, in
the same axes, enters the dynamics as $J_f^\top w_f$ (note 3).

## 2.4 Whole-body inverse kinematics

The standing and walking postures are found from a CoM target $c^*$ and two
sole placements $T_l^*, T_r^*$. The pelvis keeps its orientation; the unknowns
are the pelvis position and the 12 leg joints (15 unknowns for 15 equations).
Newton iteration:

```math
\begin{bmatrix} J_l \\ J_r \\ J_G \end{bmatrix}_{\!\text{cols}} \Delta q =
\begin{bmatrix} \log\!\big(T_l(q)^{-1} T_l^*\big) \\ \log\!\big(T_r(q)^{-1} T_r^*\big) \\ c^* - c(q) \end{bmatrix},
\qquad q \leftarrow q \oplus \Delta q,
```

with a small damping term so the step stays finite near the straight-knee
singularity. It converges in a few iterations. Over the 3240 samples of the
walking plan (note 5) the largest residual is $1.0 \times 10^{-11}$.

## 2.5 Sensor frames

The lidar and camera frames sit on the head. Their world pose follows from the
same forward kinematics with the joint angles that Gazebo reports. With the
pelvis on the harness at $z = 0.93$ m the lidar is at (0.141, 0.000, 1.980) m,
pitched by −0.31°. This pose is what note 7 uses to predict every lidar range
and depth pixel, so the sensor comparison is also a test of the kinematic chain
from the pelvis to the head.

The ROS TF tree published by `robot_state_publisher` gives the same chain; with
the robot standing in Gazebo the transforms from the pelvis are
(0.142, 0, 1.050) m to `head_lidar_link` and (0.263, 0, 0.781) m to
`head_camera_link`.
