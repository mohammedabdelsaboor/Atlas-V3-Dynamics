# 5. Walking plan by ZMP preview control

Code: [`control/atlas_control/lipm.py`](../../control/atlas_control/lipm.py),
[`gait.py`](../../control/atlas_control/gait.py).
Script: [`experiments/gait_preview.py`](../../experiments/gait_preview.py).
Data: `results/data/gait_summary.json`, `gait_plan.csv`, `gait_design_sweep.csv`, `gait_joint_load.csv`.

The walk is planned and checked against the full multibody model here; the
video and the `walk_plan` replay are kinematic playbacks of the plan. Note 8
executes the plan in closed loop in MuJoCo.

## 5.1 Footsteps and ZMP reference

Eight steps of 0.20 m and a closing step that brings the feet side by side,
step width 0.178 m. Each step is 0.2 s of double support followed by 0.8 s of
single support, so the walking speed is 0.20 m/s. The ZMP reference rests
between the feet for 3.5 s, moves to the next stance foot during each double
support and stays at the centre of that sole during single support, and rests
again for 3.5 s at the end. The whole plan lasts 16.2 s (3240 samples of 5 ms).

## 5.2 Cart-table model and preview control

With the CoM at constant height $z_c$, the cart-table model (Kajita et al.,
2003) treats the horizontal CoM as a triple integrator driven by the jerk $u$:

```math
x_{k+1} = A x_k + B u_k, \qquad p_k = C x_k,
```

```math
A = \begin{bmatrix} 1 & T & T^2/2 \\ 0 & 1 & T \\ 0 & 0 & 1 \end{bmatrix},\quad
B = \begin{bmatrix} T^3/6 \\ T^2/2 \\ T \end{bmatrix},\quad
C = \begin{bmatrix} 1 & 0 & -z_c/g \end{bmatrix},\qquad x_k = [c, \dot c, \ddot c]^\top .
```

The preview servo minimises
$\sum_k Q_e (p_k - p^{\mathrm{ref}}_k)^2 + R\,\Delta u_k^2$ with $N_L$ samples of
future reference. The optimal law, from the discrete Riccati equation of the
augmented system, is

```math
u_k = -G_i \sum_{j \le k} (p_j - p^{\mathrm{ref}}_j) - G_x x_k - \sum_{l=1}^{N_L} G_p(l)\, p^{\mathrm{ref}}_{k+l}.
```

Used here: $T = 5$ ms, $Q_e = 1$, $R = 10^{-6}$, preview 1.6 s ($N_L = 320$),
$z_c = 1.055$ m above the soles ($\omega = 3.049$ s⁻¹).

The preview length was chosen from the tracking error of the cart-table ZMP
(x axis):

| Preview [s] | 0.4 | 0.8 | 1.2 | 1.6 | 2.0 |
|---|---|---|---|---|---|
| Max $\lvert p - p^{\mathrm{ref}}\rvert$ [mm] | 94.7 | 28.0 | 8.7 | 2.6 | 2.9 |

Beyond about 1.6 s ($\approx 5/\omega$) the future reference no longer changes
the present jerk.

![Preview horizon](../../results/graphs/gait_preview.png)

Two details matter in practice:

- The truncated preview law is not invariant to a shift of the origin
  ($G_x[0] + \sum_l G_p(l)$ is not exactly zero for a finite window), so a robot
  at rest away from the origin starts with a small spurious jerk. The servo is
  therefore run in coordinates relative to $p^{\mathrm{ref}}_0$.
- The first step must be further away than one preview window from $t = 0$,
  otherwise the servo sees it immediately with no time to prepare. With the
  second stage below, two windows are needed, hence the 3.5 s rest.

## 5.3 Swing foot and inverse kinematics

The swing foot moves forward on a cycloid $s - \sin(2\pi s)/(2\pi)$ (zero
velocity and acceleration at both ends) and lifts by
$0.05\,(1 - \cos 2\pi s)/2$. A profile with zero acceleration at the ends in
height too, $64 s^3 (1-s)^3$, was tried; its larger mid-swing acceleration gave
larger ZMP errors. The joint trajectory comes from the whole-body IK of note 2
(CoM and both soles), with the pelvis orientation and the upper body fixed. The
largest IK residual over the plan is $1.0 \times 10^{-11}$.

## 5.4 Multibody ZMP

The robot is not a cart on a table: the legs and trunk carry angular momentum
and the CoM height changes slightly. From the centroidal momentum
$h_G = [m \dot c;\ L_G]$ of the joint trajectory (velocities and accelerations
by central differences, Pinocchio for $\dot h_G$), the ground reaction is
$F = m(\ddot c + g e_z)$ and its ZMP on the ground is

```math
p_x = c_x - \frac{c_z F_x + \dot L_y}{F_z}, \qquad p_y = c_y - \frac{c_z F_y - \dot L_x}{F_z}.
```

This is the ZMP the robot would actually produce if it followed the joint
trajectory exactly.

## 5.5 Second preview stage

The ZMP error $e = p^{\mathrm{ref}} - p^{\mathrm{mb}}$ of the first plan is fed
to the same preview servo, and the resulting CoM offset is added to the CoM
target (Kajita et al., 2003). The IK and the multibody ZMP are then computed
again.

| ZMP against the reference | Max | RMS (walking part) |
|---|---|---|
| Cart-table model | 3.16 mm | 1.41 mm |
| Multibody, first plan | 40.03 mm | 19.00 mm |
| Multibody, corrected plan | 7.49 mm | 2.26 mm |

The smallest distance from the corrected multibody ZMP to the edge of the
support polygon is 58.1 mm; for the reference itself it is 60.0 mm (half the
sole width).

![Walking plan](../../results/graphs/gait_plan.png)

![ZMP against the reference](../../results/graphs/gait_zmp.png)

## 5.6 Joint loads and the choice of CoM height

Joint torques along the corrected plan come from the contact inverse dynamics
of note 3 (one or two soles in contact). The knee limit of 220 N·m decides the
CoM height: a lower CoM bends the knees more and raises the knee torque; a
higher CoM straightens the trailing knee near the end of single support, where
the IK becomes ill-conditioned and the multibody ZMP error grows.

| $z_c$ [m] | Single support [s] | Peak torque / limit | Max ZMP error, corrected | Smallest knee angle [rad] |
|---|---|---|---|---|
| 1.040 | 0.7 | 107.7 % | 4.9 mm | 0.65 |
| 1.040 | 0.8 | 105.7 % | 4.1 mm | 0.66 |
| 1.045 | 0.8 | 101.5 % | 4.5 mm | 0.60 |
| 1.050 | 0.8 | 97.0 % | 5.4 mm | 0.53 |
| 1.055 | 0.7 | 94.3 % | 9.2 mm | 0.45 |
| **1.055** | **0.8** | **92.3 %** | **7.5 mm** | **0.46** |
| 1.060 | 0.7 | 89.2 % | 24.7 mm | 0.34 |
| 1.060 | 0.8 | 87.1 % | 17.8 mm | 0.36 |

The chosen design, $z_c = 1.055$ m with 0.8 s single support, is the lowest CoM
that keeps every torque below its limit with some margin; the peak is 92.3 % at
the right knee. The peak joint speed is 21.6 % of its limit (left knee).

![Design study](../../results/graphs/gait_design.png)

![Joint loads](../../results/graphs/gait_joint_load.png)

## 5.7 Replay

The corrected plan is written to `viewer/replays/walk_plan.json` and can be
played in the 3D viewer (*Recorded runs → Walking plan*), with the footprints
drawn on the floor. The video is [`demos/gait_plan.mp4`](../../demos/gait_plan.mp4).
