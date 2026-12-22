# 8. Closed-loop walking with a whole-body QP

Code: [`control/atlas_control/wbc.py`](../../control/atlas_control/wbc.py),
[`walking.py`](../../control/atlas_control/walking.py).
Script: [`experiments/walk_mujoco.py`](../../experiments/walk_mujoco.py).
Data: `results/data/walk_summary.json`, `walk_log.csv`.

Note 5 planned a walk and checked it on the model. Here the same plan is
executed in MuJoCo with torque control at 1 kHz, and the measured motion,
ground reaction and joint torques are compared with what the plan computed.

## 8.1 Whole-body inverse-dynamics QP

At every control step the controller solves for the generalized acceleration
$a$ and the wrenches $w_c$ of the soles in contact:

```math
\min_{a,\,w}\ \sum_i W_i \,\big\lVert J_i a + \dot J_i v - a_i^* \big\rVert^2 + \epsilon_a \lVert a\rVert^2 + \epsilon_w \lVert w \rVert^2
```

subject to

```math
\begin{aligned}
& M_b\, a + h_b = J_b^\top w && \text{(base rows of the dynamics, note 3)} \\
& J_c\, a + \dot J_c v = -K_c\, J_c v && \text{(soles in contact do not accelerate)} \\
& \lvert f_x \rvert,\ \lvert f_y \rvert \le \mu f_z, \quad f_{\min} \le f_z \le f_{\max} && \text{(friction pyramid, unilateral contact)} \\
& \lvert m_y \rvert \le X f_z, \quad \lvert m_x \rvert \le Y f_z, \quad \lvert m_z \rvert \le 0.05\, f_z && \text{(CoP inside the sole)} \\
& \tau_{\min} \le M_j a + h_j + D v_j - J_j^\top w \le \tau_{\max} && \text{(torque limits)}
\end{aligned}
```

with $\mu = 0.6$, $X = 0.115$ m and $Y = 0.05$ m (the sole less a 1 cm margin),
$f_{\min} = 10$ N, $K_c = 10\ \mathrm{s^{-1}}$ and $D$ the joint damping of the
MuJoCo model. The joint torques follow from the actuated rows,

```math
\tau = M_j a + h_j + D v_j - J_j^\top w ,
```

so they satisfy the torque limits by construction. The QP has 46 variables in
double support and is solved with OSQP; a control step, QP included, takes
about 3 ms in Python, so the simulation runs at about one third of real time.

## 8.2 Tasks

The plan of note 5 gives at every 5 ms the joint trajectory $q_{\mathrm{ref}}(t)$
with its velocity and acceleration, the CoM, the sole paths and the contact
schedule; the controller interpolates them to 1 ms.

| Task | Desired acceleration | Gains ($K_p$ [s⁻²], $K_d = 2\sqrt{K_p}$) | Weight |
|---|---|---|---|
| CoM | $\ddot c_{\mathrm{ref}} + K_p (c_{\mathrm{ref}} - c) + K_d(\dot c_{\mathrm{ref}} - \dot c)$ | 80 | 100 |
| Swing sole (6-D) | the same around the cycloidal path, rotation error by $\log(R_{\mathrm{ref}} R^\top)$ | 400 | 30 |
| Pelvis orientation | $K_p \log(R_{\mathrm{ref}} R^\top) - K_d\, \omega$ | 200 | 10 |
| Joints | $\ddot q_{\mathrm{ref}} + K_p (q_{\mathrm{ref}} - q) + K_d (\dot q_{\mathrm{ref}} - \dot q)$ | 100 | 0.1 |

The feed-forward accelerations come from the plan, so with a perfect model the
feedback terms stay near zero; they correct the effect of contact compliance
and of the discrete control step.

## 8.3 Contact switching

Contacts follow the plan's schedule, with two changes:

- During the last 0.12 s of double support, the bound $f_{\max}$ of the foot
  that is about to lift falls linearly to zero. The QP therefore moves the
  weight to the other foot before the swing foot is released, as the ZMP
  reference already does.
- A foot becomes a contact only when MuJoCo reports a ground force above 30 N
  on it; its $f_{\max}$ then rises over 0.04 s. A foot that is scheduled down
  but not yet touching keeps descending slowly under the swing task.

## 8.4 Results

The robot starts in the first posture of the plan, stands for 3.5 s, walks the
nine steps (1.6 m) and stands for 4.5 s.

| Quantity | Value |
|---|---|
| Steps completed | 9 of 9, no fall |
| CoM against the plan, max (x, y, z) | 0.08, 0.09, 0.23 mm |
| CoM against the plan, RMS while walking | 0.04, 0.02, 0.14 mm |
| Final CoM against the plan | 0.02 mm |
| Measured ZMP against the ZMP reference, RMS / max | 3.3 mm / 16.2 mm |
| Measured ZMP against the multibody ZMP of the plan, RMS / max | 2.5 mm / 17.1 mm |
| Swing-foot tracking, max | 2.4 mm |
| Touchdown time against the schedule | 1 to 2 ms late |
| Touchdown position error, max | 0.22 mm |
| Sole speed while in contact, max | 9.8 mm/s |
| Knee torque against the plan's inverse dynamics, single support, RMS | 4.3 N·m |

The measured ZMP (centre of pressure from the MuJoCo contact forces, 11 ms
mean) is closer to the multibody ZMP the plan computed in note 5 than to the
ZMP reference: the remaining difference between plan and reference, up to
7.5 mm, is reproduced by the simulated robot. The plan's equations predict the
ground reaction the robot actually produces. The largest ZMP deviations, about
16 mm, last a few milliseconds at the contact switches.

![CoM and ZMP tracking](../../results/graphs/walk_tracking.png)

![ZMP error](../../results/graphs/walk_zmp_error.png)

The applied joint torques follow the contact inverse dynamics of the plan. In
single support the solution is unique and the knee torques agree to 4.3 N·m RMS;
in double support the plan uses the minimum-norm load split and the QP its own,
so the two differ there.

At each lift-off the stance knee reaches its 220 N·m limit for about 5 ms (and
for 1 ms at some touchdowns); the plan needs at most 92 % of it. The limit is a
constraint of the QP, so the requested torque is never above what the joint can
deliver. The friction ratio passes the QP bound of 0.6 only in the first 4 ms
after each touchdown, when the new foot carries about 60 N (4 % of $mg$) during
the impact.

![Contact forces and swing feet](../../results/graphs/walk_contacts.png)

![Knee torques](../../results/graphs/walk_torque.png)

## 8.5 Push tolerance

A push of 0.1 s through the CoM is applied in the middle of the fourth single
support (t = 7.05 s, right foot in stance, left foot swinging). The largest
impulse after which the robot still completes the walk, found by bisection to
1 N·s:

| Direction | Survives | Falls |
|---|---|---|
| Forward | 72.2 N·s | 73.1 N·s |
| Backward | 38.4 N·s | 39.4 N·s |
| Left (toward the swing foot) | 60.0 N·s | 60.9 N·s |
| Right (outside the stance foot) | 35.6 N·s | 36.6 N·s |

The controller keeps the planned footsteps, so a push can only be absorbed by
moving the CoP inside the current support and by the feedback on the CoM. A
forward push is helped by the next step, which lands 0.2 m ahead, and a push to
the left by the swinging foot, which lands on that side; backward and to the
right the robot has only the stance foot. Adjusting the footsteps after a push
(capture-point stepping) is the next step in the
[roadmap](../guides/CONTROL_ROADMAP.md).

![Push tolerance](../../results/graphs/walk_push.png)

## 8.6 Replay

The run is written to `viewer/replays/walk_mujoco.json` and can be played in
the 3D viewer (*Recorded runs → Walk (MuJoCo)*). The video is
[`demos/walk_mujoco.mp4`](../../demos/walk_mujoco.mp4).
