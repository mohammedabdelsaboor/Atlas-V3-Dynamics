# 3. Dynamics

Code: [`control/atlas_control/dynamics.py`](../../control/atlas_control/dynamics.py).
Script: [`experiments/model_verification.py`](../../experiments/model_verification.py).
Data: `results/data/model_crosscheck.csv`, `model_stand_torque.csv`, `model_summary.json`.

## 3.1 Equation of motion

With $k$ sole frames in contact the floating-base dynamics are

```math
M(q)\,\dot v + h(q, v) = S^\top \tau + \sum_{c=1}^{k} J_c(q)^\top w_c,
\qquad h = C(q, v)\, v + g(q), \qquad S = [\,0_{28 \times 6}\ \ I_{28}\,].
```

$M$ includes the rotor armature of each joint (as MuJoCo does). The first six
rows have no actuator; they are the Newton-Euler equations of the whole robot:

```math
M_b \dot v + h_b = J_b^\top w, \qquad w = [w_1; \dots; w_k].
```

## 3.2 Inverse dynamics with contacts

For a desired acceleration $a$ the base rows fix the contact wrenches. With two
feet there are 12 unknowns for 6 equations; the minimum-norm solution

```math
w = (J_b^\top)^{+} (M_b a + h_b)
```

shares the load evenly between symmetric feet. The actuated rows then give the
torques

```math
\tau = M_j a + h_j - J_j^\top w .
```

This is the feed-forward used by the balance and jump controllers and the
torque estimate used for the walking plan.

## 3.3 MuJoCo and Pinocchio coordinates

MuJoCo's free joint uses the linear velocity in world axes, Pinocchio uses the
body axes. With $R$ the pelvis orientation,

```math
v_{\mathrm{pin}} = T^{-1} v_{\mathrm{mj}}, \qquad T = \begin{bmatrix} R & 0 & 0 \\ 0 & I_3 & 0 \\ 0 & 0 & I_{28} \end{bmatrix}.
```

Because $T$ depends on $q$, the accelerations differ by $\dot T v$:

```math
M_{\mathrm{pin}} = T^\top M_{\mathrm{mj}} T, \qquad
h_{\mathrm{pin}} = T^\top \big(h_{\mathrm{mj}} + M_{\mathrm{mj}} \dot T v\big), \qquad
\dot T v = \begin{bmatrix} R\,(\omega \times v_b) \\ 0 \end{bmatrix},
```

with $v_b$ and $\omega$ the linear and angular body velocity.

## 3.4 Cross-check

At 200 random states (random joint angles inside the limits, random base
orientation and velocities) the script compares $M$, $h$, the CoM and the
forward dynamics of the two engines, with MuJoCo's constraints disabled:

| Quantity | Largest difference | Relative |
|---|---|---|
| $M(q)$ | $4.4 \times 10^{-6}$ | $2.9 \times 10^{-8}$ |
| $h(q, v)$ | $2.2 \times 10^{-5}$ | $2.0 \times 10^{-8}$ |
| CoM | $4.4 \times 10^{-16}$ m | |
| $\dot v$ (forward dynamics, ABA against `mj_forward`) | $5.2 \times 10^{-4}$ | $3.8 \times 10^{-7}$ |

The differences are at the level of floating-point round-off and of the
precision of the inertia values written into the MJCF. The two models describe
the same robot, so a controller designed with Pinocchio is tested in MuJoCo on
the model it was designed for. The remaining gap between plan and simulation in
notes 4 to 6 comes from contact and joint compliance, not from model mismatch.

![Pinocchio against MuJoCo](../../results/graphs/model_crosscheck.png)

The same checks run as unit tests (`cd control && python -m pytest`).

## 3.5 Quiet stance

In stance the measured MuJoCo torques of the balance controller, averaged over
1 s, match the static inverse dynamics of 3.2 to $8.6 \times 10^{-5}$ N·m, and
the measured sole forces match $mg/2 = 737.2$ N to 0.001 N. Note 1 lists the
torques.
