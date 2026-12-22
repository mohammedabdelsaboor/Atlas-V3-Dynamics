# 4. Balance, ZMP and push recovery

Code: [`control/atlas_control/balance.py`](../../control/atlas_control/balance.py),
[`contacts.py`](../../control/atlas_control/contacts.py).
Script: [`experiments/balance_push.py`](../../experiments/balance_push.py).
Data: `results/data/balance_summary.json`, `balance_push_trials.csv`, `balance_push_timeseries.csv`.

## 4.1 Centre of pressure and ZMP

On flat ground the zero-moment point is the centre of pressure of the vertical
contact forces,

```math
p = \frac{\sum_i f_{z,i}\, r_i}{\sum_i f_{z,i}},
```

and a contact state can be held only while $p$ stays inside the support polygon
(the convex hull of the soles in contact). The moment balance about the CoM
links $p$ to the motion. With $F$ the total ground force and $\dot L$ the rate
of the centroidal angular momentum,

```math
m\,\ddot c_x = \frac{(c_x - p_x)\, f_z}{c_z} - \frac{\dot L_y}{c_z}.
```

For a point mass at constant height ($f_z = mg$, $\dot L = 0$) this is the
linear inverted pendulum (LIPM) $\ddot c_x = \omega^2 (c_x - p_x)$ with
$\omega^2 = g / z_c$.

## 4.2 Ankle pendulum

Atlas standing on flat feet with the hips, knees and trunk held stiff pivots
about the ankle pitch axis as one rigid body. That body is not a point mass: it
has its own rotational inertia, and the horizontal ground force acts at the
sole, a height $h_a$ below the ankle axis. Linearised about upright stance,

```math
\ddot c = \omega_e^2\,(c - p) + \kappa\,\frac{F}{m},
\qquad \omega_e^2 = \frac{m_r\, g\, r_z}{I_A},
\qquad \kappa = \frac{m_r\, r_z\, z_F}{I_A},
```

```math
I_A = I_{r,yy} + m_r\,(r_x^2 + r_z^2) + h_a\, m_r\, r_z ,
```

with $m_r$ the mass above the ankle pitch joints, $r = (r_x, r_z)$ its CoM
relative to the ankle axis, $I_{r,yy}$ its inertia about its own CoM and $F$ a
horizontal push at height $z_F$ (here through the CoM). The last term of $I_A$
comes from the horizontal ground force $f_x \approx m_r \ddot c$ acting $h_a$
below the axis. The LIPM is the limit $I_{r,yy} \to 0$, $h_a \to 0$, where
$\omega_e \to \omega$ and $\kappa \to 1$.

The values for the stance of note 1, computed from the Pinocchio model:

| Quantity | Value |
|---|---|
| $m_r$ | 145.96 kg |
| $r = (r_x, r_z)$ | (0.0487, 1.0386) m |
| $h_a$ | 0.080 m |
| $I_{r,yy}$ | 22.50 kg·m² |
| $I_A$ | 192.43 kg·m² |
| $\omega$ (LIPM) | 3.0045 s⁻¹ ($\omega^2 = 9.027$) |
| $\omega_e$ (pendulum) | 2.7800 s⁻¹ ($\omega_e^2 = 7.728$) |
| $\kappa$ | 0.8561 |

The rigid body falls more slowly than the point mass ($\omega_e^2$ is 14 %
smaller) and a push through the CoM accelerates it less ($\kappa < 1$), because
part of the push turns into rotation about the CoM.

## 4.3 Controller

The divergent component of motion (DCM, or capture point) is
$\xi = c + \dot c / \omega_e$. Without a push it obeys

```math
\dot \xi = \omega_e\,(\xi - p).
```

The CoP command

```math
p = \operatorname{sat}_{[p_{\min},\,p_{\max}]}\!\Big(\xi + \frac{k}{\omega_e}(\xi - \xi_{\mathrm{ref}})\Big), \qquad k = 2.5\ \mathrm{s^{-1}},
```

gives $\dot\xi = -k(\xi - \xi_{\mathrm{ref}})$ while $p$ is inside its limits.
The limits are the toe and heel edges less a 1 cm margin:
$p_{\max} = 0.1527$ m and $p_{\min} = -0.0773$ m, so the CoP can move
$d = 0.115$ m from the stance CoM in either direction.

The CoP command becomes joint torques through the static balance of the robot:
each foot gets the ground wrench $w_{\mathrm{sole}}$ that carries $mg/2$ at the
commanded CoP, and

```math
\tau = g_j(q) - \sum_{\mathrm{soles}} J_{\mathrm{sole},j}^\top\, w_{\mathrm{sole}} + \tau_{\mathrm{PD}} ,
```

where the PD term holds every joint except the ankle pitch at the stance
posture (ankle roll also gets a roll feedback, limited by the lateral CoP range).

## 4.4 Capture condition and critical impulse

When $p$ sits at its limit, $\xi$ converges only if it is behind the limit. A
push is therefore recoverable exactly when $\xi$ never passes $p_{\max}$ (or
$p_{\min}$). A short push of impulse $J$ through the CoM changes the CoM
velocity by $\kappa J / m$, so the impulsive critical value is

```math
J^* = \frac{m\,\omega_e\, d}{\kappa} = \frac{150.305 \times 2.780 \times 0.115}{0.8561} = 56.13\ \mathrm{N\,s}
\qquad\text{(LIPM: } m\,\omega\, d = 51.93\ \mathrm{N\,s).}
```

The push in the experiment lasts 20 ms, during which the CoM already moves;
integrating the linear model with the saturated law over the real push gives
the values in the table.

## 4.5 Experiment

The robot stands in MuJoCo (1 kHz) under the controller. A horizontal force
acts for 20 ms through the whole-body CoM (a pelvis force plus the couple that
moves its line of action to the CoM, so it changes the linear momentum by $J$
and the angular momentum by nothing). A trial is a fall if the CoM leaves the
stance by more than 0.3 m, drops by 0.15 m or the pelvis tilts by 0.5 rad; it is
a recovery if the CoM ends within 2 cm of the stance after 5 s. The critical
impulse is found by bisection to 0.1 N·s.

| Critical impulse $J^*$ [N·s] | Forward | Backward |
|---|---|---|
| Simulation (MuJoCo) | 57.23 | 57.15 |
| Ankle pendulum, 20 ms push | 56.86 | 56.86 |
| Ankle pendulum, impulsive | 56.13 | 56.13 |
| LIPM, 20 ms push | 52.61 | 52.61 |
| LIPM, impulsive | 51.93 | 51.93 |

The pendulum model predicts the simulated critical impulse to 0.7 %; the LIPM
underestimates it by 8 %.

![Push sweep](../../results/graphs/balance_push_sweep.png)

### Capture condition

Over 40 trials (impulses 10 to 80 N·s plus five near-critical values, both
directions) the sign of $\xi - p_{\lim}$ predicts the outcome:

| $\xi$ read | with $\omega_e$ | with $\omega$ (LIPM) |
|---|---|---|
| 0.4 s after the push | 40 / 40 correct | 38 / 40 |
| at the end of the push | 32 / 40 | 34 / 40 |

Read 0.4 s after the push, the pendulum DCM classifies every trial; the LIPM
DCM calls the 57.5 N·s pushes recoverable, and they fall. Read at the end of the
push, the DCM classifies the pushes of 50 to 57 N·s as falls although the robot
recovers from them. At that moment the CoM carries the full velocity $J/m$; the
rigid pendulum, which ends up with $\kappa J/m$, is only reached after the
transient described in 4.6.

![DCM trajectories near the critical push](../../results/graphs/balance_dcm.png)

### Identification of $\omega^2$

From the logged contact forces, $\ddot c = f_x / m$ and the measured CoP give a
least-squares fit of $\ddot c = \omega^2 (c - p)$ over the slow phase of eight
pushes (30 to 55 N·s, both directions):

```math
\omega^2_{\mathrm{fit}} = 7.803 \pm 0.006\ \mathrm{s^{-2}}\quad(\omega = 2.793\ \mathrm{s^{-1}}),
\qquad \text{pendulum } 7.728,\qquad \text{LIPM } 9.027 .
```

Per push the fit lies between 7.60 and 7.95. The simulated robot behaves as the
rigid ankle pendulum (1 % from $\omega_e^2$), not as the point mass (14 %).

![Identification](../../results/graphs/balance_model_identification.png)

### Near-critical push

For $J = 55.5$ N·s (97 % of the critical value, forward) the CoM moves 8.69 cm
forward and returns. The pendulum model follows the simulated CoM to 9.8 mm at
worst. The heel lifts by up to 10.3 mm during the transient, and the measured
CoP passes its commanded limit by 11.7 mm, still inside the sole.

![Near-critical push](../../results/graphs/balance_push_timeseries.png)

## 4.6 The push transient

The first 0.3 s after a push do not follow the pendulum model. A 20 ms push
gives the CoM its full velocity change $J/m$ before the reaction at the ankle has
built up; the joint servos are stiff but not rigid, so the hips deflect by about
0.025 rad, the centroidal angular momentum swings between −5 and +10 N·m·s, and
the feet rock on their edges. During this time the horizontal ground force
reaches about −340 N against −128 N in the model; acting through $h_a$ it moves
the CoP by about 1.2 cm, which is the overshoot seen above. After 0.3 s the
robot is back to a rigid pendulum, which is why the capture condition and the
identification use the state 0.4 s after the push.

## 4.7 Replay

The demonstration sequence (quiet stance, then pushes of 90 % of the critical
impulse forward and backward) is written to `viewer/replays/push.json` and can
be played in the 3D viewer (*Recorded runs → Push recovery*). The video is
[`demos/balance_push.mp4`](../../demos/balance_push.mp4).
