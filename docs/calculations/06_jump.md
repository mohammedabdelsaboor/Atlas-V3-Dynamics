# 6. Vertical jump

Code: [`control/atlas_control/jump.py`](../../control/atlas_control/jump.py).
Script: [`experiments/jump_experiment.py`](../../experiments/jump_experiment.py).
Data: `results/data/jump_summary.json`, `jump_log.csv`, `jump_plan.csv`, `jump_family.csv`, `jump_landing_plan.csv`.

The jump is planned from the model, run in MuJoCo with torque control at
1 kHz, and every phase is compared with the equation it was planned from.

## 6.1 Posture family

The whole-body motion is reduced to one coordinate, the CoM height $z$. For
each $z$ the posture $q(z)$ has both soles flat at their standing placements and
the CoM above the midpoint of the soles; it is found with the IK of note 2 on a
grid of heights and interpolated with cubic splines. Then

```math
v = q'(z)\,\dot z, \qquad \dot v = q'(z)\,\ddot z + q''(z)\,\dot z^2 .
```

The pelvis pitch $\theta(z)$ is a free choice. Keeping the pelvis upright turned
out to be wrong: the legs and trunk then rotate as the robot extends, the
centroidal angular momentum changes and the CoP moves far from the CoM (the
plan needs it between −7.8 cm and +58.5 cm from the sole centre, well outside
the sole). Instead $\theta(z)$ is chosen so that the lateral centroidal angular
momentum is zero along the family,

```math
A_{G,\omega_y}(q)\left(\frac{\partial q}{\partial z} + \theta'(z)\,\frac{\partial q}{\partial \theta}\right) = 0 ,
```

which gives $\theta'(z)$ at every height. With $L_y \equiv 0$ the contact moment
about the CoM vanishes for any $z(t)$, so the CoP stays under the CoM (the plan
needs 0 to 4.1 cm).

## 6.2 Torque model

Inverse dynamics with both soles in contact (note 3) is affine in $\dot v$ and
quadratic in $v$, so along the family

```math
\tau(z, \dot z, \ddot z) = A(z)\,\ddot z + B(z)\,\dot z^2 + C(z).
```

$A$, $B$, $C$ are tabulated on the grid. The limits
$\lvert\tau_i\rvert \le \eta\,\tau_{\max,i}$ then bound $\ddot z$ at every
$(z, \dot z^2)$. The knee (220 N·m) is the limiting joint from the deepest
crouch (0.93 m) to 1.076 m; only near full extension does the back pitch take
over. At rest the bound gives the quasi-static capacity
$F_{\max}(z) = m (g + \ddot z_{\max})$ shown below.

![Capacity along the posture family](../../results/graphs/jump_capacity.png)

## 6.3 Thrust plan

From rest in the crouch $z_c$ the plan accelerates on the torque bound (after a
short ramp-in); from the release height $z_r$ the acceleration falls smoothly to
$-g$, the ground force $m(g + \ddot z)$ reaches zero, and the robot leaves the
ground with $\dot z = v_{to}$ at $z_{to}$. A grid search over $z_c$ and $z_r$
gives the largest take-off velocity with the knee still bent by at least
0.60 rad at take-off.

| Plan | Value |
|---|---|
| Crouch $z_c$ / release $z_r$ | 0.948 m / 1.028 m |
| Take-off height $z_{to}$ | 1.0748 m |
| Take-off velocity $v_{to}$ | 0.804 m/s |
| Push duration | 0.296 s |
| Peak ground force | 1.72 $mg$ |
| Apex rise $v_{to}^2 / 2g$ | 3.30 cm |

The torque limits leave little room: with the upright-pelvis family the best
take-off velocity is 0.515 m/s.

## 6.4 Flight and landing

After take-off the CoM is ballistic:

```math
h = \frac{v_{to}^2}{2g}, \qquad
t_f = \frac{v_{to} + \sqrt{v_{to}^2 + 2 g\,\Delta z}}{g},
```

with $\Delta z$ the drop of the CoM from take-off to touchdown. In flight the
joint servos fold the legs by 3 cm (more foot clearance) and extend them again
for the touchdown posture (knee 0.70 rad).

Landing mirrors the thrust: from the touchdown velocity, $\ddot z$ rises from
$-g$ to the torque bound ($\eta = 0.95$), stays there, and ramps to zero when
the remaining speed equals what the ramp removes.

## 6.5 Controller

Stance phases (crouch, hold, push, landing, recover): inverse-dynamics
feed-forward of the planned motion along the family, joint PD toward $q(z)$
($K_p$ = 1500 legs, 1000 back, 300 arms, 10 neck, $K_d = 2\sqrt{K_p}$), and ankle
feedback on the trunk tilt. Flight: joint PD only. Contact is detected from the
measured vertical ground force.

## 6.6 Results

| Quantity | Simulation | Prediction |
|---|---|---|
| Lift-off height | 1.0701 m | (plan take-off 1.0748 m) |
| Lift-off velocity | 0.884 m/s | 0.859 m/s (plan at the same height) |
| Apex height | 1.1092 m | 1.1099 m from the lift-off state, 1.1078 m plan |
| Flight time | 0.182 s | 0.183 s |
| Touchdown velocity | −0.904 m/s | −0.916 m/s |
| Foot clearance | 4.8 cm | |
| Push impulse $\int (F_z - mg)\,dt$ | 132.48 N·s | $m\,\Delta v$ = 132.79 N·s |
| Mean CoM acceleration in flight | −9.822 m/s² | −9.81 m/s² |
| CoM tracking in the push (RMS / max) | 0.62 mm / 1.08 mm | |
| CoM tracking in the landing (max) | 3.22 mm | |
| Lowest CoM in the landing | 0.9454 m | 0.9471 m plan |
| Peak ground force in the landing | 1.66 $mg$ | |

The robot leaves the ground 4.7 mm lower than planned, because the joints are
not rigid and the soles unload slightly early; the energy is the same, and the
apex is within 1.4 mm of the plan and 0.7 mm of the ballistic prediction from
the measured lift-off state. The impulse balance closes to 0.2 %.

The largest torque in the push is 92 % of its limit, as planned ($\eta = 0.9$).
In the first milliseconds of flight and in the landing some joint servos reach
their limit and are clipped there (70 samples of 1 ms in total).

![Jump time series](../../results/graphs/jump_timeseries.png)

![Phase plane](../../results/graphs/jump_phase_plane.png)

### Centre of pressure

With the zero-momentum family the measured CoP stays within a few millimetres
of the sole centre for most of the push. In the last 25 ms before lift-off the
vertical force falls to a few percent of $mg$; the CoP is then ill-defined and
jumps between the sole edges. The touchdown shows the same for a few
milliseconds.

![Centre of pressure](../../results/graphs/jump_cop.png)

## 6.7 Integration error in flight

MuJoCo integrates with semi-implicit Euler, $v_{k+1} = v_k - g\,\Delta t$,
$z_{k+1} = z_k + v_{k+1} \Delta t$. Summing gives

```math
z_k = z_0 + v_0 t - \tfrac12 g t^2 - \tfrac12 g\,\Delta t\, t ,
```

so the measured flight drifts from the exact parabola with slope
$-g\,\Delta t / 2$. Halving the step must halve the drift:

| $\Delta t$ | Measured slope | $-g\Delta t/2$ | Apex | Flight time |
|---|---|---|---|---|
| 1 ms | −7.06 mm/s | −4.91 mm/s | 1.1092 m | 0.182 s |
| 0.5 ms | −3.66 mm/s | −2.45 mm/s | 1.1092 m | 0.178 s |
| 0.25 ms | −1.89 mm/s | −1.23 mm/s | 1.1091 m | 0.174 s |

The drift halves with the step, as predicted; it is about 1.5 times the
gravity term at every step size, so the remainder also scales with $\Delta t$
and comes from the integrator, not from a force acting in flight. The apex
height does not depend on the step (0.2 mm spread). The moment of lift-off
does: the soles unload over a few steps, so the lift-off height and velocity
shift with $\Delta t$ and the flight time changes by 8 ms, while the energy and
therefore the apex stay the same.

![Flight residual](../../results/graphs/jump_flight.png)

## 6.8 Replay

The run is written to `viewer/replays/jump.json` (100 frames per second) and
can be played in the 3D viewer (*Recorded runs → Jump*). The video is
[`demos/jump.mp4`](../../demos/jump.mp4).
