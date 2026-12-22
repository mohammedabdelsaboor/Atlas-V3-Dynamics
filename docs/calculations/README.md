# Calculations

These notes give the equations behind each part of the project, the numbers
that come out of them for Atlas v3, and the comparison with simulation. Every
number quoted here is read from a file in [`results/data`](../../results/data)
written by a script in [`experiments`](../../experiments); every figure is in
[`results/graphs`](../../results/graphs). Re-running the scripts reproduces
them (the simulations are deterministic).

| Note | Topic | Script |
|---|---|---|
| [01_model.md](01_model.md) | Mass properties, stance geometry, the two simulation models | `model_verification.py` |
| [02_kinematics.md](02_kinematics.md) | Frames, forward kinematics, Jacobians, whole-body IK | `model_verification.py`, tests |
| [03_dynamics.md](03_dynamics.md) | Floating-base equation of motion, Pinocchio against MuJoCo | `model_verification.py` |
| [04_balance_zmp.md](04_balance_zmp.md) | ZMP, ankle pendulum, DCM controller, push recovery | `balance_push.py` |
| [05_gait.md](05_gait.md) | ZMP preview control, multibody ZMP, walking plan | `gait_preview.py` |
| [06_jump.md](06_jump.md) | Torque-limited vertical jump, flight, landing | `jump_experiment.py` |
| [07_sensors.md](07_sensors.md) | Head lidar and depth camera against ray casting | `sensor_capture.py`, `sensor_validation.py` |
| [08_walking.md](08_walking.md) | Closed-loop walking with a whole-body QP in MuJoCo | `walk_mujoco.py` |
| [09_isaac_sim.md](09_isaac_sim.md) | Isaac Sim asset check, engine layer, PhysX settings (Isaac runs pending) | `isaac/check_usd_model.py`, `isaac/run.py` |

Notation used throughout: $m$ total mass, $g = 9.81\ \mathrm{m/s^2}$, $c$ centre
of mass (CoM), $p$ centre of pressure (CoP, equal to the ZMP on flat ground),
$L$ centroidal angular momentum, $q$ and $v$ the configuration and velocity of
the floating-base model ($n_q = 35$, $n_v = 34$), $\tau$ the 28 joint torques.
World frame: $x$ forward, $y$ left, $z$ up, ground at $z = 0$.
