# Control roadmap

This file records the order in which the control work was done, what each
stage had to show before the next one started, and what is planned next. The
whole project is model based: every controller is derived from the equations
of motion of the robot, and every result is checked against the equation it
came from. The derivations are in [`docs/calculations`](../calculations).

Tools: Pinocchio for the rigid-body algorithms, MuJoCo for the torque-level
simulation, Gazebo Harmonic with ROS 2 Jazzy for the full robot with sensors,
Isaac Sim 5.1 as a second physics engine (prepared, not yet run).

## Done

### 0. Model

Build an MJCF from the project URDF (floating base, box soles for contact,
rotor armature, actuator limits from the URDF) and add the sole frames to the
Pinocchio model.

Check: mass matrix, bias forces, CoM and forward dynamics of both engines agree
to round-off at 200 random states. Result: relative differences of order
$10^{-8}$ ([note 3](../calculations/03_dynamics.md)).

### 1. Standing

Gravity compensation through contact inverse dynamics, joint PD, ankle-strategy
stabiliser; squat and lateral weight shift (`control/scripts/phase1_stand_squat.py`).

Check: in quiet stance the applied torques equal the static inverse dynamics and
the sole forces equal $mg/2$ ([note 1](../calculations/01_model.md)).

### 2. Balance and push recovery

Rigid ankle-pendulum model of the standing robot, DCM controller with a
saturated CoP, capture-point condition.

Check: the critical push impulse of the simulation against the model (57.2 N·s
against 56.9 N·s), the capture condition against 40 push trials, and the
identified pendulum frequency against the model
([note 4](../calculations/04_balance_zmp.md)).

### 3. Walking plan

Footsteps, ZMP preview control on the cart-table model, whole-body IK, the ZMP
of the multibody motion, and a second preview stage that corrects the CoM.

Check: multibody ZMP within 7.5 mm of the reference, every joint torque below
its limit ([note 5](../calculations/05_gait.md)).

### 4. Vertical jump

Posture family with zero centroidal angular momentum, torque model along it,
torque-limited thrust and landing plans, stance and flight controller at 1 kHz.

Check: impulse, take-off state, apex and flight time against the plan and the
ballistic equations; the integration error in flight against the semi-implicit
Euler prediction ([note 6](../calculations/06_jump.md)).

### 5. Closed-loop walking

Whole-body inverse-dynamics QP (base dynamics, non-sliding contacts, friction
pyramid, CoP inside the soles, torque limits) tracking the walking plan at
1 kHz in MuJoCo.

Check: nine steps without a fall; CoM within 0.23 mm of the plan; measured ZMP
within 2.5 mm RMS of the plan's multibody ZMP; knee torques against the plan's
inverse dynamics ([note 8](../calculations/08_walking.md)).

### 6. Sensors

Head lidar and depth camera in Gazebo, ROS 2 bridge, URDF frames, RViz view.

Check: ranges and depths against ray casting through the known room geometry
([note 7](../calculations/07_sensors.md)).

## Next

### Re-planning

Replace the fixed preview plan by a DCM or LIPM model-predictive step planner
that adjusts the next footstep after a push. Check: recovery from pushes above
the limits found with fixed footsteps in note 8 (36 N·s to the side of the
stance foot, 38 N·s backward), with the step position against the
capture-point prediction.

### Isaac Sim runs

The asset, the engine layer and the ROS 2 scene are in [`isaac/`](../../isaac/README.md),
and the runner reproduces the MuJoCo results on the MuJoCo engine. Still to do,
on a machine with an NVIDIA RTX GPU: run `isaac/run.py --engine isaac --task all`,
fill the comparison table of [note 9](../calculations/09_isaac_sim.md), and check
the ROS 2 topics of `isaac/ros2_bridge.py` against the Gazebo ones (sensor
validation of note 7 on the Isaac lidar and camera).

### Walking in Gazebo

Run the same controller through `ros2_control` effort interfaces in Gazebo, and
compare the joint tracking and the base motion with MuJoCo.

### Perception

Use the head lidar to build a height map of the ground in front of the robot
and place footsteps on it.

## References

- S. Kajita et al., "Biped walking pattern generation by using preview control of
  zero-moment point", ICRA 2003.
- S. Kajita, H. Hirukawa, K. Harada, K. Yokoi, *Introduction to Humanoid
  Robotics*, Springer, 2014.
- J. Pratt, J. Carff, S. Drakunov, A. Goswami, "Capture point: a step toward
  humanoid push recovery", Humanoids 2006.
- J. Englsberger, C. Ott, A. Albu-Schäffer, "Three-dimensional bipedal walking
  control based on divergent component of motion", IEEE T-RO 31(2), 2015.
- D. E. Orin, A. Goswami, S.-H. Lee, "Centroidal dynamics of a humanoid robot",
  Autonomous Robots 35, 2013.
- R. Featherstone, *Rigid Body Dynamics Algorithms*, Springer, 2008.
- J. Carpentier et al., "The Pinocchio C++ library", SII 2019.
- E. Todorov, T. Erez, Y. Tassa, "MuJoCo: a physics engine for model-based
  control", IROS 2012.
