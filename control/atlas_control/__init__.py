"""Model-based control of Atlas v3 in MuJoCo, with Pinocchio for the dynamics.

model       loading both engines, index maps, state conversion
kinematics  frame placements, Jacobians, centre of mass
dynamics    M(q), h(q, v), inverse dynamics with contact wrenches
contacts    friction cone, support polygon, centre of pressure / ZMP
ik          standing whole-body inverse kinematics (CoM + soles)
lipm        linear inverted pendulum and ZMP preview control
balance     ankle-strategy DCM balance controller, push-recovery model
gait        footsteps, ZMP preview walking plan, multibody ZMP
jump        vertical jump planner and controller
wbc         whole-body inverse-dynamics QP (contacts, friction, torque limits)
walking     closed-loop walking: the QP tracking the walking plan
"""
from .model import AtlasModel  # noqa: F401
