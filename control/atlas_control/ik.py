"""
ik.py — Phase 1: differential inverse kinematics (squat + weight shift).

Goal: drive the CoM (down to squat, sideways to shift weight) while keeping BOTH
feet planted. Iterate:
    e      = task error  (CoM target - CoM(q)) stacked with (foot pose errors = 0)
    J      = stacked task Jacobians (CoM Jacobian, both foot Jacobians)
    dq     = J^+ @ e      (+ nullspace posture regularizer)
    q      = pin.integrate(model, q, alpha * dq)   # integrate on the manifold
Repeat until |e| small. Use pin.integrate (NOT q += dq) because of the quaternion.

CoM Jacobian: pin.jacobianCenterOfMass(model, data, q).
"""
import numpy as np


def solve_posture(atlas, q_init, com_target, feet=("l_foot", "r_foot"),
                  iters=200, tol=1e-4):
    """Return q achieving `com_target` with feet fixed at their q_init poses.
    -> np.ndarray(nq,)
    """
    raise NotImplementedError("Phase 1: differential IK — see docstring")


def squat_trajectory(atlas, q_stand, depth=0.15, sway=0.05, n=200):
    """Yield a sequence of q that squat by `depth` and sway by +/- `sway` laterally.
    -> iterable of np.ndarray(nq,)
    """
    raise NotImplementedError("Phase 1: build CoM targets, call solve_posture")
