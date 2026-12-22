"""Floating-base rigid-body dynamics of Atlas v3 (Pinocchio).

Equation of motion with k contact frames:

    M(q) a + h(q, v) = S^T tau + sum_c J_c(q)^T w_c

M is the joint-space inertia (including rotor armature), h = C(q, v) v + g(q),
S = [0 I] selects the 28 actuated joints, J_c is the 6 x nv Jacobian of contact
frame c and w_c = [f; m] the wrench the ground applies at that frame, with force
and moment in world axes about the frame origin (LOCAL_WORLD_ALIGNED).
See docs/calculations/03_dynamics.md.
"""
import numpy as np

from .kinematics import frame_jacobian


def mass_matrix(atlas, q):
    M = atlas.pin.crba(atlas.model, atlas.data, q)
    return np.triu(M) + np.triu(M, 1).T        # crba fills the upper triangle only


def bias(atlas, q, v):
    """h(q, v) = C(q, v) v + g(q)."""
    return atlas.pin.nonLinearEffects(atlas.model, atlas.data, q, v).copy()


def gravity(atlas, q):
    return atlas.pin.computeGeneralizedGravity(atlas.model, atlas.data, q).copy()


def centroidal_map(atlas, q):
    """Centroidal momentum matrix A_G: [p; L_G] = A_G v."""
    return atlas.pin.computeCentroidalMap(atlas.model, atlas.data, q).copy()


def contact_inverse_dynamics(atlas, q, v, a, frames):
    """Joint torques that realise the acceleration a with `frames` in contact.

    The six base rows of the equation of motion carry no actuator torque,

        M_b a + h_b = J_b^T w,          w = [w_1; ...; w_k],

    which fixes the contact wrenches up to the nullspace of J_b^T (6 equations,
    6k unknowns). The minimum-norm solution w = pinv(J_b^T)(M_b a + h_b) shares
    the load evenly between symmetric feet. The actuated rows then give

        tau = M_j a + h_j - J_j^T w.

    Returns (tau[28], {frame: w_c[6]}).
    """
    tau_full = atlas.pin.rnea(atlas.model, atlas.data, q, v, a).copy()   # M a + h
    if not frames:
        return tau_full[6:], {}
    J = np.vstack([frame_jacobian(atlas, q, f) for f in frames])
    w = np.linalg.pinv(J[:, :6].T) @ tau_full[:6]
    tau = tau_full[6:] - J[:, 6:].T @ w
    return tau, {f: w[6 * i:6 * i + 6] for i, f in enumerate(frames)}
