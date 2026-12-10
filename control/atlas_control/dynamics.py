"""
dynamics.py — Phase 1/2: joint-space and centroidal dynamics.

Equation of motion (floating base, underactuated):
    M(q) qdd + C(q,qd) qd + g(q) = S^T tau + sum_i J_i^T f_i

Pinocchio:
  M        = pin.crba(model, data, q)
  C qd + g = pin.nonLinearEffects(model, data, q, v)      ("bias")
  g        = pin.computeGeneralizedGravity(model, data, q)
  A_G      = pin.ccrba(model, data, q, v)   -> centroidal momentum matrix (Phase 2)

Cross-check against MuJoCo (the whole point of Phase 1):
  M_mj  : mujoco.mj_fullM(mj_model, dense, mj_data.qM)
  bias  : mj_data.qfrc_bias            (= C qd + g)
Align conventions (quaternion order, joint order) before comparing.
"""
import numpy as np


def mass_matrix(atlas, q):
    """Joint-space inertia M(q). -> np.ndarray(nv, nv)"""
    raise NotImplementedError("Phase 1: pin.crba")


def bias(atlas, q, v):
    """Nonlinear effects C(q,v)v + g(q). -> np.ndarray(nv,)"""
    raise NotImplementedError("Phase 1: pin.nonLinearEffects")


def gravity(atlas, q):
    """Generalized gravity g(q). -> np.ndarray(nv,)"""
    raise NotImplementedError("Phase 1: pin.computeGeneralizedGravity")


def centroidal_momentum_matrix(atlas, q, v):
    """Centroidal momentum matrix A_G with h_G = A_G v. -> np.ndarray(6, nv)"""
    raise NotImplementedError("Phase 2: pin.ccrba")
