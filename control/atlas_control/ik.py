"""Whole-body inverse kinematics for standing postures (Pinocchio).

Finds a configuration whose centre of mass is at a target while both soles stay
at given placements. The base keeps its orientation; the unknowns are the base
translation and the 12 leg joints, the tasks are the two 6-D sole placements and
the 3-D CoM, so the Newton step solves a square 15 x 15 system:

    [J_l; J_r; J_G] dq = [e_l; e_r; c* - c(q)],   q <- q (+) dq

with e the sole placement errors (position, log of the rotation error). A small
damping term keeps the step finite near the straight-knee singularity.
"""
import numpy as np


def leg_dofs(atlas):
    """Velocity indices of the base translation and the 12 leg joints."""
    return [0, 1, 2] + [6 + k for k, n in enumerate(atlas.joint_names) if "_leg_" in n]


def solve_com(atlas, q_init, com_target, sole_targets, iters=60, tol=1e-10, damping=1e-10):
    """Configuration with the CoM at com_target and each sole frame at its
    target placement (dict frame -> pin.SE3). Returns (q, residual_norm)."""
    pin, model, data = atlas.pin, atlas.model, atlas.data
    cols = leg_dofs(atlas)
    q = q_init.copy()
    res = np.inf
    for _ in range(iters):
        pin.forwardKinematics(model, data, q)
        pin.updateFramePlacements(model, data)
        err, jac = [], []
        for frame, target in sole_targets.items():
            fid = model.getFrameId(frame)
            M = data.oMf[fid]
            err.append(np.r_[target.translation - M.translation,
                             pin.log3(target.rotation @ M.rotation.T)])
            jac.append(pin.computeFrameJacobian(model, data, q, fid,
                                                pin.ReferenceFrame.LOCAL_WORLD_ALIGNED))
        err.append(com_target - pin.centerOfMass(model, data, q))
        jac.append(pin.jacobianCenterOfMass(model, data, q))
        e = np.concatenate(err)
        res = float(np.linalg.norm(e))
        if res < tol:
            break
        J = np.vstack(jac)[:, cols]
        dq = np.linalg.solve(J.T @ J + damping * np.eye(len(cols)), J.T @ e)
        v = np.zeros(model.nv)
        v[cols] = dq
        q = pin.integrate(model, q, v)
    return q, res
