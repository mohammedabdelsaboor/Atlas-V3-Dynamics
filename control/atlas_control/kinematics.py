"""
kinematics.py — Phase 1: forward kinematics and frame Jacobians.

Math (see roadmap §Phase 1):
  * FK:        world pose of a foot frame, ^W T_foot(q) in SE(3).
  * Jacobian:  v_foot = J_foot(q) @ v,  J_foot in R^{6 x nv}
               use LOCAL_WORLD_ALIGNED so the twist is in world axes at the point.

Implement with Pinocchio:
  pin.forwardKinematics / pin.updateFramePlacements   -> data.oMf[fid]
  pin.computeJointJacobians(model, data, q)
  pin.getFrameJacobian(model, data, fid, pin.ReferenceFrame.LOCAL_WORLD_ALIGNED)
"""
import numpy as np


def foot_pose(atlas, q, foot="l_foot"):
    """Return the 4x4 world transform of `foot` at configuration q. -> np.ndarray(4,4)"""
    raise NotImplementedError("Phase 1: FK — see docstring")


def foot_jacobian(atlas, q, foot="l_foot"):
    """Return the 6xnv world-aligned frame Jacobian of `foot` at q. -> np.ndarray(6,nv)"""
    raise NotImplementedError("Phase 1: frame Jacobian — see docstring")


def com_position(atlas, q):
    """Return the center-of-mass position in world frame. -> np.ndarray(3,)"""
    raise NotImplementedError("Phase 1: pin.centerOfMass")
