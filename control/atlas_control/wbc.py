"""
wbc.py — Phase 3: whole-body QP (inverse-dynamics control).

Each control tick solve for accelerations and contact forces:
    variables: x = [qdd, lambda]        (optionally tau)
    subject to (hard):
        dynamics:   M qdd + h = S^T tau + J_c^T lambda
        no-slip:    J_c qdd + Jdot_c v = 0
        friction:   A_cone lambda <= 0           (linearized pyramid)
        torque:     tau_min <= tau <= tau_max
    minimize (soft, weighted) task costs:
        CoM / DCM tracking (from mpc.py), swing-foot tracking,
        torso orientation, posture regularizer.
Send the resulting tau to MuJoCo. This is the standard TSID/WBC pattern.
"""
import numpy as np


class WholeBodyQP:
    def __init__(self, atlas, weights=None, mu=0.8, torque_limit=None):
        self.atlas = atlas
        self.weights = weights or {}
        self.mu = mu
        self.torque_limit = torque_limit

    def solve(self, q, v, tasks, contacts):
        """Return joint torques tau for this tick.
        tasks:    desired accelerations for CoM/foot/torso/posture
        contacts: active contact frames (which feet are on the ground)
        -> np.ndarray(n_joints,)
        """
        raise NotImplementedError("Phase 3: assemble & solve the whole-body QP")
