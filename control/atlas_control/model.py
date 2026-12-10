"""
model.py — load Atlas v3 in both Pinocchio and MuJoCo, and own the conventions.

This is infrastructure (not a learning exercise): it loads both engines and gives
you consistent name->index maps and quaternion conversions, so the Phase 1+ code
can assume everything lines up. Verify it with the two hello_* scripts first.

Conventions (see docs/CONTROL_ROADMAP.md §0.5):
  * SI units everywhere.
  * Pinocchio quaternion order = [x, y, z, w]; MuJoCo = [w, x, y, z].
  * Floating base: nq = 7 + n_joints, nv = 6 + n_joints  (nq != nv).
"""
import os
import numpy as np

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
URDF = os.path.join(REPO, "src", "atlas_description", "urdf", "atlas_v3.urdf")
MJCF = os.path.join(REPO, "control", "models", "atlas_v3.xml")


def quat_pin_to_mj(q_xyzw):
    """[x,y,z,w] (Pinocchio) -> [w,x,y,z] (MuJoCo)."""
    x, y, z, w = q_xyzw
    return np.array([w, x, y, z])


def quat_mj_to_pin(q_wxyz):
    """[w,x,y,z] (MuJoCo) -> [x,y,z,w] (Pinocchio)."""
    w, x, y, z = q_wxyz
    return np.array([x, y, z, w])


class AtlasModel:
    """Holds the Pinocchio model/data and (optionally) the MuJoCo model/data."""

    def __init__(self, with_mujoco=True):
        import pinocchio as pin
        self.pin = pin
        self.model = pin.buildModelFromUrdf(URDF, pin.JointModelFreeFlyer())
        self.data = self.model.createData()
        self.nq, self.nv = self.model.nq, self.model.nv

        # actuated joints (skip the universe joint [0] and the free-flyer [1])
        self.joint_names = [self.model.names[i] for i in range(2, self.model.njoints)]

        self.mj = None
        if with_mujoco and os.path.isfile(MJCF):
            import mujoco
            self.mujoco = mujoco
            self.mj_model = mujoco.MjModel.from_xml_path(MJCF)
            self.mj_data = mujoco.MjData(self.mj_model)
            self.mj = True

    # --- helpers the Phase 1+ code will lean on ---------------------------
    def frame_id(self, name):
        """Pinocchio frame id for a link/frame name (e.g. 'l_foot')."""
        assert self.model.existFrame(name), f"no frame '{name}'"
        return self.model.getFrameId(name)

    def neutral(self):
        """Neutral configuration vector q (identity base, zero joints)."""
        return self.pin.neutral(self.model)

    def pin_q_to_mj(self, q):
        """Map a Pinocchio q (base pos + xyzw quat + joints) to MuJoCo qpos layout
        (base pos + wxyz quat + joints). Assumes identical joint ordering — verify
        once with a cross-check, and build an explicit index map here if it differs.
        """
        base_pos = q[0:3]
        quat_mj = quat_pin_to_mj(q[3:7])
        joints = q[7:]
        return np.concatenate([base_pos, quat_mj, joints])
