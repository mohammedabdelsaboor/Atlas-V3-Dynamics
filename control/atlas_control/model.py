"""Atlas v3 in Pinocchio and MuJoCo, plus the conventions both sides share.

Conventions
    SI units throughout.
    Floating base: nq = 7 + 28, nv = 6 + 28.
    Quaternions: Pinocchio stores [x, y, z, w], MuJoCo stores [w, x, y, z].
    Base velocity: MuJoCo's free joint stores the linear velocity in world axes and
    the angular velocity in body axes; Pinocchio stores both in body axes.
    The 28 actuated joints appear in the same order in both models
    (checked by control/tests/test_dynamics_vs_mujoco.py).

Pinocchio is built from the ROS URDF (src/atlas_description/urdf/atlas_v3.urdf).
MuJoCo loads control/models/atlas_v3.xml, generated from the same inertial data by
control/models/make_mjcf.py. Two extra operational frames, l_sole and r_sole, mark
the centre of each sole's contact face; they match the box soles of the MJCF model.
"""
import os

import numpy as np

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
URDF = os.path.join(REPO, "src", "atlas_description", "urdf", "atlas_v3.urdf")
MJCF = os.path.join(REPO, "control", "models", "atlas_v3.xml")

GRAVITY = 9.81
FEET = ("l_foot", "r_foot")
SOLES = ("l_sole", "r_sole")
# Box sole used for contact in MuJoCo (see make_mjcf.py), in the foot frame.
SOLE_HALF = np.array([0.125, 0.06, 0.012])
SOLE_CENTER = np.array([0.048, 0.0, -0.068])
SOLE_FACE = SOLE_CENTER - np.array([0.0, 0.0, SOLE_HALF[2]])   # contact face centre


def quat_pin_to_mj(q_xyzw):
    x, y, z, w = q_xyzw
    return np.array([w, x, y, z])


def quat_mj_to_pin(q_wxyz):
    w, x, y, z = q_wxyz
    return np.array([x, y, z, w])


def quat_to_rot(q_wxyz):
    w, x, y, z = q_wxyz
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
        [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
        [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)],
    ])


def roll_pitch(q_wxyz):
    w, x, y, z = q_wxyz
    roll = np.arctan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
    pitch = np.arcsin(np.clip(2 * (w * y - z * x), -1.0, 1.0))
    return roll, pitch


class AtlasModel:
    """Pinocchio model/data and, optionally, the MuJoCo model/data of Atlas v3."""

    def __init__(self, with_mujoco=True, timestep=None):
        import pinocchio as pin
        self.pin = pin
        self.model = pin.buildModelFromUrdf(URDF, pin.JointModelFreeFlyer())
        for foot, sole in zip(FEET, SOLES):
            parent = self.model.getFrameId(foot)
            frame = self.model.frames[parent]
            self.model.addFrame(pin.Frame(
                sole, frame.parentJoint, parent,
                frame.placement * pin.SE3(np.eye(3), SOLE_FACE), pin.FrameType.OP_FRAME))
        self.data = self.model.createData()
        self.nq, self.nv = self.model.nq, self.model.nv
        self.joint_names = [self.model.names[i] for i in range(2, self.model.njoints)]
        self.mass = float(pin.computeTotalMass(self.model))
        self.effort = np.array([self.model.effortLimit[self.model.joints[i].idx_v]
                                for i in range(2, self.model.njoints)])
        self.lower = self.model.lowerPositionLimit[7:].copy()
        self.upper = self.model.upperPositionLimit[7:].copy()

        self.mj = False
        if with_mujoco:
            if not os.path.isfile(MJCF):
                raise FileNotFoundError(
                    f"{MJCF} is missing; build it with python control/models/make_mjcf.py")
            import mujoco
            self.mujoco = mujoco
            self.mj_model = mujoco.MjModel.from_xml_path(MJCF)
            if timestep is not None:
                self.mj_model.opt.timestep = timestep
            self.mj_data = mujoco.MjData(self.mj_model)
            self.mj = True
            self._index_mujoco()
            # MuJoCo adds rotor inertia (armature) to every joint; give Pinocchio the
            # same values so M(q) and the inverse dynamics of both models agree.
            self.model.armature[6:] = self.armature

    # ------------------------------------------------------------------ MuJoCo
    def _index_mujoco(self):
        mj, m = self.mujoco, self.mj_model
        qadr, vadr, aid = {}, {}, {}
        for j in range(m.njnt):
            if m.jnt_type[j] == mj.mjtJoint.mjJNT_FREE:
                continue
            name = mj.mj_id2name(m, mj.mjtObj.mjOBJ_JOINT, j)
            qadr[name], vadr[name] = int(m.jnt_qposadr[j]), int(m.jnt_dofadr[j])
        for a in range(m.nu):
            aid[mj.mj_id2name(m, mj.mjtObj.mjOBJ_JOINT, m.actuator_trnid[a, 0])] = a
        names = self.joint_names
        self.qadr = np.array([qadr[n] for n in names])
        self.vadr = np.array([vadr[n] for n in names])
        self.aid = np.array([aid[n] for n in names])
        self.ctrl_lo = m.actuator_ctrlrange[self.aid, 0].copy()
        self.ctrl_hi = m.actuator_ctrlrange[self.aid, 1].copy()
        self.armature = m.dof_armature[self.vadr].copy()
        self.damping = m.dof_damping[self.vadr].copy()
        self.ground_geom = mj.mj_name2id(m, mj.mjtObj.mjOBJ_GEOM, "ground")
        self.sole_geoms = {f[0]: mj.mj_name2id(m, mj.mjtObj.mjOBJ_GEOM, f"{f}_sole")
                           for f in FEET}
        self.idx = {n: k for k, n in enumerate(names)}

    def reset_stand(self, q_joints=None):
        """Put MuJoCo in the 'stand' keyframe (or the given joint angles) with the
        soles resting on the ground; returns the MjData."""
        mj, m, d = self.mujoco, self.mj_model, self.mj_data
        mj.mj_resetDataKeyframe(m, d, mj.mj_name2id(m, mj.mjtObj.mjOBJ_KEY, "stand"))
        if q_joints is not None:
            d.qpos[self.qadr] = q_joints
        mj.mj_forward(m, d)
        d.qpos[2] -= self.lowest_sole_z() + 0.001     # 1 mm initial penetration
        mj.mj_forward(m, d)
        return d

    def lowest_sole_z(self):
        m, d = self.mj_model, self.mj_data
        zmin = np.inf
        for g in self.sole_geoms.values():
            R, p = d.geom_xmat[g].reshape(3, 3), d.geom_xpos[g]
            for corner in np.array(np.meshgrid([-1, 1], [-1, 1], [-1, 1])).T.reshape(-1, 3):
                zmin = min(zmin, float(p[2] + (R @ (corner * m.geom_size[g]))[2]))
        return zmin

    def mj_to_pin(self, qpos, qvel=None):
        """MuJoCo (qpos, qvel) -> Pinocchio (q, v)."""
        q = np.concatenate([qpos[0:3], quat_mj_to_pin(qpos[3:7]), qpos[self.qadr]])
        if qvel is None:
            return q
        R = quat_to_rot(qpos[3:7])
        v = np.concatenate([R.T @ qvel[0:3], qvel[3:6], qvel[self.vadr]])
        return q, v

    def pin_to_mj_qpos(self, q):
        qpos = np.zeros(self.mj_model.nq)
        qpos[0:3] = q[0:3]
        qpos[3:7] = quat_pin_to_mj(q[3:7])
        qpos[self.qadr] = q[7:]
        return qpos
