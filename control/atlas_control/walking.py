"""Closed-loop walking: the whole-body QP of wbc.py tracking the walking plan of gait.py.

The plan gives, at every 5 ms sample, the joint trajectory q_ref(t) (with its
velocity and acceleration), the CoM, the sole paths and the contact schedule.
Each 1 ms control step asks the QP for

    CoM          c''* = c''_ref + K_c (c_ref - c) + D_c (c'_ref - c')
    swing sole   6-D PD around its cycloidal path
    pelvis       orientation held (PD on the rotation error)
    joints       q''* = q''_ref + K_q (q_ref - q) + D_q (v_ref - v), small weight

with the soles in contact constrained not to accelerate. Contacts follow the
schedule, with two corrections for the real robot: a foot about to lift has its
normal force bound ramped down to zero over the end of double support, so the
QP moves the weight off it before it is released; and a foot becomes a contact
only once MuJoCo reports a ground force on it, its force bound then ramping up.
See docs/calculations/08_walking.md.
"""
import numpy as np

from .model import GRAVITY as G, SOLES
from .wbc import WholeBodyQP


def ramp(x):
    return float(np.clip(x, 0.0, 1.0))


class WalkingController:
    def __init__(self, atlas, plan, Q, V, A, k_com=80.0, k_swing=400.0, k_pelvis=200.0,
                 k_joint=100.0, w_com=100.0, w_swing=30.0, w_pelvis=10.0, w_joint=0.1,
                 t_unload=0.12, t_load=0.04, fz_contact=30.0):
        pin = atlas.pin
        self.atlas, self.plan, self.Q, self.V, self.A = atlas, plan, Q, V, A
        self.qp = WholeBodyQP(atlas)
        self.T = plan.T
        self.gains = dict(com=(k_com, 2 * np.sqrt(k_com)), swing=(k_swing, 2 * np.sqrt(k_swing)),
                          pelvis=(k_pelvis, 2 * np.sqrt(k_pelvis)), joint=(k_joint, 2 * np.sqrt(k_joint)))
        self.w = dict(com=w_com, swing=w_swing, pelvis=w_pelvis, joint=w_joint)
        self.t_unload, self.t_load, self.fz_contact = t_unload, t_load, fz_contact
        self.fz_full = 1.5 * atlas.mass * G
        # references
        n = len(plan.t)
        self.com = np.array([pin.centerOfMass(atlas.model, atlas.data, Q[i]) for i in range(n)])
        self.comd = np.gradient(self.com, self.T, axis=0)
        self.comdd = np.gradient(self.comd, self.T, axis=0)
        self.sole = {f: plan.soles[f] for f in SOLES}
        self.soled = {f: np.gradient(p, self.T, axis=0) for f, p in self.sole.items()}
        self.soledd = {f: np.gradient(p, self.T, axis=0) for f, p in self.soled.items()}
        pin.framesForwardKinematics(atlas.model, atlas.data, Q[0])
        self.R_sole = {f: atlas.data.oMf[atlas.model.getFrameId(f)].rotation.copy() for f in SOLES}
        self.R_pelvis = atlas.data.oMf[atlas.model.getFrameId("pelvis")].rotation.copy()
        # contact schedule: stance flag and time to the next lift-off of each foot
        self.stance = {f: np.array([f in s for s in plan.support]) for f in SOLES}
        self.t_lift = {}
        for f in SOLES:
            tl = np.full(n, np.inf)
            nxt = np.inf
            for i in range(n - 1, -1, -1):
                if i + 1 < n and self.stance[f][i] and not self.stance[f][i + 1]:
                    nxt = plan.t[i + 1]
                tl[i] = nxt - plan.t[i] if self.stance[f][i] else np.inf
            self.t_lift[f] = tl
        self.in_contact = {f: True for f in SOLES}
        self.t_touch = {f: -np.inf for f in SOLES}

    def sample(self, t):
        """Index and interpolation weight of time t on the plan grid."""
        x = np.clip(t / self.T, 0, len(self.plan.t) - 1)
        i = min(int(x), len(self.plan.t) - 2)
        return i, x - i

    def lerp(self, arr, i, s):
        return arr[i] + (arr[i + 1] - arr[i]) * s

    def update_contacts(self, t, i, fz_measured):
        for f in SOLES:
            if not self.stance[f][i]:
                self.in_contact[f] = False
            elif not self.in_contact[f] and fz_measured[f] > self.fz_contact:
                self.in_contact[f] = True
                self.t_touch[f] = t

    def torques(self, t, q, v, fz_measured):
        """Joint torques at time t for the Pinocchio state (q, v); fz_measured:
        {sole frame: vertical ground force from the simulator}."""
        pin, qp, gn, w = self.atlas.pin, self.qp, self.gains, self.w
        i, s = self.sample(t)
        self.update_contacts(t, i, fz_measured)
        qp.update(q, v)

        # centre of mass
        kp, kd = gn["com"]
        c_ref, cd_ref = self.lerp(self.com, i, s), self.lerp(self.comd, i, s)
        a_c = self.lerp(self.comdd, i, s) + kp * (c_ref - qp.com) + kd * (cd_ref - qp.vcom)
        qp.com_task(a_c, w["com"])

        # pelvis orientation
        kp, kd = gn["pelvis"]
        M, vel, _, _ = qp.frame("pelvis")
        e_r = pin.log3(self.R_pelvis @ M.rotation.T)
        qp.frame_task("pelvis", kp * e_r - kd * vel[3:], w["pelvis"], rows=slice(3, 6))

        # soles: contact, or 6-D tracking of the swing path
        contacts = {}
        kp, kd = gn["swing"]
        for f in SOLES:
            if self.in_contact[f]:
                load = ramp((t - self.t_touch[f]) / self.t_load)
                unload = ramp(self.t_lift[f][i] / self.t_unload)
                contacts[f] = max(self.fz_full * min(load, unload), 1.0)
                continue
            M, vel, _, _ = qp.frame(f)
            p_ref, pd_ref = self.lerp(self.sole[f], i, s), self.lerp(self.soled[f], i, s)
            pdd_ref = self.lerp(self.soledd[f], i, s)
            if self.stance[f][i]:              # scheduled down but not touching yet: descend
                p_ref = p_ref - np.array([0.0, 0.0, 0.01])
                pd_ref, pdd_ref = np.array([0.0, 0.0, -0.05]), np.zeros(3)
            a_lin = pdd_ref + kp * (p_ref - M.translation) + kd * (pd_ref - vel[:3])
            a_ang = kp * pin.log3(self.R_sole[f] @ M.rotation.T) - kd * vel[3:]
            qp.frame_task(f, np.concatenate([a_lin, a_ang]), w["swing"])

        # posture
        kp, kd = gn["joint"]
        q_ref, v_ref, a_ref = (self.lerp(X, i, s) for X in (self.Q, self.V, self.A))
        a_j = a_ref[6:] + kp * (q_ref[7:] - q[7:]) + kd * (v_ref[6:] - v[6:])
        qp.joint_task(a_j, w["joint"])

        tau, wrenches, a = qp.solve(contacts)
        info = dict(i=i, contacts=dict(contacts), wrenches=wrenches, com_ref=c_ref,
                    com=qp.com.copy(), vcom=qp.vcom.copy(), status=qp.status)
        return tau, info
