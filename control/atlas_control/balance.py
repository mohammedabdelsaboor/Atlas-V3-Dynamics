"""Standing balance by the ankle strategy and the divergent component of motion.

Plant. With hips, knees and trunk held stiff, Atlas on flat feet pivots about the
ankle pitch axis like one rigid body. Linearised about upright stance, the
horizontal CoM coordinate c and the centre of pressure p obey

    c'' = w_e^2 (c - p) + kappa F / m,
    w_e^2 = m_r g r_z / I_A,      kappa = m_r r_z z_F / I_A,

with m_r the mass of the pivoting part (everything above the ankle pitch joints),
r = (r_x, r_z) its CoM relative to the ankle axis, I_A = I_r,yy + m_r |r|^2 + h_a m_r r_z
its inertia about the axis plus the term from the horizontal ground force that
acts a height h_a below the axis, and F a horizontal push at height z_F above the
ground. The point-mass LIPM is the limit I_r -> 0, h_a -> 0, where
w_e -> w = sqrt(g / z_c) and kappa -> 1.

Control. The divergent component xi = c + c'/w_e obeys xi' = w_e (xi - p) when no
push acts, so the law

    p = sat( xi + (k / w_e) (xi - xi_ref) ),   sat to [heel + margin, toe - margin],

gives xi' = -k (xi - xi_ref) while p is inside its limits. With p at the limit,
xi converges if and only if it is behind the limit: a push is recoverable exactly
when xi stays inside [p_min, p_max] (the capture-point condition).

The CoP command becomes an ankle pitch torque through the static balance of the
foot, tau = g_j(q) - J_sole,j^T w_sole, where w_sole is the ground wrench that puts
the load m g / 2 of each foot at the commanded CoP. The same expression gives the
feed-forward of every other joint; those joints add a PD term toward the stance
posture. See docs/calculations/04_balance_zmp.md.
"""
import numpy as np

from .jump import joint_gains
from .model import GRAVITY as G, SOLE_HALF, SOLES, roll_pitch


def ankle_pendulum(atlas, q, ground_z, z_push=None):
    """Parameters of the rigid pendulum about the ankle pitch axis at q.

    The static part is the subtree of each ankle pitch joint (talus and foot).
    Returns a dict with the masses, the lever r = (r_x, r_z), I_A, w (LIPM),
    w_e (pendulum) and kappa for a push at height z_push (default: the CoM).
    """
    pin, model, data = atlas.pin, atlas.model, atlas.data
    pin.forwardKinematics(model, data, q)
    feet = set()
    for side in "lr":
        jid = model.getJointId(f"{side}_leg_aky")
        feet |= {j for j in range(1, model.njoints) if jid in model.supports[j]}
    rot = pin.Inertia.Zero()
    for j in range(1, model.njoints):
        if j not in feet:
            rot += data.oMi[j].act(model.inertias[j])
    com = pin.centerOfMass(model, data, q)
    m, m_r = atlas.mass, rot.mass
    axis = data.oMi[model.getJointId("l_leg_aky")].translation
    r_x, r_z = rot.lever[0] - axis[0], rot.lever[2] - axis[2]
    h_a = axis[2] - ground_z
    z_c = com[2] - ground_z
    z_f = z_c if z_push is None else z_push
    I_A = rot.inertia[1, 1] + m_r * (r_x ** 2 + r_z ** 2) + h_a * m_r * r_z
    return dict(m=m, m_r=m_r, r_x=r_x, r_z=r_z, h_a=h_a, z_c=z_c, I_ry=rot.inertia[1, 1],
                I_A=I_A, omega=np.sqrt(G / z_c), omega_eff=np.sqrt(m_r * r_z * G / I_A),
                kappa=m_r * r_z * z_f / I_A, com_x=com[0], axis_x=axis[0])


class DCMBalance:
    """Ankle-strategy stance controller with a saturated DCM law in x."""

    KP_TILT, KD_TILT = 1200.0, 300.0      # trunk roll -> ankle roll, as in Phase 1
    COP_Y = 0.045                         # lateral CoP margin of the roll feedback [m]

    def __init__(self, atlas, q_ref, k=2.5, margin=0.01, omega=None):
        pin = atlas.pin
        self.a = atlas
        self.q_ref = q_ref[7:].copy()
        self.kp, self.kd = joint_gains(atlas.joint_names)
        self.fid = {s: atlas.model.getFrameId(s) for s in SOLES}
        pin.forwardKinematics(atlas.model, atlas.data, q_ref)
        pin.updateFramePlacements(atlas.model, atlas.data)
        sole = {s: atlas.data.oMf[self.fid[s]].translation.copy() for s in SOLES}
        self.ground_z = float(np.mean([p[2] for p in sole.values()]))
        self.c_ref = 0.5 * (sole["l_sole"] + sole["r_sole"])[:2]
        xs = [p[0] for p in sole.values()]
        self.toe, self.heel = min(xs) + SOLE_HALF[0], max(xs) - SOLE_HALF[0]
        self.p_max, self.p_min = self.toe - margin, self.heel + margin
        self.pend = ankle_pendulum(atlas, q_ref, self.ground_z)
        self.omega = self.pend["omega_eff"] if omega is None else omega
        self.k = k
        self.aky = [atlas.idx[f"{s}_leg_aky"] for s in "lr"]
        self.akx = [atlas.idx[f"{s}_leg_akx"] for s in "lr"]

    def torques(self):
        """Joint torques for the current MuJoCo state; returns (tau, info)."""
        a, d = self.a, self.a.mj_data
        pin, model, data = a.pin, a.model, a.data
        q, v = a.mj_to_pin(d.qpos, d.qvel)
        a.mujoco.mj_subtreeVel(a.mj_model, d)
        c, cd = d.subtree_com[1][:2].copy(), d.subtree_linvel[1][:2].copy()
        w = self.omega
        xi = c + cd / w
        p_x = float(np.clip(xi[0] + self.k / w * (xi[0] - self.c_ref[0]), self.p_min, self.p_max))
        f_z = 0.5 * a.mass * G                               # nominal load per foot
        f_x = 0.5 * a.mass * w ** 2 * (c[0] - p_x)           # c'' = w^2 (c - p)

        pin.computeJointJacobians(model, data, q)
        pin.updateFramePlacements(model, data)
        tau_ff = pin.computeGeneralizedGravity(model, data, q)[6:].copy()
        for s in SOLES:
            o = data.oMf[self.fid[s]].translation
            # CoP of this foot at (p_x, sole centre line): moment about the sole origin
            wrench = np.array([f_x, 0.0, f_z, 0.0, -(p_x - o[0]) * f_z, 0.0])
            J = pin.getFrameJacobian(model, data, self.fid[s], pin.ReferenceFrame.LOCAL_WORLD_ALIGNED)
            tau_ff -= J[:, 6:].T @ wrench

        qj, qdj = d.qpos[a.qadr], d.qvel[a.vadr]
        tau = tau_ff + self.kp * (self.q_ref - qj) - self.kd * qdj
        tau[self.aky] = tau_ff[self.aky]                     # ankle pitch: CoP law only
        roll, _ = roll_pitch(d.qpos[3:7])
        lim = self.COP_Y * f_z
        for k in self.akx:
            fb = tau[k] - tau_ff[k] + self.KP_TILT * roll + self.KD_TILT * d.qvel[3]
            tau[k] = tau_ff[k] + np.clip(fb, -lim, lim)
        info = dict(c=c, cd=cd, xi=xi, p_cmd=p_x, f_x=2 * f_x)
        return np.clip(tau, a.ctrl_lo, a.ctrl_hi), info


def linear_push_response(J, t_push, omega_plant, kappa, omega_ctrl, k, c0, p_min, p_max, m,
                         direction=1, dt=2e-4, t_end=4.0):
    """Simulate the linear plant c'' = w_p^2 (c - p) + kappa F / m under the saturated
    DCM law for a rectangular push of impulse J (N s) lasting t_push.
    Returns (recovered, t, c, p)."""
    n = int(round(t_end / dt))
    F = direction * J / t_push
    c, cd = c0, 0.0
    ts, cs, ps = np.zeros(n), np.zeros(n), np.zeros(n)
    for i in range(n):
        t = i * dt
        xi = c + cd / omega_ctrl
        p = min(max(xi + k / omega_ctrl * (xi - c0), p_min), p_max)
        cdd = omega_plant ** 2 * (c - p) + (kappa * F / m if t < t_push else 0.0)
        cd += cdd * dt
        c += cd * dt
        ts[i], cs[i], ps[i] = t, c, p
        if abs(c - c0) > 0.5:
            return False, ts[:i + 1], cs[:i + 1], ps[:i + 1]
    return abs(c - c0) < 0.01, ts, cs, ps


def critical_impulse(recovers, lo=0.0, hi=400.0, tol=0.05):
    """Bisection for the smallest impulse that `recovers(J)` reports as a fall."""
    while hi - lo > tol:
        mid = 0.5 * (lo + hi)
        if recovers(mid):
            lo = mid
        else:
            hi = mid
    return 0.5 * (lo + hi)
