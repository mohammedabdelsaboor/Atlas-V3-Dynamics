"""Whole-body inverse-dynamics controller as a quadratic program.

Every control step solves for the generalized acceleration a and the contact
wrenches w = [w_1; ...; w_k] of the soles in contact:

    min_{a, w}   sum_i W_i || J_i a + Jd_i v - a*_i ||^2  +  e_a ||a||^2 + e_w ||w||^2

    s.t.  M_b a + h_b = J_b^T w                  (unactuated base rows of the dynamics)
          J_c a + Jd_c v = -K_c J_c v             (soles in contact do not accelerate)
          |f_x|, |f_y| <= mu f_z,  f_min <= f_z <= f_max     (friction pyramid, unilateral)
          |p_x| <= X f_z ... i.e. CoP inside the sole less a margin
          tau_min <= M_j a + h_j + D v_j - J_j^T w <= tau_max

Each task i asks a frame, the centre of mass or the joints for an acceleration
a*_i, normally a feed-forward plus PD feedback on the tracking error. The joint
torques follow from the actuated rows, tau = M_j a + h_j + D v_j - J_j^T w, where
D is the joint damping of the MuJoCo model. Wrenches are expressed at the sole
frame in world axes (LOCAL_WORLD_ALIGNED), as in dynamics.py.
See docs/calculations/08_walking.md.
"""
import numpy as np
import osqp
from scipy import sparse

from .model import SOLE_HALF


class WholeBodyQP:
    def __init__(self, atlas, mu=0.6, cop_margin=0.01, fz_min=10.0, k_contact=10.0,
                 eps_a=1e-6, eps_w=1e-5):
        self.atlas = atlas
        self.pin, self.model, self.data = atlas.pin, atlas.model, atlas.data
        self.nv = atlas.nv
        self.mu, self.fz_min, self.k_contact = mu, fz_min, k_contact
        self.X, self.Y = SOLE_HALF[0] - cop_margin, SOLE_HALF[1] - cop_margin
        self.eps_a, self.eps_w = eps_a, eps_w
        self.D = np.asarray(getattr(atlas, "damping", np.zeros(self.nv - 6)))
        self.tau_lo = getattr(atlas, "ctrl_lo", -atlas.effort)
        self.tau_hi = getattr(atlas, "ctrl_hi", atlas.effort)
        self.fid = {}

    # ------------------------------------------------------------ kinematics
    def update(self, q, v):
        """Dynamics and kinematics terms at (q, v); call once per step before the tasks."""
        pin, model, data = self.pin, self.model, self.data
        pin.computeAllTerms(model, data, q, v)
        self.M = data.M.copy()
        self.M[np.tril_indices(self.nv, -1)] = self.M.T[np.tril_indices(self.nv, -1)]
        self.h = data.nle.copy()
        pin.centerOfMass(model, data, q, v, np.zeros(self.nv))   # data.acom[0] = Jd_G v
        pin.updateFramePlacements(model, data)
        self.q, self.v = q, v
        self.com, self.vcom = data.com[0].copy(), data.vcom[0].copy()
        self.Jcom, self.dcom = data.Jcom.copy(), data.acom[0].copy()
        self.tasks = []

    def frame_id(self, name):
        if name not in self.fid:
            self.fid[name] = self.model.getFrameId(name)
        return self.fid[name]

    def frame(self, name):
        """Placement, 6-D velocity, Jacobian and drift Jd v of a frame (world axes)."""
        pin, model, data = self.pin, self.model, self.data
        f = self.frame_id(name)
        rf = pin.ReferenceFrame.LOCAL_WORLD_ALIGNED
        J = pin.getFrameJacobian(model, data, f, rf)
        vel = J @ self.v
        drift = pin.getFrameClassicalAcceleration(model, data, f, rf).vector
        return data.oMf[f], vel, J, drift

    # ----------------------------------------------------------------- tasks
    def add_task(self, J, drift, a_des, weight):
        self.tasks.append((np.atleast_2d(J), np.atleast_1d(drift), np.atleast_1d(a_des), weight))

    def com_task(self, a_des, weight):
        self.add_task(self.Jcom, self.dcom, a_des, weight)

    def frame_task(self, name, a_des, weight, rows=slice(0, 6)):
        _, _, J, drift = self.frame(name)
        self.add_task(J[rows], drift[rows], a_des, weight)

    def joint_task(self, a_des, weight):
        J = np.zeros((self.nv - 6, self.nv))
        J[:, 6:] = np.eye(self.nv - 6)
        self.add_task(J, np.zeros(self.nv - 6), a_des, weight)

    # ----------------------------------------------------------------- solve
    def wrench_rows(self, fz_max):
        """C w <= d for one contact wrench [f; m] (sole frame origin, world axes)."""
        mu, X, Y = self.mu, self.X, self.Y
        C = np.array([
            [1, 0, -mu, 0, 0, 0], [-1, 0, -mu, 0, 0, 0],       # |f_x| <= mu f_z
            [0, 1, -mu, 0, 0, 0], [0, -1, -mu, 0, 0, 0],       # |f_y| <= mu f_z
            [0, 0, -X, 0, -1, 0], [0, 0, -X, 0, 1, 0],         # p_x = -m_y / f_z in [-X, X]
            [0, 0, -Y, 1, 0, 0], [0, 0, -Y, -1, 0, 0],         # p_y = m_x / f_z in [-Y, Y]
            [0, 0, -0.05, 0, 0, 1], [0, 0, -0.05, 0, 0, -1],   # |m_z| <= 0.05 f_z
        ], float)
        lo = np.full(len(C), -np.inf)
        hi = np.zeros(len(C))
        Cz = np.array([[0, 0, 1, 0, 0, 0]], float)             # f_min <= f_z <= f_max
        return (np.vstack([C, Cz]), np.concatenate([lo, [min(self.fz_min, fz_max)]]),
                np.concatenate([hi, [fz_max]]))

    def solve(self, contacts):
        """contacts: {sole frame: f_z upper bound [N]}. Returns (tau, {frame: w}, a)."""
        nv, nc = self.nv, len(contacts)
        n = nv + 6 * nc
        P = np.zeros((n, n))
        g = np.zeros(n)
        for J, drift, a_des, W in self.tasks:
            P[:nv, :nv] += W * J.T @ J
            g[:nv] -= W * J.T @ (a_des - drift)
        P[:nv, :nv] += self.eps_a * np.eye(nv)
        P[nv:, nv:] += self.eps_w * np.eye(6 * nc)

        Jc, dc = [], []
        for name in contacts:
            _, vel, J, drift = self.frame(name)
            Jc.append(J)
            dc.append(-drift - self.k_contact * vel)
        Jc = np.vstack(Jc) if nc else np.zeros((0, nv))
        rows, lo, hi = [], [], []
        # base rows of the dynamics: M_b a - J_b^T w = -h_b
        rows.append(np.hstack([self.M[:6], -Jc[:, :6].T]))
        lo.append(-self.h[:6])
        hi.append(-self.h[:6])
        # contact accelerations
        if nc:
            rows.append(np.hstack([Jc, np.zeros((6 * nc, 6 * nc))]))
            lo.append(np.concatenate(dc))
            hi.append(np.concatenate(dc))
        # contact wrench limits
        for k, (name, fz_max) in enumerate(contacts.items()):
            C, l, u = self.wrench_rows(fz_max)
            block = np.zeros((len(C), n))
            block[:, nv + 6 * k: nv + 6 * k + 6] = C
            rows.append(block)
            lo.append(l)
            hi.append(u)
        # torque limits
        bias = self.h[6:] + self.D * self.v[6:]
        rows.append(np.hstack([self.M[6:], -Jc[:, 6:].T]))
        lo.append(self.tau_lo - bias)
        hi.append(self.tau_hi - bias)
        A = np.vstack(rows)
        l, u = np.concatenate(lo), np.concatenate(hi)

        prob = osqp.OSQP()
        prob.setup(sparse.csc_matrix(np.triu(P)), g, sparse.csc_matrix(A), l, u, verbose=False,
                   eps_abs=1e-7, eps_rel=1e-7, max_iter=20000, polishing=True, adaptive_rho=True)
        res = prob.solve()
        x = res.x
        if x is None or not np.all(np.isfinite(x)):
            raise RuntimeError(f"whole-body QP failed: {res.info.status}")
        self.status = res.info.status
        a, w = x[:nv], x[nv:]
        tau = self.M[6:] @ a + bias - Jc[:, 6:].T @ w
        wrenches = {name: w[6 * k: 6 * k + 6] for k, name in enumerate(contacts)}
        return np.clip(tau, self.tau_lo, self.tau_hi), wrenches, a
