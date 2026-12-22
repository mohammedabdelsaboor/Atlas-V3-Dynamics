"""Vertical jump of Atlas v3: posture family, torque model, thrust plan, controller.

1. Posture family. The jump moves the centre of mass along one family of upright
   double-support postures q(z): both soles flat at their standing placements,
   trunk upright, CoM above the midpoint of the soles, CoM height z. Along it

       v = q'(z) z',        a = q'(z) z'' + q''(z) z'^2 ,

   so the whole-body motion is fixed by the scalar CoM height z(t).

2. Torque model. Inverse dynamics with both soles in contact is affine in a and
   quadratic in v, so along the family the joint torques take the form

       tau(z, z', z'') = A(z) z'' + B(z) z'^2 + C(z),

   and the limits |tau_i| <= eta tau_max,i bound z'' at every (z, z'^2).

3. Thrust. From rest in the crouch z_c the plan accelerates at that bound (after
   a short ramp-in), then from z_r releases: z'' falls smoothly to -g, the ground
   reaction m (g + z'') reaches zero and the robot leaves the ground with v_to.
   The CoM is then ballistic:

       apex rise h = v_to^2 / (2 g),    flight time t_f = (v_to + sqrt(v_to^2 + 2 g dz)) / g

   for a touchdown CoM height dz below the take-off height.

4. Control. Stance phases: inverse-dynamics feed-forward of the planned motion,
   joint PD, and ankle feedback on trunk tilt. Flight: joint PD only.

See docs/calculations/06_jump.md for the derivation and the numbers.
"""
from dataclasses import dataclass, field

import numpy as np
from scipy.interpolate import CubicSpline

from . import contacts, dynamics, ik, kinematics
from .dynamics import contact_inverse_dynamics
from .model import GRAVITY, SOLES, roll_pitch

G = GRAVITY


def smoothstep(x):
    x = np.clip(x, 0.0, 1.0)
    return x * x * (3.0 - 2.0 * x)


# --------------------------------------------------------------------------- family
def pitch_quat(theta):
    """Pinocchio quaternion (x, y, z, w) of a rotation theta about the world y axis."""
    return np.array([0.0, np.sin(theta / 2), 0.0, np.cos(theta / 2)])


def rot_y(theta):
    c, s = np.cos(theta), np.sin(theta)
    return np.array([[c, 0.0, s], [0.0, 1.0, 0.0], [-s, 0.0, c]])


class PostureFamily:
    """Double-support postures q(z) on a grid of CoM heights, with cubic-spline
    derivatives. The soles stay at their standing placements and the CoM stays
    above their midpoint. The pelvis pitch theta(z) is either held at zero or
    chosen so that the centroidal angular momentum about the lateral axis
    vanishes along the family (zero_momentum=True):

        A_G,wy(q) (dq/dz + theta'(z) dq/dtheta) = 0

    which gives theta'(z) at every height. With it the contact moment about the
    CoM is zero for any z(t), so the centre of pressure stays under the CoM."""

    def __init__(self, atlas, q_stand, zero_momentum=True, knee_min=0.35, knee_max=1.6,
                 dz=0.0025, pitch_max=0.6):
        self.atlas = atlas
        self.soles = {s: kinematics.frame_placement(atlas, q_stand, s) for s in SOLES}
        mid = 0.5 * sum(M.translation for M in self.soles.values())
        self.com_xy = mid[:2]
        self.zero_momentum = zero_momentum
        z_stand = kinematics.com(atlas, q_stand)[2]
        knee = 7 + atlas.idx["l_leg_kny"]
        sols = {}
        # march down from the standing height (the top of the family) so every
        # solve is warm-started from the previous posture
        for step in (-dz,):
            q, z, th = q_stand.copy(), z_stand, 0.0
            while True:
                q_new, res = self.solve(q, z, th)
                if (res > 1e-7 or not knee_min <= q_new[knee] <= knee_max
                        or abs(th) > pitch_max):
                    break
                q = q_new
                sols[round(float(z), 6)] = (th, q.copy())
                if zero_momentum:                    # Heun step of theta'(z)
                    s1 = self.pitch_slope(q, z, th)
                    q_p, _ = self.solve(q, z + step, th + s1 * step)
                    s2 = self.pitch_slope(q_p, z + step, th + s1 * step)
                    th += 0.5 * (s1 + s2) * step
                z += step
        self.z = np.array(sorted(sols))
        theta = np.array([sols[round(float(z), 6)][0] for z in self.z])
        Q = np.array([sols[round(float(z), 6)][1] for z in self.z])
        # spline columns: base position (3), pelvis pitch, joints
        X = np.column_stack([Q[:, :3], theta, Q[:, 7:]])
        self.spline = CubicSpline(self.z, X, axis=0)

    def solve(self, q_init, z, theta):
        q = q_init.copy()
        q[3:7] = pitch_quat(theta)
        return ik.solve_com(self.atlas, q, np.r_[self.com_xy, z], self.soles)

    def pitch_slope(self, q, z, theta, h=1e-4):
        """theta'(z) that zeroes the lateral centroidal angular momentum."""
        pin, model = self.atlas.pin, self.atlas.model
        q_z, _ = self.solve(q, z + h, theta)
        q_t, _ = self.solve(q, z, theta + h)
        t_z = pin.difference(model, q, q_z) / h
        t_t = pin.difference(model, q, q_t) / h
        a_wy = dynamics.centroidal_map(self.atlas, q)[4]
        return -float(a_wy @ t_z) / float(a_wy @ t_t)

    def _clip(self, z):
        return np.clip(z, self.z[0], self.z[-1])

    def pitch(self, z):
        return float(self.spline(self._clip(z))[3])

    def pitch_rate(self, z, zd):
        return float(self.spline(self._clip(z), 1)[3]) * zd

    def q(self, z):
        x = self.spline(self._clip(z))
        return np.concatenate([x[:3], pitch_quat(x[3]), x[4:]])

    def joints(self, z):
        return self.spline(self._clip(z))[4:]

    def joint_rates(self, z, zd):
        return self.spline(self._clip(z), 1)[4:] * zd

    def state(self, z, zd=0.0, zdd=0.0):
        """(q, v, a) of the family for one sample z, z', z'' of the CoM height.
        The base velocity is in Pinocchio's local convention:
            v_lin = R^T p',   w = theta' e_y,   a_lin = R^T p'' - w x v_lin."""
        z = self._clip(z)
        x, d1, d2 = self.spline(z), self.spline(z, 1), self.spline(z, 2)
        Rt = rot_y(x[3]).T
        w = np.array([0.0, d1[3] * zd, 0.0])
        v_lin = Rt @ d1[:3] * zd
        v = np.concatenate([v_lin, w, d1[4:] * zd])
        a_lin = Rt @ (d1[:3] * zdd + d2[:3] * zd * zd) - np.cross(w, v_lin)
        a_ang = np.array([0.0, d1[3] * zdd + d2[3] * zd * zd, 0.0])
        a = np.concatenate([a_lin, a_ang, d1[4:] * zdd + d2[4:] * zd * zd])
        return self.q(z), v, a


def capacity(atlas, family, z):
    """Torque-limited quasi-static capacity at CoM height z: at rest the torques
    are affine in the CoM acceleration, tau = tau_0 + a tau_1, so every joint
    bounds a. Returns (a_max, F_max = m (g + a_max), limiting joint, tau_0)."""
    q, _, a1 = family.state(z, 0.0, 1.0)
    zero = np.zeros(atlas.nv)
    tau0, _ = contact_inverse_dynamics(atlas, q, zero, zero, SOLES)
    tau1 = contact_inverse_dynamics(atlas, q, zero, a1, SOLES)[0] - tau0
    lim = atlas.effort
    with np.errstate(divide="ignore", invalid="ignore"):
        bound = np.where(tau1 > 0, (lim - tau0) / tau1,
                         np.where(tau1 < 0, (-lim - tau0) / tau1, np.inf))
    k = int(np.argmin(bound))
    a_max = float(bound[k])
    return a_max, atlas.mass * (G + a_max), atlas.joint_names[k], tau0


# --------------------------------------------------------------------- torque model
class TorqueModel:
    """tau(z, z', z'') = A(z) z'' + B(z) z'^2 + C(z) along the posture family."""

    def __init__(self, atlas, family):
        zero = np.zeros(atlas.nv)
        A, B, C = [], [], []
        for z in family.z:
            q, v1, a2 = family.state(z, 1.0, 0.0)     # z' = 1, z'' = 0
            _, _, a1 = family.state(z, 0.0, 1.0)      # z' = 0, z'' = 1
            c = contact_inverse_dynamics(atlas, q, zero, zero, SOLES)[0]
            A.append(contact_inverse_dynamics(atlas, q, zero, a1, SOLES)[0] - c)
            B.append(contact_inverse_dynamics(atlas, q, v1, a2, SOLES)[0] - c)
            C.append(c)
        self.z = family.z
        self.mass = atlas.mass
        self.effort = atlas.effort.copy()
        self.A = CubicSpline(family.z, np.array(A), axis=0)
        self.B = CubicSpline(family.z, np.array(B), axis=0)
        self.C = CubicSpline(family.z, np.array(C), axis=0)

    def torque(self, z, zd, zdd):
        z = np.clip(z, self.z[0], self.z[-1])
        return self.A(z) * zdd + self.B(z) * zd * zd + self.C(z)

    def accel_bounds(self, z, zd, eta):
        """(lowest, highest) z'' that keeps every |tau_i| <= eta tau_max,i, and
        the index of the joint that sets the upper bound."""
        z = np.clip(z, self.z[0], self.z[-1])
        lim = eta * self.effort
        A = self.A(z)
        rest = self.B(z) * zd * zd + self.C(z)
        with np.errstate(divide="ignore", invalid="ignore"):
            upper = np.where(A > 0, (lim - rest) / A, np.where(A < 0, (-lim - rest) / A, np.inf))
            lower = np.where(A > 0, (-lim - rest) / A, np.where(A < 0, (lim - rest) / A, -np.inf))
        k = int(np.argmin(upper))
        return float(np.max(lower)), float(upper[k]), k

    def peak_ratio(self, z, zd, zdd):
        taus = np.array([self.torque(*s) for s in zip(z, zd, zdd)])
        return float(np.max(np.abs(taus) / self.effort))


# ------------------------------------------------------------------------- plans
@dataclass
class Trajectory:
    """CoM height samples z(t), z'(t), z''(t) on a uniform time grid."""
    t: np.ndarray
    z: np.ndarray
    zd: np.ndarray
    zdd: np.ndarray
    info: dict = field(default_factory=dict)

    @property
    def duration(self):
        return float(self.t[-1])

    def sample(self, t):
        if t >= self.t[-1]:
            return float(self.z[-1]), float(self.zd[-1]), float(self.zdd[-1])
        return (float(np.interp(t, self.t, self.z)), float(np.interp(t, self.t, self.zd)),
                float(np.interp(t, self.t, self.zdd)))


def quintic(T, x0, v0, a0, x1, v1, a1):
    """Coefficients c[0..5] of x(t) = sum c_i t^i meeting both boundary states."""
    c0, c1, c2 = x0, v0, a0 / 2
    M = np.array([[T ** 3, T ** 4, T ** 5],
                  [3 * T ** 2, 4 * T ** 3, 5 * T ** 4],
                  [6 * T, 12 * T ** 2, 20 * T ** 3]])
    rhs = np.array([x1 - (c0 + c1 * T + c2 * T * T), v1 - (c1 + 2 * c2 * T), a1 - 2 * c2])
    return np.r_[c0, c1, c2, np.linalg.solve(M, rhs)]


def quintic_trajectory(T, x0, v0, a0, x1, v1=0.0, a1=0.0, dt=0.001):
    c = quintic(T, x0, v0, a0, x1, v1, a1)
    t = np.arange(0.0, T + 0.5 * dt, dt)
    z = sum(c[i] * t ** i for i in range(6))
    zd = sum(i * c[i] * t ** (i - 1) for i in range(1, 6))
    zdd = sum(i * (i - 1) * c[i] * t ** (i - 2) for i in range(2, 6))
    return Trajectory(t, z, zd, zdd)


def plan_thrust(tm, z_c, z_r, eta=0.9, t_in=0.06, t_out=0.05, dt=0.001):
    """Torque-limited thrust from rest at z_c, released at z_r (see module doc).
    Returns a Trajectory ending at take-off, or None if infeasible."""
    t, z, zd = 0.0, z_c, 0.0
    rows, limiting = [], []
    t_rel = a_rel = None
    while True:
        lo, hi, k = tm.accel_bounds(z, zd, eta)
        if t_rel is None:
            if hi <= 0.0:
                return None
            a = hi * smoothstep(t / t_in)
            if z >= z_r:
                t_rel, a_rel = t, a
        if t_rel is not None:
            a = min(a_rel + (-G - a_rel) * smoothstep((t - t_rel) / t_out), hi)
            if a < lo - 1e-9:
                return None                      # the release itself exceeds a limit
        rows.append((t, z, zd, a))
        limiting.append(k)
        if t_rel is not None and t - t_rel >= t_out - 1e-12:
            break
        zd += a * dt                             # semi-implicit Euler, like MuJoCo
        z += zd * dt
        t += dt
        if z > tm.z[-1] or zd < 0.0 or t > 2.0:
            return None
    t, z, zd, zdd = (np.array(c) for c in zip(*rows))
    return Trajectory(t, z, zd, zdd, {"z_c": z_c, "z_r": z_r, "eta": eta, "t_in": t_in,
                                      "t_out": t_out, "t_release": t_rel,
                                      "limiting": np.array(limiting)})


def design_thrust(tm, z_c_grid, z_r_grid, z_to_max, eta=0.9, **kw):
    """Grid search for the largest take-off velocity with z_to <= z_to_max."""
    best = None
    for z_c in z_c_grid:
        for z_r in z_r_grid:
            if z_r <= z_c:
                continue
            p = plan_thrust(tm, z_c, z_r, eta, **kw)
            if p is None or p.z[-1] > z_to_max:
                continue
            if best is None or p.zd[-1] > best.zd[-1]:
                best = p
    return best


def plan_landing(tm, z_td, v_td, eta=0.9, t_in=0.04, t_out=0.10, dt=0.001):
    """Torque-limited braking from touchdown (z_td, v_td < 0), the mirror of
    plan_thrust: z'' rises from -g to the upper bound over t_in, stays on the
    bound, and ramps to zero over t_out once the remaining speed equals the
    speed that ramp removes (a t_out / 2). Returns None if the family's
    deepest crouch is reached first."""
    t, z, zd = 0.0, z_td, v_td
    rows, limiting = [], []
    t_sw = a_sw = None
    a0 = max(-G, tm.accel_bounds(z, zd, eta)[0])   # the impact may start above -g
    while True:
        lo, hi, k = tm.accel_bounds(z, zd, eta)
        if lo > hi:
            return None
        if t_sw is None:
            a = min(a0 + (hi - a0) * smoothstep(t / t_in), hi)
            if t >= t_in and -zd <= 0.5 * a * t_out:
                t_sw, a_sw = t, a
        if t_sw is not None:
            a = min(a_sw * (1.0 - smoothstep((t - t_sw) / t_out)), hi)
        a = max(a, lo)
        rows.append((t, z, zd, a))
        limiting.append(k)
        if t_sw is not None and t - t_sw >= t_out - 1e-12:
            break
        zd += a * dt
        z += zd * dt
        t += dt
        if z < tm.z[0] or t > 2.0:
            return None
    t, z, zd, zdd = (np.array(c) for c in zip(*rows))
    zd[-1], zdd[-1] = 0.0, 0.0                  # residual speed is below 1 mm/s
    return Trajectory(t, z, zd, zdd, {"z_td": z_td, "v_td": v_td, "eta": eta, "t_in": t_in,
                                      "t_out": t_out, "limiting": np.array(limiting)})


# ----------------------------------------------------------------------- control
def joint_gains(names):
    kp = np.array([1500.0 if "_leg_" in n else 1000.0 if "back" in n
                   else 10.0 if "neck" in n else 300.0 for n in names])
    return kp, 2.0 * np.sqrt(kp)


class JumpController:
    """Phase machine stand -> crouch -> hold -> push -> flight -> landing -> recover."""

    KP_TILT, KD_TILT = 1200.0, 300.0        # trunk tilt -> ankle torque, as in Phase 1
    F_TAKEOFF, F_TOUCHDOWN = 5.0, 100.0     # contact-force thresholds [N]
    T_UNLOADED = 0.002                      # take-off needs this long below F_TAKEOFF [s]
    COP_X, COP_Y = 0.100, 0.045             # CoP margin for the ankle feedback [m]

    def __init__(self, atlas, family, tm, thrust, z_stand, flight, landing_eta=0.9,
                 t_stand=0.5, t_crouch=1.2, t_hold=0.4, t_recover=1.5):
        self.a, self.fam, self.tm, self.thrust = atlas, family, tm, thrust
        self.z_stand, self.flight = z_stand, flight
        self.landing_eta = landing_eta
        self.t_recover = t_recover
        self.kp, self.kd = joint_gains(atlas.joint_names)
        z_c = thrust.info["z_c"]
        self.crouch = quintic_trajectory(t_crouch, z_stand, 0, 0, z_c)
        self.t_crouch0 = t_stand
        self.t_push0 = t_stand + t_crouch + t_hold
        self.phase, self.t_phase = "stand", 0.0
        self.landing = self.recover = None
        self.events = {}
        self._unloaded_since = None            # time the reaction fell below F_TAKEOFF

    # reference CoM height for the stance phases ------------------------------
    def stance_reference(self, t):
        if self.phase == "stand":
            return self.z_stand, 0.0, 0.0
        if self.phase in ("crouch", "hold"):
            return self.crouch.sample(t - self.t_crouch0)
        if self.phase == "push":
            return self.thrust.sample(t - self.t_push0)
        if self.phase == "landing":
            return self.landing.sample(t - self.t_phase)
        return self.recover.sample(t - self.t_phase)

    def flight_joints(self, t):
        """Joint targets in flight: the legs fold along the family (z_f falls
        from the take-off height to z_tuck) and unfold to the touchdown posture."""
        f = self.flight
        tau = t - self.t_phase
        if tau < f["t_tuck"]:
            s = smoothstep(tau / f["t_tuck"])
            z, zd = f["z_to"] + (f["z_tuck"] - f["z_to"]) * s, 0.0
        else:
            s = smoothstep((tau - f["t_tuck"]) / f["t_extend"])
            z, zd = f["z_tuck"] + (f["z_land"] - f["z_tuck"]) * s, 0.0
        return self.fam.joints(z), self.fam.joint_rates(z, zd), z

    def update(self, t, grf_z):
        """Advance the phase machine; returns the reference used this step."""
        a = self.a
        if self.phase == "stand" and t >= self.t_crouch0 and "push" not in self.events:
            self.phase = "crouch"
        if self.phase == "crouch" and t >= self.t_crouch0 + self.crouch.duration:
            self.phase = "hold"
        if self.phase == "hold" and t >= self.t_push0:
            self.phase, self.events["push"] = "push", t
        if self.phase == "push":
            # take-off: the reaction stays below F_TAKEOFF for T_UNLOADED after the
            # release has begun (a single empty contact step of the soft contact
            # model is not a take-off), or the plan has ended
            if grf_z < self.F_TAKEOFF:
                if self._unloaded_since is None:
                    self._unloaded_since = t
            else:
                self._unloaded_since = None
            released = t >= self.t_push0 + self.thrust.info["t_release"]
            unloaded = (self._unloaded_since is not None
                        and t - self._unloaded_since >= self.T_UNLOADED - 1e-9)
            if (released and unloaded) or t >= self.t_push0 + self.thrust.duration + 0.02:
                self.phase, self.t_phase, self.events["takeoff"] = "flight", t, t
        if self.phase == "flight" and grf_z > self.F_TOUCHDOWN and t > self.t_phase + 0.03:
            self.events["touchdown"] = t
            d = a.mj_data
            a.mujoco.mj_subtreeVel(a.mj_model, d)
            z_td, v_td = float(d.subtree_com[1][2]), float(d.subtree_linvel[1][2])
            # plan the braking from the measured touchdown state; widen the torque
            # margin step by step if the nominal one is not enough
            for eta in sorted({self.landing_eta, 0.95, 1.0}):
                self.landing = plan_landing(self.tm, z_td, min(v_td, -1e-3), eta)
                if self.landing is not None:
                    break
            if self.landing is None:
                raise RuntimeError(f"no feasible landing from z={z_td:.3f}, v={v_td:.3f}")
            self.phase, self.t_phase = "landing", t
        if self.phase == "landing" and t >= self.t_phase + self.landing.duration:
            z_end = float(self.landing.z[-1])
            self.recover = quintic_trajectory(self.t_recover, z_end, 0, 0, self.z_stand)
            self.phase, self.t_phase, self.events["landed"] = "recover", t, t
        if self.phase == "recover" and t >= self.t_phase + self.t_recover:
            self.phase = "done"

    def torques(self, t):
        """Joint torques for the current MuJoCo state; returns (tau, reference)."""
        a, d = self.a, self.a.mj_data
        q, qd = d.qpos[a.qadr], d.qvel[a.vadr]
        if self.phase == "flight":
            q_ref, qd_ref, z_ref = self.flight_joints(t)
            tau = self.kp * (q_ref - q) + self.kd * (qd_ref - qd)
            ref = (z_ref, np.nan, np.nan)
        else:
            phase = self.phase if self.phase != "done" else "recover"
            z, zd, zdd = (self.stance_reference(t) if phase != "recover" or self.recover
                          else (self.z_stand, 0.0, 0.0))
            q_ref, qd_ref = self.fam.joints(z), self.fam.joint_rates(z, zd)
            tau_ff = self.tm.torque(z, zd, zdd) + a.damping * qd_ref
            tau = tau_ff + self.kp * (q_ref - q) + self.kd * (qd_ref - qd)
            roll, pitch = roll_pitch(d.qpos[3:7])
            e_pitch = pitch - self.fam.pitch(z)
            e_rate = d.qvel[4] - self.fam.pitch_rate(z, zd)
            # the ankle feedback moves the centre of pressure; keep it inside the
            # sole by bounding the feedback part by (CoP margin) x (planned normal
            # force of one foot), which goes to zero at take-off and touchdown
            f_foot = max(0.0, 0.5 * a.mass * (G + zdd))
            for side in ("l", "r"):
                for joint, fb, half in (("aky", self.KP_TILT * e_pitch + self.KD_TILT * e_rate, self.COP_X),
                                        ("akx", self.KP_TILT * roll + self.KD_TILT * d.qvel[3], self.COP_Y)):
                    k = a.idx[f"{side}_leg_{joint}"]
                    lim = half * f_foot
                    tau[k] = tau_ff[k] + np.clip(tau[k] - tau_ff[k] + fb, -lim, lim)
            ref = (z, zd, zdd)
        return np.clip(tau, a.ctrl_lo, a.ctrl_hi), ref


def measure(atlas):
    """Measured CoM, CoM velocity and sole reactions of the current MuJoCo state
    (call after mj_forward)."""
    m, d = atlas.mj_model, atlas.mj_data
    atlas.mujoco.mj_subtreeVel(m, d)
    soles = contacts.mujoco_sole_contacts(atlas)
    return d.subtree_com[1].copy(), d.subtree_linvel[1].copy(), soles
