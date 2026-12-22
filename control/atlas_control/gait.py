"""Walking pattern generation: footsteps, ZMP reference, CoM by preview control,
swing-foot trajectories, joint trajectories by inverse kinematics, and the ZMP of
the full multibody motion.

The CoM plan comes from the cart-table model (lipm.py). The real robot is not a
cart on a table: the swing leg and the trunk carry angular momentum, so the ZMP
of the multibody motion differs from the planned one. With the centroidal
momentum h_G = [m c'; L_G] of the joint trajectory, the ground reaction is
F = m (c'' + g e_z) and its ZMP on flat ground (z = 0) is

    p_x = c_x - (c_z F_x + L'_y) / F_z,      p_y = c_y - (c_z F_y - L'_x) / F_z.

Following Kajita et al. (ICRA 2003) a second preview servo, driven by the ZMP
error p_ref - p_multibody, corrects the CoM. See docs/calculations/05_gait.md.
"""
from dataclasses import dataclass, field

import numpy as np

from . import ik, lipm
from .kinematics import frame_placement
from .model import GRAVITY as G, SOLE_HALF, SOLES


@dataclass
class WalkPlan:
    t: np.ndarray                     # sample times [s]
    zmp_ref: np.ndarray               # (n, 2)
    com: np.ndarray                   # (n, 3)
    zmp_cart: np.ndarray              # (n, 2) ZMP of the cart-table model
    soles: dict                       # frame -> (n, 3) sole positions
    support: list                     # per sample: tuple of frames in contact
    z_c: float
    T: float
    events: list = field(default_factory=list)   # (t, text)


def cycloid(s):
    """0 -> 1 with zero velocity and acceleration at both ends."""
    return s - np.sin(2 * np.pi * s) / (2 * np.pi)


def swing_height(s):
    """0 -> 1 -> 0 with zero velocity at both ends, (1 - cos 2 pi s) / 2. A profile
    with zero acceleration at the ends as well, 64 s^3 (1 - s)^3, was tried; its
    larger mid-swing acceleration gave larger multibody ZMP errors."""
    return 0.5 * (1.0 - np.cos(2 * np.pi * s))


def footsteps(x0, width, n_steps, stride, first="r_sole"):
    """Landing positions of n_steps alternating steps plus a closing step that
    brings the feet side by side. Returns [(frame, x, y), ...]."""
    y = {"l_sole": width / 2, "r_sole": -width / 2}
    other = {"l_sole": "r_sole", "r_sole": "l_sole"}
    steps, foot = [], first
    for k in range(1, n_steps + 1):
        steps.append((foot, x0 + k * stride, y[foot]))
        foot = other[foot]
    steps.append((foot, x0 + n_steps * stride, y[foot]))       # close the stance
    return steps


def plan_walk(sole0, steps, z_c, t_single=0.7, t_double=0.2, T=0.005, preview=1.6,
              t_start=3.5, t_end=3.5, clearance=0.05):
    """Footstep plan -> ZMP reference -> CoM (preview control) and sole paths.

    sole0: frame -> initial sole position (3,). The ZMP rests between the feet,
    moves to the stance foot during each double-support phase and stays there for
    the single-support phase in which the other foot swings.

    The rest phases are longer than two preview windows: the first-stage CoM starts
    to move t_start - preview after the start, and the second (correction) stage
    must also see a constant input over its first window, otherwise it starts with
    a jerk at t = 0."""
    pos = {f: np.array(p, float) for f, p in sole0.items()}
    mid0 = 0.5 * (pos["l_sole"] + pos["r_sole"])
    # the stance foot of step k is the foot that does not swing
    zmp_pts, swings = [mid0[:2]], []
    cur = {f: p.copy() for f, p in pos.items()}
    for frame, x, y in steps:
        stance = "l_sole" if frame == "r_sole" else "r_sole"
        zmp_pts.append(cur[stance][:2].copy())
        new = np.array([x, y, cur[frame][2]])
        swings.append((frame, cur[frame].copy(), new))
        cur[frame] = new
    zmp_pts.append(0.5 * (cur["l_sole"] + cur["r_sole"])[:2])
    t, px, py = lipm.zmp_reference(zmp_pts, t_single, t_double, T, t_start, t_end)
    n_prev = int(round(preview / T))
    x, _, _, p_x = lipm.preview_control(px, z_c, T, n_prev)
    y, _, _, p_y = lipm.preview_control(py, z_c, T, n_prev)

    soles = {f: np.tile(p, (len(t), 1)) for f, p in pos.items()}
    support = [tuple(SOLES)] * len(t)
    events = []
    for k, (frame, a, b) in enumerate(swings):
        t0 = t_start + k * (t_double + t_single) + t_double     # single support begins
        sel = (t >= t0) & (t < t0 + t_single)
        s = (t[sel] - t0) / t_single
        path = a + np.outer(cycloid(s), b - a)
        path[:, 2] += clearance * swing_height(s)
        soles[frame][sel] = path
        soles[frame][t >= t0 + t_single] = b
        stance = "l_sole" if frame == "r_sole" else "r_sole"
        for i in np.flatnonzero(sel):
            support[i] = (stance,)
        events.append((t0, f"{frame[0]} lift-off"))
        events.append((t0 + t_single, f"{frame[0]} touch-down"))
    com = np.column_stack([x, y, np.full(len(t), mid0[2] + z_c)])
    return WalkPlan(t=t, zmp_ref=np.column_stack([px, py]), com=com,
                    zmp_cart=np.column_stack([p_x, p_y]), soles=soles, support=support,
                    z_c=z_c, T=T, events=events)


def joint_trajectory(atlas, plan, q_init, com=None):
    """Whole-body configurations along the plan (base orientation and upper body
    fixed; base translation and legs from the CoM + sole IK)."""
    pin = atlas.pin
    com = plan.com if com is None else com
    R = {f: frame_placement(atlas, q_init, f).rotation for f in SOLES}
    q = q_init.copy()
    out = np.zeros((len(plan.t), atlas.nq))
    worst = 0.0
    for i in range(len(plan.t)):
        targets = {f: pin.SE3(R[f], plan.soles[f][i]) for f in SOLES}
        q, res = ik.solve_com(atlas, q, com[i], targets, iters=30, tol=1e-11)
        worst = max(worst, res)
        out[i] = q
    return out, worst


def derivatives(atlas, Q, T):
    """Central-difference velocities and accelerations of a configuration path."""
    pin = atlas.pin
    n = len(Q)
    V, A = np.zeros((n, atlas.nv)), np.zeros((n, atlas.nv))
    for i in range(1, n - 1):
        d0 = pin.difference(atlas.model, Q[i - 1], Q[i])
        d1 = pin.difference(atlas.model, Q[i], Q[i + 1])
        V[i] = (d0 + d1) / (2 * T)
        A[i] = (d1 - d0) / T ** 2
    V[0], V[-1], A[0], A[-1] = V[1], V[-2], A[1], A[-2]
    return V, A


def multibody_zmp(atlas, Q, V, A, ground_z=0.0):
    """ZMP of the multibody motion and the centroidal momentum rate per sample."""
    pin, model, data = atlas.pin, atlas.model, atlas.data
    m = atlas.mass
    n = len(Q)
    p, L, Ld, C = np.zeros((n, 2)), np.zeros((n, 3)), np.zeros((n, 3)), np.zeros((n, 3))
    for i in range(n):
        pin.computeCentroidalMomentumTimeVariation(model, data, Q[i], V[i], A[i])
        c = data.com[0].copy()
        c[2] -= ground_z
        F = data.dhg.linear + m * G * np.array([0.0, 0.0, 1.0])
        Lr = data.dhg.angular
        p[i] = [c[0] - (c[2] * F[0] + Lr[1]) / F[2], c[1] - (c[2] * F[1] - Lr[0]) / F[2]]
        L[i], Ld[i], C[i] = data.hg.angular, Lr, c
    return p, L, Ld, C


def correct_com(plan, zmp_mb, preview=1.6):
    """Second preview stage: CoM correction from the ZMP error (Kajita 2003)."""
    n_prev = int(round(preview / plan.T))
    err = plan.zmp_ref - zmp_mb
    dx = lipm.preview_control(err[:, 0], plan.z_c, plan.T, n_prev)[0]
    dy = lipm.preview_control(err[:, 1], plan.z_c, plan.T, n_prev)[0]
    com = plan.com.copy()
    com[:, 0] += dx
    com[:, 1] += dy
    return com


def support_polygons(plan):
    """Per sample, the support polygon (CCW vertices) of the soles in contact."""
    from .contacts import convex_hull
    corners = np.array([[1, 1], [1, -1], [-1, -1], [-1, 1]]) * SOLE_HALF[:2]
    polys = []
    for i, sup in enumerate(plan.support):
        pts = np.vstack([plan.soles[f][i][:2] + corners for f in sup])
        polys.append(convex_hull(pts))
    return polys
