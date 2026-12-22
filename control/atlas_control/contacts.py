"""Contact quantities: friction cone, support polygon, centre of pressure (ZMP).

On flat ground the zero-moment point equals the centre of pressure of the
vertical contact forces,

    p = sum_i f_z,i r_i / sum_i f_z,i ,

and a contact state is statically admissible while p lies inside the support
polygon (the convex hull of the soles in contact). See
docs/calculations/04_balance_zmp.md.
"""
import numpy as np


def friction_pyramid(mu, n_facets=4):
    """Rows a_k of the inner linear approximation  a_k . f <= 0  of the cone
    sqrt(fx^2 + fy^2) <= mu fz."""
    th = 2 * np.pi * np.arange(n_facets) / n_facets
    mu_in = mu * np.cos(np.pi / n_facets)
    return np.column_stack([np.cos(th), np.sin(th), -mu_in * np.ones(n_facets)])


def in_friction_cone(force, mu):
    fx, fy, fz = force
    return fz >= 0.0 and np.hypot(fx, fy) <= mu * fz


def convex_hull(points):
    """Counter-clockwise convex hull of 2D points (Andrew's monotone chain)."""
    pts = sorted(map(tuple, np.asarray(points, dtype=float)))
    if len(pts) <= 2:
        return np.array(pts)

    def cross(o, a, b):
        return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])

    lower, upper = [], []
    for p in pts:
        while len(lower) >= 2 and cross(lower[-2], lower[-1], p) <= 0:
            lower.pop()
        lower.append(p)
    for p in reversed(pts):
        while len(upper) >= 2 and cross(upper[-2], upper[-1], p) <= 0:
            upper.pop()
        upper.append(p)
    return np.array(lower[:-1] + upper[:-1])


def polygon_margin(p, hull):
    """Signed distance from point p to the boundary of a CCW convex polygon:
    positive inside, negative outside."""
    p = np.asarray(p, dtype=float)[:2]
    n = len(hull)
    inside, best = True, np.inf
    for i in range(n):
        a, b = hull[i], hull[(i + 1) % n]
        e = b - a
        t = np.clip(np.dot(p - a, e) / np.dot(e, e), 0.0, 1.0)
        best = min(best, np.linalg.norm(p - (a + t * e)))
        if e[0] * (p[1] - a[1]) - e[1] * (p[0] - a[0]) < 0:
            inside = False
    return best if inside else -best


def mujoco_sole_contacts(atlas):
    """Ground reaction on each sole from MuJoCo's contact solver.

    Returns {side: (force_world[3], cop_world[2] or None, n_contacts)} for
    side in ('l', 'r'). The force is the one the ground applies to the robot.
    """
    mj, m, d = atlas.mujoco, atlas.mj_model, atlas.mj_data
    out = {}
    f6 = np.zeros(6)
    for side, gid in atlas.sole_geoms.items():
        F, moment_z, n = np.zeros(3), np.zeros(2), 0
        for i in range(d.ncon):
            con = d.contact[i]
            if {con.geom1, con.geom2} != {gid, atlas.ground_geom}:
                continue
            mj.mj_contactForce(m, d, i, f6)
            frame = con.frame.reshape(3, 3)          # rows: normal, tangent 1, tangent 2
            f_world = frame.T @ f6[:3]               # force on geom2, in world axes
            if con.geom1 == gid:
                f_world = -f_world
            F += f_world
            moment_z += f_world[2] * con.pos[:2]
            n += 1
        cop = moment_z / F[2] if F[2] > 1e-6 else None
        out[side] = (F, cop, n)
    return out


def total_cop(contacts):
    """Overall centre of pressure (the ZMP on flat ground) of both soles."""
    fz = sum(c[0][2] for c in contacts.values())
    if fz <= 1e-6:
        return None
    return sum(c[0][2] * c[1] for c in contacts.values() if c[1] is not None) / fz
