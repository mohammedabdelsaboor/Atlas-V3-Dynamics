"""
contacts.py — Phase 1/3: friction cones and support polygon.

Static friction cone (contact frame, normal = z):
    f_z >= 0        and        sqrt(f_x^2 + f_y^2) <= mu * f_z
Linearize to a pyramid (4 or 8 facets) so it becomes linear inequalities A f <= 0,
usable inside the Phase 3 QP.

Phase 1 check: solve the two foot wrenches that balance gravity in the standing
pose (static equilibrium: sum of contact wrenches = gravity wrench at the CoM) and
verify each lies inside its cone.
"""
import numpy as np


def friction_pyramid(mu=0.8, n_facets=4):
    """Return A such that A @ f <= 0 approximates the friction cone. -> np.ndarray(k,3)"""
    raise NotImplementedError("Phase 1: linearized cone")


def in_friction_cone(force, mu=0.8):
    """True if a single contact force (fx,fy,fz) is inside the cone. -> bool"""
    fx, fy, fz = force
    return fz >= 0.0 and np.hypot(fx, fy) <= mu * fz


def static_contact_forces(atlas, q, feet=("l_foot", "r_foot")):
    """Solve foot contact forces balancing gravity in the standing pose q.
    -> dict{foot: np.ndarray(3,)}
    """
    raise NotImplementedError("Phase 1: static equilibrium LS / QP")


def support_polygon(atlas, q, feet=("l_foot", "r_foot")):
    """Convex hull (xy) of the foot contact points — for ZMP feasibility checks.
    -> np.ndarray(k,2)
    """
    raise NotImplementedError("Phase 2/3: support polygon")
