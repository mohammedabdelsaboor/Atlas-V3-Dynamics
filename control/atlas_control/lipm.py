"""
lipm.py — Phase 2: Linear Inverted Pendulum Model, ZMP preview, DCM.

LIPM:   xdd = (g / z_c) (x - p_x)        (p = ZMP; same form in y)
ZMP:    p   = x - (z_c / g) xdd          (cart-table)
omega:  w   = sqrt(g / z_c)
DCM:    xi  = x + xd / w,     xi_dot = w (xi - p),     xd = -w (x - xi)
Capture point: where to step to stop in one move.

Preview control (Kajita): discrete 3-state LIPM (x, xd, xdd) with jerk input and
ZMP output; optimal law = integral + state feedback + feed-forward over N future
ZMP samples. That feed-forward is why the CoM leans before a step.
"""
import numpy as np


def omega(z_c, g=9.81):
    """Natural frequency sqrt(g/z_c)."""
    return np.sqrt(g / z_c)


def zmp_reference(footsteps, dt, z_c):
    """Footstep list -> piecewise ZMP reference under the stance foot.
    -> np.ndarray(T, 2)
    """
    raise NotImplementedError("Phase 2: build ZMP ref from footsteps")


def preview_gains(z_c, dt, horizon, g=9.81):
    """Kajita preview-control gains (G_I, G_x, G_p[.]) for the discrete LIPM."""
    raise NotImplementedError("Phase 2: solve DARE for preview gains")


def preview_com(zmp_ref, gains, z_c, dt):
    """Run preview control: ZMP reference -> CoM trajectory (x, xd, xdd).
    -> np.ndarray(T, 3) per axis
    """
    raise NotImplementedError("Phase 2: preview control loop")


def dcm(x, xd, z_c, g=9.81):
    """Divergent Component of Motion xi = x + xd/omega. -> same shape as x"""
    return x + xd / omega(z_c, g)
