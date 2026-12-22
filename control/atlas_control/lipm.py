"""Linear inverted pendulum model (LIPM) and ZMP preview control.

With the CoM at constant height z_c, the horizontal CoM motion and the ZMP p obey

    x'' = (g / z_c) (x - p),        p = x - (z_c / g) x''        (same in y).

Preview control (Kajita et al., ICRA 2003) treats the CoM as a triple integrator
x_k = [x, x', x''] driven by the jerk u_k:

    x_{k+1} = A x_k + B u_k,    p_k = C x_k,
    A = [[1, T, T^2/2], [0, 1, T], [0, 0, 1]],  B = [T^3/6, T^2/2, T],  C = [1, 0, -z_c/g]

and minimises  sum Q_e (p_k - p_ref,k)^2 + R du_k^2  over an infinite horizon with
N_L samples of future reference. The optimal law is

    u_k = -G_i sum_{j<=k} (p_j - p_ref,j) - G_x x_k - sum_{l=1}^{N_L} G_p(l) p_ref,k+l .

See docs/calculations/05_gait.md for the derivation and the numbers.
"""
import numpy as np
from scipy.linalg import solve_discrete_are

G = 9.81


def omega(z_c, g=G):
    return np.sqrt(g / z_c)


def cart_table(z_c, T, g=G):
    A = np.array([[1.0, T, T * T / 2], [0.0, 1.0, T], [0.0, 0.0, 1.0]])
    B = np.array([[T ** 3 / 6], [T * T / 2], [T]])
    C = np.array([[1.0, 0.0, -z_c / g]])
    return A, B, C


def preview_gains(z_c, T, n_preview, q_e=1.0, r=1e-6, g=G):
    """Gains (G_i, G_x[3], G_p[n_preview]) of the preview servo."""
    A, B, C = cart_table(z_c, T, g)
    At = np.block([[np.eye(1), C @ A], [np.zeros((3, 1)), A]])
    Bt = np.vstack([C @ B, B])
    It = np.array([[1.0], [0.0], [0.0], [0.0]])
    Ft = np.vstack([C @ A, A])
    Q = np.zeros((4, 4))
    Q[0, 0] = q_e
    R = np.array([[r]])
    P = solve_discrete_are(At, Bt, Q, R)
    K = np.linalg.inv(R + Bt.T @ P @ Bt) @ Bt.T
    G_i = (K @ P @ It).item()
    G_x = (K @ P @ Ft).ravel()
    Ac = At - Bt @ (K @ P @ At)
    X = -Ac.T @ P @ It
    G_p = np.zeros(n_preview)
    G_p[0] = -G_i
    for j in range(1, n_preview):
        G_p[j] = (K @ X).item()
        X = Ac.T @ X
    return G_i, G_x, G_p


def preview_control(p_ref, z_c, T, n_preview, q_e=1.0, r=1e-6, g=G):
    """Run the preview servo along a ZMP reference (1-D array, one axis).

    The reference is padded with its last value for the preview window.
    Returns arrays x, x', x'' and the resulting ZMP p, all of len(p_ref).

    The servo runs in coordinates relative to p_ref[0]. The cart-table model is
    invariant to a shift of the origin but the truncated preview law is not
    (G_x[0] + sum G_p is not exactly zero for a finite window), so a robot at rest
    away from the origin would otherwise start with a small spurious jerk.
    """
    A, B, C = cart_table(z_c, T, g)
    G_i, G_x, G_p = preview_gains(z_c, T, n_preview, q_e, r, g)
    off = float(p_ref[0])
    ref = np.concatenate([p_ref, np.full(n_preview, p_ref[-1])]) - off
    n = len(p_ref)
    x = np.zeros((3, 1))
    out = np.zeros((n, 4))
    err_sum = 0.0
    for k in range(n):
        p = (C @ x).item()
        err_sum += p - ref[k]
        u = -G_i * err_sum - G_x @ x.ravel() - G_p @ ref[k + 1:k + 1 + n_preview]
        out[k] = [x[0, 0] + off, x[1, 0], x[2, 0], p + off]
        x = A @ x + B * u
    return out[:, 0], out[:, 1], out[:, 2], out[:, 3]


def zmp_reference(footsteps, t_single, t_double, T, t_start=2.0, t_end=2.0):
    """Piecewise-linear ZMP reference for a footstep list [(x, y), ...].

    The ZMP rests on the first footstep for t_start, then for each later step
    moves linearly to it during t_double and stays there for t_single; it rests
    on the last step for t_end. Returns (t, p_x, p_y). t_start must be longer
    than the preview window, otherwise the servo sees the first step at t = 0
    with no time to prepare and starts with a large ZMP transient.
    """
    seg_t, seg_p = [0.0], [np.asarray(footsteps[0], float)]
    t = t_start
    for step in footsteps[1:]:
        seg_t += [t, t + t_double]
        seg_p += [seg_p[-1], np.asarray(step, float)]
        t += t_double + t_single
    seg_t.append(t - t_single + t_end)
    seg_p.append(seg_p[-1])
    seg_t, seg_p = np.array(seg_t), np.array(seg_p)
    time = np.arange(0.0, seg_t[-1], T)
    return time, np.interp(time, seg_t, seg_p[:, 0]), np.interp(time, seg_t, seg_p[:, 1])


def dcm(x, xd, z_c, g=G):
    """Divergent component of motion xi = x + x'/omega."""
    return x + xd / omega(z_c, g)
