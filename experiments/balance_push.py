#!/usr/bin/env python3
"""Push recovery with the ankle strategy, against the capture-point condition.

Atlas stands on both feet under the DCM controller of atlas_control.balance. A
horizontal push of impulse J acts for T_PUSH = 20 ms through the whole-body centre
of mass (a pelvis force plus the couple that moves its line of action to the CoM),
so it changes the linear momentum by J and the centroidal angular momentum by
nothing. The questions are:

1. Is the measured critical impulse the one the model predicts?
2. Does the robot follow c'' = w_e^2 (c - p) of the rigid ankle pendulum, or
   c'' = w^2 (c - p) of the point-mass LIPM?  (least squares on contact forces)
3. Does the capture-point condition, xi behind the CoP limit, separate the
   recoveries from the falls?

A 20 ms push excites the joint compliance and rocks the feet for about 0.3 s, so
the slow (pendulum) state is read T_EVAL = 0.4 s after the push.

Outputs: results/data/balance_*.{csv,json}, results/graphs/balance_*.png,
viewer/replays/push.json and demos/balance_push.{mp4,gif} with --video.
Derivation: docs/calculations/04_balance_zmp.md.

Run from the repository root:  ~/atlas-venv/bin/python experiments/balance_push.py [--video]
"""
import argparse
import os
import time

import numpy as np

from common import DEMOS, ensure_dirs, rel, write_csv, write_json
import figstyle as fs
from replay import write_replay
from atlas_control import AtlasModel, contacts, kinematics
from atlas_control.balance import DCMBalance, critical_impulse, linear_push_response
from atlas_control.jump import PostureFamily
from atlas_control.model import GRAVITY as G, roll_pitch

DT = 0.001
T_PUSH = 0.020           # push duration [s]
N_PRE = 50               # steps of quiet stance before the push
T_AFTER = 5.0            # observation time after the push [s]
T_EVAL = 0.4             # the slow state is read this long after the push [s]
K_DCM = 2.5              # DCM convergence rate [1/s]
MARGIN = 0.010           # CoP kept this far inside the sole edge [m]
SWEEP = np.arange(10.0, 85.0, 5.0)
ID_PUSHES = (30.0, 40.0, 50.0, 55.0)      # identification trials, both directions
DCM_PUSHES = (50.0, 55.0, 56.0, 57.0, 57.5, 58.0, 60.0)


# ----------------------------------------------------------------------- set-up
class Env:
    def __init__(self):
        a = AtlasModel(timestep=DT)
        d = a.reset_stand()
        q0 = a.mj_to_pin(d.qpos)
        fam = PostureFamily(a, q0)
        q_stand = fam.q(kinematics.com(a, q0)[2])      # CoM over the sole midpoint
        mj, m = a.mujoco, a.mj_model
        mj.mj_resetData(m, d)
        d.qpos[:] = a.pin_to_mj_qpos(q_stand)
        mj.mj_forward(m, d)
        d.qpos[2] -= a.lowest_sole_z() + 0.001
        mj.mj_forward(m, d)
        self.a, self.mj, self.m, self.d = a, mj, m, d
        self.ctl = DCMBalance(a, a.mj_to_pin(d.qpos), k=K_DCM, margin=MARGIN)
        self.pelvis = mj.mj_name2id(m, mj.mjtObj.mjOBJ_BODY, "pelvis")
        for _ in range(int(1.5 / DT)):                  # settle
            self.step(np.zeros(3))
        self.settled = mj.MjData(m)
        mj.mj_copyData(self.settled, m, d)
        self.c_z0 = float(d.subtree_com[1][2])

    def step(self, F):
        """One control + physics step with the push force F (world, through the CoM)."""
        mj, m, d = self.mj, self.m, self.d
        mj.mj_forward(m, d)
        tau, info = self.ctl.torques()
        d.ctrl[self.a.aid] = tau
        d.xfrc_applied[self.pelvis, :3] = F
        d.xfrc_applied[self.pelvis, 3:] = np.cross(d.subtree_com[1] - d.xipos[self.pelvis], F)
        mj.mj_step(m, d)
        return tau, info

    def sole_lift(self):
        """Largest height difference between the bottom corners of a sole [m]."""
        m, d = self.m, self.d
        out = 0.0
        for g in self.a.sole_geoms.values():
            R, p, h = d.geom_xmat[g].reshape(3, 3), d.geom_xpos[g], m.geom_size[g]
            z = [p[2] + (R @ np.array([sx * h[0], sy * h[1], -h[2]]))[2]
                 for sx in (-1, 1) for sy in (-1, 1)]
            out = max(out, max(z) - min(z))
        return out


def trial(env, J, direction, log=False):
    """Push of impulse J [N s] forward (+1) or backward (-1). Returns a dict."""
    mj, m, d, a, ctl = env.mj, env.m, env.d, env.a, env.ctl
    mj.mj_copyData(d, m, env.settled)
    t_start = d.time
    F = np.array([direction * J / T_PUSH, 0.0, 0.0])
    n_push = int(round(T_PUSH / DT))
    limit = ctl.p_max if direction > 0 else ctl.p_min
    w_e, w = ctl.pend["omega_eff"], ctl.pend["omega"]
    res = dict(J=J, direction=direction, fell=False, peak=0.0, lift=0.0, tau_ratio=0.0)
    rows = []
    for i in range(N_PRE + int(round(T_AFTER / DT))):
        pushing = N_PRE <= i < N_PRE + n_push
        tau, info = env.step(F if pushing else np.zeros(3))
        mj.mj_subtreeVel(m, d)
        c, cd = d.subtree_com[1].copy(), d.subtree_linvel[1].copy()
        e = c[0] - ctl.c_ref[0]
        res["peak"] = max(res["peak"], direction * e)
        res["lift"] = max(res["lift"], env.sole_lift())
        res["tau_ratio"] = max(res["tau_ratio"], float(np.max(np.abs(tau) / a.effort)))
        if i == N_PRE + n_push - 1:                     # state at the end of the push
            res["xi_e_end"] = direction * (c[0] + cd[0] / w_e - limit)
            res["xi_lipm_end"] = direction * (c[0] + cd[0] / w - limit)
            res["v_after"] = cd[0]
        if i == N_PRE + n_push - 1 + int(round(T_EVAL / DT)):   # slow state
            res["xi_e_eval"] = direction * (c[0] + cd[0] / w_e - limit)
            res["xi_lipm_eval"] = direction * (c[0] + cd[0] / w - limit)
        if log:
            con = contacts.mujoco_sole_contacts(a)
            cop = contacts.total_cop(con)
            fx = sum(s[0][0] for s in con.values())
            fz = sum(s[0][2] for s in con.values())
            roll, pitch = roll_pitch(d.qpos[3:7])
            rows.append([d.time - t_start, c[0], cd[0], c[2], c[0] + cd[0] / w_e,
                         c[0] + cd[0] / w, info["p_cmd"], cop[0] if cop is not None else np.nan,
                         fx, fz, F[0] if pushing else 0.0, tau[a.idx["l_leg_aky"]],
                         env.sole_lift(), pitch])
        tilt = np.hypot(*roll_pitch(d.qpos[3:7]))
        if abs(e) > 0.3 or c[2] < env.c_z0 - 0.15 or tilt > 0.5:
            res["fell"] = True
            break
    res["final_error"] = float(d.subtree_com[1][0] - ctl.c_ref[0])
    res["recovered"] = (not res["fell"]) and abs(res["final_error"]) < 0.02
    if log:
        cols = ["t", "c_x", "cd_x", "c_z", "xi_e", "xi_lipm", "p_cmd", "p_meas", "f_x", "f_z",
                "push_x", "tau_l_aky", "sole_lift", "pitch"]
        res["log"] = {k: np.array([r[j] for r in rows]) for j, k in enumerate(cols)}
        res["cols"], res["rows"] = cols, rows
    return res


# ------------------------------------------------------------------ predictions
def predictions(ctl, m):
    P = ctl.pend
    out = {}
    for direction, limit in ((1, ctl.p_max), (-1, ctl.p_min)):
        d_lim = abs(limit - ctl.c_ref[0])
        args = dict(t_push=T_PUSH, k=K_DCM, c0=ctl.c_ref[0], p_min=ctl.p_min, p_max=ctl.p_max,
                    m=m, direction=direction, t_end=T_AFTER)
        J_pend = critical_impulse(lambda J: linear_push_response(
            J, omega_plant=P["omega_eff"], kappa=P["kappa"], omega_ctrl=P["omega_eff"], **args)[0])
        J_lipm = critical_impulse(lambda J: linear_push_response(
            J, omega_plant=P["omega"], kappa=1.0, omega_ctrl=P["omega"], **args)[0])
        out["forward" if direction > 0 else "backward"] = dict(
            cop_reach_m=d_lim,
            J_star_pendulum_impulsive=m * P["omega_eff"] * d_lim / P["kappa"],
            J_star_lipm_impulsive=m * P["omega"] * d_lim,
            J_star_pendulum=J_pend, J_star_lipm=J_lipm,
            dv_star_pendulum=P["omega_eff"] * d_lim, dv_star_lipm=P["omega"] * d_lim)
    return out


def identify(logs, m, n=11):
    """Least-squares w^2 in c'' = w^2 (c - p), c'' from the contact forces, over
    the slow phase (T_EVAL after the push) of the logged trials. Also returns the
    samples of the first T_EVAL (the transient) for the figure."""
    t_slow = N_PRE * DT + T_PUSH + T_EVAL
    slow, fast, per_trial = [[], []], [[], []], []
    for lg in logs:
        cdd = fs.moving_average(lg["f_x"] / m, n)
        x = lg["c_x"] - fs.moving_average(lg["p_meas"], n)
        after = lg["t"] >= N_PRE * DT + T_PUSH
        keep = lg["t"] >= t_slow
        per_trial.append(float(np.dot(x[keep], cdd[keep]) / np.dot(x[keep], x[keep])))
        for dst, sel in ((slow, keep), (fast, after & ~keep)):
            dst[0].append(x[sel])
            dst[1].append(cdd[sel])
    x, y = np.concatenate(slow[0]), np.concatenate(slow[1])
    w2 = float(np.dot(x, y) / np.dot(x, x))
    r = y - w2 * x
    se = float(np.sqrt(np.sum(r ** 2) / (len(x) - 1) / np.dot(x, x)))
    return dict(w2=w2, se=se, rms=float(np.sqrt(np.mean(r ** 2))), per_trial=per_trial,
                x=x, y=y, x_fast=np.concatenate(fast[0]), y_fast=np.concatenate(fast[1]))


# ---------------------------------------------------------------------- figures
def plot_sweep(trials, pred, meas):
    import matplotlib.pyplot as plt
    fig, axes = plt.subplots(2, 1, figsize=(7.2, 5.4), sharex=True)
    fig.subplots_adjust(hspace=0.35)
    for ax, (name, direction, color) in zip(axes, (("forward", 1, fs.BLUE),
                                                   ("backward", -1, fs.ORANGE))):
        tr = [r for r in trials if r["direction"] == direction]
        J = np.array([r["J"] for r in tr])
        peak = np.array([min(r["peak"], 0.3) * 100 for r in tr])
        ok = np.array([r["recovered"] for r in tr])
        ax.plot(J[ok], peak[ok], "o", color=color, ms=6, label="recovered")
        ax.plot(J[~ok], peak[~ok], "x", color=color, ms=7, mew=1.6, label="fell")
        p = pred[name]
        ax.axvline(p["J_star_lipm"], color=fs.INK2, lw=1.2, ls=(0, (4, 3)),
                   label=f"critical J, LIPM model {p['J_star_lipm']:.1f}")
        ax.axvline(p["J_star_pendulum"], color=fs.GREEN, lw=1.4, ls=(0, (4, 2)),
                   label=f"critical J, ankle-pendulum model {p['J_star_pendulum']:.1f}")
        ax.axvline(meas[name], color=fs.INK, lw=1.3,
                   label=f"critical J, simulation {meas[name]:.1f}")
        ax.set_ylabel("peak CoM excursion [cm]")
        ax.set_ylim(0, 34)
        fs.panel_label(ax, f"({'ab'[direction < 0]}) {name} pushes")
        ax.legend(loc="upper left", fontsize=8)
    axes[1].set_xlabel("push impulse J [N s] (20 ms, through the CoM); a fall ends the run at 30 cm")
    return fs.save(fig, "balance_push_sweep.png")


def plot_dcm(dcm_logs, ctl):
    """DCM relative to the CoP limit after forward pushes around the critical one."""
    import matplotlib.pyplot as plt
    fig, ax = plt.subplots(figsize=(8.6, 3.8))
    ramp = fs.BLUE_RAMP
    t_push = N_PRE * DT
    for k, (J, lg, ok) in enumerate(dcm_logs):
        t = lg["t"] - t_push
        y = (lg["xi_e"] - ctl.p_max) * 100
        ax.plot(t, y, color=ramp[min(k, len(ramp) - 1)], lw=1.4, ls="-" if ok else (0, (4, 2)),
                label=f"J = {J:g} N s, {'recovered' if ok else 'fell'}")
    fs.limit_line(ax, 0.0, "CoP limit", xpos=0.995)
    ax.axvline(T_PUSH + T_EVAL, color=fs.INK2, lw=0.8, ls=":")
    ax.annotate("slow state read here", xy=(T_PUSH + T_EVAL, 0.03), xycoords=("data", "axes fraction"),
                xytext=(3, 0), textcoords="offset points", fontsize=8, color=fs.INK2)
    ax.set_xlim(-0.05, 1.6)
    ax.set_ylim(-6, 6)
    ax.set_xlabel("time after the push starts [s]")
    ax.set_ylabel(r"$\xi - p_{max}$  [cm]")
    ax.legend(loc="upper left", bbox_to_anchor=(1.01, 1.0), fontsize=7.5)
    fs.panel_label(ax, r"DCM $\xi = c + \dot c/\omega_e$ after forward pushes: beyond the limit it runs away")
    return fs.save(fig, "balance_dcm.png")


def plot_timeseries(res, ctl, pred_c, J):
    import matplotlib.pyplot as plt
    lg = res["log"]
    t = lg["t"] - N_PRE * DT
    fig, axes = plt.subplots(2, 1, figsize=(7.2, 5.6), sharex=True,
                             gridspec_kw=dict(height_ratios=[2.4, 1]))
    fig.subplots_adjust(hspace=0.25)
    for ax in axes:
        ax.axvspan(0.0, T_PUSH, color=fs.BAND, lw=0, zorder=0)
    ax = axes[0]
    c0 = ctl.c_ref[0]
    ax.plot(t, (lg["c_x"] - c0) * 100, color=fs.BLUE, label="CoM, simulation")
    ax.plot(pred_c[0] - N_PRE * DT, (pred_c[1] - c0) * 100, color=fs.BLUE, ls=(0, (4, 2)), lw=1.3,
            label="CoM, ankle-pendulum model")
    ax.plot(t, (lg["xi_e"] - c0) * 100, color=fs.GREEN, label=r"DCM $\xi = c + \dot c/\omega_e$")
    ax.plot(t, (fs.moving_average(lg["p_meas"], 11) - c0) * 100, color=fs.ORANGE, lw=1.1,
            label="CoP, contact forces (11 ms mean)")
    ax.plot(t, (lg["p_cmd"] - c0) * 100, color=fs.ORANGE, ls=(0, (4, 2)), lw=1.3,
            label="CoP command")
    fs.limit_line(ax, (ctl.toe - c0) * 100, f"toe {100 * (ctl.toe - c0):.1f} cm", xpos=0.995)
    fs.limit_line(ax, (ctl.p_max - c0) * 100, f"CoP limit {100 * (ctl.p_max - c0):.1f} cm",
                  xpos=0.995, va="top")
    ax.annotate("push, 20 ms", xy=(T_PUSH, 0.02), xycoords=("data", "axes fraction"),
                xytext=(4, 0), textcoords="offset points", fontsize=8, color=fs.INK2)
    ax.set_ylabel("x relative to stance [cm]")
    ax.legend(loc="center right", fontsize=8)
    fs.panel_label(ax, f"(a) forward push J = {J:.1f} N s, 97 % of the critical impulse")
    ax = axes[1]
    ax.plot(t, lg["sole_lift"] * 1000, color=fs.VIOLET)
    ax.set_ylabel("sole edge lift [mm]")
    ax.set_xlabel("time after the push starts [s]")
    fs.panel_label(ax, "(b) foot rotation: height difference of the sole corners")
    ax.set_xlim(-0.05, 3.0)
    return fs.save(fig, "balance_push_timeseries.png")


def plot_identification(ident, P):
    import matplotlib.pyplot as plt
    fig, ax = plt.subplots(figsize=(6.0, 4.4))
    ax.plot(ident["x_fast"] * 100, ident["y_fast"], ".", color="#c9c9c9", ms=2, zorder=1,
            label=f"first {T_EVAL:.1f} s after the push (feet rocking)")
    ax.plot(ident["x"] * 100, ident["y"], ".", color=fs.BLUE_RAMP[3], ms=2, zorder=2,
            label="slow phase, 8 pushes")
    xs = np.array([ident["x"].min(), ident["x"].max()])
    for w2, name, color, ls in (
            (P["omega"] ** 2, f"LIPM  $\\omega^2$ = {P['omega'] ** 2:.2f}", fs.ORANGE, (0, (4, 2))),
            (P["omega_eff"] ** 2, f"ankle pendulum  $\\omega_e^2$ = {P['omega_eff'] ** 2:.2f}", fs.GREEN, (0, (4, 2))),
            (ident["w2"], f"least squares {ident['w2']:.2f} $\\pm$ {ident['se']:.2f}", fs.INK, "-")):
        ax.plot(xs * 100, w2 * xs, color=color, ls=ls, lw=1.5 if ls == "-" else 1.7, label=name,
                zorder=3 if ls == "-" else 4)
    ax.set_xlabel("c - p  [cm]")
    ax.set_ylabel(r"$\ddot c_x$ from contact forces [m/s$^2$]")
    ax.set_xlim(-7, 7)
    ax.set_ylim(-0.8, 0.8)
    ax.legend(loc="upper left", fontsize=7.5)
    fs.panel_label(ax, r"Slope of $\ddot c = \omega^2 (c - p)$  [1/s$^2$]")
    return fs.save(fig, "balance_model_identification.png")


# ------------------------------------------------------------------------ video
def draw_gauge(dr, ctl, c, xi, W, H, small):
    """Heel-to-toe gauge at the bottom of the frame: sole (grey), CoP limits
    (black ticks), CoM (blue) and DCM (green), 2400 px per metre."""
    cx, y, scale = W // 2, H - 52, 2400.0
    px = lambda x: cx + (x - ctl.c_ref[0]) * scale
    dr.line([(px(ctl.c_ref[0] - 0.2), y), (px(ctl.c_ref[0] + 0.2), y)], fill=(190, 190, 190), width=2)
    for k in range(-4, 5):
        xk = px(ctl.c_ref[0] + 0.05 * k)
        dr.line([(xk, y + 12), (xk, y + 18)], fill=(150, 150, 150), width=2)
    dr.rectangle([px(ctl.heel), y - 7, px(ctl.toe), y + 7], fill=(160, 160, 160))
    for xl in (ctl.p_min, ctl.p_max):
        dr.rectangle([px(xl) - 2, y - 16, px(xl) + 2, y + 16], fill=(30, 30, 30))
    for x, color, r in ((c, (37, 125, 224), 11), (xi, (0, 184, 148), 8)):
        xc = min(max(px(x), px(ctl.c_ref[0] - 0.2)), px(ctl.c_ref[0] + 0.2))
        dr.ellipse([xc - r, y - r, xc + r, y + r], fill=color)
    dr.text((px(ctl.heel), y + 22), "heel", fill=(90, 90, 90), font=small, anchor="ma")
    dr.text((px(ctl.toe), y + 22), "toe", fill=(90, 90, 90), font=small, anchor="ma")
    dr.text((px(ctl.c_ref[0] - 0.2) - 14, y), "5 cm ticks", fill=(120, 120, 120), font=small,
            anchor="rm")


def push_sequence(env, plan):
    """Quiet stance, then the pushes of plan [(window s, signed impulse N s)] one
    after the other, each starting from the state the previous one left. Returns
    arrays sampled every DT from t = 0: time, qpos, the impulse of the current
    window, the time since the window began, the CoM and the DCM x (with w_e)."""
    mj, m, d, ctl = env.mj, env.m, env.d, env.ctl
    mj.mj_copyData(d, m, env.settled)
    mj.mj_forward(m, d)
    out = {k: [] for k in ("t", "qpos", "J", "t_win", "c", "xi")}

    def record(t, Jsig, t_win):
        mj.mj_subtreeVel(m, d)
        c, cd = d.subtree_com[1].copy(), d.subtree_linvel[1].copy()
        for k, v in zip(out, (t, d.qpos.copy(), Jsig, t_win, c, c[0] + cd[0] / ctl.pend["omega_eff"])):
            out[k].append(v)

    record(0.0, 0.0, 0.0)
    t_rel = 0.0
    for window, Jsig in plan:
        n_push = int(round(T_PUSH / DT)) if Jsig else 0
        F = np.array([Jsig / T_PUSH, 0.0, 0.0])
        for i in range(int(round(window / DT))):
            env.step(F if i < n_push else np.zeros(3))
            record(t_rel + (i + 1) * DT, Jsig, (i + 1) * DT)
        t_rel += window
    return {k: np.array(v) for k, v in out.items()}


def write_push_replay(env, seq, plan, rate=50):
    """viewer/replays/push.json: the push sequence at `rate` frames per second."""
    a = env.a
    qp = seq["qpos"][::int(round(1.0 / (rate * DT)))]
    phases, pushes, t0 = [], [], 0.0
    for window, Jsig in plan:
        if Jsig:
            word = "forward" if Jsig > 0 else "backward"
            phases += [(f"push {word}, {abs(Jsig):.0f} N s in 20 ms", t0, t0 + 0.35),
                       ("recovery", t0 + 0.35, t0 + window)]
            pushes.append((t0, T_PUSH, abs(Jsig), (float(np.sign(Jsig)), 0.0, 0.0)))
        else:
            phases.append(("quiet stance", t0, t0 + window))
        t0 += window
    return write_replay("push", "Push recovery",
                        "MuJoCo 1 kHz, DCM ankle-strategy controller (experiments/balance_push.py)",
                        rate, qp[:, 0:3], qp[:, 3:7], a.joint_names, qp[:, a.qadr],
                        phases=phases, pushes=pushes)


def render(env, seq, path_mp4, path_gif, fps=60):
    """Side view of the push sequence with the heel-to-toe gauge."""
    from PIL import Image, ImageDraw
    import video as vid
    mj, m, d, ctl = env.mj, env.m, env.d, env.ctl
    W, H = 1280, 720
    renderer = mj.Renderer(m, H, W)
    cam = mj.MjvCamera()
    cam.type = mj.mjtCamera.mjCAMERA_FREE
    cam.azimuth, cam.elevation, cam.distance = 90.0, -8.0, 3.5
    cam.lookat[:] = [ctl.c_ref[0], 0.0, 0.92]
    font, small = vid.fonts()
    out = vid.Video(path_mp4, W, H, fps)
    gif = []
    frames = np.round(np.arange(0.0, seq["t"][-1], 1.0 / fps) / DT).astype(int)
    for k, i in enumerate(frames):
        t, Jsig, t_win, c, xi = (seq[key][i] for key in ("t", "J", "t_win", "c", "xi"))
        d.qpos[:] = seq["qpos"][i]
        mj.mj_forward(m, d)
        renderer.update_scene(d, cam)
        if Jsig and t_win < 0.35:
            sgn = np.sign(Jsig)
            vid.add_arrow(mj, renderer.scene, [c[0] - sgn * 0.6, 0.0, c[2]],
                          [c[0] - sgn * 0.12, 0.0, c[2]], 0.04, [0.93, 0.27, 0.28, 1])
        img = Image.fromarray(renderer.render())
        dr = ImageDraw.Draw(img)
        label = ("quiet stance" if not Jsig else
                 f"push {'forward' if Jsig > 0 else 'backward'}  J = {abs(Jsig):.0f} N s in 20 ms")
        dr.text((28, 22), f"t = {t:4.2f} s    {label}", fill=(25, 25, 25), font=font)
        dr.text((28, 58), "gauge: grey = sole, black = CoP limits, blue = CoM, green = DCM "
                "(capture point)", fill=(70, 70, 70), font=small)
        draw_gauge(dr, ctl, c[0], xi, W, H, small)
        out.write(img)
        if Jsig > 0 and k % 3 == 0 and t_win < 2.5:
            gif.append(img.resize((640, 360), Image.LANCZOS))
    out.close()
    renderer.close()
    vid.write_gif(gif, path_gif)


# ------------------------------------------------------------------------- main
def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--video", action="store_true")
    args = ap.parse_args()
    ensure_dirs()
    fs.apply()
    t0 = time.time()
    env = Env()
    ctl, m = env.ctl, env.a.mass
    P = ctl.pend
    print(f"pendulum  m_r {P['m_r']:.2f} kg  r = ({P['r_x']:.4f}, {P['r_z']:.4f}) m  "
          f"I_A {P['I_A']:.2f} kg m^2  w {P['omega']:.4f}  w_e {P['omega_eff']:.4f}  "
          f"kappa {P['kappa']:.4f}")
    pred = predictions(ctl, m)
    meas = {}
    for name, direction in (("forward", 1), ("backward", -1)):
        meas[name] = critical_impulse(lambda J: trial(env, J, direction)["recovered"],
                                      lo=20.0, hi=100.0, tol=0.1)
        p = pred[name]
        print(f"{name:8s} J* simulation {meas[name]:6.2f}   pendulum {p['J_star_pendulum']:6.2f} "
              f"(impulsive {p['J_star_pendulum_impulsive']:.2f})   LIPM {p['J_star_lipm']:6.2f} "
              f"(impulsive {p['J_star_lipm_impulsive']:.2f})  N s")

    near = (56.0, 57.0, 57.5, 58.0, 59.0)
    trials = [trial(env, J, sgn) for sgn in (1, -1) for J in list(SWEEP) + list(near)]
    nan = float("nan")
    write_csv("balance_push_trials.csv",
              ["direction", "J_Ns", "recovered", "peak_excursion_m", "v_after_push_m_s",
               "xi_e_minus_limit_push_end_m", "xi_lipm_minus_limit_push_end_m",
               "xi_e_minus_limit_eval_m", "xi_lipm_minus_limit_eval_m", "max_sole_lift_m",
               "max_tau_ratio"],
              [[r["direction"], r["J"], int(r["recovered"]), r["peak"], r["v_after"],
                r["xi_e_end"], r["xi_lipm_end"], r.get("xi_e_eval", nan),
                r.get("xi_lipm_eval", nan), r["lift"], r["tau_ratio"]] for r in trials])
    # outcome predicted by the capture-point condition (xi behind the CoP limit)
    agree = {key: sum((r.get(key, nan) < 0) == r["recovered"] for r in trials)
             for key in ("xi_e_end", "xi_lipm_end", "xi_e_eval", "xi_lipm_eval")}
    n_tr = len(trials)
    print(f"capture condition, {n_tr} trials: read {T_EVAL:.1f} s after the push "
          f"{agree['xi_e_eval']} (w_e) / {agree['xi_lipm_eval']} (w) correct; read at the end "
          f"of the push {agree['xi_e_end']} / {agree['xi_lipm_end']}")

    # least-squares w^2 over the slow phase of eight logged pushes
    id_logs = [trial(env, J, sgn, log=True)["log"] for sgn in (1, -1) for J in ID_PUSHES]
    ident = identify(id_logs, m)
    print(f"identified w^2 {ident['w2']:.3f} +- {ident['se']:.3f} (w {np.sqrt(ident['w2']):.4f}); "
          f"per push {min(ident['per_trial']):.2f}..{max(ident['per_trial']):.2f}; pendulum "
          f"{P['omega_eff'] ** 2:.3f}, LIPM {P['omega'] ** 2:.3f}")

    # DCM trajectories around the critical forward push
    dcm_logs = []
    for J in DCM_PUSHES:
        r = trial(env, J, 1, log=True)
        dcm_logs.append((J, r["log"], r["recovered"]))

    # near-critical forward push, logged, against the linear pendulum model
    J_ts = 0.97 * meas["forward"]
    res = trial(env, J_ts, 1, log=True)
    lg = res["log"]
    write_csv("balance_push_timeseries.csv", res["cols"], res["rows"])
    ok, tp, cp, _ = linear_push_response(J_ts, T_PUSH, P["omega_eff"], P["kappa"], P["omega_eff"],
                                         K_DCM, ctl.c_ref[0], ctl.p_min, ctl.p_max, m, 1,
                                         dt=DT, t_end=T_AFTER)
    sim_c = np.interp(tp + N_PRE * DT, lg["t"], lg["c_x"])
    dev = float(np.max(np.abs(sim_c - cp)))
    late = tp >= T_PUSH + T_EVAL
    dev_late = float(np.max(np.abs(sim_c[late] - cp[late])))
    overshoot = float(np.nanmax(fs.moving_average(lg["p_meas"], 11) - ctl.p_max))
    print(f"near-critical push {J_ts:.1f} N s: peak {res['peak'] * 100:.2f} cm; CoM vs pendulum model "
          f"max |diff| {dev * 1000:.1f} mm ({dev_late * 1000:.1f} mm after the transient); sole lift "
          f"{res['lift'] * 1000:.1f} mm; CoP beyond its limit by {overshoot * 1000:.1f} mm")

    figs = [plot_sweep(trials, pred, meas), plot_dcm(dcm_logs, ctl),
            plot_timeseries(res, ctl, (tp + N_PRE * DT, cp), J_ts),
            plot_identification(ident, P)]
    summary = dict(
        dt_s=DT, push_duration_s=T_PUSH, dcm_gain_per_s=K_DCM, cop_margin_m=MARGIN,
        slow_state_delay_s=T_EVAL,
        pendulum={k: float(v) for k, v in P.items()},
        stance=dict(com_ref_x_m=float(ctl.c_ref[0]), toe_x_m=float(ctl.toe),
                    heel_x_m=float(ctl.heel), p_max_m=float(ctl.p_max), p_min_m=float(ctl.p_min)),
        predicted=pred, measured_critical_impulse_N_s=meas,
        capture_condition_correct=dict(n_trials=n_tr, **{k: int(v) for k, v in agree.items()}),
        identification=dict(omega2_fit=ident["w2"], omega2_std_err=ident["se"],
                            omega_fit=float(np.sqrt(ident["w2"])),
                            omega2_per_push=ident["per_trial"],
                            omega2_pendulum=P["omega_eff"] ** 2, omega2_lipm=P["omega"] ** 2,
                            residual_rms_m_s2=ident["rms"]),
        near_critical_trial=dict(J_N_s=J_ts, recovered=bool(res["recovered"]),
                                 peak_excursion_m=res["peak"], max_sole_lift_m=res["lift"],
                                 cop_beyond_limit_m=overshoot,
                                 com_vs_pendulum_model_max_abs_m=dev,
                                 com_vs_pendulum_model_after_transient_m=dev_late,
                                 linear_model_recovered=bool(ok)))
    write_json("balance_summary.json", summary)
    for f in figs:
        print("figure   ", rel(f))

    # demonstration: quiet stance, then pushes of 90 % of the critical impulse
    # forward and backward (3D viewer replay, and the video with --video)
    plan = [(0.6, 0.0), (3.4, round(0.9 * meas["forward"])), (3.4, -round(0.9 * meas["backward"]))]
    seq = push_sequence(env, plan)
    print("replay   ", rel(write_push_replay(env, seq, plan)))
    if args.video:
        render(env, seq, os.path.join(DEMOS, "balance_push.mp4"), os.path.join(DEMOS, "balance_push.gif"))
        print("video    ", rel(os.path.join(DEMOS, "balance_push.mp4")))
    print(f"done in {time.time() - t0:.0f} s")


if __name__ == "__main__":
    main()
