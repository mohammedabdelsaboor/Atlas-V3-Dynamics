#!/usr/bin/env python3
"""Closed-loop walking in MuJoCo: the walking plan of gait_preview.py executed by
the whole-body QP controller (atlas_control.walking) with torque control at 1 kHz.

1. The plan (8 steps of 0.20 m, z_c = 1.055 m, 0.8 s single support) is rebuilt
   exactly as in gait_preview.py.
2. The robot starts in the first posture of the plan and walks it in MuJoCo.
3. Comparison with the plan: CoM, measured ZMP against the reference and against
   the multibody ZMP of the plan, swing-foot tracking, touchdown timing, stance
   foot slip, friction use, and the joint torques against the contact inverse
   dynamics of the plan.
4. Robustness: the largest push (forward and lateral, 0.1 s, at the middle of a
   single-support phase) after which the robot still finishes the walk. The
   controller does not re-plan footsteps, so this measures what the fixed plan
   tolerates.

Outputs: results/data/walk_*.{csv,json}, results/graphs/walk_*.png,
viewer/replays/walk_mujoco.json and demos/walk_mujoco.{mp4,gif} with --video.
Derivation: docs/calculations/08_walking.md.

Run from the repository root:  ~/atlas-venv/bin/python experiments/walk_mujoco.py [--video]
"""
import argparse
import os
import time

import numpy as np

from common import DEMOS, ensure_dirs, rel, write_csv, write_json
import figstyle as fs
import gait_preview as gp
from replay import segments, write_replay
from atlas_control import AtlasModel, contacts, gait
from atlas_control.balance import critical_impulse
from atlas_control.kinematics import frame_placement
from atlas_control.model import GRAVITY as G, SOLES, roll_pitch
from atlas_control.walking import WalkingController

DT = 0.001
T_EXTRA = 1.0            # simulated after the end of the plan [s]
PUSH_T = 0.1             # push duration [s]
PUSH_STEP = 4            # push in the single support of this step (1-based)
REPLAY_HZ = 50


# ----------------------------------------------------------------------- set-up
class Walk:
    def __init__(self):
        a = AtlasModel(timestep=DT)
        d = a.reset_stand()
        q0 = a.mj_to_pin(d.qpos)
        self.sole0 = {f: frame_placement(a, q0, f).translation.copy() for f in SOLES}
        ground_z = float(np.mean([p[2] for p in self.sole0.values()]))
        ev = gp.evaluate(a, q0, self.sole0, ground_z, gp.Z_C, gp.T_SS)
        self.a, self.ev, self.plan, self.steps = a, ev, ev["plan"], ev["steps"]
        self.Q, self.V = ev["Q2"], ev["V2"]
        _, self.A = gait.derivatives(a, self.Q, self.plan.T)
        self.pelvis = a.mujoco.mj_name2id(a.mj_model, a.mujoco.mjtObj.mjOBJ_BODY, "pelvis")
        self.t_end = float(self.plan.t[-1]) + T_EXTRA

    def reset(self):
        a, mj, m, d = self.a, self.a.mujoco, self.a.mj_model, self.a.mj_data
        mj.mj_resetData(m, d)
        d.qpos[:] = a.pin_to_mj_qpos(self.Q[0])
        mj.mj_forward(m, d)
        d.qpos[2] -= a.lowest_sole_z() + 0.001
        mj.mj_forward(m, d)
        self.ctl = WalkingController(a, self.plan, self.Q, self.V, self.A)

    def push_time(self, step=PUSH_STEP):
        """Middle of the single support of the given step."""
        t0 = gp.T_REST + (step - 1) * (gp.T_SS + gp.T_DS) + gp.T_DS
        return t0 + 0.5 * gp.T_SS - 0.5 * PUSH_T

    def snapshot(self, t):
        """Walk undisturbed to time t; return the simulator and controller state."""
        a, mj, m = self.a, self.a.mujoco, self.a.mj_model
        self.run(t_stop=t)
        data = mj.MjData(m)
        mj.mj_copyData(data, m, a.mj_data)
        return dict(data=data, in_contact=dict(self.ctl.in_contact), t_touch=dict(self.ctl.t_touch))

    def run(self, push=None, t_stop=None, log=False, start=None):
        """Walk the plan; push = (t0, impulse N s, direction (3,)) through the CoM;
        start = a snapshot to continue from. Returns (completed, log dict or None)."""
        a, mj, m, d = self.a, self.a.mujoco, self.a.mj_model, self.a.mj_data
        self.reset()
        ctl = self.ctl
        if start is not None:
            mj.mj_copyData(d, m, start["data"])
            ctl.in_contact, ctl.t_touch = dict(start["in_contact"]), dict(start["t_touch"])
        t_stop = self.t_end if t_stop is None else t_stop
        rows, qpos = [], []
        fallen = False
        for k in range(int(round((t_stop - d.time) / DT))):
            t = d.time
            mj.mj_forward(m, d)
            q, v = a.mj_to_pin(d.qpos, d.qvel)
            con = contacts.mujoco_sole_contacts(a)
            fz = {"l_sole": con["l"][0][2], "r_sole": con["r"][0][2]}
            tau, info = ctl.torques(t, q, v, fz)
            d.ctrl[a.aid] = tau
            F = np.zeros(3)
            if push is not None and push[0] <= t < push[0] + PUSH_T:
                F = push[1] / PUSH_T * np.asarray(push[2], float)
            d.xfrc_applied[self.pelvis, :3] = F
            d.xfrc_applied[self.pelvis, 3:] = np.cross(d.subtree_com[1] - d.xipos[self.pelvis], F)
            if log:
                qpos.append(d.qpos.copy())
                rows.append(self.sample(t, info, con, tau, F))
            mj.mj_step(m, d)
            c = d.subtree_com[1]
            tilt = np.hypot(*roll_pitch(d.qpos[3:7]))
            if c[2] < info["com_ref"][2] - 0.15 or tilt > 0.5 or \
                    np.linalg.norm(c[:2] - info["com_ref"][:2]) > 0.25:
                fallen = True
                break
        out = None
        if log:
            out = {k_: np.array([r[j] for r in rows]) for j, k_ in enumerate(LOG_COLS)}
            out["qpos"] = np.array(qpos)
        return not fallen, out

    def sample(self, t, info, con, tau, F):
        a, d, plan, ctl = self.a, self.a.mj_data, self.plan, self.ctl
        i, s = ctl.sample(t)
        lerp = lambda X: X[i] + (X[i + 1] - X[i]) * s
        cop = contacts.total_cop(con)
        sole = {}                                   # centre of the contact face of each box sole
        for f in SOLES:
            g = a.sole_geoms[f[0]]
            sole[f] = d.geom_xpos[g] - d.geom_xmat[g].reshape(3, 3)[:, 2] * a.mj_model.geom_size[g][2]
        sole_ref = {f: lerp(plan.soles[f]) for f in SOLES}
        ft = []
        for side in "lr":
            f = con[side][0]
            ft.append(np.hypot(f[0], f[1]) / f[2] if f[2] > 50 else np.nan)
        mj = a.mujoco
        vel = np.zeros(6)
        slip = []
        for side in "lr":
            mj.mj_objectVelocity(a.mj_model, d, mj.mjtObj.mjOBJ_GEOM, a.sole_geoms[side], vel, 0)
            slip.append(np.hypot(vel[3], vel[4]))
        tau_plan = lerp(self.ev["taus"])
        return [t, *info["com"], *info["com_ref"], *(cop if cop is not None else [np.nan] * 2),
                *lerp(plan.zmp_ref), *lerp(self.ev["p2"]),
                *sole["l_sole"], *sole["r_sole"], *sole_ref["l_sole"], *sole_ref["r_sole"],
                con["l"][0][2], con["r"][0][2], *ft, *slip,
                int("l_sole" in info["contacts"]), int("r_sole" in info["contacts"]),
                int(len(plan.support[i]) == 2), float(np.max(np.abs(tau) / a.effort)),
                tau[a.idx["l_leg_kny"]], tau[a.idx["r_leg_kny"]],
                tau_plan[a.idx["l_leg_kny"]], tau_plan[a.idx["r_leg_kny"]], F[0], F[1]]


LOG_COLS = ["t", "com_x", "com_y", "com_z", "com_ref_x", "com_ref_y", "com_ref_z",
            "zmp_x", "zmp_y", "zmp_ref_x", "zmp_ref_y", "zmp_plan_mb_x", "zmp_plan_mb_y",
            "l_sole_x", "l_sole_y", "l_sole_z", "r_sole_x", "r_sole_y", "r_sole_z",
            "l_sole_ref_x", "l_sole_ref_y", "l_sole_ref_z", "r_sole_ref_x", "r_sole_ref_y",
            "r_sole_ref_z", "fz_l", "fz_r", "ft_over_fz_l", "ft_over_fz_r", "slip_l", "slip_r",
            "contact_l", "contact_r", "double_support_planned", "tau_ratio_max",
            "tau_l_kny", "tau_r_kny", "tau_plan_l_kny", "tau_plan_r_kny", "push_x", "push_y"]


# ---------------------------------------------------------------------- analyse
def analyse(w, lg):
    plan = w.plan
    t = lg["t"]
    walk = (t >= gp.T_REST) & (t <= plan.t[-1] - gp.T_REST)
    e_c = np.column_stack([lg["com_x"] - lg["com_ref_x"], lg["com_y"] - lg["com_ref_y"],
                           lg["com_z"] - lg["com_ref_z"]])
    zmp = np.column_stack([fs.moving_average(lg["zmp_x"], 11), fs.moving_average(lg["zmp_y"], 11)])
    e_ref = np.linalg.norm(zmp - np.column_stack([lg["zmp_ref_x"], lg["zmp_ref_y"]]), axis=1)
    e_mb = np.linalg.norm(zmp - np.column_stack([lg["zmp_plan_mb_x"], lg["zmp_plan_mb_y"]]), axis=1)
    # swing-foot tracking and touchdowns
    out = dict(swing={}, touchdown=[])
    for side in "lr":
        f = f"{side}_sole"
        sw = lg[f"contact_{side}"] == 0
        err = np.linalg.norm(np.column_stack([lg[f"{f}_{a}"] - lg[f"{f}_ref_{a}"] for a in "xyz"]), axis=1)
        out["swing"][side] = float(np.max(err[sw])) if sw.any() else 0.0
        c = lg[f"contact_{side}"]
        for k in np.flatnonzero((c[1:] == 1) & (c[:-1] == 0)) + 1:
            sched = [e[0] for e in plan.events if e[1] == f"{side} touch-down"]
            t_s = min(sched, key=lambda x: abs(x - t[k]))
            out["touchdown"].append(dict(side=side, t_s=float(t[k]), delay_ms=float((t[k] - t_s) * 1000),
                                         pos_err_mm=float(1000 * np.linalg.norm(
                                             [lg[f"{f}_{a}"][k] - lg[f"{f}_ref_{a}"][k] for a in "xy"]))))
    # slip of a foot in contact (horizontal sole speed) and friction use
    slip = np.concatenate([lg[f"slip_{s}"][(lg[f"contact_{s}"] == 1) & walk] for s in "lr"])
    ft = np.concatenate([lg[f"ft_over_fz_{s}"][lg[f"contact_{s}"] == 1] for s in "lr"])
    # joint torques against the inverse dynamics of the plan, single support only
    ss = walk & (lg["double_support_planned"] == 0)
    d_tau = np.concatenate([lg["tau_l_kny"][ss] - lg["tau_plan_l_kny"][ss],
                            lg["tau_r_kny"][ss] - lg["tau_plan_r_kny"][ss]])
    final = np.array([lg["com_x"][-1], lg["com_y"][-1]])
    out.update(
        com_err_max_mm=(np.max(np.abs(e_c), axis=0) * 1000).tolist(),
        com_err_rms_mm=(np.sqrt(np.mean(e_c[walk] ** 2, axis=0)) * 1000).tolist(),
        zmp_vs_reference_max_mm=float(np.nanmax(e_ref[walk]) * 1000),
        zmp_vs_reference_rms_mm=float(np.sqrt(np.nanmean(e_ref[walk] ** 2)) * 1000),
        zmp_vs_plan_multibody_max_mm=float(np.nanmax(e_mb[walk]) * 1000),
        zmp_vs_plan_multibody_rms_mm=float(np.sqrt(np.nanmean(e_mb[walk] ** 2)) * 1000),
        stance_slip_speed_max_mm_s=float(np.max(slip) * 1000),
        friction_ratio_max=float(np.nanmax(ft)),
        tau_ratio_max=float(np.max(lg["tau_ratio_max"])),
        tau_ratio_plan=float(np.max(np.abs(w.ev["taus"]) / w.a.effort)),
        knee_tau_vs_plan_single_support_rms_Nm=float(np.sqrt(np.mean(d_tau ** 2))),
        knee_tau_vs_plan_single_support_max_Nm=float(np.max(np.abs(d_tau))),
        final_com_xy_m=final.tolist(),
        final_com_ref_xy_m=[float(lg["com_ref_x"][-1]), float(lg["com_ref_y"][-1])],
        touchdowns=len(out["touchdown"]))
    return out, zmp


# ---------------------------------------------------------------------- figures
def support_spans(lg):
    """Planned double-support spans for shading."""
    t, dsp = lg["t"], lg["double_support_planned"]
    return [(a, b) for lab, a, b in segments(t, list(dsp)) if lab == 1]


def plot_tracking(w, lg, zmp):
    import matplotlib.pyplot as plt
    t = lg["t"]
    fig, axes = plt.subplots(3, 1, figsize=(7.6, 7.8), sharex=True,
                             gridspec_kw=dict(height_ratios=[1.3, 1.3, 1]))
    fig.subplots_adjust(hspace=0.3)
    for ax, k, name in ((axes[0], "x", "forward"), (axes[1], "y", "lateral")):
        ax.plot(t, lg[f"zmp_ref_{k}"] * 100, color=fs.INK, lw=1.2, ls=(0, (4, 2)), label="ZMP reference")
        ax.plot(t, zmp[:, "xy".index(k)] * 100, color=fs.ORANGE, lw=1.0, label="ZMP measured (11 ms mean)")
        ax.plot(t, lg[f"com_ref_{k}"] * 100, color=fs.INK2, lw=1.2, ls=(0, (1.5, 1.5)), label="CoM plan")
        ax.plot(t, lg[f"com_{k}"] * 100, color=fs.BLUE, lw=1.4, label="CoM measured")
        ax.set_ylabel(f"{k} [cm]")
        fs.panel_label(ax, f"({'ab'['xy'.index(k)]}) {name}")
    axes[0].set_ylim(-10, 200)
    axes[1].set_ylim(-12, 18)
    axes[1].legend(loc="upper center", fontsize=7, ncol=4, handlelength=2.5)
    ax = axes[2]
    for k, color in (("x", fs.BLUE), ("y", fs.GREEN), ("z", fs.VIOLET)):
        ax.plot(t, (lg[f"com_{k}"] - lg[f"com_ref_{k}"]) * 1000, color=color, lw=1.0, label=f"CoM error {k}")
    ax.set_ylabel("CoM - plan [mm]")
    ax.set_xlabel("time [s]")
    ax.set_ylim(-0.35, 0.2)
    ax.legend(loc="lower right", fontsize=7.5, ncol=3)
    fs.panel_label(ax, "(c) CoM tracking error")
    return fs.save(fig, "walk_tracking.png")


def plot_zmp_error(w, lg, zmp, s):
    import matplotlib.pyplot as plt
    t = lg["t"]
    fig, axes = plt.subplots(2, 1, figsize=(7.6, 5.4), sharex=True)
    fig.subplots_adjust(hspace=0.3)
    for ax, k in zip(axes, "xy"):
        j = "xy".index(k)
        for a, b in support_spans(lg):
            ax.axvspan(a, b, color=fs.BAND, lw=0)
        ax.plot(t, (lg[f"zmp_plan_mb_{k}"] - lg[f"zmp_ref_{k}"]) * 1000, color=fs.INK2, lw=1.1,
                ls=(0, (4, 2)), label="plan: multibody ZMP minus reference")
        ax.plot(t, (zmp[:, j] - lg[f"zmp_ref_{k}"]) * 1000, color=fs.ORANGE, lw=0.9,
                label="MuJoCo: measured ZMP minus reference")
        ax.set_ylabel(f"ZMP error {k} [mm]")
        ax.set_ylim(-40, 40)
        fs.panel_label(ax, f"({'ab'[j]}) {k}; grey: planned double support")
    axes[0].legend(loc="upper right", fontsize=7.5)
    axes[1].set_xlabel("time [s]")
    return fs.save(fig, "walk_zmp_error.png")


def plot_contacts(w, lg):
    import matplotlib.pyplot as plt
    t = lg["t"]
    mg = w.a.mass * G
    fig, axes = plt.subplots(3, 1, figsize=(7.6, 7.2), sharex=True)
    fig.subplots_adjust(hspace=0.3)
    ax = axes[0]
    ax.plot(t, lg["fz_l"] / mg, color=fs.BLUE, lw=1.1, label="left sole")
    ax.plot(t, lg["fz_r"] / mg, color=fs.ORANGE, lw=1.1, label="right sole")
    ax.set_ylabel("vertical force / mg")
    ax.set_ylim(-0.05, 1.25)
    ax.legend(loc="upper right", fontsize=7.5, ncol=2)
    fs.panel_label(ax, "(a) ground reaction")
    ax = axes[1]
    for side, color in (("l", fs.BLUE), ("r", fs.ORANGE)):
        ax.plot(t, lg[f"{side}_sole_z"] * 1000, color=color, lw=1.2, label=f"{side} sole measured")
        ax.plot(t, lg[f"{side}_sole_ref_z"] * 1000, color=fs.INK2, lw=1.0, ls=(0, (4, 2)))
    ax.plot([], [], color=fs.INK2, lw=1.0, ls=(0, (4, 2)), label="plan")
    ax.set_ylabel("sole height [mm]")
    ax.set_ylim(-5, 68)
    ax.legend(loc="upper right", fontsize=7.5, ncol=3)
    fs.panel_label(ax, "(b) swing-foot height (centre of the box sole)")
    ax = axes[2]
    for side, color in (("l", fs.BLUE), ("r", fs.ORANGE)):
        ax.plot(t, lg[f"ft_over_fz_{side}"], color=color, lw=0.9)
    fs.limit_line(ax, w.ctl.qp.mu, f"friction bound in the QP {w.ctl.qp.mu}")
    ax.set_ylabel("|f_t| / f_z")
    ax.set_ylim(0, 0.7)
    ax.set_xlabel("time [s]")
    fs.panel_label(ax, "(c) friction use of each sole in contact")
    return fs.save(fig, "walk_contacts.png")


def plot_torque(w, lg):
    import matplotlib.pyplot as plt
    t = lg["t"]
    fig, axes = plt.subplots(2, 1, figsize=(7.6, 5.6), sharex=True)
    fig.subplots_adjust(hspace=0.3)
    eff = w.a.effort[w.a.idx["l_leg_kny"]]
    for ax, side in zip(axes, "lr"):
        for a, b in support_spans(lg):
            ax.axvspan(a, b, color=fs.BAND, lw=0)
        ax.plot(t, lg[f"tau_plan_{side}_kny"], color=fs.INK2, lw=1.2, ls=(0, (4, 2)),
                label="plan: contact inverse dynamics")
        ax.plot(t, lg[f"tau_{side}_kny"], color=fs.BLUE, lw=1.0, label="MuJoCo: applied by the QP")
        fs.limit_line(ax, -eff, f"limit -{eff:.0f} N m", va="top", ypos=0.97)
        ax.set_ylabel(f"{side} knee torque [N m]")
        fs.panel_label(ax, f"({'ab'['lr'.index(side)]}) {'left' if side == 'l' else 'right'} knee; grey: double support")
    axes[0].legend(loc="upper right", fontsize=7.5)
    axes[1].set_xlabel("time [s]")
    return fs.save(fig, "walk_torque.png")


def plot_push(results):
    import matplotlib.pyplot as plt
    fig, ax = plt.subplots(figsize=(7.0, 3.4))
    for k, (name, rows) in enumerate(results.items()):
        J = [r[0] for r in rows]
        ok = [r[1] for r in rows]
        ax.scatter([J[i] for i in range(len(J)) if ok[i]], [k] * sum(ok), color=fs.GREEN, s=28,
                   zorder=3, label="walk completed" if k == 0 else None)
        ax.scatter([J[i] for i in range(len(J)) if not ok[i]], [k] * (len(J) - sum(ok)), color=fs.RED,
                   marker="x", s=32, zorder=3, label="fell" if k == 0 else None)
    ax.set_yticks(range(len(results)), list(results))
    ax.set_ylim(-0.6, len(results) - 0.4)
    ax.set_xlabel("push impulse [N s] (0.1 s, mid single support of step 4)")
    ax.legend(loc="lower right", fontsize=7.5)
    return fs.save(fig, "walk_push.png")


# ------------------------------------------------------------------------ video
def render(w, lg, path_mp4, path_gif, fps=50):
    from PIL import Image, ImageDraw
    import video as vid
    a = w.a
    mj, m, d = a.mujoco, a.mj_model, a.mj_data
    W, H = 1280, 720
    renderer = mj.Renderer(m, H, W)
    cam = mj.MjvCamera()
    cam.type = mj.mjtCamera.mjCAMERA_FREE
    cam.azimuth, cam.elevation, cam.distance = 125.0, -14.0, 3.6
    font, small = vid.fonts()
    out = vid.Video(path_mp4, W, H, fps)
    every = int(round(1.0 / (fps * DT)))
    gif = []
    t_first = gp.T_REST - 0.2
    for k, i in enumerate(range(0, len(lg["t"]), every)):
        d.qpos[:] = lg["qpos"][i]
        mj.mj_forward(m, d)
        cam.lookat[:] = [d.subtree_com[1][0] + 0.1, 0.0, 0.85]
        renderer.update_scene(d, cam)
        img = Image.fromarray(renderer.render())
        dr = ImageDraw.Draw(img)
        dr.text((28, 22), f"t = {lg['t'][i]:5.2f} s    closed-loop walking, MuJoCo, torque control "
                "at 1 kHz", fill=(25, 25, 25), font=font)
        dr.text((28, 58), "whole-body QP tracking the ZMP preview plan", fill=(70, 70, 70), font=small)
        out.write(img)
        if t_first <= lg["t"][i] <= t_first + 3.6 and k % 3 == 0:
            gif.append(img.resize((640, 360), Image.LANCZOS))
    out.close()
    renderer.close()
    vid.write_gif(gif, path_gif, fps=int(fps / 3))


# ------------------------------------------------------------------------- main
def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--video", action="store_true")
    ap.add_argument("--no-push", action="store_true")
    args = ap.parse_args()
    ensure_dirs()
    fs.apply()
    t0 = time.time()
    w = Walk()
    ok, lg = w.run(log=True)
    print(f"walk: {'completed' if ok else 'FELL'} at t = {lg['t'][-1]:.2f} s "
          f"({time.time() - t0:.0f} s wall time)")
    if not ok:
        raise SystemExit("the robot fell; nothing to compare")
    s, zmp = analyse(w, lg)
    print(f"CoM error max {np.round(s['com_err_max_mm'], 2)} mm, rms {np.round(s['com_err_rms_mm'], 2)} mm")
    print(f"ZMP measured vs reference: max {s['zmp_vs_reference_max_mm']:.1f} mm, rms "
          f"{s['zmp_vs_reference_rms_mm']:.1f} mm; vs plan multibody ZMP max "
          f"{s['zmp_vs_plan_multibody_max_mm']:.1f} mm, rms {s['zmp_vs_plan_multibody_rms_mm']:.1f} mm")
    print(f"swing foot max error l {s['swing']['l'] * 1000:.1f} mm, r {s['swing']['r'] * 1000:.1f} mm; "
          f"{s['touchdowns']} touchdowns, delay "
          f"{min(x['delay_ms'] for x in s['touchdown']):.0f}..{max(x['delay_ms'] for x in s['touchdown']):.0f} ms")
    print(f"stance slip max {s['stance_slip_speed_max_mm_s']:.2f} mm/s, friction ratio max "
          f"{s['friction_ratio_max']:.3f}; peak torque {s['tau_ratio_max'] * 100:.1f} % "
          f"(plan {s['tau_ratio_plan'] * 100:.1f} %); knee torque vs plan in single support rms "
          f"{s['knee_tau_vs_plan_single_support_rms_Nm']:.2f} N m")

    write_csv("walk_log.csv", LOG_COLS, np.column_stack([lg[c] for c in LOG_COLS])[::5])
    figs = [plot_tracking(w, lg, zmp), plot_zmp_error(w, lg, zmp, s), plot_contacts(w, lg),
            plot_torque(w, lg)]

    # replay for the viewer
    every = int(round(1.0 / (REPLAY_HZ * DT)))
    qs = lg["qpos"][::every]
    labels = ["double support" if len(sp) == 2 else
              f"{'right' if sp[0] == 'l_sole' else 'left'} foot swings" for sp in w.plan.support]
    feet = [w.sole0["l_sole"][:2], w.sole0["r_sole"][:2]] + [(x, y) for _, x, y in w.steps]
    from atlas_control.model import SOLE_HALF
    replay = write_replay("walk_mujoco", "Walk in MuJoCo",
                          "MuJoCo 1 kHz, whole-body QP tracking the walking plan "
                          "(experiments/walk_mujoco.py)", REPLAY_HZ, qs[:, 0:3], qs[:, 3:7],
                          w.a.joint_names, qs[:, w.a.qadr], phases=segments(w.plan.t, labels),
                          footprints=feet, sole_size=2 * SOLE_HALF[:2], follow=True)

    push = {}
    if not args.no_push:
        tp = w.push_time()
        t_stop = tp + 3.0
        start = w.snapshot(tp)
        for name, u in (("forward", (1, 0, 0)), ("backward", (-1, 0, 0)), ("lateral (left)", (0, 1, 0)),
                        ("lateral (right)", (0, -1, 0))):
            rows = []

            def survives(J, u=u, rows=rows):
                r = w.run(push=(tp, J, u), t_stop=t_stop, start=start)[0]
                rows.append((J, r))
                return r
            J_max = critical_impulse(survives, lo=0.0, hi=120.0, tol=1.0)
            push[name] = dict(largest_survived_N_s=float(max([j for j, r in rows if r], default=0.0)),
                              smallest_fall_N_s=float(min([j for j, r in rows if not r], default=np.nan)),
                              trials=rows)
            print(f"push {name:16s}: survives {push[name]['largest_survived_N_s']:.1f} N s, "
                  f"falls at {push[name]['smallest_fall_N_s']:.1f} N s")
        figs.append(plot_push({k: v["trials"] for k, v in push.items()}))

    summary = dict(dt_s=DT, plan=dict(steps=len(w.steps), stride_m=gp.STRIDE, z_c_m=gp.Z_C,
                                      t_single_s=gp.T_SS, t_double_s=gp.T_DS,
                                      duration_s=float(w.plan.t[-1])),
                   gains=dict(w.ctl.gains), weights=dict(w.ctl.w), mu_qp=w.ctl.qp.mu,
                   cop_margin_m=float(0.125 - w.ctl.qp.X), completed=True, **s,
                   push_test=dict(t_s=w.push_time(), duration_s=PUSH_T,
                                  results={k: {kk: vv for kk, vv in v.items() if kk != "trials"}
                                           for k, v in push.items()}))
    write_json("walk_summary.json", summary)
    for f in figs:
        print("figure   ", rel(f))
    print("replay   ", rel(replay))
    if args.video:
        render(w, lg, os.path.join(DEMOS, "walk_mujoco.mp4"), os.path.join(DEMOS, "walk_mujoco.gif"))
        print("video    ", rel(os.path.join(DEMOS, "walk_mujoco.mp4")))
    print(f"done in {time.time() - t0:.0f} s")


if __name__ == "__main__":
    main()
