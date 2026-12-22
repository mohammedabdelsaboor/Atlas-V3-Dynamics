#!/usr/bin/env python3
"""Vertical jump of Atlas v3 in MuJoCo, compared with the equations it was planned from.

    python experiments/jump_experiment.py             # simulate, write CSV + figures
    python experiments/jump_experiment.py --video     # also render demos/jump.mp4 / .gif
    python experiments/jump_experiment.py --no-dt-study

Steps
  1. Posture families (upright pelvis / zero lateral angular momentum) and the
     torque-limited capacity along each.
  2. Thrust plan on the torque bound (eta = 0.9), flight schedule.
  3. Simulation at 1 kHz with torque control, logged every step.
  4. Comparison: CoM trajectory, take-off state, apex, flight time, impulse,
     ballistic residual, angular momentum, torques against limits.
  5. Integration-step study: the flight residual of semi-implicit Euler is
     -g dt tau / 2, so halving dt must halve it.

The recorded motion is also written to viewer/replays/jump.json for the 3D viewer.

Derivation and discussion: docs/calculations/06_jump.md.
"""
import argparse
import os
import subprocess
import time

import numpy as np

from common import DEMOS, ensure_dirs, rel, write_csv, write_json
import figstyle as fs
from replay import segments, write_replay
from atlas_control import AtlasModel, contacts, jump, kinematics
from atlas_control.model import GRAVITY as G, roll_pitch

PHASES = ["stand", "crouch", "hold", "push", "flight", "landing", "recover", "done"]
REPLAY_HZ = 100          # frame rate of viewer/replays/jump.json
ETA_PUSH = 0.9           # torque margin of the thrust plan
KNEE_TAKEOFF = 0.60      # rad; the take-off posture keeps the knee at least this bent
KNEE_LAND = 0.70         # rad; touchdown posture
T_SIM = 6.0
LOG_JOINTS = ["l_leg_hpy", "l_leg_kny", "l_leg_aky", "l_leg_hpx", "l_leg_akx", "back_bky"]


# ----------------------------------------------------------------------- set-up
def build(dt, zero_momentum=True):
    atlas = AtlasModel(timestep=dt)
    atlas.reset_stand()
    q_stand = atlas.mj_to_pin(atlas.mj_data.qpos)
    fam = jump.PostureFamily(atlas, q_stand, zero_momentum=zero_momentum)
    tm = jump.TorqueModel(atlas, fam)
    return atlas, q_stand, fam, tm


def z_at_knee(atlas, fam, angle):
    k = atlas.idx["l_leg_kny"]
    knee = np.array([fam.joints(z)[k] for z in fam.z])
    return float(np.interp(-angle, -knee, fam.z))


def design(atlas, fam, tm, eta=ETA_PUSH):
    z_to_max = z_at_knee(atlas, fam, KNEE_TAKEOFF)
    thrust = jump.design_thrust(tm, np.arange(fam.z[0] + 0.01, fam.z[0] + 0.1, 0.01),
                                np.arange(fam.z[0] + 0.05, z_to_max, 0.005), z_to_max, eta=eta)
    return thrust, z_to_max


def flight_schedule(atlas, fam, thrust):
    z_to, v_to = float(thrust.z[-1]), float(thrust.zd[-1])
    t_f = 2 * v_to / G
    return dict(z_to=z_to, z_tuck=z_to - 0.03, z_land=z_at_knee(atlas, fam, KNEE_LAND),
                t_tuck=0.4 * t_f, t_extend=0.4 * t_f)


def plan_cop(atlas, fam, traj):
    """Centre of pressure of the left sole (x, relative to the sole frame) that
    the plan implies, from contact inverse dynamics."""
    out = []
    for z, zd, zdd in zip(traj.z, traj.zd, traj.zdd):
        q, v, a = fam.state(z, zd, zdd)
        _, w = jump.contact_inverse_dynamics(atlas, q, v, a, ["l_sole", "r_sole"])
        f = w["l_sole"]
        out.append(-f[4] / f[2] if f[2] > 0.05 * atlas.mass * G / 2 else np.nan)
    return np.array(out)


# --------------------------------------------------------------------- simulate
def simulate(atlas, q_stand, fam, tm, thrust, flight, t_end=T_SIM, record=False):
    mj, m, d = atlas.mujoco, atlas.mj_model, atlas.mj_data
    z_stand = kinematics.com(atlas, q_stand)[2]
    mj.mj_resetData(m, d)
    d.qpos[:] = atlas.pin_to_mj_qpos(fam.q(z_stand))
    mj.mj_forward(m, d)
    d.qpos[2] -= atlas.lowest_sole_z() + 0.001
    mj.mj_forward(m, d)
    ctl = jump.JumpController(atlas, fam, tm, thrust, z_stand, flight)
    sole_x = {s[0]: fam.soles[s].translation[0] for s in fam.soles}
    jidx = [atlas.idx[j] for j in LOG_JOINTS]
    rows, qpos = [], []
    for _ in range(int(round(t_end / m.opt.timestep))):
        t = d.time
        mj.mj_forward(m, d)
        com, comv, soles = jump.measure(atlas)
        fz = sum(s[0][2] for s in soles.values())
        ctl.update(t, fz)
        tau, ref = ctl.torques(t)
        d.ctrl[atlas.aid] = tau
        roll, pitch = roll_pitch(d.qpos[3:7])
        state = [t, PHASES.index(ctl.phase), *com, *comv, *d.subtree_angmom[1], fz]
        sole_z = atlas.lowest_sole_z()
        if record:
            qpos.append(d.qpos.copy())
        mj.mj_step(m, d)
        # contact forces of the step just taken (computed with this step's torques):
        # these are the forces that changed the momentum from sample k to k+1
        app = contacts.mujoco_sole_contacts(atlas)
        cop = [app[s][1][0] - sole_x[s] if app[s][1] is not None else np.nan for s in "lr"]
        rows.append(state + [app["l"][0][2] + app["r"][0][2], app["l"][0][2], app["r"][0][2],
                             *cop, roll, pitch, *ref, *tau[jidx],
                             float(np.max(np.abs(tau) / atlas.effort)), sole_z])
    cols = (["t", "phase", "com_x", "com_y", "com_z", "vcom_x", "vcom_y", "vcom_z",
             "L_x", "L_y", "L_z", "fz_sensor", "fz", "fz_l", "fz_r", "cop_x_l", "cop_x_r",
             "roll", "pitch", "z_ref", "zd_ref", "zdd_ref"] + [f"tau_{j}" for j in LOG_JOINTS]
            + ["tau_ratio_max", "sole_z_min"])
    log = {c: np.array([r[i] for r in rows], float) for i, c in enumerate(cols)}
    return log, cols, rows, ctl, np.array(qpos)


# ---------------------------------------------------------------------- analyse
def spans(log):
    out, ph, t = [], log["phase"].astype(int), log["t"]
    start = 0
    for i in range(1, len(ph) + 1):
        if i == len(ph) or ph[i] != ph[start]:
            out.append((PHASES[ph[start]], t[start], t[i - 1]))
            start = i
    return out


def analyse(atlas, log, ctl, thrust, flight, dt):
    t, fz, z, vz = log["t"], log["fz"], log["com_z"], log["vcom_z"]
    ph = log["phase"].astype(int)
    m = atlas.mass
    # lift-off: first sample of the last contact-free run before the flight phase;
    # touchdown: first sample after it with contact again (fz = applied force)
    i_fl = int(np.argmax(ph == PHASES.index("flight")))
    i_lo = i_fl
    while i_lo > 0 and fz[i_lo - 1] <= 0.0:
        i_lo -= 1
    i_td = i_fl + int(np.argmax(fz[i_fl:] > 0.0))
    i_push = int(np.argmax(ph == PHASES.index("push")))
    z_lo, v_lo, t_lo = z[i_lo], vz[i_lo], t[i_lo]
    z_td, t_td = z[i_td], t[i_td]
    # ballistic predictions from the measured take-off state
    apex_pred = z_lo + v_lo ** 2 / (2 * G)
    disc = v_lo ** 2 - 2 * G * (z_td - z_lo)
    t_f_pred = (v_lo + np.sqrt(disc)) / G
    v_td_pred = -np.sqrt(disc)
    fl = slice(i_lo, i_td)
    tau_f = t[fl] - t_lo
    parabola = z_lo + v_lo * tau_f - 0.5 * G * tau_f ** 2
    resid = z[fl] - parabola
    slope = np.polyfit(tau_f, resid, 1)[0]
    # impulse-momentum over the push (exact in discrete time: v_{k+1} = v_k + dt F_k / m)
    impulse = float(np.sum(fz[i_push:i_lo] - m * G) * dt)
    dmom = m * (v_lo - vz[i_push])
    # plan values
    z_to, v_to = float(thrust.z[-1]), float(thrust.zd[-1])
    i_mono = np.argmax(thrust.zd)                  # z is monotonic over the push
    v_plan_at_zlo = float(np.interp(z_lo, thrust.z, thrust.zd)) if z_lo <= thrust.z[-1] else np.nan
    push = slice(i_push, i_lo)
    land = ph == PHASES.index("landing")
    e_push = z[push] - log["z_ref"][push]
    e_land = z[land] - log["z_ref"][land]
    L_y = log["L_y"][fl]
    summary = {
        "dt_s": dt,
        "mass_kg": round(m, 3),
        "plan": {
            "eta": ETA_PUSH, "z_crouch_m": thrust.info["z_c"], "z_release_m": thrust.info["z_r"],
            "push_duration_s": thrust.duration, "z_takeoff_m": z_to, "v_takeoff_m_s": v_to,
            "apex_rise_cm": 100 * v_to ** 2 / (2 * G), "z_apex_m": z_to + v_to ** 2 / (2 * G),
            "peak_force_over_mg": float(np.max(1 + thrust.zdd / G)),
            "flight": flight,
        },
        "measured": {
            "t_push_start_s": float(t[i_push]), "t_liftoff_s": float(t_lo),
            "z_liftoff_m": float(z_lo), "v_liftoff_m_s": float(v_lo),
            "plan_v_at_same_height_m_s": v_plan_at_zlo,
            "z_apex_m": float(np.max(z[fl])), "z_apex_predicted_from_liftoff_m": float(apex_pred),
            "apex_rise_cm": float(100 * (np.max(z[fl]) - z_lo)),
            "foot_clearance_cm": float(100 * np.max(log["sole_z_min"][fl] - log["sole_z_min"][i_lo])),
            "t_touchdown_s": float(t_td), "z_touchdown_m": float(z_td),
            "flight_time_s": float(t_td - t_lo), "flight_time_predicted_s": float(t_f_pred),
            "v_touchdown_m_s": float(vz[i_td]), "v_touchdown_predicted_m_s": float(v_td_pred),
            "impulse_N_s": impulse, "momentum_change_N_s": float(dmom),
            "ballistic_residual_max_mm": float(1000 * np.max(np.abs(resid))),
            "ballistic_residual_slope_mm_per_s": float(1000 * slope),
            "ballistic_residual_slope_predicted_mm_per_s": float(-1000 * G * dt / 2),
            "flight_L_y_mean": float(np.mean(L_y)), "flight_L_y_std": float(np.std(L_y)),
            "flight_vx_mean_m_s": float(np.mean(log["vcom_x"][fl])),
            "flight_com_accel_mean_m_s2": float(np.mean(np.diff(vz[fl]) / dt)),
            "push_z_error_rms_mm": float(1000 * np.sqrt(np.mean(e_push ** 2))),
            "push_z_error_max_mm": float(1000 * np.max(np.abs(e_push))),
            "landing_z_error_max_mm": float(1000 * np.max(np.abs(e_land))),
            "landing_eta": ctl.landing.info["eta"], "landing_z_end_plan_m": float(ctl.landing.z[-1]),
            "landing_z_min_m": float(np.min(z[land])),
            "peak_force_landing_over_mg": float(np.max(fz[land]) / (m * G)),
            "peak_tau_ratio_push": float(np.max(log["tau_ratio_max"][push])),
            "push_cop_abs_max_cm": float(100 * np.nanmax(np.abs(log["cop_x_l"][push]))),
            "push_cop_abs_p99_cm": float(100 * np.nanpercentile(np.abs(log["cop_x_l"][push]), 99)),
            "contact_free_samples_in_push": int(np.sum(fz[push] <= 0.0)),
            "peak_tau_ratio_run": float(np.max(log["tau_ratio_max"])),
            "final_com_m": [float(log["com_x"][-1]), float(log["com_y"][-1]), float(z[-1])],
        },
        "indices": {"push": i_push, "liftoff": i_lo, "touchdown": i_td},
    }
    return summary, dict(i_push=i_push, i_lo=i_lo, i_td=i_td, tau_f=tau_f, resid=resid,
                         parabola=parabola, i_mono=i_mono)


# ------------------------------------------------------------------------ plots
def plot_capacity(atlas, fam0, tm0, fam1, tm1, z_to_max, thr0, thr1):
    fig, (a1, a2) = fs.plt.subplots(2, 1, figsize=(6.4, 5.2), sharex=True,
                                     gridspec_kw={"height_ratios": [1.6, 1]})
    for fam, tm, color, name in ((fam0, tm0, fs.BLUE, "pelvis upright"),
                                 (fam1, tm1, fs.ORANGE, "zero angular momentum")):
        zs = fam.z[1:-1]
        F = np.array([jump.capacity(atlas, fam, z)[1] for z in zs]) / (atlas.mass * G)
        a1.plot(zs, F, color=color, label=name)
    fs.limit_line(a1, 1.0, "body weight 1 mg", xpos=0.30)
    a1.set_ylabel("static force capacity  $F_{max}/mg$")
    fs.panel_label(a1, "(a) Torque-limited vertical force, both soles flat")
    a1.legend(loc="upper left")
    a2.plot(fam1.z, np.degrees([fam1.pitch(z) for z in fam1.z]), color=fs.ORANGE)
    a2.plot(fam0.z, np.zeros_like(fam0.z), color=fs.BLUE)
    a2.set_ylabel("pelvis pitch [deg]")
    a2.set_xlabel("CoM height z [m]")
    fs.panel_label(a2, "(b) Pelvis pitch along each family (positive = forward lean)")
    for ax in (a1, a2):
        fs.limit_line(ax, z_to_max, "", horizontal=False)
    a1.annotate(f"take-off limit (knee 34 deg) {z_to_max:.3f} m", xy=(z_to_max, 1.1),
                xytext=(-4, 0), textcoords="offset points", ha="right", va="center",
                fontsize=8, color=fs.INK2)
    return fs.save(fig, "jump_capacity.png")


def plot_timeseries(log, sp, thrust, ctl, idx, t0=1.95, t1=3.25):
    t = log["t"]
    w = (t >= t0) & (t <= t1)
    fig, ax = fs.plt.subplots(4, 1, figsize=(7.2, 8.4), sharex=True)
    fig.subplots_adjust(hspace=0.18)
    tp = idx["i_push"]
    t_push = t[tp]
    # (a) CoM height
    ax[0].plot(t[w], log["com_z"][w], color=fs.BLUE, label="measured")
    ax[0].plot(thrust.t + t_push, thrust.z, color=fs.ORANGE, ls="--", label="plan (thrust)")
    lt = ctl.events["touchdown"]
    ax[0].plot(ctl.landing.t + lt, ctl.landing.z, color=fs.GREEN, ls="--", label="plan (landing)")
    ax[0].set_ylabel("CoM height [m]")
    ax[0].legend(loc="upper left", fontsize=8)
    # (b) vertical CoM velocity
    ax[1].plot(t[w], log["vcom_z"][w], color=fs.BLUE)
    ax[1].plot(thrust.t + t_push, thrust.zd, color=fs.ORANGE, ls="--")
    ax[1].plot(ctl.landing.t + lt, ctl.landing.zd, color=fs.GREEN, ls="--")
    ax[1].set_ylabel("CoM velocity [m/s]")
    # (c) ground reaction
    mg = 150.305 * G
    ax[2].plot(t[w], log["fz"][w] / mg, color=fs.BLUE, lw=0.6, alpha=0.35, label="measured (1 kHz)")
    ax[2].plot(t[w], fs.moving_average(log["fz"], 11)[w] / mg, color=fs.BLUE, label="measured, 11 ms mean")
    ax[2].plot(thrust.t + t_push, 1 + thrust.zdd / G, color=fs.ORANGE, ls="--", label="plan")
    ax[2].plot(ctl.landing.t + lt, 1 + ctl.landing.zdd / G, color=fs.GREEN, ls="--")
    ax[2].set_ylabel("vertical reaction  $F_z/mg$")
    ax[2].legend(loc="lower right", fontsize=8)
    ax[2].set_ylim(-0.05, 2.0)
    # (d) torque ratios
    lim = {"l_leg_kny": 220.0, "l_leg_hpy": 260.0, "l_leg_aky": 700.0}
    for (j, name), c in zip((("l_leg_kny", "knee"), ("l_leg_hpy", "hip pitch"),
                             ("l_leg_aky", "ankle pitch")), (fs.BLUE, fs.ORANGE, fs.GREEN)):
        ax[3].plot(t[w], np.abs(log[f"tau_{j}"][w]) / lim[j], color=c, label=name)
    fs.limit_line(ax[3], 1.0, "limit 1.0", xpos=0.01)
    fs.limit_line(ax[3], ETA_PUSH, f"plan margin {ETA_PUSH}", xpos=0.01, va="top")
    ax[3].set_ylabel(r"$|\tau| / \tau_{max}$")
    ax[3].set_xlabel("time [s]")
    ax[3].legend(loc="center right", bbox_to_anchor=(1.0, 0.42), fontsize=8)
    ax[3].set_ylim(0, 1.12)
    sp_w = [(n, max(a, t0), min(b, t1)) for n, a, b in sp if b >= t0 and a <= t1]
    fs.phase_bands(ax, sp_w)
    for a in ax:
        a.set_xlim(t0, t1)
    return fs.save(fig, "jump_timeseries.png")


def plot_phase(log, thrust, ctl, idx):
    z, vz = log["com_z"], log["vcom_z"]
    fig, ax = fs.plt.subplots(figsize=(6.4, 4.6))
    i0, i1 = idx["i_push"] - 50, idx["i_td"] + 320
    ax.plot(z[i0:i1], vz[i0:i1], color=fs.BLUE, label="measured")
    ax.plot(thrust.z, thrust.zd, color=fs.ORANGE, ls="--", label="plan: thrust")
    v_to, z_to = thrust.zd[-1], thrust.z[-1]
    zz = np.linspace(z_to, z_to + v_to ** 2 / (2 * G), 100)
    vb = np.sqrt(np.maximum(v_to ** 2 - 2 * G * (zz - z_to), 0))
    ax.plot(np.r_[zz, zz[::-1]], np.r_[vb, -vb[::-1]], color=fs.VIOLET, ls="--",
            label=r"ballistic: $\dot z^2 = v_{to}^2 - 2g(z - z_{to})$")
    ax.plot(ctl.landing.z, ctl.landing.zd, color=fs.GREEN, ls="--", label="plan: landing")
    for i, name in ((idx["i_lo"], "lift-off"), (idx["i_td"], "touchdown")):
        ax.plot(z[i], vz[i], "o", ms=6, color=fs.INK, mec="white", mew=1.5, zorder=5)
        ax.annotate(name, (z[i], vz[i]), xytext=(6, 6 if name == "lift-off" else -12),
                    textcoords="offset points", fontsize=8, color=fs.INK2)
    ax.axhline(0, color=fs.AXIS, lw=0.8)
    ax.set_xlabel("CoM height z [m]")
    ax.set_ylabel(r"CoM velocity $\dot z$ [m/s]")
    ax.legend(loc="lower left", fontsize=8)
    fs.panel_label(ax, "Phase plane of the CoM height, push to end of braking")
    return fs.save(fig, "jump_phase_plane.png")


def plot_flight(log, idx, dt_results):
    t = log["t"]
    i_lo, i_td = idx["i_lo"], idx["i_td"]
    tau = idx["tau_f"]
    fig, ax = fs.plt.subplots(3, 1, figsize=(6.4, 7.6), sharex=True)
    fig.subplots_adjust(hspace=0.32)
    ax[0].plot(tau * 1000, log["com_z"][i_lo:i_td], color=fs.BLUE, label="measured")
    ax[0].plot(tau * 1000, idx["parabola"], color=fs.ORANGE, ls="--",
               label=r"$z_{lo} + v_{lo}\tau - g\tau^2/2$")
    ax[0].set_ylabel("CoM height [m]")
    ax[0].legend(loc="lower center")
    fs.panel_label(ax[0], "(a) Flight: CoM height against the ballistic parabola")
    for (dt, tf, res), c in zip(dt_results, (fs.BLUE, fs.ORANGE, fs.GREEN)):
        ax[1].plot(tf * 1000, res * 1000, color=c, label=f"measured, dt = {dt * 1000:g} ms")
        ax[1].plot(tf * 1000, -G * dt * tf / 2 * 1000, color=c, ls="--", lw=1.1,
                   label=rf"$-g\,dt\,\tau/2$, dt = {dt * 1000:g} ms")
    ax[1].set_ylabel("residual [mm]")
    ax[1].legend(loc="lower left", fontsize=7.5, ncol=2)
    fs.panel_label(ax[1], "(b) Residual and the semi-implicit Euler prediction")
    L = log["L_y"][i_lo:i_td]
    ax[2].plot(tau * 1000, L, color=fs.BLUE)
    ax[2].set_ylabel(r"$L_y$ about CoM [kg m$^2$/s]")
    ax[2].set_xlabel(r"time since lift-off $\tau$ [ms]")
    pad = max(0.5, 3 * np.std(L))
    ax[2].set_ylim(np.mean(L) - pad, np.mean(L) + pad)
    fs.panel_label(ax[2], "(c) Lateral angular momentum in flight (conserved)")
    return fs.save(fig, "jump_flight.png")


def plot_cop(log, sp, thrust, cop_plan, thrust0, cop0, idx, t0=1.95, t1=3.25):
    t = log["t"]
    w = (t >= t0) & (t <= t1)
    fig, ax = fs.plt.subplots(figsize=(7.2, 3.4))
    ax.plot(t[w], 100 * log["cop_x_l"][w], color=fs.BLUE, lw=0.8, label="measured, left sole")
    ax.plot(thrust.t + log["t"][idx["i_push"]], 100 * cop_plan, color=fs.ORANGE, ls="--",
            label="plan, zero-momentum family")
    ax.plot(thrust0.t + log["t"][idx["i_push"]], 100 * cop0, color=fs.VIOLET, ls="--",
            label="plan, pelvis-upright family")
    fs.limit_line(ax, 12.5, "toe edge 12.5 cm", xpos=0.2)
    fs.limit_line(ax, -12.5, "heel edge -12.5 cm", xpos=0.2, va="top")
    ax.set_ylim(-15, 15)
    ax.set_ylabel("CoP x in sole frame [cm]")
    ax.set_xlabel("time [s]")
    ax.legend(loc="lower right", fontsize=8)
    sp_w = [(n, max(a, t0), min(b, t1)) for n, a, b in sp if b >= t0 and a <= t1]
    fs.phase_bands(ax, sp_w)
    ax.set_xlim(t0, t1)
    return fs.save(fig, "jump_cop.png")


# ------------------------------------------------------------------------ video
def render_video(atlas, log, qpos, out_mp4, out_gif, fps=60, slow=(2.0, 3.1, 0.25)):
    """Real time for the whole run, then the jump again at quarter speed."""
    from PIL import Image, ImageDraw, ImageFont
    os.environ.setdefault("MUJOCO_GL", "egl")
    mj, m, d = atlas.mujoco, atlas.mj_model, atlas.mj_data
    W, H = 1280, 720
    renderer = mj.Renderer(m, H, W)
    cam = mj.MjvCamera()
    cam.type = mj.mjtCamera.mjCAMERA_FREE
    cam.azimuth, cam.elevation, cam.distance = 150.0, -5.0, 3.0
    t = log["t"]
    times = list(np.arange(0.0, t[-1], 1.0 / fps))
    s0, s1, rate = slow
    times_slow = list(np.arange(s0, s1, rate / fps))
    try:
        font = ImageFont.truetype("DejaVuSans.ttf", 26)
        small = ImageFont.truetype("DejaVuSans.ttf", 20)
    except OSError:
        font = small = ImageFont.load_default()
    ff = subprocess.Popen(["ffmpeg", "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgb24",
                           "-s", f"{W}x{H}", "-r", str(fps), "-i", "-", "-c:v", "libx264",
                           "-pix_fmt", "yuv420p", "-crf", "20", "-movflags", "+faststart", out_mp4],
                          stdin=subprocess.PIPE)
    gif_frames = []
    for seg, ts in (("real time", times), ("1/4 speed", times_slow)):
        for k, tk in enumerate(ts):
            i = min(int(round(tk / (t[1] - t[0]))), len(qpos) - 1)
            d.qpos[:] = qpos[i]
            mj.mj_forward(m, d)
            cam.lookat[:] = [d.subtree_com[1][0], d.subtree_com[1][1], 0.80]
            renderer.update_scene(d, cam)
            img = Image.fromarray(renderer.render())
            dr = ImageDraw.Draw(img)
            phase = PHASES[int(log["phase"][i])]
            dr.text((28, 22), f"t = {t[i]:5.2f} s    {phase}", fill=(25, 25, 25), font=font)
            dr.text((28, 58), f"CoM height {log['com_z'][i]:.3f} m    ground force "
                    f"{log['fz'][i] / (atlas.mass * G):.2f} mg", fill=(70, 70, 70), font=small)
            dr.text((W - 28, 22), seg, fill=(70, 70, 70), font=small, anchor="ra")
            ff.stdin.write(img.tobytes())
            if seg == "1/4 speed" and k % 3 == 0:
                gif_frames.append(img.resize((640, 360), Image.LANCZOS))
    ff.stdin.close()
    ff.wait()
    renderer.close()
    # GIF of the slow-motion part for the README (20 fps)
    tmp = out_gif + ".frames"
    os.makedirs(tmp, exist_ok=True)
    for k, im in enumerate(gif_frames):
        im.save(os.path.join(tmp, f"{k:04d}.png"))
    subprocess.run(["ffmpeg", "-y", "-loglevel", "error", "-framerate", "20", "-i",
                    os.path.join(tmp, "%04d.png"), "-vf",
                    "split[a][b];[a]palettegen=max_colors=96[p];[b][p]paletteuse=dither=bayer:bayer_scale=4",
                    out_gif], check=True)
    for f in os.listdir(tmp):
        os.remove(os.path.join(tmp, f))
    os.rmdir(tmp)


# ------------------------------------------------------------------------- main
def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--video", action="store_true")
    ap.add_argument("--dt", type=float, default=0.001)
    ap.add_argument("--no-dt-study", action="store_true")
    args = ap.parse_args()
    ensure_dirs()
    fs.apply()
    t_start = time.time()

    # 1. families and capacity
    atlas, q_stand, fam, tm = build(args.dt, zero_momentum=True)
    _, _, fam0, tm0 = build(args.dt, zero_momentum=False)
    thrust, z_to_max = design(atlas, fam, tm)
    thrust0, _ = design(atlas, fam0, tm0)
    cop0 = plan_cop(atlas, fam0, thrust0)
    cop1 = plan_cop(atlas, fam, thrust)
    flight = flight_schedule(atlas, fam, thrust)
    print(f"plan: z_c {thrust.info['z_c']:.3f}  z_r {thrust.info['z_r']:.3f}  "
          f"z_to {thrust.z[-1]:.4f}  v_to {thrust.zd[-1]:.3f} m/s  push {thrust.duration:.3f} s")
    print(f"      upright pelvis family for comparison: v_to {thrust0.zd[-1]:.3f} m/s, "
          f"plan CoP range {np.nanmin(cop0) * 100:+.1f}..{np.nanmax(cop0) * 100:+.1f} cm")

    k = atlas.idx
    write_csv("jump_family.csv",
              ["z_m", "pelvis_pitch_rad", "hip_pitch_rad", "knee_rad", "ankle_pitch_rad",
               "Fmax_over_mg", "limiting_joint"],
              [[z, fam.pitch(z), fam.joints(z)[k["l_leg_hpy"]], fam.joints(z)[k["l_leg_kny"]],
                fam.joints(z)[k["l_leg_aky"]], jump.capacity(atlas, fam, z)[1] / (atlas.mass * G),
                jump.capacity(atlas, fam, z)[2]] for z in fam.z])
    write_csv("jump_plan.csv", ["t_s", "z_m", "zd_m_s", "zdd_m_s2", "F_over_mg", "cop_x_m"],
              [[a, b, c, e, 1 + e / G, f] for a, b, c, e, f in
               zip(thrust.t, thrust.z, thrust.zd, thrust.zdd, cop1)])

    # 2-3. simulation
    log, cols, rows, ctl, qpos = simulate(atlas, q_stand, fam, tm, thrust, flight, record=True)
    if "landed" not in ctl.events:
        raise SystemExit(f"the jump did not complete: events {ctl.events}")
    write_csv("jump_log.csv", cols, rows)
    write_csv("jump_landing_plan.csv", ["t_s", "z_m", "zd_m_s", "zdd_m_s2"],
              list(zip(ctl.landing.t, ctl.landing.z, ctl.landing.zd, ctl.landing.zdd)))
    every = int(round(1.0 / (REPLAY_HZ * args.dt)))
    qs = qpos[::every]
    labels = [PHASES[int(p)].replace("done", "stand") for p in log["phase"]]
    replay = write_replay("jump", "Vertical jump",
                          "MuJoCo, torque control at 1 kHz (experiments/jump_experiment.py)",
                          REPLAY_HZ, qs[:, 0:3], qs[:, 3:7], atlas.joint_names, qs[:, atlas.qadr],
                          phases=segments(log["t"], labels))

    # 4. comparison
    summary, idx = analyse(atlas, log, ctl, thrust, flight, args.dt)
    summary["plan"]["upright_family_v_takeoff_m_s"] = float(thrust0.zd[-1])
    summary["plan"]["upright_family_cop_range_cm"] = [float(np.nanmin(cop0) * 100),
                                                      float(np.nanmax(cop0) * 100)]
    summary["plan"]["zero_momentum_cop_range_cm"] = [float(np.nanmin(cop1) * 100),
                                                     float(np.nanmax(cop1) * 100)]

    # 5. integration-step study (flight residual)
    dt_results = [(args.dt, idx["tau_f"], idx["resid"])]
    if not args.no_dt_study:
        study = []
        for dt in (args.dt / 2, args.dt / 4):
            a2, q2, f2, t2 = build(dt)
            th2, _ = design(a2, f2, t2)
            lg2, _, _, c2, _ = simulate(a2, q2, f2, t2, th2, flight_schedule(a2, f2, th2), t_end=3.0)
            s2, i2 = analyse(a2, lg2, c2, th2, flight_schedule(a2, f2, th2), dt)
            dt_results.append((dt, i2["tau_f"], i2["resid"]))
            study.append({"dt_s": dt, **{k_: s2["measured"][k_] for k_ in (
                "z_liftoff_m", "v_liftoff_m_s", "z_apex_m", "z_apex_predicted_from_liftoff_m",
                "flight_time_s", "flight_time_predicted_s", "ballistic_residual_slope_mm_per_s",
                "ballistic_residual_slope_predicted_mm_per_s", "flight_com_accel_mean_m_s2",
                "impulse_N_s", "momentum_change_N_s")}})
        summary["dt_study"] = study

    sp = spans(log)
    summary["phases"] = [{"phase": n, "t0_s": float(a), "t1_s": float(b)} for n, a, b in sp]
    write_json("jump_summary.json", summary)

    figs = [plot_capacity(atlas, fam0, tm0, fam, tm, z_to_max, thrust0, thrust),
            plot_timeseries(log, sp, thrust, ctl, idx),
            plot_phase(log, thrust, ctl, idx),
            plot_flight(log, idx, dt_results),
            plot_cop(log, sp, thrust, cop1, thrust0, cop0, idx)]
    s = summary["measured"]
    print(f"lift-off  z {s['z_liftoff_m']:.4f} m  v {s['v_liftoff_m_s']:.3f} m/s "
          f"(plan at the same height {s['plan_v_at_same_height_m_s']:.3f})")
    print(f"apex      {s['z_apex_m']:.4f} m  (predicted {s['z_apex_predicted_from_liftoff_m']:.4f}, "
          f"plan {summary['plan']['z_apex_m']:.4f})")
    print(f"flight    {s['flight_time_s']:.3f} s  (predicted {s['flight_time_predicted_s']:.3f})  "
          f"foot clearance {s['foot_clearance_cm']:.1f} cm")
    print(f"impulse   {s['impulse_N_s']:.2f} N s  vs  m dv {s['momentum_change_N_s']:.2f} N s")
    print(f"residual  slope {s['ballistic_residual_slope_mm_per_s']:.2f} mm/s "
          f"(predicted {s['ballistic_residual_slope_predicted_mm_per_s']:.2f})")
    print(f"tracking  push rms {s['push_z_error_rms_mm']:.2f} mm, landing max "
          f"{s['landing_z_error_max_mm']:.2f} mm; peak |tau|/limit {s['peak_tau_ratio_run']:.2f}")
    for f in figs:
        print("figure   ", rel(f))
    print("replay   ", rel(replay))
    if args.video:
        render_video(atlas, log, qpos, os.path.join(DEMOS, "jump.mp4"), os.path.join(DEMOS, "jump.gif"))
        print("video     demos/jump.mp4, demos/jump.gif")
    print(f"done in {time.time() - t_start:.0f} s")


if __name__ == "__main__":
    main()
