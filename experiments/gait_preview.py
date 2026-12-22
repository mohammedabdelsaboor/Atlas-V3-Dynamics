#!/usr/bin/env python3
"""Walking pattern by ZMP preview control, checked against the multibody ZMP.

1. Footsteps (8 steps of 0.20 m and a closing step) give a piecewise-linear ZMP
   reference; the preview servo of the cart-table model (Kajita et al. 2003)
   turns it into a CoM trajectory at constant height z_c = 1.055 m.
2. Whole-body inverse kinematics (CoM + both soles) gives the joint trajectory,
   with cycloidal swing-foot paths and 5 cm clearance.
3. The ZMP of that multibody motion is computed from the rate of change of the
   centroidal momentum (Pinocchio) and compared with the reference.
4. A second preview stage, driven by the ZMP error, corrects the CoM; steps 2-3
   are repeated.
5. Joint torques along the corrected plan (contact inverse dynamics) and joint
   speeds are compared with the actuator limits.
6. Design study: CoM height and single-support time against the peak joint
   torque and the remaining multibody ZMP error.

The motion is planned and checked here; it is not run in closed loop in MuJoCo.
The video is a kinematic playback of the plan.

Outputs: results/data/gait_*.{csv,json}, results/graphs/gait_*.png,
viewer/replays/walk_plan.json and demos/gait_plan.{mp4,gif} with --video.
Derivation: docs/calculations/05_gait.md.

Run from the repository root:  ~/atlas-venv/bin/python experiments/gait_preview.py [--video]
"""
import argparse
import os
import time

import numpy as np

from common import DEMOS, ensure_dirs, rel, write_csv, write_json
import figstyle as fs
from replay import segments, write_replay
from atlas_control import AtlasModel, contacts, dynamics, gait, lipm
from atlas_control.kinematics import frame_placement
from atlas_control.model import SOLE_HALF, SOLES

STRIDE, N_STEPS = 0.20, 8
Z_C = 1.055              # CoM height above the soles [m]
T_SS, T_DS = 0.8, 0.2    # single / double support [s]
T = 0.005                # sample time of the plan [s]
PREVIEW = 1.6            # preview horizon [s]
CLEARANCE = 0.05         # swing-foot apex [m]
T_REST = 3.5             # rest before the first and after the last step [s]
DESIGN_ZC = (1.04, 1.045, 1.05, 1.055, 1.06)
DESIGN_TSS = (0.7, 0.8)


def leg_and_back(names):
    return [k for k, n in enumerate(names) if "_leg_" in n or n.startswith("back")]


def evaluate(atlas, q0, sole0, ground_z, z_c, t_ss):
    """Plan one gait, correct it with the second preview stage and compute the
    multibody ZMP of both versions and the joint torques of the corrected one."""
    width = sole0["l_sole"][1] - sole0["r_sole"][1]
    steps = gait.footsteps(sole0["l_sole"][0], width, N_STEPS, STRIDE)
    plan = gait.plan_walk(sole0, steps, z_c, t_ss, T_DS, T, PREVIEW, t_start=T_REST,
                          t_end=T_REST, clearance=CLEARANCE)
    Q1, res1 = gait.joint_trajectory(atlas, plan, q0)
    V1, A1 = gait.derivatives(atlas, Q1, T)
    p1, _, _, _ = gait.multibody_zmp(atlas, Q1, V1, A1, ground_z)
    com2 = gait.correct_com(plan, p1, PREVIEW)
    Q2, res2 = gait.joint_trajectory(atlas, plan, q0, com=com2)
    V2, A2 = gait.derivatives(atlas, Q2, T)
    p2, L2, _, _ = gait.multibody_zmp(atlas, Q2, V2, A2, ground_z)
    taus = np.zeros((len(plan.t), len(atlas.joint_names)))
    for i in range(len(plan.t)):
        taus[i], _ = dynamics.contact_inverse_dynamics(atlas, Q2[i], V2[i], A2[i],
                                                       list(plan.support[i]))
    return dict(plan=plan, steps=steps, width=width, Q2=Q2, V2=V2, p1=p1, p2=p2, L2=L2,
                com2=com2, taus=taus, ik_residual=max(res1, res2))


# ---------------------------------------------------------------------- figures
def plot_plan(plan, steps, sole0, p2, com2):
    import matplotlib.pyplot as plt
    from matplotlib.patches import Rectangle
    fig, ax = plt.subplots(figsize=(9.6, 2.9))
    feet = [(f, p[0], p[1]) for f, p in sole0.items()] + [(f, x, y) for f, x, y in steps]
    for f, x, y in feet:
        ax.add_patch(Rectangle((x - SOLE_HALF[0], y - SOLE_HALF[1]), 2 * SOLE_HALF[0],
                               2 * SOLE_HALF[1], fill=False, lw=1.0, ec=fs.AXIS))
        ax.annotate(f[0].upper(), xy=(x, y + np.sign(y) * 0.045), ha="center", va="center",
                    fontsize=7, color=fs.INK2)
    ax.plot(plan.zmp_ref[:, 0], plan.zmp_ref[:, 1], color=fs.INK, lw=1.2, ls=(0, (4, 2)),
            label="ZMP reference")
    ax.plot(p2[:, 0], p2[:, 1], color=fs.ORANGE, lw=1.0, label="multibody ZMP, corrected plan")
    ax.plot(com2[:, 0], com2[:, 1], color=fs.BLUE, lw=1.6, label="CoM, corrected plan")
    ax.set_aspect("equal")
    ax.set_xlim(-0.2, plan.zmp_ref[-1, 0] + 0.25)
    ax.set_ylim(-0.21, 0.21)
    ax.set_xlabel("x [m]")
    ax.set_ylabel("y [m]")
    ax.legend(loc="upper center", bbox_to_anchor=(0.5, -0.32), ncol=3, fontsize=8)
    fs.panel_label(ax, f"Footsteps ({N_STEPS} steps of {STRIDE:.2f} m and a closing step), "
                       "ZMP and CoM, top view")
    return fs.save(fig, "gait_plan.png")


def plot_zmp(plan, p1, p2, polys):
    import matplotlib.pyplot as plt
    t = plan.t
    lo = np.array([P.min(axis=0) for P in polys])
    hi = np.array([P.max(axis=0) for P in polys])
    fig, axes = plt.subplots(3, 1, figsize=(7.6, 7.6), sharex=True,
                             gridspec_kw=dict(height_ratios=[1.5, 1, 1]))
    fig.subplots_adjust(hspace=0.3)
    ax = axes[0]
    ax.fill_between(t, lo[:, 1] * 100, hi[:, 1] * 100, color=fs.BAND, lw=0, label="support polygon")
    ax.plot(t, plan.zmp_ref[:, 1] * 100, color=fs.INK, lw=1.2, ls=(0, (4, 2)), label="ZMP reference")
    ax.plot(t, p2[:, 1] * 100, color=fs.ORANGE, lw=1.1, label="multibody ZMP, corrected plan")
    ax.plot(t, plan.com[:, 1] * 100, color=fs.BLUE, lw=1.5, label="CoM (first plan)")
    ax.set_ylabel("y [cm]")
    ax.legend(loc="upper right", fontsize=7.5, ncol=2)
    ax.set_ylim(-24, 30)
    fs.panel_label(ax, "(a) lateral ZMP and CoM")
    for ax, k, name in ((axes[1], 0, "x"), (axes[2], 1, "y")):
        ax.plot(t, (p1[:, k] - plan.zmp_ref[:, k]) * 1000, color=fs.ORANGE, lw=1.0,
                label="first plan (cart-table CoM)")
        ax.plot(t, (p2[:, k] - plan.zmp_ref[:, k]) * 1000, color=fs.GREEN, lw=1.0,
                label="after the second preview stage")
        ax.plot(t, (plan.zmp_cart[:, k] - plan.zmp_ref[:, k]) * 1000, color=fs.INK2, lw=0.9,
                ls=(0, (4, 2)), label="cart-table model")
        ax.set_ylabel(f"ZMP error {name} [mm]")
        fs.panel_label(ax, f"({'bc'[k]}) multibody ZMP minus reference, {name}")
    axes[1].legend(loc="upper right", fontsize=7.5, ncol=3)
    axes[2].set_xlabel("time [s]")
    return fs.save(fig, "gait_zmp.png")


def plot_preview(T_, z_c, horizons, errs):
    import matplotlib.pyplot as plt
    _, _, G_p = lipm.preview_gains(z_c, T_, int(round(2.0 / T_)))
    fig, axes = plt.subplots(1, 2, figsize=(8.4, 3.2))
    fig.subplots_adjust(wspace=0.32)
    ax = axes[0]
    tt = np.arange(1, len(G_p) + 1) * T_
    ax.plot(tt, -G_p, color=fs.BLUE)
    ax.axhline(0, color=fs.AXIS, lw=0.8)
    fs.limit_line(ax, PREVIEW, f"horizon used {PREVIEW:.1f} s", horizontal=False, ypos=0.5)
    ax.set_xlabel("preview time [s]")
    ax.set_ylabel(r"$-G_p(l)$")
    fs.panel_label(ax, f"(a) preview gain, z_c = {z_c:.3f} m, T = {T_ * 1000:.0f} ms")
    ax = axes[1]
    ax.plot(horizons, np.array(errs) * 1000, "o-", color=fs.BLUE, ms=4)
    ax.set_yscale("log")
    fs.limit_line(ax, PREVIEW, f"{PREVIEW:.1f} s", horizontal=False, ypos=0.5)
    ax.set_xlabel("preview horizon [s]")
    ax.set_ylabel("max |p - p_ref| [mm]")
    fs.panel_label(ax, "(b) ZMP tracking of the cart-table model")
    return fs.save(fig, "gait_preview.png")


def plot_load(names, idx, tau_ratio, qd_ratio):
    import matplotlib.pyplot as plt
    fig, ax = plt.subplots(figsize=(7.2, 4.8))
    y = np.arange(len(idx))[::-1]
    ax.barh(y + 0.18, tau_ratio[idx] * 100, height=0.34, color=fs.BLUE, label="peak |torque| / limit")
    ax.barh(y - 0.18, qd_ratio[idx] * 100, height=0.34, color=fs.ORANGE, label="peak |speed| / limit")
    ax.set_yticks(y)
    ax.set_yticklabels([names[k] for k in idx], fontsize=8)
    ax.set_xlabel("percent of the URDF limit")
    ax.grid(axis="y", visible=False)
    ax.legend(loc="lower right", fontsize=8)
    fs.limit_line(ax, 100, "limit", horizontal=False, ypos=0.97, side="left")
    ax.set_xlim(0, 105)
    fs.panel_label(ax, "Leg and trunk joints along the corrected walking plan")
    return fs.save(fig, "gait_joint_load.png")


def plot_design(rows):
    import matplotlib.pyplot as plt
    fig, axes = plt.subplots(1, 2, figsize=(8.4, 3.3))
    fig.subplots_adjust(wspace=0.3)
    for k, t_ss in enumerate(DESIGN_TSS):
        r = [x for x in rows if x[1] == t_ss]
        zc = [x[0] for x in r]
        style = dict(color=fs.COLORS[k], marker="o", ms=4, label=f"single support {t_ss:.1f} s")
        axes[0].plot(zc, [x[2] * 100 for x in r], **style)
        axes[1].plot(zc, [x[4] * 1000 for x in r], **style)
    fs.limit_line(axes[0], 100, "torque limit", xpos=0.02)
    axes[0].set_ylabel("peak |torque| / limit, worst joint [%]")
    axes[1].set_ylabel("max |p_mb - p_ref| after correction [mm]")
    for ax in axes:
        ax.set_xlabel("CoM height z_c [m]")
        ax.axvline(Z_C, color=fs.INK2, lw=0.8, ls=":")
        ax.annotate("chosen", xy=(Z_C, 0.97), xycoords=("data", "axes fraction"), xytext=(3, 0),
                    textcoords="offset points", va="top", fontsize=8, color=fs.INK2)
    axes[1].legend(loc="upper left", fontsize=8)
    fs.panel_label(axes[0], "(a) knee torque falls as the legs straighten")
    fs.panel_label(axes[1], "(b) swing-leg ZMP error rises near a straight knee")
    return fs.save(fig, "gait_design.png")


# ------------------------------------------------------------------------ video
def draw_inset(dr, plan, i, p_mb, com, feet, W, H, small):
    """Top view in the upper right corner: footsteps, ZMP reference path, and the
    current ZMP reference (black), multibody ZMP (orange) and CoM (blue)."""
    x0, x1 = -0.15, plan.zmp_ref[-1, 0] + 0.2
    bw, bh = 480, 104
    left, top = W - bw - 28, 128
    sx = bw / (x1 - x0)
    px = lambda x, y: (left + (x - x0) * sx, top + bh / 2 - y * sx)
    dr.rectangle([left - 8, top - 26, left + bw + 8, top + bh + 6], fill=(255, 255, 255))
    dr.text((left, top - 22), "top view", fill=(90, 90, 90), font=small)
    for f in feet:
        a, b = px(f[0] - SOLE_HALF[0], f[1] + SOLE_HALF[1]), px(f[0] + SOLE_HALF[0], f[1] - SOLE_HALF[1])
        dr.rectangle([a, b], outline=(170, 170, 170), width=2)
    dr.line([px(*q) for q in plan.zmp_ref[::4]], fill=(60, 60, 60), width=1)
    dr.line([px(*q) for q in com[:i + 1:4, :2]] or [px(*com[0, :2])] * 2, fill=(37, 125, 224), width=3)
    for q, color, r in ((plan.zmp_ref[i], (25, 25, 25), 7), (p_mb[i], (244, 114, 48), 6),
                        (com[i, :2], (37, 125, 224), 6)):
        c = px(*q)
        dr.ellipse([c[0] - r, c[1] - r, c[0] + r, c[1] + r], fill=color)


def render(atlas, plan, Q, p_mb, com, steps, sole0, path_mp4, path_gif, fps=50):
    from PIL import Image, ImageDraw
    import video as vid
    mj, m, d = atlas.mujoco, atlas.mj_model, atlas.mj_data
    W, H = 1280, 720
    renderer = mj.Renderer(m, H, W)
    cam = mj.MjvCamera()
    cam.type = mj.mjtCamera.mjCAMERA_FREE
    cam.azimuth, cam.elevation, cam.distance = 125.0, -14.0, 3.6
    font, small = vid.fonts()
    out = vid.Video(path_mp4, W, H, fps)
    every = int(round(1.0 / (fps * plan.T)))
    feet = [p for p in sole0.values()] + [np.array([x, y, -0.001]) for _, x, y in steps]
    gif = []
    t_first = T_REST - 0.2
    for k, i in enumerate(range(0, len(plan.t), every)):
        d.qpos[:] = atlas.pin_to_mj_qpos(Q[i])
        mj.mj_forward(m, d)
        cam.lookat[:] = [com[i, 0] + 0.1, 0.0, 0.85]
        renderer.update_scene(d, cam)
        sc = renderer.scene
        for p in feet:
            if sc.ngeom < sc.maxgeom:
                mj.mjv_initGeom(sc.geoms[sc.ngeom], mj.mjtGeom.mjGEOM_BOX,
                                np.array([SOLE_HALF[0], SOLE_HALF[1], 0.0015]),
                                np.array([p[0], p[1], 0.0015]), np.eye(3).ravel(),
                                np.array([0.55, 0.55, 0.55, 0.45], np.float32))
                sc.ngeom += 1
        img = Image.fromarray(renderer.render())
        dr = ImageDraw.Draw(img)
        dr.text((28, 22), f"t = {plan.t[i]:5.2f} s    planned walk, kinematic playback "
                "(not a dynamic simulation)", fill=(25, 25, 25), font=font)
        dr.text((28, 58), "inset: black = ZMP reference, orange = multibody ZMP of this motion, "
                "blue = CoM", fill=(70, 70, 70), font=small)
        draw_inset(dr, plan, i, p_mb, com, feet, W, H, small)
        out.write(img)
        if t_first <= plan.t[i] <= t_first + 3.6 and k % 3 == 0:
            gif.append(img.resize((640, 360), Image.LANCZOS))
    out.close()
    renderer.close()
    vid.write_gif(gif, path_gif, fps=int(fps / 3))


def write_walk_replay(atlas, plan, Q, steps, sole0, rate=50):
    """viewer/replays/walk_plan.json: the corrected plan at `rate` frames per second."""
    Qs = Q[::int(round(1.0 / (rate * plan.T)))]
    labels = ["double support" if len(s) == 2 else
              f"{'right' if s[0] == 'l_sole' else 'left'} foot swings" for s in plan.support]
    feet = [sole0["l_sole"][:2], sole0["r_sole"][:2]] + [(x, y) for _, x, y in steps]
    return write_replay("walk_plan", "Walking plan",
                        "ZMP preview control and whole-body IK, kinematic playback "
                        "(experiments/gait_preview.py)",
                        rate, Qs[:, 0:3], np.column_stack([Qs[:, 6], Qs[:, 3:6]]),
                        atlas.joint_names, Qs[:, 7:], phases=segments(plan.t, labels),
                        footprints=feet, sole_size=2 * SOLE_HALF[:2], follow=True)


# ------------------------------------------------------------------------- main
def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--video", action="store_true")
    args = ap.parse_args()
    ensure_dirs()
    fs.apply()
    t0 = time.time()
    atlas = AtlasModel(with_mujoco=True)
    d = atlas.reset_stand()
    q0 = atlas.mj_to_pin(d.qpos)
    sole0 = {f: frame_placement(atlas, q0, f).translation.copy() for f in SOLES}
    ground_z = float(np.mean([p[2] for p in sole0.values()]))

    ev = evaluate(atlas, q0, sole0, ground_z, Z_C, T_SS)
    plan, steps = ev["plan"], ev["steps"]
    p1, p2, com2, L2, Q2, V2, taus = (ev[k] for k in ("p1", "p2", "com2", "L2", "Q2", "V2", "taus"))
    print(f"plan: {len(steps)} steps, {plan.t[-1]:.2f} s, {len(plan.t)} samples, z_c {Z_C} m, "
          f"w {lipm.omega(Z_C):.3f} 1/s, speed {STRIDE / (T_SS + T_DS):.3f} m/s; "
          f"IK residual max {ev['ik_residual']:.1e}")
    print("replay   ", rel(write_walk_replay(atlas, plan, Q2, steps, sole0)))

    polys = gait.support_polygons(plan)
    marg = {k: np.array([contacts.polygon_margin(p[i], polys[i]) for i in range(len(plan.t))])
            for k, p in (("ref", plan.zmp_ref), ("cart", plan.zmp_cart), ("first", p1),
                         ("corrected", p2))}
    walk = (plan.t >= T_REST) & (plan.t <= plan.t[-1] - T_REST)
    err = {}
    for k, p in (("cart", plan.zmp_cart), ("first", p1), ("corrected", p2)):
        e = np.linalg.norm(p - plan.zmp_ref, axis=1)
        err[k] = dict(max_m=float(e.max()), rms_m=float(np.sqrt(np.mean(e[walk] ** 2))),
                      min_margin_m=float(marg[k].min()))
        print(f"ZMP {k:9s}: max |p - p_ref| {e.max() * 1000:6.2f} mm, rms {err[k]['rms_m'] * 1000:5.2f} mm, "
              f"smallest margin to the support polygon {marg[k].min() * 1000:6.1f} mm")
    print(f"reference ZMP smallest margin {marg['ref'].min() * 1000:.1f} mm")

    vel_lim = np.array([atlas.model.velocityLimit[6 + k] for k in range(len(atlas.joint_names))])
    tau_ratio = np.max(np.abs(taus), axis=0) / atlas.effort
    qd_ratio = np.max(np.abs(V2[:, 6:]), axis=0) / vel_lim
    k_t, k_v = int(np.argmax(tau_ratio)), int(np.argmax(qd_ratio))
    print(f"peak torque {tau_ratio[k_t] * 100:.1f} % of the limit ({atlas.joint_names[k_t]}), "
          f"peak speed {qd_ratio[k_v] * 100:.1f} % ({atlas.joint_names[k_v]})")

    # design study: CoM height and single-support time
    design = []
    for zc in DESIGN_ZC:
        for t_ss in DESIGN_TSS:
            e = ev if (zc, t_ss) == (Z_C, T_SS) else evaluate(atlas, q0, sole0, ground_z, zc, t_ss)
            kn = [7 + atlas.idx["l_leg_kny"], 7 + atlas.idx["r_leg_kny"]]
            ratio = float(np.max(np.abs(e["taus"]) / atlas.effort))
            e1 = np.linalg.norm(e["p1"] - e["plan"].zmp_ref, axis=1)
            e2 = np.linalg.norm(e["p2"] - e["plan"].zmp_ref, axis=1)
            design.append((zc, t_ss, ratio, float(e1.max()), float(e2.max()),
                           float(np.sqrt(np.mean(e2 ** 2))), float(e["Q2"][:, kn].min())))
            print(f"design z_c {zc:.3f} t_ss {t_ss:.1f}: peak torque {ratio * 100:5.1f} %, ZMP max "
                  f"{e1.max() * 1000:5.1f} -> {e2.max() * 1000:4.1f} mm, knee min {design[-1][6]:.2f} rad")

    # preview horizon study on the x reference
    horizons = np.round(np.arange(0.2, 2.01, 0.2), 2)
    errs = [float(np.max(np.abs(lipm.preview_control(plan.zmp_ref[:, 0], Z_C, T, int(round(h / T)))[3]
                                - plan.zmp_ref[:, 0]))) for h in horizons]

    write_csv("gait_plan.csv",
              ["t", "zmp_ref_x", "zmp_ref_y", "com_x", "com_y", "com_z", "zmp_cart_x", "zmp_cart_y",
               "zmp_mb_first_x", "zmp_mb_first_y", "com2_x", "com2_y", "zmp_mb_corr_x", "zmp_mb_corr_y",
               "l_sole_x", "l_sole_y", "l_sole_z", "r_sole_x", "r_sole_y", "r_sole_z", "L_x", "L_y", "L_z",
               "margin_corr_m"],
              np.column_stack([plan.t, plan.zmp_ref, plan.com, plan.zmp_cart, p1, com2[:, :2], p2,
                               plan.soles["l_sole"], plan.soles["r_sole"], L2, marg["corrected"]]))
    write_csv("gait_joint_load.csv", ["joint", "peak_tau_Nm", "effort_Nm", "peak_speed_rad_s",
                                      "velocity_limit_rad_s"],
              [(n, np.max(np.abs(taus[:, k])), atlas.effort[k], np.max(np.abs(V2[:, 6 + k])), vel_lim[k])
               for k, n in enumerate(atlas.joint_names)])
    write_csv("gait_preview_horizon.csv", ["horizon_s", "max_zmp_error_m"], zip(horizons, errs))
    write_csv("gait_design_sweep.csv", ["z_c_m", "t_single_s", "peak_torque_ratio",
                                        "zmp_err_max_first_m", "zmp_err_max_corrected_m",
                                        "zmp_err_rms_corrected_m", "knee_min_rad"], design)
    write_json("gait_summary.json", dict(
        stride_m=STRIDE, n_steps=N_STEPS, z_c_m=Z_C, t_single_s=T_SS, t_double_s=T_DS,
        sample_time_s=T, preview_s=PREVIEW, clearance_m=CLEARANCE, rest_s=T_REST,
        step_width_m=float(ev["width"]), speed_m_s=STRIDE / (T_SS + T_DS),
        duration_s=float(plan.t[-1]), omega_per_s=float(lipm.omega(Z_C)),
        ik_residual_max=float(ev["ik_residual"]), zmp=err,
        reference_min_margin_m=float(marg["ref"].min()),
        peak_torque_ratio=float(tau_ratio[k_t]), peak_torque_joint=atlas.joint_names[k_t],
        peak_speed_ratio=float(qd_ratio[k_v]), peak_speed_joint=atlas.joint_names[k_v],
        angular_momentum_max=np.max(np.abs(L2), axis=0).tolist(),
        preview_horizon_study=dict(zip(map(str, horizons), errs))))
    figs = [plot_plan(plan, steps, sole0, p2, com2), plot_zmp(plan, p1, p2, polys),
            plot_preview(T, Z_C, horizons, errs),
            plot_load(atlas.joint_names, leg_and_back(atlas.joint_names), tau_ratio, qd_ratio),
            plot_design(design)]
    for f in figs:
        print("figure   ", rel(f))
    if args.video:
        render(atlas, plan, Q2, p2, com2, steps, sole0, os.path.join(DEMOS, "gait_plan.mp4"),
               os.path.join(DEMOS, "gait_plan.gif"))
        print("video    ", rel(os.path.join(DEMOS, "gait_plan.mp4")))
    print(f"done in {time.time() - t0:.0f} s")


if __name__ == "__main__":
    main()
