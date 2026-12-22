#!/usr/bin/env python3
"""Model properties and the Pinocchio / MuJoCo cross-check.

Every controller in this repository computes with Pinocchio (built from the ROS
URDF) and is tested in MuJoCo (built from the generated MJCF). This script checks
that the two describe the same robot:

1. mass properties, joint limits and the stance geometry (tables for the docs);
2. M(q), h(q, v), the centre of mass and the forward dynamics at 200 random
   states (constraints disabled), after converting MuJoCo's free-joint
   coordinates to Pinocchio's;
3. the joint torques of quiet stance: static inverse dynamics with the contact
   wrenches against the torques the controller applies in MuJoCo.

Outputs: results/data/model_*.{csv,json}, results/graphs/model_*.png.
Derivation: docs/calculations/01_model.md and 03_dynamics.md.

Run from the repository root:  ~/atlas-venv/bin/python experiments/model_verification.py
"""
import time
import xml.etree.ElementTree as ET

import numpy as np

from common import ensure_dirs, rel, write_csv, write_json
import figstyle as fs
from atlas_control import AtlasModel, dynamics, kinematics
from atlas_control.balance import DCMBalance
from atlas_control.jump import PostureFamily
from atlas_control.model import GRAVITY as G, SOLE_HALF, URDF, quat_to_rot

N_STATES = 200


def tables(atlas):
    """Per-link masses from the URDF and the joint table."""
    root = ET.parse(URDF).getroot()
    links = []
    for link in root.findall("link"):
        mass = link.find("inertial/mass")
        if mass is not None and float(mass.get("value")) > 0:
            links.append((link.get("name"), float(mass.get("value"))))
    model = atlas.model
    joints = []
    for k, name in enumerate(atlas.joint_names):
        iv = model.joints[model.getJointId(name)].idx_v
        joints.append((name, atlas.lower[k], atlas.upper[k], atlas.effort[k],
                       float(model.velocityLimit[iv]), atlas.armature[k], atlas.damping[k]))
    return links, joints


def stance(atlas):
    """Stand configuration used by the balance and jump experiments."""
    d = atlas.reset_stand()
    q0 = atlas.mj_to_pin(d.qpos)
    fam = PostureFamily(atlas, q0)
    q = fam.q(kinematics.com(atlas, q0)[2])
    return q, fam


def random_state(atlas, rng):
    m = atlas.mj_model
    qpos = np.zeros(m.nq)
    qpos[0:3] = rng.uniform(-1, 1, 3)
    quat = rng.normal(size=4)
    qpos[3:7] = quat / np.linalg.norm(quat)
    qpos[atlas.qadr] = rng.uniform(atlas.lower, atlas.upper)
    return qpos, rng.normal(scale=0.5, size=m.nv)


def cross_check(atlas, n, seed=0):
    """Max absolute differences per state: M, h, CoM, forward dynamics."""
    mj, m, d, pin = atlas.mujoco, atlas.mj_model, atlas.mj_data, atlas.pin
    rng = np.random.default_rng(seed)
    flags = m.opt.disableflags
    m.opt.disableflags = flags | mj.mjtDisableBit.mjDSBL_CONSTRAINT
    out = []
    M_mj = np.zeros((m.nv, m.nv))
    for _ in range(n):
        d.qpos[:], d.qvel[:] = random_state(atlas, rng)
        d.ctrl[:] = rng.uniform(m.actuator_ctrlrange[:, 0], m.actuator_ctrlrange[:, 1])
        mj.mj_forward(m, d)
        try:
            mj.mj_fullM(m, d, M_mj)
        except TypeError:
            mj.mj_fullM(m, M_mj, d.qM)
        R = quat_to_rot(d.qpos[3:7])
        T = np.eye(atlas.nv)
        T[0:3, 0:3] = R
        q, v = atlas.mj_to_pin(d.qpos, d.qvel)
        Tdot_v = np.zeros(atlas.nv)
        Tdot_v[0:3] = R @ np.cross(v[3:6], v[0:3])
        M_pin = dynamics.mass_matrix(atlas, q)
        h_pin = dynamics.bias(atlas, q, v)
        h_mj = T.T @ (d.qfrc_bias + M_mj @ Tdot_v)
        com_pin = kinematics.com(atlas, q)
        # forward dynamics: MuJoCo qacc against Pinocchio ABA with the same forces
        tau = T.T @ (d.qfrc_actuator + d.qfrc_passive)
        a_pin = pin.aba(atlas.model, atlas.data, q, v, tau).copy()
        a_mj = np.linalg.solve(T, d.qacc - Tdot_v)
        out.append((float(np.max(np.abs(M_pin - T.T @ M_mj @ T))), float(np.max(np.abs(M_mj))),
                    float(np.max(np.abs(h_pin - h_mj))), float(np.max(np.abs(h_mj))),
                    float(np.max(np.abs(com_pin - d.subtree_com[1]))),
                    float(np.max(np.abs(a_pin - a_mj))), float(np.max(np.abs(a_mj)))))
    m.opt.disableflags = flags
    return np.array(out)


def quiet_stance(atlas, q_stand, t_settle=2.0, t_avg=1.0):
    """Mean torques and sole forces of quiet stance under the balance controller,
    and the static inverse dynamics at the same configuration."""
    mj, m, d = atlas.mujoco, atlas.mj_model, atlas.mj_data
    mj.mj_resetData(m, d)
    d.qpos[:] = atlas.pin_to_mj_qpos(q_stand)
    mj.mj_forward(m, d)
    d.qpos[2] -= atlas.lowest_sole_z() + 0.001
    mj.mj_forward(m, d)
    ctl = DCMBalance(atlas, atlas.mj_to_pin(d.qpos))
    from atlas_control import contacts
    taus, fz, qs = [], [], []
    n_settle, n_avg = int(t_settle / m.opt.timestep), int(t_avg / m.opt.timestep)
    for i in range(n_settle + n_avg):
        mj.mj_forward(m, d)
        tau, _ = ctl.torques()
        d.ctrl[atlas.aid] = tau
        mj.mj_step(m, d)
        if i >= n_settle:
            taus.append(tau)
            con = contacts.mujoco_sole_contacts(atlas)
            fz.append([con["l"][0][2], con["r"][0][2]])
            qs.append(d.qpos.copy())
    tau_meas = np.mean(taus, axis=0)
    q = atlas.mj_to_pin(np.mean(qs, axis=0))
    q[3:7] /= np.linalg.norm(q[3:7])
    tau_id, w = dynamics.contact_inverse_dynamics(atlas, q, np.zeros(atlas.nv), np.zeros(atlas.nv),
                                                  ["l_sole", "r_sole"])
    return tau_meas, tau_id, np.mean(fz, axis=0), w, np.std(np.array(taus), axis=0)


# ---------------------------------------------------------------------- figures
def plot_crosscheck(E):
    import matplotlib.pyplot as plt
    fig, ax = plt.subplots(figsize=(7.2, 3.0))
    rows = [("mass matrix M(q)  [kg m$^2$]", E[:, 0], E[:, 1]),
            ("bias forces h(q, v)  [N, N m]", E[:, 2], E[:, 3]),
            ("centre of mass  [m]", E[:, 4], None),
            ("accelerations, ABA vs MuJoCo  [m/s$^2$, rad/s$^2$]", E[:, 5], E[:, 6])]
    rng = np.random.default_rng(1)
    for k, (name, e, ref) in enumerate(rows):
        y0 = len(rows) - 1 - k
        ax.plot(np.maximum(e, 1e-17), y0 + rng.uniform(-0.18, 0.18, len(e)), "o", ms=3,
                color=fs.BLUE, alpha=0.55)
        if ref is not None:
            ax.annotate(f"relative {np.max(e / ref):.0e}", xy=(np.max(e), y0), xytext=(8, 0),
                        textcoords="offset points", va="center", fontsize=8, color=fs.INK2)
    ax.set_xscale("log")
    ax.set_yticks(range(len(rows)))
    ax.set_yticklabels([r[0] for r in rows[::-1]])
    ax.grid(axis="y", visible=False)
    ax.set_xlim(1e-17, 1e-2)
    ax.set_xlabel(f"largest absolute difference over all entries, {len(E)} random states")
    fs.panel_label(ax, "Pinocchio (URDF) against MuJoCo (MJCF)")
    return fs.save(fig, "model_crosscheck.png")


def plot_stand_torque(names, tau_id, tau_meas, effort):
    import matplotlib.pyplot as plt
    order = [k for k, n in enumerate(names) if "_leg_" in n] + \
            [k for k, n in enumerate(names) if n.startswith("back") or n.startswith("neck")] + \
            [k for k, n in enumerate(names) if "_arm_" in n]
    fig, ax = plt.subplots(figsize=(7.2, 7.4))
    y = np.arange(len(order))[::-1]
    r_id = np.abs(tau_id[order]) / effort[order] * 100
    ax.barh(y, r_id, height=0.62, color=fs.BLUE)
    for yy, k, r in zip(y, order, r_id):
        ax.annotate(f"{abs(tau_id[k]):.1f} / {effort[k]:.0f} N m", xy=(r, yy),
                    xytext=(5, 0), textcoords="offset points", va="center", fontsize=7, color=fs.INK2)
    ax.set_yticks(y)
    ax.set_yticklabels([names[k] for k in order], fontsize=7.5)
    ax.set_xlim(0, 50)
    ax.set_xlabel("|torque| / effort limit  [%]")
    ax.grid(axis="y", visible=False)
    fs.panel_label(ax, "Static joint torques of quiet stance (both soles loaded equally)")
    return fs.save(fig, "model_stand_torque.png")


# ------------------------------------------------------------------------- main
def main():
    ensure_dirs()
    fs.apply()
    t0 = time.time()
    atlas = AtlasModel(timestep=0.001)
    pin = atlas.pin
    links, joints = tables(atlas)
    write_csv("model_links.csv", ["link", "mass_kg"], links)
    write_csv("model_joints.csv", ["joint", "lower_rad", "upper_rad", "effort_Nm", "velocity_rad_s",
                                   "armature_kg_m2", "damping_Nm_s"], joints)

    q, fam = stance(atlas)
    com = kinematics.com(atlas, q)
    soles = {s: kinematics.frame_placement(atlas, q, s).translation for s in ("l_sole", "r_sole")}
    pin.ccrba(atlas.model, atlas.data, q, np.zeros(atlas.nv))
    I_G = atlas.data.Ig.inertia.copy()
    ground = 0.5 * (soles["l_sole"][2] + soles["r_sole"][2])
    z_c = com[2] - ground
    legs = sum(mm for n, mm in links if "leg" in n or "foot" in n or "talus" in n
               or "uglut" in n or "lglut" in n or "uleg" in n or "lleg" in n)
    props = dict(
        mass_kg=atlas.mass, nq=atlas.nq, nv=atlas.nv, actuated_joints=len(atlas.joint_names),
        urdf_links_with_mass=len(links), leg_mass_kg=legs,
        stance=dict(com_m=com.tolist(), com_height_above_soles_m=z_c,
                    sole_centres_m={k: v.tolist() for k, v in soles.items()},
                    foot_separation_m=float(soles["l_sole"][1] - soles["r_sole"][1]),
                    sole_size_m=[2 * SOLE_HALF[0], 2 * SOLE_HALF[1]],
                    support_polygon_m=[2 * SOLE_HALF[0],
                                       float(soles["l_sole"][1] - soles["r_sole"][1]) + 2 * SOLE_HALF[1]],
                    centroidal_inertia_kg_m2=I_G.tolist(),
                    lipm_omega_per_s=float(np.sqrt(G / z_c)),
                    lipm_time_constant_s=float(np.sqrt(z_c / G))))
    print(f"mass {atlas.mass:.3f} kg, {len(links)} links with mass, nq {atlas.nq}, nv {atlas.nv}")
    print(f"stance CoM {np.round(com, 4)}, height above soles {z_c:.4f} m, "
          f"I_G diag {np.round(np.diag(I_G), 2)} kg m^2")

    E = cross_check(atlas, N_STATES)
    write_csv("model_crosscheck.csv", ["max_abs_dM", "max_abs_M", "max_abs_dh", "max_abs_h",
                                       "max_abs_dcom_m", "max_abs_dacc", "max_abs_acc"], E)
    cc = dict(n_states=N_STATES,
              M_max_abs=float(E[:, 0].max()), M_rel=float((E[:, 0] / E[:, 1]).max()),
              h_max_abs=float(E[:, 2].max()), h_rel=float((E[:, 2] / E[:, 3]).max()),
              com_max_abs_m=float(E[:, 4].max()),
              acc_max_abs=float(E[:, 5].max()), acc_rel=float((E[:, 5] / E[:, 6]).max()))
    print(f"cross-check over {N_STATES} states: M {cc['M_max_abs']:.2e} (rel {cc['M_rel']:.1e}), "
          f"h {cc['h_max_abs']:.2e} (rel {cc['h_rel']:.1e}), CoM {cc['com_max_abs_m']:.1e} m, "
          f"accel {cc['acc_max_abs']:.2e} (rel {cc['acc_rel']:.1e})")

    tau_meas, tau_id, fz, w, tau_std = quiet_stance(atlas, q)
    write_csv("model_stand_torque.csv", ["joint", "tau_inverse_dynamics_Nm", "tau_applied_Nm",
                                         "tau_applied_std_Nm", "effort_Nm"],
              [(n, tau_id[k], tau_meas[k], tau_std[k], atlas.effort[k])
               for k, n in enumerate(atlas.joint_names)])
    dif = np.abs(tau_meas - tau_id)
    ratio = np.abs(tau_id) / atlas.effort
    k_max = int(np.argmax(ratio))
    st = dict(fz_measured_N=fz.tolist(), fz_predicted_N=[float(w["l_sole"][2]), float(w["r_sole"][2])],
              tau_max_abs_difference_Nm=float(dif.max()),
              tau_max_abs_difference_joint=atlas.joint_names[int(np.argmax(dif))],
              tau_ratio_max=float(ratio.max()), tau_ratio_max_joint=atlas.joint_names[k_max])
    print(f"quiet stance: sole forces {fz.round(1)} N (predicted {w['l_sole'][2]:.1f} each); "
          f"applied vs inverse dynamics max |diff| {dif.max():.1e} N m "
          f"({st['tau_max_abs_difference_joint']}); highest load {ratio.max() * 100:.1f} % "
          f"({st['tau_ratio_max_joint']})")
    write_json("model_summary.json", dict(properties=props, cross_check=cc, quiet_stance=st))
    for f in (plot_crosscheck(E), plot_stand_torque(atlas.joint_names, tau_id, tau_meas, atlas.effort)):
        print("figure   ", rel(f))
    print(f"done in {time.time() - t0:.0f} s")


if __name__ == "__main__":
    main()
