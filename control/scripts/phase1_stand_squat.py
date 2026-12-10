#!/usr/bin/env python3
"""
Phase 1 — Atlas stands, squats, and shifts its weight in MuJoCo, with a
Pinocchio-vs-MuJoCo dynamics cross-check.

The controller has three parts (all torque control; the actuators are direct
torque motors whose range is each joint's URDF effort limit):

  1. Gravity-compensated joint-space PD toward a reference posture q*(t):
         tau_j = Kp_j (q*_j - q_j) - Kd_j qd_j + g_j(q)
     where g(q) = MuJoCo's `qfrc_bias` restricted to the actuated DOFs. The
     feed-forward lets modest gains hold the ~150 kg robot's posture.

  2. An ANKLE-STRATEGY balance stabilizer. Joint PD alone cannot stabilise the
     *unactuated* floating base — any lean grows and the robot tips. So we feed
     the pelvis tilt (roll, pitch) and angular rate back into the ankle roll/
     pitch joints, which pushes the torso upright, like an inverted pendulum
     balancing at the ankle:
         tau_aky += Kp_bal * pitch + Kd_bal * w_y     (both feet)
         tau_akx += Kp_bal * roll  + Kd_bal * w_x

  3. A posture scheduler q*(t) that holds the stand pose, then squats, then
     sways, so you can watch the balance controller reject the disturbance.

Model requirements (built by make_mjcf.py): flat box foot soles, feet-only
ground collision, and joint armature + damping for numerical stability.

Run:
    python control/scripts/phase1_stand_squat.py          # headless, prints a verdict
    python control/scripts/phase1_stand_squat.py --view   # watch it in the viewer
"""
import os
import sys
import numpy as np

sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), "..")))
from atlas_control import AtlasModel  # noqa: E402
from atlas_control.model import quat_mj_to_pin  # noqa: E402


# --- per-joint posture PD gains ---------------------------------------------
# Legs and torso carry the load (stiff); arms hold a pose (soft); the neck has a
# tiny 5 N·m actuator so its gain must stay small.  (Kp [N·m/rad], Kd factor.)
def gains_for(name):
    if "leg" in name:
        return 800.0
    if "back" in name:
        return 400.0
    if "neck" in name:
        return 10.0
    return 150.0


# Ankle-strategy balance gains (pelvis tilt -> ankle torque).
KP_BAL = 1200.0
KD_BAL = 300.0


def main():
    view = "--view" in sys.argv
    atlas = AtlasModel(with_mujoco=True)
    if not atlas.mj:
        raise SystemExit("MuJoCo model not built. Run: python control/models/make_mjcf.py")
    mj = atlas.mujoco
    m, d = atlas.mj_model, atlas.mj_data

    # --- index maps: actuated joint name -> qpos addr, dof addr, actuator id ---
    jinfo = {}
    for jid in range(m.njnt):
        if m.jnt_type[jid] == mj.mjtJoint.mjJNT_FREE:
            continue
        nm = mj.mj_id2name(m, mj.mjtObj.mjOBJ_JOINT, jid)
        jinfo[nm] = {"qadr": int(m.jnt_qposadr[jid]), "vadr": int(m.jnt_dofadr[jid])}
    for a in range(m.nu):
        nm = mj.mj_id2name(m, mj.mjtObj.mjOBJ_JOINT, m.actuator_trnid[a, 0])
        jinfo[nm]["aid"] = a
    names = list(jinfo.keys())
    idx = {n: k for k, n in enumerate(names)}
    qadr = np.array([jinfo[n]["qadr"] for n in names])
    vadr = np.array([jinfo[n]["vadr"] for n in names])
    aid = np.array([jinfo[n]["aid"] for n in names])
    ctrl_lo = m.actuator_ctrlrange[aid, 0]
    ctrl_hi = m.actuator_ctrlrange[aid, 1]

    Kp = np.array([gains_for(n) for n in names])
    Kd = 2.0 * np.sqrt(Kp) * 0.6          # ~0.6 of critical damping

    # --- reference posture = 'stand' keyframe ---------------------------------
    key = mj.mj_name2id(m, mj.mjtObj.mjOBJ_KEY, "stand")
    if key < 0:
        raise SystemExit("model has no 'stand' keyframe; rebuild make_mjcf.py")
    mj.mj_resetDataKeyframe(m, d, key)
    q_stand = d.qpos[qadr].copy()

    # Seat the feet on the ground: drop the base so the soles just touch.
    mj.mj_forward(m, d)
    ground_gid = mj.mj_name2id(m, mj.mjtObj.mjOBJ_GEOM, "ground")
    sole_gids = [g for g in range(m.ngeom)
                 if (mj.mj_id2name(m, mj.mjtObj.mjOBJ_GEOM, g) or "").endswith("_sole")]
    d.qpos[2] -= lowest_point_z(m, d, sole_gids) + 0.001     # 1 mm penetration
    mj.mj_forward(m, d)
    base_z0 = float(d.qpos[2])

    # --- one-time Pinocchio vs MuJoCo dynamics cross-check --------------------
    cross_check(atlas, m, d)

    # --- posture schedule q*(t) ----------------------------------------------
    dt = m.opt.timestep
    T = 12.0
    squat_amp, sway_amp, sway_period = 0.30, 0.05, 4.0

    def targets(t):
        q = q_stand.copy()
        if 2.0 <= t < 8.0:                     # squat down and back up
            s = 0.5 * (1.0 - np.cos(2 * np.pi * (t - 2.0) / 6.0))
            for side in ("l", "r"):
                q[idx[f"{side}_leg_hpy"]] += -squat_amp * s
                q[idx[f"{side}_leg_kny"]] += 2 * squat_amp * s
                q[idx[f"{side}_leg_aky"]] += -squat_amp * s
        if 8.0 <= t < 12.0:                    # gentle lateral weight shift
            r = sway_amp * np.sin(2 * np.pi * (t - 8.0) / sway_period)
            for side in ("l", "r"):
                q[idx[f"{side}_leg_hpx"]] += r
        return q

    def controller():
        q, qd = d.qpos[qadr], d.qvel[vadr]
        tau = Kp * (targets(d.time) - q) - Kd * qd + d.qfrc_bias[vadr]
        roll, pitch = base_roll_pitch(d.qpos[3:7])
        wx, wy = d.qvel[3], d.qvel[4]          # base angular velocity (x, y)
        for side in ("l", "r"):
            tau[idx[f"{side}_leg_aky"]] += KP_BAL * pitch + KD_BAL * wy
            tau[idx[f"{side}_leg_akx"]] += KP_BAL * roll + KD_BAL * wx
        d.ctrl[aid] = np.clip(tau, ctrl_lo, ctrl_hi)

    print(f"\n[phase1] feet seated; base z={base_z0:.3f} m; running {T:.0f}s\n")
    print(f"{'t':>5} {'pelvis_z':>9} {'tilt°':>6} {'com_x':>7} {'com_y':>7} "
          f"{'Lfoot_N':>8} {'Rfoot_N':>8}")

    log_every = int(0.5 / dt)
    min_z, max_tilt = base_z0, 0.0

    def do_step():
        nonlocal min_z, max_tilt
        controller()
        mj.mj_step(m, d)
        min_z = min(min_z, float(d.qpos[2]))
        r, p = base_roll_pitch(d.qpos[3:7])
        max_tilt = max(max_tilt, np.degrees(np.hypot(r, p)))

    if view:
        import mujoco.viewer
        with mujoco.viewer.launch_passive(m, d) as viewer:
            i = 0
            while viewer.is_running() and d.time < T:
                do_step()
                if i % log_every == 0:
                    log_row(m, d, mj, sole_gids, ground_gid)
                i += 1
                viewer.sync()
    else:
        for i in range(int(T / dt)):
            do_step()
            if i % log_every == 0:
                log_row(m, d, mj, sole_gids, ground_gid)

    pelvis_z = float(d.qpos[2])
    r, p = base_roll_pitch(d.qpos[3:7])
    ok = pelvis_z > 0.7 and abs(np.degrees(p)) < 25 and np.isfinite(d.qpos).all()
    print("\n[verdict]")
    print(f"  final pelvis z = {pelvis_z:.3f} m (min {min_z:.3f}); "
          f"final tilt = {np.degrees(np.hypot(r,p)):.1f}° (max {max_tilt:.1f}°)")
    print("  PASS — Atlas stood, squatted and swayed without falling."
          if ok else "  FAIL — the robot lost its balance.")


# ---------------------------------------------------------------------------
def base_roll_pitch(quat_wxyz):
    w, x, y, z = quat_wxyz
    roll = np.arctan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
    pitch = np.arcsin(np.clip(2 * (w * y - z * x), -1.0, 1.0))
    return roll, pitch


def lowest_point_z(m, d, gids):
    """World-frame minimum z over the AABB corners of the given geoms."""
    zmin = np.inf
    for g in gids:
        c, h = m.geom_aabb[g, 0:3], m.geom_aabb[g, 3:6]
        R, p = d.geom_xmat[g].reshape(3, 3), d.geom_xpos[g]
        for sx in (-1, 1):
            for sy in (-1, 1):
                for sz in (-1, 1):
                    corner = c + np.array([sx, sy, sz]) * h
                    zmin = min(zmin, float(p[2] + (R @ corner)[2]))
    return zmin


def contact_normal(m, d, mj, sole_gids, ground_gid):
    """(left_N, right_N): total vertical contact force under each foot sole."""
    forces, f6 = {"l": 0.0, "r": 0.0}, np.zeros(6)
    for c in range(d.ncon):
        con = d.contact[c]
        if ground_gid not in (con.geom1, con.geom2):
            continue
        other = con.geom1 if con.geom2 == ground_gid else con.geom2
        if other not in sole_gids:
            continue
        mj.mj_contactForce(m, d, c, f6)
        n_world = con.frame.reshape(3, 3)[0]
        gname = mj.mj_id2name(m, mj.mjtObj.mjOBJ_GEOM, other) or ""
        forces["l" if gname.startswith("l") else "r"] += abs(f6[0] * n_world[2])
    return forces["l"], forces["r"]


def log_row(m, d, mj, sole_gids, ground_gid):
    com = d.subtree_com[0]
    r, p = base_roll_pitch(d.qpos[3:7])
    lN, rN = contact_normal(m, d, mj, sole_gids, ground_gid)
    print(f"{d.time:5.1f} {d.qpos[2]:9.3f} {np.degrees(np.hypot(r,p)):6.1f} "
          f"{com[0]:7.3f} {com[1]:7.3f} {lN:8.1f} {rN:8.1f}")


def cross_check(atlas, m, d):
    """Compare MuJoCo and Pinocchio on frame-independent quantities at the
    current state: total mass, CoM position, and joint-space gravity torque."""
    pin = atlas.pin
    q = np.zeros(atlas.nq)
    q[0:3] = d.qpos[0:3]
    q[3:7] = quat_mj_to_pin(d.qpos[3:7])
    q[7:] = d.qpos[7:]
    pin.forwardKinematics(atlas.model, atlas.data, q)
    com_pin = pin.centerOfMass(atlas.model, atlas.data, q)
    mass_pin = pin.computeTotalMass(atlas.model)
    g_pin = pin.computeGeneralizedGravity(atlas.model, atlas.data, q)

    mass_mj = float(sum(m.body_mass))
    com_mj = np.array(d.subtree_com[0])
    g_mj = d.qfrc_bias.copy()           # at rest this is the gravity term

    print("[cross-check] MuJoCo vs Pinocchio at the stand pose")
    print(f"  total mass   : {mass_mj:8.3f} vs {mass_pin:8.3f} kg "
          f"(|dif|={abs(mass_mj-mass_pin):.2e})")
    print(f"  CoM position : max|dif| = {np.max(np.abs(com_mj-com_pin)):.2e} m")
    dif = np.max(np.abs(g_mj[6:] - g_pin[6:]))
    print(f"  joint gravity: max|dif| = {dif:.2e} N·m  "
          f"({'MATCH' if dif < 1e-3 else 'CHECK axes/order'})")


if __name__ == "__main__":
    main()
