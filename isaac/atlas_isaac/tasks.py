"""The experiments of experiments/ run over an Engine (see engines.py).

Each task rebuilds its controller exactly as the original MuJoCo experiment does,
runs the closed loop through the engine, and compares the result with the
summary the original experiment wrote to results/data:

    pose   position drives hold the stand posture        (m g / 2 per foot)
    push   critical push impulse under DCMBalance        (balance_summary.json)
    jump   vertical jump under JumpController            (jump_summary.json)
    walk   8-step walk under the whole-body QP           (walk_summary.json)

The controllers read the state from the MuJoCo mirror (engines.Mirror); the
contact forces they need come from the engine. Only the physics differs between
engines, so with MujocoEngine the numbers must match the published ones, and with
IsaacEngine the differences measure PhysX against MuJoCo.
"""
import json
import os
import sys
import time

import numpy as np

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
sys.path.insert(0, os.path.join(REPO, "experiments"))
sys.path.insert(0, os.path.join(REPO, "control"))

from common import DATA, write_csv, write_json          # noqa: E402  (also adds control/)
from atlas_control import AtlasModel, contacts, kinematics   # noqa: E402
from atlas_control.model import GRAVITY as G, roll_pitch     # noqa: E402

from .engines import Mirror                               # noqa: E402

TASKS = ("pose", "push", "jump", "walk")


def published(name):
    with open(os.path.join(DATA, name)) as f:
        return json.load(f)


def compare(rows):
    """rows: [(name, engine value, published value, unit)] -> list of dicts."""
    out = []
    for name, val, ref, unit in rows:
        val, ref = float(val), float(ref)
        out.append(dict(quantity=name, unit=unit, engine=val, published_mujoco=ref,
                        difference=val - ref))
    return out


def print_table(title, table):
    print(f"\n{title}", flush=True)
    for r in table:
        print(f"  {r['quantity']:34s} {r['engine']:12.4f} {r['published_mujoco']:12.4f} "
              f"{r['difference']:+11.4f} {r['unit']}", flush=True)


def place_on_ground(atlas, qpos):
    """qpos lowered so the lowest sole corner is 1 mm below the ground (as the experiments)."""
    m, d = atlas.mj_model, atlas.mj_data
    d.qpos[:] = qpos
    atlas.mujoco.mj_forward(m, d)
    d.qpos[2] -= atlas.lowest_sole_z() + 0.001
    atlas.mujoco.mj_forward(m, d)
    return d.qpos.copy()


def fallen(atlas, c, c_ref_z, tilt_max=0.5, drop=0.15):
    return c[2] < c_ref_z - drop or np.hypot(*roll_pitch(atlas.mj_data.qpos[3:7])) > tilt_max


# ------------------------------------------------------------------------- pose
def task_pose(engine, t_hold=3.0, gain_scale=4.0):
    """Stand posture held by joint position drives only (no balance controller).

    The drives are the joint_gains of the controllers scaled by gain_scale, with
    critical damping kd = 2 sqrt(kp). Checks: the robot stays up, the ground carries
    the weight, the load splits evenly between the feet."""
    from atlas_control.jump import joint_gains
    a = AtlasModel(timestep=engine.dt)
    mirror = Mirror(a)
    d = a.reset_stand()
    q_ref = d.qpos[a.qadr].copy()
    engine.reset(d.qpos.copy())
    kp = gain_scale * joint_gains(a.joint_names)[0]
    engine.set_position_mode(kp, 2.0 * np.sqrt(kp))
    engine.set_position_targets(q_ref)
    c0 = d.subtree_com[1].copy()
    n = int(round(t_hold / engine.dt))
    fz, fell = [], False
    for k in range(n):
        engine.apply(np.zeros(len(q_ref)))
        engine.step()
        con = engine.sole_contacts()
        qpos, qvel = engine.state()
        mirror.sync(qpos, qvel, engine.time)
        fz.append([con["l"][0][2], con["r"][0][2]])
        if fallen(a, d.subtree_com[1], c0[2]):
            fell = True
            break
    engine.set_torque_mode()
    fz = np.array(fz)
    last = fz[-int(0.5 / engine.dt):]
    mg = a.mass * G
    qj = d.qpos[a.qadr]
    res = dict(task="pose", engine=engine.name, t_hold_s=t_hold, gain_scale=gain_scale, fell=fell,
               weight_N=mg, fz_left_N=float(last[:, 0].mean()), fz_right_N=float(last[:, 1].mean()),
               fz_total_over_mg=float(last.sum(1).mean() / mg),
               joint_error_max_rad=float(np.max(np.abs(qj - q_ref))),
               com_shift_m=(d.subtree_com[1] - c0).tolist(),
               tilt_rad=float(np.hypot(*roll_pitch(d.qpos[3:7]))))
    half = 0.5 * mg
    res["comparison"] = compare([("left sole normal force", res["fz_left_N"], half, "N"),
                                 ("right sole normal force", res["fz_right_N"], half, "N"),
                                 ("total normal force / mg", res["fz_total_over_mg"], 1.0, "-")])
    res["passed"] = (not fell) and abs(res["fz_total_over_mg"] - 1) < 0.01
    return res


# ------------------------------------------------------------------------- push
class PushEnv:
    """balance_push.Env over an engine."""

    def __init__(self, engine):
        import balance_push as bp
        from atlas_control.balance import DCMBalance
        from atlas_control.jump import PostureFamily
        self.bp, self.e = bp, engine
        a = AtlasModel(timestep=engine.dt)
        d = a.reset_stand()
        q0 = a.mj_to_pin(d.qpos)
        fam = PostureFamily(a, q0)
        q_stand = fam.q(kinematics.com(a, q0)[2])
        qpos = place_on_ground(a, a.pin_to_mj_qpos(q_stand))
        self.a, self.mirror = a, Mirror(a)
        engine.set_torque_mode()
        engine.reset(qpos)
        self.ctl = DCMBalance(a, a.mj_to_pin(qpos), k=bp.K_DCM, margin=bp.MARGIN)
        self.sync()
        for _ in range(int(1.5 / engine.dt)):
            self.step(np.zeros(3))
        self.settled = engine.save()
        self.c_z0 = float(self.sync()[2])

    def sync(self):
        qpos, qvel = self.e.state()
        self.mirror.sync(qpos, qvel, self.e.time)
        return self.a.mj_data.subtree_com[1].copy()

    def step(self, F):
        c = self.sync()
        tau, info = self.ctl.torques()
        self.e.apply(tau, push=(F, c) if np.any(F) else None)
        self.e.step()
        return tau, info

    def trial(self, J, direction):
        bp, e, a, ctl = self.bp, self.e, self.a, self.ctl
        e.restore(self.settled)
        F = np.array([direction * J / bp.T_PUSH, 0.0, 0.0])
        n_push = int(round(bp.T_PUSH / e.dt))
        fell = False
        for i in range(bp.N_PRE + int(round(bp.T_AFTER / e.dt))):
            self.step(F if bp.N_PRE <= i < bp.N_PRE + n_push else np.zeros(3))
            c = self.sync()
            if abs(c[0] - ctl.c_ref[0]) > 0.3 or fallen(a, c, self.c_z0):
                fell = True
                break
        err = float(self.sync()[0] - ctl.c_ref[0])
        return (not fell) and abs(err) < 0.02


def task_push(engine, tol=0.1):
    from atlas_control.balance import critical_impulse
    env = PushEnv(engine)
    meas = {name: critical_impulse(lambda J, s=s: env.trial(J, s), lo=20.0, hi=100.0, tol=tol)
            for name, s in (("forward", 1), ("backward", -1))}
    ref = published("balance_summary.json")["measured_critical_impulse_N_s"]
    res = dict(task="push", engine=engine.name, push_duration_s=env.bp.T_PUSH, tolerance_N_s=tol,
               critical_impulse_N_s=meas)
    res["comparison"] = compare([(f"critical impulse {k}", meas[k], ref[k], "N s") for k in meas])
    return res


# ------------------------------------------------------------------------- jump
def task_jump(engine, t_end=None):
    """jump_experiment.simulate with the physics in the engine."""
    import jump_experiment as je
    from atlas_control import jump
    a, q_stand, fam, tm = je.build(engine.dt)
    thrust, _ = je.design(a, fam, tm)
    flight = je.flight_schedule(a, fam, thrust)
    mirror, d = Mirror(a), a.mj_data
    z_stand = kinematics.com(a, q_stand)[2]
    engine.set_torque_mode()
    engine.reset(place_on_ground(a, a.pin_to_mj_qpos(fam.q(z_stand))))
    ctl = jump.JumpController(a, fam, tm, thrust, z_stand, flight)
    sole_x = {s[0]: fam.soles[s].translation[0] for s in fam.soles}
    jidx = [a.idx[j] for j in je.LOG_JOINTS]
    t_end = je.T_SIM if t_end is None else t_end
    rows, qlog = [], []
    for _ in range(int(round(t_end / engine.dt))):
        t = engine.time
        qpos, qvel = engine.state()
        mirror.sync(qpos, qvel, t)
        com, comv = d.subtree_com[1].copy(), d.subtree_linvel[1].copy()
        con = engine.sole_contacts()         # force sensor: the current contact forces
        fz = con["l"][0][2] + con["r"][0][2]
        ctl.update(t, fz)
        tau, ref = ctl.torques(t)
        roll, pitch = roll_pitch(qpos[3:7])
        state = [t, je.PHASES.index(ctl.phase), *com, *comv, *d.subtree_angmom[1], fz]
        sole_z = a.lowest_sole_z()
        qlog.append(qpos)
        engine.apply(tau)
        engine.step()
        con = engine.sole_contacts()         # forces of the step just taken
        cop = [con[s][1][0] - sole_x[s] if con[s][1] is not None else np.nan for s in "lr"]
        rows.append(state + [con["l"][0][2] + con["r"][0][2], con["l"][0][2], con["r"][0][2], *cop, roll, pitch, *ref,
                             *tau[jidx], float(np.max(np.abs(tau) / a.effort)), sole_z])
        if com[2] < 0.5:
            break
    cols = (["t", "phase", "com_x", "com_y", "com_z", "vcom_x", "vcom_y", "vcom_z",
             "L_x", "L_y", "L_z", "fz_sensor", "fz", "fz_l", "fz_r", "cop_x_l", "cop_x_r",
             "roll", "pitch", "z_ref", "zd_ref", "zdd_ref"] + [f"tau_{j}" for j in je.LOG_JOINTS]
            + ["tau_ratio_max", "sole_z_min"])
    log = {c: np.array([r[i] for r in rows], float) for i, c in enumerate(cols)}
    res = dict(task="jump", engine=engine.name, events=list(ctl.events))
    if "landed" not in ctl.events:
        res["completed"] = False
        return res, cols, rows, np.array(qlog)
    summary, _ = je.analyse(a, log, ctl, thrust, flight, engine.dt)
    s, ref = summary["measured"], published("jump_summary.json")["measured"]
    res.update(completed=True, measured=s)
    keys = [("v_liftoff_m_s", "lift-off speed", "m/s"), ("z_liftoff_m", "lift-off CoM height", "m"),
            ("z_apex_m", "apex CoM height", "m"), ("flight_time_s", "flight time", "s"),
            ("impulse_N_s", "push impulse", "N s"), ("push_z_error_rms_mm", "push tracking rms", "mm"),
            ("peak_force_landing_over_mg", "landing peak force / mg", "-"),
            ("landing_z_error_max_mm", "landing tracking max", "mm")]
    res["comparison"] = compare([(n, s[k], ref[k], u) for k, n, u in keys])
    return res, cols, rows, np.array(qlog)


# ------------------------------------------------------------------------- walk
def task_walk(engine):
    """walk_mujoco.Walk.run with the physics in the engine (no push study)."""
    import walk_mujoco as wm
    w = wm.Walk()
    w.reset()                                # mirror in the first posture, controller built
    a, d, ctl = w.a, w.a.mj_data, w.ctl
    mirror = Mirror(a)
    engine.set_torque_mode()
    engine.reset(d.qpos.copy())
    rows, qlog = [], []
    fell = False
    zero = np.zeros(3)
    for _ in range(int(round(w.t_end / engine.dt))):
        t = engine.time
        qpos, qvel = engine.state()
        mirror.sync(qpos, qvel, t)
        q, v = a.mj_to_pin(qpos, qvel)
        con = engine.sole_contacts()
        tau, info = ctl.torques(t, q, v, {"l_sole": con["l"][0][2], "r_sole": con["r"][0][2]})
        qlog.append(qpos)
        rows.append(w.sample(t, info, con, tau, zero))
        engine.apply(tau)
        engine.step()
        c = d.subtree_com[1]
        if c[2] < info["com_ref"][2] - 0.15 or np.hypot(*roll_pitch(qpos[3:7])) > 0.5 or \
                np.linalg.norm(c[:2] - info["com_ref"][:2]) > 0.25:
            fell = True
            break
    lg = {k: np.array([r[j] for r in rows]) for j, k in enumerate(wm.LOG_COLS)}
    res = dict(task="walk", engine=engine.name, completed=not fell, t_end_s=float(lg["t"][-1]))
    if fell:
        return res, lg, np.array(qlog)
    s, _ = wm.analyse(w, lg)
    ref = published("walk_summary.json")
    res["measured"] = s
    rows_c = [("touchdowns", s["touchdowns"], ref["touchdowns"], "-")]
    rows_c += [(f"CoM error max {ax}", s["com_err_max_mm"][i], ref["com_err_max_mm"][i], "mm")
               for i, ax in enumerate("xyz")]
    rows_c += [("ZMP vs reference rms", s["zmp_vs_reference_rms_mm"], ref["zmp_vs_reference_rms_mm"], "mm"),
               ("ZMP vs plan multibody rms", s["zmp_vs_plan_multibody_rms_mm"],
                ref["zmp_vs_plan_multibody_rms_mm"], "mm"),
               ("swing foot error max l", s["swing"]["l"] * 1000, ref["swing"]["l"] * 1000, "mm"),
               ("swing foot error max r", s["swing"]["r"] * 1000, ref["swing"]["r"] * 1000, "mm"),
               ("stance slip speed max", s["stance_slip_speed_max_mm_s"], ref["stance_slip_speed_max_mm_s"], "mm/s"),
               ("peak torque / limit", s["tau_ratio_max"], ref["tau_ratio_max"], "-"),
               ("final CoM x", s["final_com_xy_m"][0], ref["final_com_xy_m"][0], "m")]
    res["comparison"] = compare(rows_c)
    return res, lg, np.array(qlog)


# ---------------------------------------------------------------------- driver
def run(engine, tasks, prefix=None, write_logs=None):
    """Run the tasks; write results/data/<prefix>_<task>.json (and logs for Isaac)."""
    prefix = prefix or f"engine_{engine.name}"
    write_logs = engine.name != "mujoco" if write_logs is None else write_logs
    out = {}
    for task in tasks:
        t0 = time.time()
        print(f"\n[{engine.name}] {task} ...", flush=True)
        if task == "pose":
            res = task_pose(engine)
        elif task == "push":
            res = task_push(engine)
        elif task == "jump":
            res, cols, rows, _ = task_jump(engine)
            if write_logs:
                write_csv(f"{prefix}_jump_log.csv", cols, rows)
        elif task == "walk":
            res, lg, _ = task_walk(engine)
            if write_logs:
                import walk_mujoco as wm
                write_csv(f"{prefix}_walk_log.csv", wm.LOG_COLS,
                          np.column_stack([lg[c] for c in wm.LOG_COLS])[::5])
        else:
            raise ValueError(task)
        res["wall_time_s"] = round(time.time() - t0, 1)
        res["dt_s"] = engine.dt
        write_json(f"{prefix}_{task}.json", _plain(res))
        if "comparison" in res:
            print_table(f"{task}: {engine.name} vs published MuJoCo ({res['wall_time_s']:.0f} s)",
                        res["comparison"])
        else:
            print(f"{task}: did not complete ({res})", flush=True)
        out[task] = res
    return out


def _plain(x):
    if isinstance(x, dict):
        return {k: _plain(v) for k, v in x.items()}
    if isinstance(x, (list, tuple)):
        return [_plain(v) for v in x]
    if isinstance(x, np.ndarray):
        return _plain(x.tolist())
    if isinstance(x, (np.floating, np.integer, np.bool_)):
        return x.item()
    return x
