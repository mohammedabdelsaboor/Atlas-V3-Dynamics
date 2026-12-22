"""Pinocchio (from the ROS URDF) against MuJoCo (from the generated MJCF).

The two engines use different base-velocity coordinates: MuJoCo's free joint
stores the linear velocity in world axes, Pinocchio in body axes. With
v_mj = T(q) v_pin, T = diag(R, I, I), accelerations pick up a term from the
rotating frame, a_mj = T a_pin + T' v_pin with T' v_pin = [R (w x v); 0], so

    M_pin = T^T M_mj T,        h_pin = T^T (h_mj + M_mj T' v_pin).

The MJCF stores inertias to about seven significant digits, hence the 1e-5
tolerance. Run from control/:  ~/atlas-venv/bin/python -m pytest
"""
import os
import sys

import numpy as np
import pytest

pin = pytest.importorskip("pinocchio")
mujoco = pytest.importorskip("mujoco")

sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), "..")))
from atlas_control import AtlasModel  # noqa: E402
from atlas_control import contacts, dynamics, ik, kinematics, lipm  # noqa: E402
from atlas_control.model import quat_to_rot  # noqa: E402


@pytest.fixture(scope="module")
def atlas():
    return AtlasModel(with_mujoco=True)


def random_state(atlas, rng):
    m = atlas.mj_model
    qpos = np.zeros(m.nq)
    qpos[0:3] = rng.uniform(-1, 1, 3)
    quat = rng.normal(size=4)
    qpos[3:7] = quat / np.linalg.norm(quat)
    qpos[atlas.qadr] = rng.uniform(atlas.lower, atlas.upper)
    qvel = rng.normal(scale=0.5, size=m.nv)
    return qpos, qvel


def velocity_map(atlas, qpos):
    T = np.eye(atlas.nv)
    T[0:3, 0:3] = quat_to_rot(qpos[3:7])
    return T


def full_inertia(atlas):
    m, d = atlas.mj_model, atlas.mj_data
    M = np.zeros((m.nv, m.nv))
    try:
        atlas.mujoco.mj_fullM(m, d, M)          # MuJoCo >= 4
    except TypeError:
        atlas.mujoco.mj_fullM(m, M, d.qM)       # MuJoCo 3.x
    return M


def test_joint_order_matches(atlas):
    names = [atlas.mujoco.mj_id2name(atlas.mj_model, atlas.mujoco.mjtObj.mjOBJ_JOINT, j)
             for j in range(1, atlas.mj_model.njnt)]
    assert names == atlas.joint_names


def test_mass_matrix_matches_mujoco(atlas):
    rng = np.random.default_rng(0)
    m, d = atlas.mj_model, atlas.mj_data
    for _ in range(5):
        d.qpos[:], d.qvel[:] = random_state(atlas, rng)
        atlas.mujoco.mj_forward(m, d)
        T = velocity_map(atlas, d.qpos)
        M_pin = dynamics.mass_matrix(atlas, atlas.mj_to_pin(d.qpos))
        assert np.allclose(M_pin, T.T @ full_inertia(atlas) @ T, atol=1e-5)


def test_bias_matches_mujoco(atlas):
    rng = np.random.default_rng(1)
    m, d = atlas.mj_model, atlas.mj_data
    for _ in range(5):
        d.qpos[:], d.qvel[:] = random_state(atlas, rng)
        atlas.mujoco.mj_forward(m, d)
        T = velocity_map(atlas, d.qpos)
        q, v = atlas.mj_to_pin(d.qpos, d.qvel)
        Tdot_v = np.zeros(atlas.nv)
        Tdot_v[0:3] = T[0:3, 0:3] @ np.cross(v[3:6], v[0:3])
        h_mj = T.T @ (d.qfrc_bias + full_inertia(atlas) @ Tdot_v)
        assert np.allclose(dynamics.bias(atlas, q, v), h_mj, atol=1e-5)


def test_com_matches_mujoco(atlas):
    d = atlas.reset_stand()
    q = atlas.mj_to_pin(d.qpos)
    assert np.allclose(kinematics.com(atlas, q), d.subtree_com[1], atol=1e-10)
    assert abs(atlas.mass - float(atlas.mj_model.body_subtreemass[1])) < 1e-9


def test_static_contact_wrenches_balance_gravity(atlas):
    d = atlas.reset_stand()
    q = atlas.mj_to_pin(d.qpos)
    tau, w = dynamics.contact_inverse_dynamics(
        atlas, q, np.zeros(atlas.nv), np.zeros(atlas.nv), ["l_sole", "r_sole"])
    fz = w["l_sole"][2] + w["r_sole"][2]
    assert abs(fz - atlas.mass * 9.81) < 1e-6
    assert abs(w["l_sole"][2] - w["r_sole"][2]) < 1e-3 * fz      # symmetric stance
    assert np.all(np.abs(tau) <= atlas.effort)                    # stand is feasible


def test_ik_reaches_com_target(atlas):
    d = atlas.reset_stand()
    q0 = atlas.mj_to_pin(d.qpos)
    soles = {s: kinematics.frame_placement(atlas, q0, s) for s in ("l_sole", "r_sole")}
    target = kinematics.com(atlas, q0) + np.array([0.02, 0.0, -0.05])
    q, res = ik.solve_com(atlas, q0, target, soles)
    assert res < 1e-8
    assert np.allclose(kinematics.com(atlas, q), target, atol=1e-8)


def test_support_polygon_and_margin():
    hull = contacts.convex_hull([[0, 0], [1, 0], [1, 1], [0, 1], [0.5, 0.5]])
    assert len(hull) == 4
    assert abs(contacts.polygon_margin([0.5, 0.5], hull) - 0.5) < 1e-12
    assert abs(contacts.polygon_margin([1.5, 0.5], hull) + 0.5) < 1e-12


def test_preview_control_tracks_zmp():
    t, px, _ = lipm.zmp_reference([(0, 0), (0.2, 0), (0.4, 0)], 0.6, 0.2, 0.01)
    x, xd, xdd, p = lipm.preview_control(px, 0.85, 0.01, 160)
    assert np.max(np.abs(p - px)) < 0.01                       # within 1 cm
    assert abs(p[-1] - px[-1]) < 1e-4
    assert np.allclose(p, x - 0.85 / 9.81 * xdd)                # cart-table output
