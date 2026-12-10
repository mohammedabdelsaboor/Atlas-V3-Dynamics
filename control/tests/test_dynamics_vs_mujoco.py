"""
Phase 1 gate: Pinocchio dynamics must match MuJoCo.

Run: pytest control/tests/  (after implementing atlas_control.dynamics)

For random (q, v):
  * M_pin  ~= mujoco.mj_fullM(...)         (joint-space inertia)
  * bias_pin ~= mj_data.qfrc_bias          (C qd + g)
within tolerance, AFTER aligning conventions (quaternion order, joint order).
If these fail, fix conventions before trusting anything downstream.
"""
import numpy as np
import pytest

pin = pytest.importorskip("pinocchio")
mujoco = pytest.importorskip("mujoco")


@pytest.mark.skip(reason="implement atlas_control.dynamics first (Phase 1)")
def test_mass_matrix_matches_mujoco():
    raise NotImplementedError


@pytest.mark.skip(reason="implement atlas_control.dynamics first (Phase 1)")
def test_bias_matches_mujoco():
    raise NotImplementedError
