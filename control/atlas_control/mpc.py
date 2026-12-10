"""
mpc.py — Phase 3: linear MPC on the LIPM, solved as a QP.

Replace preview control with a receding-horizon QP that, each tick, minimizes
CoM/ZMP tracking + control effort subject to:
  * LIPM dynamics over the horizon,
  * ZMP staying inside the (moving) support polygon,
  * CoM continuity with the current state.
Decision variables: future ZMP (or CoM jerk) over the horizon. Solve with
qpsolvers/osqp; apply the first input, re-solve next tick.
"""
import numpy as np


def build_qp(state, zmp_ref, support_bounds, z_c, dt, horizon, weights):
    """Assemble (P, q, G, h, A, b) for the LIPM tracking QP. -> tuple"""
    raise NotImplementedError("Phase 3: assemble LIPM MPC QP")


def solve_mpc(state, zmp_ref, support_bounds, z_c, dt, horizon, weights):
    """Solve one MPC step -> CoM/DCM reference for the current horizon."""
    raise NotImplementedError("Phase 3: qpsolvers.solve_qp")
