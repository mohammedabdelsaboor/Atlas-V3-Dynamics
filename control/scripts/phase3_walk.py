#!/usr/bin/env python3
"""
Phase 3 milestone: Atlas walks ~0.3-0.5 m/s in MuJoCo and survives a push.

Outline (control loop):
  gait state machine (double/single support) from the Phase 2 footstep plan
  -> mpc.solve_mpc(...)      gives CoM/DCM reference for the horizon
  -> wbc.WholeBodyQP.solve() gives joint torques tracking CoM/swing-foot/torso
  -> write tau to mj_data.ctrl, mj_step, repeat (sim ~1 kHz, MPC ~50-100 Hz).
Push test: set mj_data.xfrc_applied on the pelvis for a few ms.

Run: python control/scripts/phase3_walk.py
"""


def main():
    raise NotImplementedError(
        "Phase 3 — implement mpc.py + wbc.py, then run the loop here. "
        "See docs/CONTROL_ROADMAP.md.")


if __name__ == "__main__":
    main()
