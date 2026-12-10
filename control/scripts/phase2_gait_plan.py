#!/usr/bin/env python3
"""
Phase 2 milestone: a smooth CoM + footstep plan, plotted with ZMP and DCM.

Outline:
  1. define a footstep list (positions + timings).
  2. lipm.zmp_reference(...) -> lipm.preview_com(...) -> CoM trajectory.
  3. lipm.dcm(...) -> DCM trajectory; add a capture-point step for a push.
  4. plot CoM, ZMP reference, realized ZMP and DCM together (matplotlib).

Run: python control/scripts/phase2_gait_plan.py
"""


def main():
    raise NotImplementedError(
        "Phase 2 — implement atlas_control/lipm.py, then plot here. "
        "See docs/CONTROL_ROADMAP.md.")


if __name__ == "__main__":
    main()
