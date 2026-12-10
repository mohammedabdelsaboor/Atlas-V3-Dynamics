#!/usr/bin/env python3
"""
Phase 1 milestone: Atlas stands, squats and shifts weight in MuJoCo, and the
Pinocchio dynamics match MuJoCo.

Outline (implement the atlas_control stubs, then wire them here):
  1. atlas = AtlasModel()
  2. find a standing posture (IK or a hand-tuned stand pose).
  3. ik.squat_trajectory(...) -> stream q to MuJoCo (position targets) and watch.
  4. print the Pinocchio-vs-MuJoCo M(q)/bias comparison (see tests/).
  5. contacts.static_contact_forces(...) -> confirm forces stay in the cones.

Run: python control/scripts/phase1_stand_squat.py
"""
from atlas_control import AtlasModel  # noqa: F401


def main():
    raise NotImplementedError(
        "Phase 1 — implement kinematics/dynamics/ik/contacts, then assemble here. "
        "See docs/CONTROL_ROADMAP.md.")


if __name__ == "__main__":
    main()
