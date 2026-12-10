#!/usr/bin/env python3
"""
hello_pinocchio.py — sanity check that Pinocchio loads Atlas v3 and FK works.

Run (inside your venv):
    python control/scripts/hello_pinocchio.py

Expected: prints nq/nv, both foot positions, and the CoM. nq = nv + 1 because the
floating base uses a quaternion (7 pos coords) vs 6 velocity coords.
"""
import os
import numpy as np

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
URDF = os.path.join(REPO, "src", "atlas_description", "urdf", "atlas_v3.urdf")


def main():
    try:
        import pinocchio as pin
    except ImportError:
        raise SystemExit("pinocchio not installed. `pip install pin` in your venv.")

    # Floating base (free-flyer root) — the model is drc_skeleton rooted at pelvis.
    model = pin.buildModelFromUrdf(URDF, pin.JointModelFreeFlyer())
    data = model.createData()
    print(f"model: {model.name} | nq={model.nq} nv={model.nv} njoints={model.njoints}")

    q = pin.neutral(model)                 # zero pose, identity base
    pin.forwardKinematics(model, data, q)
    pin.updateFramePlacements(model, data)

    for foot in ("l_foot", "r_foot"):
        if model.existFrame(foot):
            p = data.oMf[model.getFrameId(foot)].translation
            print(f"  {foot}: {np.round(p, 3)}")
        else:
            print(f"  (frame '{foot}' not found — check link names)")

    com = pin.centerOfMass(model, data, q)
    print(f"  CoM: {np.round(com, 3)}")
    print("OK — Pinocchio can load Atlas and run forward kinematics.")


if __name__ == "__main__":
    main()
