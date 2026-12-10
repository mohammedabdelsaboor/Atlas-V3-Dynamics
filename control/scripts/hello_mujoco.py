#!/usr/bin/env python3
"""
hello_mujoco.py — sanity check that MuJoCo loads the Atlas MJCF and simulates.

First build the model once:
    python control/models/make_mjcf.py        # -> control/models/atlas_v3.xml

Then:
    python control/scripts/hello_mujoco.py           # headless: let it fall, print state
    python control/scripts/hello_mujoco.py --view    # viewer, posed upright on the 'stand' keyframe
    python control/scripts/hello_mujoco.py --view --fall   # viewer, let the passive robot collapse

Expected (headless): prints nq/nv/nu, then the pelvis height dropping over a few
hundred steps (the robot falls with no control) and no NaNs.

Note: with no controller the robot cannot hold itself up, so --view freezes it at
the 'stand' keyframe for inspection. Standing under gravity comes with Phase 1.
"""
import os
import sys
import numpy as np

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
XML = os.path.join(REPO, "control", "models", "atlas_v3.xml")


def main():
    try:
        import mujoco
    except ImportError:
        raise SystemExit("mujoco not installed. `pip install mujoco` in your venv.")
    if not os.path.isfile(XML):
        raise SystemExit(f"{XML} not found — build it first:\n"
                         f"    python control/models/make_mjcf.py")

    model = mujoco.MjModel.from_xml_path(XML)
    data = mujoco.MjData(model)
    print(f"loaded {XML}\n  nq={model.nq} nv={model.nv} nu={model.nu} "
          f"nbody={model.nbody} ngeom={model.ngeom}")

    # Start from the 'stand' keyframe if the model defines one.
    key_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_KEY, "stand")
    if key_id >= 0:
        mujoco.mj_resetDataKeyframe(model, data, key_id)
    mujoco.mj_forward(model, data)

    if "--view" in sys.argv:
        import mujoco.viewer
        fall = "--fall" in sys.argv
        with mujoco.viewer.launch_passive(model, data) as viewer:
            while viewer.is_running():
                if fall:
                    mujoco.mj_step(model, data)   # passive: watch it collapse
                else:
                    mujoco.mj_forward(model, data)  # hold the stand pose for inspection
                viewer.sync()
        return

    # headless: free-fall for a bit, report pelvis height
    z0 = float(data.qpos[2])
    for _ in range(300):
        mujoco.mj_step(model, data)
    z1 = float(data.qpos[2])
    assert np.all(np.isfinite(data.qpos)), "NaNs in state — model is unstable"
    print(f"  pelvis height: start={z0:.3f} m -> after 300 steps={z1:.3f} m "
          f"({'fell / settled' if z1 < z0 else 'rose?'})")
    print("OK — MuJoCo simulates the Atlas model.")


if __name__ == "__main__":
    main()
