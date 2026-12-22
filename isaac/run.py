#!/usr/bin/env python3
"""Run the Atlas experiments over a physics engine and compare with the published
MuJoCo results.

    # Isaac Sim (NVIDIA RTX GPU), from the repository root
    ~/isaacsim/python.sh isaac/run.py --engine isaac --task all [--gui]

    # the same code path on MuJoCo (any machine), to check the runner itself
    ~/atlas-venv/bin/python isaac/run.py --engine mujoco --task all

Results: results/data/engine_<engine>_<task>.json, and for Isaac the jump and walk
logs engine_isaac_{jump,walk}_log.csv in the column layout of the MuJoCo logs.
Build the asset first with isaac/convert_urdf.py. See isaac/README.md.
"""
import argparse
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(HERE)
USD = os.path.join(HERE, "assets", "atlas_v3.usd")


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--engine", choices=("isaac", "mujoco"), default="isaac")
    ap.add_argument("--task", default="all", help="pose, push, jump, walk or all (comma separated)")
    ap.add_argument("--dt", type=float, default=0.001)
    ap.add_argument("--gui", action="store_true", help="Isaac: open the viewport (rendered at 30 Hz)")
    ap.add_argument("--device", default="cpu", help="Isaac physics device: cpu or cuda:0")
    ap.add_argument("--usd", default=USD)
    args = ap.parse_args()

    app = None
    if args.engine == "isaac":
        from isaacsim import SimulationApp        # must come before any omni / pxr import
        app = SimulationApp({"headless": not args.gui})

    sys.path.insert(0, HERE)
    from atlas_isaac import tasks
    names = list(tasks.TASKS) if args.task == "all" else args.task.split(",")

    if args.engine == "isaac":
        if not os.path.exists(args.usd):
            raise SystemExit(f"{args.usd} not found; run isaac/convert_urdf.py first")
        from atlas_control import AtlasModel
        from atlas_isaac.engines import IsaacEngine
        engine = IsaacEngine(AtlasModel(timestep=args.dt), args.usd, dt=args.dt,
                             render_hz=30.0 if args.gui else 0.0, device=args.device)
    else:
        from atlas_isaac.engines import MujocoEngine
        engine = MujocoEngine(dt=args.dt)

    try:
        tasks.run(engine, names)
    finally:
        engine.close()
        if app is not None:
            app.close()


if __name__ == "__main__":
    main()
