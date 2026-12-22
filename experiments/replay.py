"""Recorded motions for the browser viewer (viewer/replays/<name>.json).

The viewer plays back the floating-base pose and the 28 joint angles exactly as
an experiment recorded them; it does not simulate anything itself. Each frame is

    x y z  qw qx qy qz  q_1 ... q_28

with the pelvis position (m) and orientation in the world frame of the
simulation (z up) and the joint angles (rad) in the order of the "joints" list.
Frames are equally spaced at rate_hz; the viewer interpolates between them.
"""
import json
import os

import numpy as np

from common import REPO

REPLAY_DIR = os.path.join(REPO, "viewer", "replays")
DECIMALS = [4, 4, 4, 5, 5, 5, 5]        # base position, quaternion; joints use 4


def segments(t, labels):
    """[(label, t0, t1)] for the runs of equal consecutive labels."""
    out, start = [], 0
    for i in range(1, len(labels) + 1):
        if i == len(labels) or labels[i] != labels[start]:
            out.append((labels[start], float(t[start]), float(t[min(i, len(t) - 1)])))
            start = i
    return out


def write_replay(name, label, source, rate, pos, quat_wxyz, joint_names, q, phases=(),
                 pushes=(), footprints=(), sole_size=None, follow=False):
    """Write viewer/replays/<name>.json from samples already spaced at 1/rate.

    phases     [(label, t0, t1)] shown under the time bar
    pushes     [(t, duration, impulse N s, (dx, dy, dz))] drawn as an arrow at the CoM
    footprints [(x, y)] sole centres drawn on the floor, size sole_size (m)
    follow     the camera follows the pelvis along x (for walking)
    """
    os.makedirs(REPLAY_DIR, exist_ok=True)
    frames = np.column_stack([pos, quat_wxyz, q])
    if frames.shape[1] != 7 + len(joint_names):
        raise ValueError("frame width does not match the joint list")
    dec = DECIMALS + [4] * len(joint_names)
    head = dict(
        name=name, label=label, source=source, rate_hz=rate,
        duration_s=round((len(frames) - 1) / rate, 4), follow=bool(follow),
        layout="x y z qw qx qy qz (pelvis in the world frame, z up), then the joint "
               "angles in the order of 'joints'",
        joints=list(joint_names),
        phases=[dict(label=a, t0=round(b, 3), t1=round(c, 3)) for a, b, c in phases],
        pushes=[dict(t=round(t, 4), duration=d, impulse_N_s=round(J, 2),
                     direction=[float(v) for v in u]) for t, d, J, u in pushes],
        footprints=[[round(float(x), 4), round(float(y), 4)] for x, y in footprints],
        sole_size=None if sole_size is None else [float(v) for v in sole_size])
    rows = [json.dumps([round(float(v), k) + 0.0 for v, k in zip(f, dec)], separators=(",", ":"))
            for f in frames]
    path = os.path.join(REPLAY_DIR, f"{name}.json")
    with open(path, "w") as f:
        f.write("{\n")
        for k, v in head.items():
            f.write(f"  {json.dumps(k)}: {json.dumps(v)},\n")
        f.write('  "frames": [\n    ' + ",\n    ".join(rows) + "\n  ]\n}\n")
    return path
