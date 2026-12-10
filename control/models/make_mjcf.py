#!/usr/bin/env python3
"""
make_mjcf.py — build a floating-base MuJoCo model (atlas_v3.xml) from the
MuJoCo-ready URDF (atlas_v3_mjc.urdf).

Why a build script instead of a hand-written XML:
  MuJoCo imports a URDF with the base welded to the world. A humanoid needs a
  FLOATING base, plus a ground plane, a light and actuators. This script compiles
  the URDF, saves it as MJCF, then post-processes that XML to add those things.
  Re-run it whenever the URDF changes.

Usage (inside your venv, with mujoco installed):
    python control/models/make_mjcf.py
Produces:
    control/models/atlas_v3.xml

If something fails, paste the full error — the step names below make it locatable.
"""

import os
import sys
import tempfile
import xml.etree.ElementTree as ET

HERE = os.path.dirname(os.path.abspath(__file__))
URDF = os.path.join(HERE, "atlas_v3_mjc.urdf")
OUT = os.path.join(HERE, "atlas_v3.xml")

ROOT_BODY = "pelvis"      # the link that becomes the floating base
FREE_JOINT = "floating_base"
GEAR = 100.0              # motor gear (N·m per unit ctrl); tune later
CTRL = 1.0               # |ctrl| range -> +/- GEAR*CTRL N·m
BASE_Z = 0.95             # initial pelvis height (feet near the ground)

# Nominal "stand" posture (rad) — knees bent, arms at sides. Used for a keyframe.
STAND = {
    "back_bkx": 0.0, "back_bky": 0.0, "back_bkz": 0.0, "neck_ry": 0.0,
    "l_leg_hpz": 0.0, "l_leg_hpx": 0.0, "l_leg_hpy": -0.25, "l_leg_kny": 0.50,
    "l_leg_aky": -0.25, "l_leg_akx": 0.0,
    "r_leg_hpz": 0.0, "r_leg_hpx": 0.0, "r_leg_hpy": -0.25, "r_leg_kny": 0.50,
    "r_leg_aky": -0.25, "r_leg_akx": 0.0,
    "l_arm_shy": 0.3, "l_arm_shx": -1.2, "l_arm_ely": 1.5, "l_arm_elx": 0.5,
    "l_arm_wry": 0.0, "l_arm_wrx": 0.0,
    "r_arm_shy": 0.3, "r_arm_shx": 1.2, "r_arm_ely": 1.5, "r_arm_elx": -0.5,
    "r_arm_wry": 0.0, "r_arm_wrx": 0.0,
}


def main():
    try:
        import mujoco
    except ImportError:
        sys.exit("[make_mjcf] mujoco not installed. `pip install mujoco` in your venv.")

    if not os.path.isfile(URDF):
        sys.exit(f"[make_mjcf] URDF not found: {URDF}")

    # --- Step 1: compile the URDF (fixed base) -------------------------------
    print(f"[1/6] compiling URDF: {URDF}")
    try:
        model = mujoco.MjModel.from_xml_path(URDF)
    except Exception as e:
        sys.exit(f"[make_mjcf] URDF failed to compile in MuJoCo:\n{e}")
    print(f"      ok: {model.nbody} bodies, {model.njnt} joints, {model.nmesh} meshes")

    # --- Step 2: dump the compiled model back out as MJCF --------------------
    print("[2/6] saving compiled model as MJCF")
    tmp = os.path.join(tempfile.gettempdir(), "atlas_v3_fixed.xml")
    try:
        mujoco.mj_saveLastXML(tmp, model)
    except TypeError:
        # older/newer binding signatures
        err = bytearray(1000)
        mujoco.mj_saveLastXML(tmp, model, err, len(err))
    tree = ET.parse(tmp)
    root = tree.getroot()

    def get_or_make(tag):
        el = root.find(tag)
        if el is None:
            el = ET.SubElement(root, tag)
        return el

    # --- Step 3: simulation options + sane defaults --------------------------
    print("[3/6] adding options, defaults, ground and light")
    opt = get_or_make("option")
    opt.set("timestep", "0.002")
    opt.set("integrator", "implicitfast")

    # default contact behaviour (collision geoms collide; visuals do not)
    dflt = get_or_make("default")
    if dflt.find("geom") is None:
        ET.SubElement(dflt, "geom", {"condim": "4", "friction": "0.8 0.02 0.001"})

    worldbody = get_or_make("worldbody")
    ET.SubElement(worldbody, "light", {
        "name": "top", "pos": "0 0 3", "dir": "0 0 -1", "directional": "true"})
    ET.SubElement(worldbody, "geom", {
        "name": "ground", "type": "plane", "size": "20 20 0.1",
        "rgba": "0.3 0.3 0.35 1", "condim": "4", "friction": "0.8 0.02 0.001"})

    # --- Step 4: floating base -----------------------------------------------
    print(f"[4/6] adding free joint to body '{ROOT_BODY}'")
    pelvis = None
    for body in worldbody.iter("body"):
        if body.get("name") == ROOT_BODY:
            pelvis = body
            break
    if pelvis is None:
        sys.exit(f"[make_mjcf] could not find body '{ROOT_BODY}' to attach the free joint")
    # lift the base so the feet start just above the ground
    px, py, pz = (pelvis.get("pos", "0 0 0").split() + ["0", "0", "0"])[:3]
    pelvis.set("pos", f"{px} {py} {BASE_Z}")
    free = ET.Element("freejoint", {"name": FREE_JOINT})
    pelvis.insert(0, free)

    # --- Step 5: one torque motor per actuated joint -------------------------
    print("[5/6] adding torque actuators")
    joints = [j.get("name") for j in root.iter("joint")
              if j.get("name") and j.get("name") != FREE_JOINT]
    act = get_or_make("actuator")
    for jn in joints:
        ET.SubElement(act, "motor", {
            "name": f"act_{jn}", "joint": jn,
            "gear": str(GEAR), "ctrlrange": f"{-CTRL} {CTRL}"})
    print(f"      {len(joints)} actuators")

    # --- Step 6: camera framing, lighting, and a 'stand' keyframe -------------
    print("[6/6] adding camera framing, visuals and a 'stand' keyframe")
    stat = get_or_make("statistic")
    stat.set("center", f"0 0 {BASE_Z}")
    stat.set("extent", "2.2")
    vis = get_or_make("visual")
    if vis.find("global") is None:
        ET.SubElement(vis, "global", {"azimuth": "130", "elevation": "-20"})
    if vis.find("headlight") is None:
        ET.SubElement(vis, "headlight", {"diffuse": "0.6 0.6 0.6",
                                         "ambient": "0.4 0.4 0.4", "specular": "0 0 0"})
    # keyframe qpos = base(x,y,z) + quat(w,x,y,z) + joint angles in model order
    qpos = [0.0, 0.0, BASE_Z, 1.0, 0.0, 0.0, 0.0] + [STAND.get(j, 0.0) for j in joints]
    kf = get_or_make("keyframe")
    ET.SubElement(kf, "key", {"name": "stand",
                              "qpos": " ".join(f"{v:.4f}" for v in qpos)})

    ET.indent(tree, space="  ")
    tree.write(OUT, encoding="unicode")
    print(f"\nWrote {OUT}")

    # --- self-check ----------------------------------------------------------
    m2 = mujoco.MjModel.from_xml_path(OUT)
    print(f"[check] reloads ok: nq={m2.nq} nv={m2.nv} nu={m2.nu} "
          f"(nq>=7 and nv>=6 means the floating base is in)")


if __name__ == "__main__":
    main()
