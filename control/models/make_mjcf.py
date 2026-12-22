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
# Each actuator is a direct torque motor (gear=1) whose ctrlrange is the joint's
# effort limit read from the URDF, so ctrl is torque in N·m and is capped at the
# real hardware limit (knee ~220, hip_py ~260, ankle_py ~700 ...).
DEFAULT_EFFORT = 100.0    # fallback if a joint has no <limit effort=...>
BASE_Z = 0.95             # initial pelvis height (feet near the ground)

# Flat box "soles" replace the foot meshes for contact. Mesh-on-plane contact is
# unstable (vertices tunnel at stiff gains); a box gives a clean 4-corner support
# polygon. Measured from the foot mesh AABB in the foot body frame (see README).
FOOT_BODIES = ("l_foot", "r_foot")
SOLE_HALF = (0.125, 0.06, 0.012)   # half-size (x fore-aft, y lateral, z thin)
SOLE_POS = (0.048, 0.0, -0.068)    # center in foot body frame (sole bottom ~ -0.080)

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


def read_efforts(urdf_path):
    """joint name -> effort limit [N·m] from the URDF <limit effort=...> tags."""
    efforts = {}
    for j in ET.parse(urdf_path).getroot().iter("joint"):
        name = j.get("name")
        lim = j.find("limit")
        if name and lim is not None and lim.get("effort"):
            efforts[name] = float(lim.get("effort"))
    return efforts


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
    # Armature (reflected rotor inertia) + joint damping make stiff joint-space PD
    # numerically stable at this timestep; without them the joints buzz and the
    # robot shakes itself over. These apply to the 28 <joint>s, not the freejoint.
    if dflt.find("joint") is None:
        ET.SubElement(dflt, "joint", {"armature": "0.1", "damping": "1.0"})

    # appearance only: white background and a white floor with a 0.5 m grid, the
    # same figure style as the browser viewer (the grid helps judge heights in videos)
    asset = get_or_make("asset")
    ET.SubElement(asset, "texture", {
        "name": "sky", "type": "skybox", "builtin": "gradient",
        "rgb1": "1 1 1", "rgb2": "1 1 1", "width": "256", "height": "256"})
    ET.SubElement(asset, "texture", {
        "name": "floor", "type": "2d", "builtin": "checker", "width": "256", "height": "256",
        "rgb1": "0.80 0.80 0.79", "rgb2": "0.80 0.80 0.79", "mark": "edge",
        "markrgb": "0.60 0.60 0.58"})
    ET.SubElement(asset, "material", {
        "name": "floor", "texture": "floor", "texrepeat": "40 40", "reflectance": "0"})

    worldbody = get_or_make("worldbody")
    ET.SubElement(worldbody, "light", {
        "name": "top", "pos": "0 0 3", "dir": "0 0 -1", "directional": "true"})
    ET.SubElement(worldbody, "geom", {
        "name": "ground", "type": "plane", "size": "20 20 0.1", "material": "floor",
        "condim": "4", "friction": "0.8 0.02 0.001"})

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

    # --- Step 4b: contacts — only foot soles touch the ground ----------------
    # Turn off collision on every imported geom (prevents self-collision chaos),
    # then add a colliding box sole to each foot. Ground keeps collision on.
    print("[4b ] foot soles collide with the ground; everything else is visual")
    for g in worldbody.iter("geom"):
        if g.get("name") == "ground":
            g.set("contype", "1"); g.set("conaffinity", "1")
        else:
            g.set("contype", "0"); g.set("conaffinity", "0")
    hx, hy, hz = SOLE_HALF
    px_, py_, pz_ = SOLE_POS
    for fb in FOOT_BODIES:
        body = next((b for b in worldbody.iter("body") if b.get("name") == fb), None)
        if body is None:
            sys.exit(f"[make_mjcf] foot body '{fb}' not found for sole geom")
        ET.SubElement(body, "geom", {
            "name": f"{fb}_sole", "type": "box",
            "size": f"{hx} {hy} {hz}", "pos": f"{px_} {py_} {pz_}",
            "contype": "1", "conaffinity": "1",
            "condim": "4", "friction": "0.9 0.02 0.001",
            "rgba": "0.1 0.1 0.1 1"})

    # --- Step 5: one torque motor per actuated joint -------------------------
    print("[5/6] adding torque actuators (ctrlrange = URDF effort limit)")
    efforts = read_efforts(URDF)
    joints = [j.get("name") for j in root.iter("joint")
              if j.get("name") and j.get("name") != FREE_JOINT]
    act = get_or_make("actuator")
    for jn in joints:
        eff = efforts.get(jn, DEFAULT_EFFORT)
        ET.SubElement(act, "motor", {
            "name": f"act_{jn}", "joint": jn,
            "gear": "1", "ctrlrange": f"{-eff} {eff}"})
    print(f"      {len(joints)} actuators (effort {min(efforts.values()):.0f}"
          f"..{max(efforts.values()):.0f} N·m)")

    # --- Step 6: camera framing, lighting, and a 'stand' keyframe -------------
    print("[6/6] adding camera framing, visuals and a 'stand' keyframe")
    stat = get_or_make("statistic")
    stat.set("center", f"0 0 {BASE_Z}")
    stat.set("extent", "2.2")
    vis = get_or_make("visual")
    if vis.find("global") is None:
        ET.SubElement(vis, "global", {"azimuth": "130", "elevation": "-20",
                                      "offwidth": "1920", "offheight": "1080"})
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
