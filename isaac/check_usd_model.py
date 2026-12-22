"""Compare the Isaac Sim asset with the URDF it was built from.

    ~/isaacsim/python.sh isaac/convert_urdf.py        # writes isaac/assets/atlas_v3_usd.json
    ~/atlas-venv/bin/python isaac/check_usd_model.py  # this script

For every body: mass, centre of mass and the full inertia tensor (USD stores the
principal moments and axes; the tensor is rebuilt as R diag(I) R^T and compared
with the URDF tensor rotated by the inertial rpy). For every revolute joint: the
joint origin in the parent body, the axis direction in the parent body, the
position limits and the effort limit. Writes results/data/isaac_model_check.json.
No GPU is needed for either step.
"""
import json
import os
import sys
import xml.etree.ElementTree as ET

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(HERE)
PROPS = os.path.join(HERE, "assets", "atlas_v3_usd.json")
URDF = os.path.join(REPO, "src", "atlas_description", "urdf", "atlas_v3.urdf")
OUT = os.path.join(REPO, "results", "data", "isaac_model_check.json")
sys.path.insert(0, os.path.join(REPO, "control"))


def rpy_matrix(r, p, y):
    cr, sr, cp, sp, cy, sy = np.cos(r), np.sin(r), np.cos(p), np.sin(p), np.cos(y), np.sin(y)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def quat_matrix(wxyz):
    w, x, y, z = wxyz
    n = np.sqrt(w * w + x * x + y * y + z * z)
    w, x, y, z = w / n, x / n, y / n, z / n
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                     [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                     [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


def vec(el, attr, default):
    return np.array([float(v) for v in (el.get(attr, default) if el is not None else default).split()])


def urdf_tables():
    robot = ET.parse(URDF).getroot()
    links, joints = {}, {}
    for link in robot.findall("link"):
        ie = link.find("inertial")
        if ie is None:
            continue
        o = ie.find("origin")
        i = ie.find("inertia")
        I = np.array([[float(i.get("ixx")), float(i.get("ixy")), float(i.get("ixz"))],
                      [float(i.get("ixy")), float(i.get("iyy")), float(i.get("iyz"))],
                      [float(i.get("ixz")), float(i.get("iyz")), float(i.get("izz"))]])
        R = rpy_matrix(*vec(o, "rpy", "0 0 0"))
        links[link.get("name")] = {"mass": float(ie.find("mass").get("value")),
                                   "com": vec(o, "xyz", "0 0 0"), "inertia": R @ I @ R.T}
    for j in robot.findall("joint"):
        if j.get("type") != "revolute":
            continue
        o, lim = j.find("origin"), j.find("limit")
        R = rpy_matrix(*vec(o, "rpy", "0 0 0"))
        joints[j.get("name")] = {"xyz": vec(o, "xyz", "0 0 0"), "axis_parent": R @ vec(j.find("axis"), "xyz", "1 0 0"),
                                 "lower": float(lim.get("lower")), "upper": float(lim.get("upper")),
                                 "effort": float(lim.get("effort"))}
    return links, joints


def main():
    if not os.path.isfile(PROPS):
        raise SystemExit(f"{os.path.relpath(PROPS, REPO)} is missing: run ~/isaacsim/python.sh isaac/convert_urdf.py")
    usd = json.load(open(PROPS))
    links_u, joints_u = urdf_tables()

    rows, worst = [], dict(mass=0.0, com=0.0, inertia_rel=0.0)
    for name, ref in links_u.items():
        if name not in usd["links"]:
            raise SystemExit(f"body {name} is missing from the USD")
        u = usd["links"][name]
        R = quat_matrix(u["principal_axes_wxyz"])
        I = R @ np.diag(u["diagonal_inertia"]) @ R.T
        d_m = abs(u["mass"] - ref["mass"])
        d_c = float(np.max(np.abs(np.array(u["com"]) - ref["com"])))
        scale = max(np.max(np.abs(ref["inertia"])), 1e-9)
        d_i = float(np.max(np.abs(I - ref["inertia"])) / scale)
        worst["mass"] = max(worst["mass"], d_m)
        worst["com"] = max(worst["com"], d_c)
        worst["inertia_rel"] = max(worst["inertia_rel"], d_i)
        rows.append({"body": name, "mass_kg": ref["mass"], "d_mass_kg": d_m, "d_com_m": d_c,
                     "d_inertia_rel": d_i})

    jrows, jworst = [], dict(origin=0.0, axis=0.0, limit=0.0, effort=0.0)
    for name, ref in joints_u.items():
        u = usd["revolute_joints"][name]
        # an unauthored axis token reads back empty; the UsdPhysics default is X
        e = {"X": [1, 0, 0], "Y": [0, 1, 0], "Z": [0, 0, 1]}[u["axis"] or "X"]
        axis_parent = quat_matrix(u["local_rot0_wxyz"]) @ np.array(e, float)
        # the importer may flip the axis; then the limits swap sign as well
        sign = 1.0 if axis_parent @ ref["axis_parent"] > 0 else -1.0
        lo, hi = np.radians(u["lower_deg"]), np.radians(u["upper_deg"])
        if sign < 0:
            lo, hi = -hi, -lo
        d_o = float(np.max(np.abs(np.array(u["local_pos0"]) - ref["xyz"])))
        d_a = float(np.linalg.norm(sign * axis_parent - ref["axis_parent"]))
        d_l = float(max(abs(lo - ref["lower"]), abs(hi - ref["upper"])))
        d_e = abs((u["max_force"] or 0.0) - ref["effort"])
        for k, v in (("origin", d_o), ("axis", d_a), ("limit", d_l), ("effort", d_e)):
            jworst[k] = max(jworst[k], v)
        jrows.append({"joint": name, "axis_sign": sign, "d_origin_m": d_o, "d_axis": d_a,
                      "d_limit_rad": d_l, "d_effort_Nm": d_e,
                      "max_velocity_rad_s_in_asset": np.radians(u["max_velocity_deg_s"] or 0.0)})

    sizes = []
    for c in usd["colliders"]:
        M = np.array(c["world_matrix_at_zero"])
        body = next(part for part in c["path"].split("/") if part in ("l_foot", "r_foot"))
        sizes.append((body, [round(float(v), 6) for v in np.linalg.norm(M[:3, :3], axis=1) * c["size"]]))
    total_u = sum(v["mass"] for v in usd["links"].values())
    total_r = sum(v["mass"] for v in links_u.values())

    from atlas_control.model import SOLE_HALF
    summary = {
        "usd": usd["usd"], "urdf": os.path.relpath(URDF, REPO),
        "bodies_compared": len(rows), "revolute_joints_compared": len(jrows),
        "total_mass_kg": {"usd": total_u, "urdf": total_r},
        "max_difference": {"mass_kg": worst["mass"], "com_m": worst["com"],
                           "inertia_relative": worst["inertia_rel"], "joint_origin_m": jworst["origin"],
                           "joint_axis": jworst["axis"], "joint_limit_rad": jworst["limit"],
                           "effort_limit_Nm": jworst["effort"]},
        "colliders": [{"body": b, "box_size_m": s} for b, s in sizes],
        "sole_box_expected_m": [float(v) for v in 2 * SOLE_HALF],
        "bodies": rows, "joints": jrows,
    }
    os.makedirs(os.path.dirname(OUT), exist_ok=True)
    with open(OUT, "w") as f:
        json.dump(summary, f, indent=2)
        f.write("\n")
    w = summary["max_difference"]
    print(f"bodies {len(rows)}, total mass USD {total_u:.4f} kg, URDF {total_r:.4f} kg")
    print(f"max difference: mass {w['mass_kg']:.2e} kg, CoM {w['com_m']:.2e} m, inertia "
          f"{w['inertia_relative']:.2e} (relative)")
    print(f"joints {len(jrows)}: origin {w['joint_origin_m']:.2e} m, axis {w['joint_axis']:.2e}, "
          f"limits {w['joint_limit_rad']:.2e} rad, effort {w['effort_limit_Nm']:.2e} N m")
    print("colliders:", ", ".join(f"{b} {s}" for b, s in sizes), f"(expected {[float(v) for v in 2 * SOLE_HALF]})")
    print(f"wrote {os.path.relpath(OUT, REPO)}")


if __name__ == "__main__":
    main()
