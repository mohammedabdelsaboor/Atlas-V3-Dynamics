"""Build the Isaac Sim asset of Atlas v3 from the project URDF.

    ~/isaacsim/python.sh isaac/convert_urdf.py

Writes (all generated, not tracked by git)
    isaac/assets/atlas_v3_isaac.urdf    the URDF given to the importer
    isaac/assets/atlas_v3.usd           the robot (plus isaac/assets/configuration/)
    isaac/assets/atlas_v3_usd.json      mass properties, joints and colliders read
                                        back from the USD, for isaac/check_usd_model.py

The importer gets a copy of src/atlas_description/urdf/atlas_v3.urdf with two
changes, the same ones control/models/make_mjcf.py makes for MuJoCo:

  * mesh paths are absolute (the importer does not resolve package:// URIs);
  * every <collision> element is removed and each foot gets one box, the sole
    used by the MuJoCo model (SOLE_CENTER, SOLE_HALF in atlas_control/model.py).
    Contact therefore happens only between the two soles and the ground, in
    both engines.

Inertial data, joint axes, limits and effort limits are taken unchanged. The
URDF velocity limits (12 rad/s on most joints) are kept in the asset; the
runtime (atlas_isaac/engines.py) raises them, because MuJoCo does not enforce
them and the experiments must run on the same model.

This step runs without a GPU (it was tested on the AMD laptop the project is
developed on); simulating the asset needs an NVIDIA RTX GPU.
"""
import json
import os
import sys
import xml.etree.ElementTree as ET

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(HERE)
URDF_SRC = os.path.join(REPO, "src", "atlas_description", "urdf", "atlas_v3.urdf")
PKG_DIR = os.path.join(REPO, "src", "atlas_description")
ASSETS = os.path.join(HERE, "assets")
URDF_OUT = os.path.join(ASSETS, "atlas_v3_isaac.urdf")
USD_OUT = os.path.join(ASSETS, "atlas_v3.usd")
PROPS_OUT = os.path.join(ASSETS, "atlas_v3_usd.json")

sys.path.insert(0, os.path.join(REPO, "control"))
from atlas_control.model import SOLE_CENTER, SOLE_HALF  # noqa: E402  (numpy only)


def isaac_urdf():
    """URDF text for the importer: absolute meshes, box soles as the only colliders."""
    tree = ET.parse(URDF_SRC)
    robot = tree.getroot()
    for mesh in robot.iter("mesh"):
        fn = mesh.get("filename", "")
        if fn.startswith("package://atlas_description/"):
            mesh.set("filename", os.path.join(PKG_DIR, fn[len("package://atlas_description/"):]))
    removed = 0
    for link in robot.findall("link"):
        for col in link.findall("collision"):
            link.remove(col)
            removed += 1
        if link.get("name") in ("l_foot", "r_foot"):
            col = ET.SubElement(link, "collision", {"name": f"{link.get('name')}_sole"})
            ET.SubElement(col, "origin", {"xyz": " ".join(f"{v:g}" for v in SOLE_CENTER),
                                          "rpy": "0 0 0"})
            geo = ET.SubElement(col, "geometry")
            ET.SubElement(geo, "box", {"size": " ".join(f"{2 * v:g}" for v in SOLE_HALF)})
    os.makedirs(ASSETS, exist_ok=True)
    ET.indent(tree, space="  ")
    tree.write(URDF_OUT, encoding="unicode")
    return removed


def main():
    removed = isaac_urdf()
    print(f"[1/3] {os.path.relpath(URDF_OUT, REPO)}: {removed} collision elements replaced by two box soles", flush=True)

    from isaacsim import SimulationApp
    app = SimulationApp({"headless": True})
    from isaacsim.core.utils.extensions import enable_extension
    enable_extension("isaacsim.asset.importer.urdf")
    app.update()
    import omni.kit.commands
    from isaacsim.asset.importer.urdf import _urdf
    from pxr import Usd, UsdGeom, UsdPhysics, PhysxSchema

    _, cfg = omni.kit.commands.execute("URDFCreateImportConfig")
    cfg.merge_fixed_joints = False       # keep the sensor frames as prims (camera, lidar)
    cfg.fix_base = False                 # floating base, as in Pinocchio and MuJoCo
    cfg.import_inertia_tensor = True     # use the URDF inertias, not ones from the meshes
    cfg.self_collision = False
    cfg.collision_from_visuals = False
    cfg.convex_decomp = False
    cfg.create_physics_scene = False     # the runtime builds the scene
    cfg.make_default_prim = True
    cfg.distance_scale = 1.0
    cfg.default_drive_type = _urdf.UrdfJointTargetType.JOINT_DRIVE_POSITION
    ok, root = omni.kit.commands.execute("URDFParseAndImportFile", urdf_path=URDF_OUT,
                                         import_config=cfg, dest_path=USD_OUT,
                                         get_articulation_root=True)
    if not ok:
        raise SystemExit("URDF import failed")
    print(f"[2/3] {os.path.relpath(USD_OUT, REPO)} (articulation root {root})", flush=True)

    # read the asset back: what the simulator will actually use
    stage = Usd.Stage.Open(USD_OUT)
    links, joints, colliders = {}, {}, []
    for prim in Usd.PrimRange(stage.GetPseudoRoot(), Usd.TraverseInstanceProxies()):
        name = prim.GetName()
        if prim.HasAPI(UsdPhysics.MassAPI) and prim.HasAPI(UsdPhysics.RigidBodyAPI):
            m = UsdPhysics.MassAPI(prim)
            q = m.GetPrincipalAxesAttr().Get()
            links[name] = {
                "path": str(prim.GetPath()),
                "mass": m.GetMassAttr().Get(),
                "com": list(m.GetCenterOfMassAttr().Get() or (0, 0, 0)),
                "diagonal_inertia": list(m.GetDiagonalInertiaAttr().Get() or (0, 0, 0)),
                "principal_axes_wxyz": [q.GetReal(), *q.GetImaginary()] if q else [1, 0, 0, 0],
            }
        if prim.IsA(UsdPhysics.RevoluteJoint):
            j = UsdPhysics.RevoluteJoint(prim)
            drive = UsdPhysics.DriveAPI.Get(prim, "angular")
            joints[name] = {
                "path": str(prim.GetPath()),
                "body0": [str(t) for t in j.GetBody0Rel().GetTargets()],
                "body1": [str(t) for t in j.GetBody1Rel().GetTargets()],
                "axis": j.GetAxisAttr().Get(),
                "lower_deg": j.GetLowerLimitAttr().Get(),
                "upper_deg": j.GetUpperLimitAttr().Get(),
                "max_force": drive.GetMaxForceAttr().Get() if drive else None,
                "max_velocity_deg_s": PhysxSchema.PhysxJointAPI(prim).GetMaxJointVelocityAttr().Get(),
                "local_pos0": list(j.GetLocalPos0Attr().Get()),
                "local_rot0_wxyz": [j.GetLocalRot0Attr().Get().GetReal(), *j.GetLocalRot0Attr().Get().GetImaginary()],
            }
        if prim.HasAPI(UsdPhysics.CollisionAPI):
            entry = {"path": str(prim.GetPath()), "type": prim.GetTypeName()}
            if prim.IsA(UsdGeom.Cube):
                cube = UsdGeom.Cube(prim)
                xf = UsdGeom.Xformable(prim).ComputeLocalToWorldTransform(Usd.TimeCode.Default())
                entry["size"] = cube.GetSizeAttr().Get()
                entry["world_matrix_at_zero"] = [list(r) for r in xf]
            colliders.append(entry)
    props = {"source_urdf": os.path.relpath(URDF_OUT, REPO), "usd": os.path.relpath(USD_OUT, REPO),
             "articulation_root": root, "links": links, "revolute_joints": joints,
             "colliders": colliders}
    with open(PROPS_OUT, "w") as f:
        json.dump(props, f, indent=1)
    total = sum(v["mass"] for v in links.values())
    print(f"[3/3] {os.path.relpath(PROPS_OUT, REPO)}: {len(links)} bodies, {total:.3f} kg, "
          f"{len(joints)} revolute joints, {len(colliders)} colliders")
    app.close()


if __name__ == "__main__":
    main()
