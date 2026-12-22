#!/usr/bin/env python3
"""Atlas v3 in Isaac Sim with the ROS 2 interface of the Gazebo simulation.

    ~/isaacsim/python.sh isaac/ros2_bridge.py [--world sensors] [--fix-base] [--headless]

The robot stands under joint position drives (the stand posture of
control/models/make_mjcf.py, stiffness 4x the controllers' joint gains, critical
damping). The topics and frames are those of the Gazebo bridge
(src/atlas_description/scripts/ros_gz_bridge.yaml):

    /clock                      rosgraph_msgs/Clock           every rendered frame
    /joint_states               sensor_msgs/JointState        every rendered frame
    /joint_command   (in)       sensor_msgs/JointState        position targets
    /tf                         tf2_msgs/TFMessage            link poses
    /imu                        sensor_msgs/Imu               pelvis IMU, --imu-hz
    /head_lidar/points          sensor_msgs/PointCloud2       16 x 900, 10 Hz, 0.3-30 m
    /head_camera/image          sensor_msgs/Image             640 x 480, 60 deg, 15 Hz
    /head_camera/depth_image    sensor_msgs/Image             32FC1
    /head_camera/points         sensor_msgs/PointCloud2
    /head_camera/camera_info    sensor_msgs/CameraInfo

Gazebo takes /joint_trajectory (trajectory_msgs/JointTrajectory); Isaac Sim's
articulation controller takes JointState, so isaac/ros2/joint_trajectory_relay.py
converts one into the other for existing clients.

The sensors world is read from src/atlas_description/sdf/worlds/atlas_world_sensors.sdf
(walls, box and cylinder), so the lidar and camera see the same room as in Gazebo.
Sensor noise is not modelled here (Gazebo adds sigma 0.01 m to the lidar and 0.005
to the camera).
"""
import argparse
import ast
import os
import xml.etree.ElementTree as ET

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(HERE)
USD = os.path.join(HERE, "assets", "atlas_v3.usd")
SDF_SENSORS = os.path.join(REPO, "src", "atlas_description", "sdf", "worlds", "atlas_world_sensors.sdf")
MAKE_MJCF = os.path.join(REPO, "control", "models", "make_mjcf.py")

BASE_Z = 0.9130          # pelvis height with the soles on the ground in the stand posture
                         # (AtlasModel.reset_stand() gives 0.91262 with 1 mm penetration)
LIDAR = dict(pos=(-0.06, 0.0, 0.30), min_range=0.3, max_range=30.0, hfov=360.0, vfov=30.0,
             hres=0.4, vres=2.0, hz=10.0)                  # on 'head', as the Gazebo sensor
CAMERA = dict(width=640, height=480, hfov=1.0472, near=0.1, far=10.0, hz=15.0)
IMU_POS = (0.05991527603, 0.0, -0.01415)                   # imu_joint origin on the pelvis
# link frame (x forward, z up) -> USD camera (looks along -Z, +Y up), [w, x, y, z]
CAMERA_IN_LINK = (0.5, 0.5, -0.5, -0.5)


def stand_posture():
    """STAND dict of make_mjcf.py, read without importing it (it imports mujoco)."""
    tree = ast.parse(open(MAKE_MJCF).read())
    for node in tree.body:
        if isinstance(node, ast.Assign) and getattr(node.targets[0], "id", "") == "STAND":
            return ast.literal_eval(node.value)
    raise RuntimeError("STAND not found in make_mjcf.py")


def joint_kp(name):
    """atlas_control.jump.joint_gains (stiffness), repeated here to keep this script
    free of the Pinocchio dependency."""
    return 1500.0 if "_leg_" in name else 1000.0 if "back" in name else 10.0 if "neck" in name else 300.0


def sdf_static_shapes(path):
    """[(name, 'box'|'cylinder', pose xyz, size (box) or (radius, length), rgb)] of the
    static models of an SDF world, skipping the ground plane."""
    out = []
    for model in ET.parse(path).getroot().iter("model"):
        geom = model.find("link/collision/geometry")
        if geom is None or geom.find("plane") is not None:
            continue
        pose = [float(v) for v in (model.findtext("pose") or "0 0 0 0 0 0").split()][:3]
        rgb = [float(v) for v in (model.findtext("link/visual/material/diffuse") or "0.8 0.8 0.8 1").split()][:3]
        if geom.find("box") is not None:
            size = [float(v) for v in geom.findtext("box/size").split()]
            out.append((model.get("name"), "box", pose, size, rgb))
        elif geom.find("cylinder") is not None:
            out.append((model.get("name"), "cylinder", pose,
                        (float(geom.findtext("cylinder/radius")), float(geom.findtext("cylinder/length"))), rgb))
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--world", choices=("empty", "sensors"), default="sensors")
    ap.add_argument("--fix-base", action="store_true", help="hold the pelvis in place (harness)")
    ap.add_argument("--headless", action="store_true")
    ap.add_argument("--no-sensors", action="store_true", help="joints, clock and tf only")
    ap.add_argument("--physics-hz", type=float, default=1000.0)
    ap.add_argument("--render-hz", type=float, default=60.0)
    ap.add_argument("--imu-hz", type=float, default=200.0)
    ap.add_argument("--gain-scale", type=float, default=4.0)
    ap.add_argument("--usd", default=USD)
    args = ap.parse_args()

    from isaacsim import SimulationApp
    app = SimulationApp({"headless": args.headless, "width": 1280, "height": 720})

    import omni.graph.core as og
    import omni.kit.commands
    import omni.usd
    from isaacsim.core.api import World
    from isaacsim.core.api.materials import PhysicsMaterial
    from isaacsim.core.api.objects import FixedCuboid, FixedCylinder, GroundPlane
    from isaacsim.core.prims import SingleArticulation
    from isaacsim.core.utils.extensions import enable_extension
    from isaacsim.core.utils.stage import add_reference_to_stage
    from pxr import Gf, Usd, UsdGeom, UsdPhysics

    for ext in ("isaacsim.ros2.bridge", "isaacsim.sensors.physx", "isaacsim.sensors.physics"):
        enable_extension(ext)
    app.update()

    if not os.path.exists(args.usd):
        raise SystemExit(f"{args.usd} not found; run isaac/convert_urdf.py first")
    world = World(stage_units_in_meters=1.0, physics_dt=1.0 / args.physics_hz,
                  rendering_dt=1.0 / args.render_hz, backend="numpy")
    world.get_physics_context().set_solver_type("TGS")
    mat = PhysicsMaterial(prim_path="/World/Physics_Materials/ground", static_friction=0.8,
                          dynamic_friction=0.8, restitution=0.0)
    GroundPlane(prim_path="/World/ground", size=100.0, physics_material=mat, color=np.array([0.75, 0.75, 0.75]))
    if args.world == "sensors":
        for name, kind, pos, size, rgb in sdf_static_shapes(SDF_SENSORS):
            if kind == "box":
                FixedCuboid(prim_path=f"/World/room/{name}", name=name, position=np.array(pos),
                            scale=np.array(size), size=1.0, color=np.array(rgb), physics_material=mat)
            else:
                FixedCylinder(prim_path=f"/World/room/{name}", name=name, position=np.array(pos),
                              radius=size[0], height=size[1], color=np.array(rgb), physics_material=mat)

    stage = omni.usd.get_context().get_stage()
    add_reference_to_stage(usd_path=args.usd, prim_path="/World/atlas")
    root, links = None, {}
    for prim in Usd.PrimRange(stage.GetPrimAtPath("/World/atlas")):
        if prim.HasAPI(UsdPhysics.ArticulationRootAPI):
            root = str(prim.GetPath())
        if prim.HasAPI(UsdPhysics.RigidBodyAPI):
            links[prim.GetName()] = str(prim.GetPath())
    if root is None:
        raise SystemExit("no articulation root in the asset; rebuild it with isaac/convert_urdf.py")

    if args.fix_base:            # a fixed joint between the world and the pelvis makes the base fixed
        j = UsdPhysics.FixedJoint.Define(stage, "/World/harness")
        j.CreateBody1Rel().SetTargets([links["pelvis"]])
        j.CreateLocalPos0Attr().Set(Gf.Vec3f(0.0, 0.0, BASE_Z + 0.05))
        j.CreateLocalRot0Attr().Set(Gf.Quatf(1.0))

    if not args.no_sensors:
        omni.kit.commands.execute(
            "RangeSensorCreateLidar", path="/lidar", parent=links["head_lidar_link"],
            translation=Gf.Vec3d(0, 0, 0), orientation=Gf.Quatd(1, 0, 0, 0),
            min_range=LIDAR["min_range"], max_range=LIDAR["max_range"], draw_points=False, draw_lines=False,
            horizontal_fov=LIDAR["hfov"], vertical_fov=LIDAR["vfov"],
            horizontal_resolution=LIDAR["hres"], vertical_resolution=LIDAR["vres"],
            rotation_rate=0.0, high_lod=True, yaw_offset=0.0, enable_semantics=False)
        cam = UsdGeom.Camera.Define(stage, links["head_camera_link"] + "/camera")
        cam.AddOrientOp().Set(Gf.Quatf(*CAMERA_IN_LINK))
        h_ap = 20.955                                     # USD default aperture [mm]
        cam.CreateHorizontalApertureAttr(h_ap)
        cam.CreateVerticalApertureAttr(h_ap * CAMERA["height"] / CAMERA["width"])
        cam.CreateFocalLengthAttr(0.5 * h_ap / np.tan(0.5 * CAMERA["hfov"]))
        cam.CreateClippingRangeAttr(Gf.Vec2f(CAMERA["near"], CAMERA["far"]))
        omni.kit.commands.execute("IsaacSensorCreateImuSensor", path="/imu", parent=links["pelvis"],
                                  sensor_period=1.0 / args.imu_hz, translation=Gf.Vec3d(*IMU_POS),
                                  orientation=Gf.Quatd(1, 0, 0, 0))

    art = world.scene.add(SingleArticulation(prim_path=root, name="atlas"))
    world.reset()
    names = list(art.dof_names)
    stand = stand_posture()
    q0 = np.array([stand.get(n, 0.0) for n in names])
    kp = np.array([args.gain_scale * joint_kp(n) for n in names])
    view = art._articulation_view
    view.set_gains(kps=kp[None, :], kds=(2.0 * np.sqrt(kp) + 1.0)[None, :])   # + joint damping 1.0
    view.set_armatures(np.full((1, len(names)), 0.1))
    art.set_world_pose(position=np.array([0.0, 0.0, BASE_Z + (0.05 if args.fix_base else 0.0)]),
                       orientation=np.array([1.0, 0.0, 0.0, 0.0]))
    art.set_joint_positions(q0)
    from isaacsim.core.utils.types import ArticulationAction
    art.apply_action(ArticulationAction(joint_positions=q0))

    # ------------------------------------------------------------------ graph
    import usdrt
    T = usdrt.Sdf.Path                       # relationship (target) inputs take usdrt paths
    keys = og.Controller.Keys
    nodes = [("tick", "omni.graph.action.OnPlaybackTick"),
             ("physics_step", "isaacsim.core.nodes.OnPhysicsStep"),
             ("context", "isaacsim.ros2.bridge.ROS2Context"),
             ("sim_time", "isaacsim.core.nodes.IsaacReadSimulationTime"),
             ("clock", "isaacsim.ros2.bridge.ROS2PublishClock"),
             ("joint_states", "isaacsim.ros2.bridge.ROS2PublishJointState"),
             ("joint_command", "isaacsim.ros2.bridge.ROS2SubscribeJointState"),
             ("controller", "isaacsim.core.nodes.IsaacArticulationController"),
             ("tf", "isaacsim.ros2.bridge.ROS2PublishTransformTree")]
    connect = [("tick.outputs:tick", "clock.inputs:execIn"),
               ("tick.outputs:tick", "joint_states.inputs:execIn"),
               ("tick.outputs:tick", "joint_command.inputs:execIn"),
               ("tick.outputs:tick", "controller.inputs:execIn"),
               ("tick.outputs:tick", "tf.inputs:execIn"),
               ("joint_command.outputs:jointNames", "controller.inputs:jointNames"),
               ("joint_command.outputs:positionCommand", "controller.inputs:positionCommand"),
               ("joint_command.outputs:velocityCommand", "controller.inputs:velocityCommand"),
               ("joint_command.outputs:effortCommand", "controller.inputs:effortCommand")]
    values = [("clock.inputs:topicName", "clock"),
              ("joint_states.inputs:topicName", "joint_states"),
              ("joint_states.inputs:targetPrim", [T(root)]),
              ("joint_command.inputs:topicName", "joint_command"),
              ("controller.inputs:targetPrim", [T(root)]),
              ("controller.inputs:robotPath", root),
              ("tf.inputs:topicName", "tf"),
              ("tf.inputs:targetPrims", [T(root)])]
    stamped = ["clock", "joint_states", "tf"]
    ros = ["clock", "joint_states", "joint_command", "tf"]

    if not args.no_sensors:
        lidar_skip = max(1, int(round(args.render_hz / LIDAR["hz"])))
        cam_skip = max(0, int(round(args.render_hz / CAMERA["hz"])) - 1)
        imu_skip = max(1, int(round(args.physics_hz / args.imu_hz)))
        nodes += [("lidar_gate", "isaacsim.core.nodes.IsaacSimulationGate"),
                  ("lidar_read", "isaacsim.sensors.physx.IsaacReadLidarPointCloud"),
                  ("lidar_pub", "isaacsim.ros2.bridge.ROS2PublishPointCloud"),
                  ("render_product", "isaacsim.core.nodes.IsaacCreateRenderProduct"),
                  ("cam_rgb", "isaacsim.ros2.bridge.ROS2CameraHelper"),
                  ("cam_depth", "isaacsim.ros2.bridge.ROS2CameraHelper"),
                  ("cam_points", "isaacsim.ros2.bridge.ROS2CameraHelper"),
                  ("cam_info", "isaacsim.ros2.bridge.ROS2CameraInfoHelper"),
                  ("imu_gate", "isaacsim.core.nodes.IsaacSimulationGate"),
                  ("imu_read", "isaacsim.sensors.physics.IsaacReadIMU"),
                  ("imu_pub", "isaacsim.ros2.bridge.ROS2PublishImu")]
        connect += [("tick.outputs:tick", "lidar_gate.inputs:execIn"),
                    ("lidar_gate.outputs:execOut", "lidar_read.inputs:execIn"),
                    ("lidar_read.outputs:execOut", "lidar_pub.inputs:execIn"),
                    ("lidar_read.outputs:data", "lidar_pub.inputs:data"),
                    ("tick.outputs:tick", "render_product.inputs:execIn"),
                    ("physics_step.outputs:step", "imu_gate.inputs:execIn"),
                    ("imu_gate.outputs:execOut", "imu_read.inputs:execIn"),
                    ("imu_read.outputs:execOut", "imu_pub.inputs:execIn"),
                    ("imu_read.outputs:angVel", "imu_pub.inputs:angularVelocity"),
                    ("imu_read.outputs:linAcc", "imu_pub.inputs:linearAcceleration"),
                    ("imu_read.outputs:orientation", "imu_pub.inputs:orientation")]
        for c in ("cam_rgb", "cam_depth", "cam_points", "cam_info"):
            connect += [("render_product.outputs:execOut", f"{c}.inputs:execIn"),
                        ("render_product.outputs:renderProductPath", f"{c}.inputs:renderProductPath")]
            values += [(f"{c}.inputs:frameId", "head_camera_link"), (f"{c}.inputs:frameSkipCount", cam_skip)]
        values += [("lidar_gate.inputs:step", lidar_skip),
                   ("lidar_read.inputs:lidarPrim", [T(links["head_lidar_link"] + "/lidar")]),
                   ("lidar_pub.inputs:topicName", "head_lidar/points"),
                   ("lidar_pub.inputs:frameId", "head_lidar_link"),
                   ("render_product.inputs:cameraPrim", [T(links["head_camera_link"] + "/camera")]),
                   ("render_product.inputs:width", CAMERA["width"]),
                   ("render_product.inputs:height", CAMERA["height"]),
                   ("cam_rgb.inputs:type", "rgb"), ("cam_rgb.inputs:topicName", "head_camera/image"),
                   ("cam_depth.inputs:type", "depth"), ("cam_depth.inputs:topicName", "head_camera/depth_image"),
                   ("cam_points.inputs:type", "depth_pcl"), ("cam_points.inputs:topicName", "head_camera/points"),
                   ("cam_info.inputs:topicName", "head_camera/camera_info"),
                   ("imu_gate.inputs:step", imu_skip),
                   ("imu_read.inputs:imuPrim", [T(links["pelvis"] + "/imu")]),
                   ("imu_read.inputs:readGravity", True),
                   ("imu_pub.inputs:topicName", "imu"), ("imu_pub.inputs:frameId", "imu_link")]
        stamped += ["lidar_pub", "imu_pub"]
        ros += ["lidar_pub", "cam_rgb", "cam_depth", "cam_points", "cam_info", "imu_pub"]

    connect += [(f"context.outputs:context", f"{n}.inputs:context") for n in ros]
    connect += [("sim_time.outputs:simulationTime", f"{n}.inputs:timeStamp") for n in stamped]
    og.Controller.edit({"graph_path": "/World/ros2_graph", "evaluator_name": "execution"},
                       {keys.CREATE_NODES: nodes, keys.CONNECT: connect, keys.SET_VALUES: values})

    print(f"Atlas ready: {len(names)} joints, world '{args.world}', "
          f"{'fixed' if args.fix_base else 'floating'} base. Ctrl+C to stop.", flush=True)
    world.play()
    try:
        while app.is_running():
            world.step(render=True)
    except KeyboardInterrupt:
        pass
    world.stop()
    app.close()


if __name__ == "__main__":
    main()
