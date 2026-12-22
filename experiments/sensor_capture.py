#!/usr/bin/env python3
"""Record the head lidar and depth camera of Atlas v3 in the Gazebo sensor room.

Run with the system Python of a sourced ROS 2 Jazzy shell (it needs the
gz-transport bindings, not the control venv):

    source /opt/ros/jazzy/setup.bash
    python3 experiments/sensor_capture.py

The script starts `gz sim` headless with sdf/worlds/atlas_world_sensors.sdf,
waits until the harnessed robot has settled, records

    20 lidar scans (with the sensor world pose that Gazebo reports),
    10 depth images, one colour image, the camera intrinsics,
    the joint positions,

stops the simulator it started and writes results/data/sensor_capture.npz.
experiments/sensor_validation.py compares these data with the geometry.
"""
import os
import signal
import subprocess
import sys
import threading
import time

import numpy as np
from gz.msgs10.camera_info_pb2 import CameraInfo
from gz.msgs10.image_pb2 import Image
from gz.msgs10.laserscan_pb2 import LaserScan
from gz.msgs10.model_pb2 import Model
from gz.transport13 import Node

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
PKG = os.path.join(REPO, "src", "atlas_description")
WORLD = os.path.join(PKG, "sdf", "worlds", "atlas_world_sensors.sdf")
OUT = os.path.join(REPO, "results", "data", "sensor_capture.npz")
TOPIC = "/model/atlas_v3"
N_SCANS, N_DEPTH, T_SETTLE = 20, 10, 3.0


class Recorder:
    def __init__(self):
        self.lock = threading.Lock()
        self.scans, self.depth, self.rgb, self.info, self.joints = [], [], None, None, None
        self.sim_time = 0.0

    @staticmethod
    def stamp(msg):
        return msg.header.stamp.sec + 1e-9 * msg.header.stamp.nsec

    def on_scan(self, msg):
        t = self.stamp(msg)
        with self.lock:
            self.sim_time = max(self.sim_time, t)
            if t < T_SETTLE or len(self.scans) >= N_SCANS:
                return
            p, o = msg.world_pose.position, msg.world_pose.orientation
            self.scans.append(dict(
                t=t, ranges=np.array(msg.ranges, dtype=np.float32),
                pose=np.array([p.x, p.y, p.z, o.w, o.x, o.y, o.z]),
                h=(msg.angle_min, msg.angle_max, msg.angle_step, msg.count),
                v=(msg.vertical_angle_min, msg.vertical_angle_max,
                   msg.vertical_angle_step, msg.vertical_count),
                rng=(msg.range_min, msg.range_max)))

    def on_depth(self, msg):
        t = self.stamp(msg)
        with self.lock:
            if t < T_SETTLE or len(self.depth) >= N_DEPTH:
                return
            img = np.frombuffer(msg.data, dtype=np.float32).reshape(msg.height, msg.width)
            self.depth.append((t, img.copy()))

    def on_rgb(self, msg):
        if self.stamp(msg) >= T_SETTLE and self.rgb is None:
            self.rgb = np.frombuffer(msg.data, dtype=np.uint8).reshape(
                msg.height, msg.width, 3).copy()

    def on_info(self, msg):
        if self.info is None:
            self.info = dict(width=msg.width, height=msg.height,
                             K=np.array(msg.intrinsics.k).reshape(3, 3),
                             P=np.array(msg.projection.p).reshape(3, 4))

    def on_joints(self, msg):
        if self.stamp(msg) >= T_SETTLE:
            self.joints = {j.name: j.axis1.position for j in msg.joint}

    def done(self):
        with self.lock:
            return (len(self.scans) >= N_SCANS and len(self.depth) >= N_DEPTH
                    and self.rgb is not None and self.info is not None and self.joints)


def main():
    env = dict(os.environ)
    env["GZ_SIM_RESOURCE_PATH"] = f"{os.path.join(PKG, 'sdf')}:{os.path.join(REPO, 'src')}"
    print("starting gz sim (headless) ...")
    gz = subprocess.Popen(["gz", "sim", "-s", "-r", "--headless-rendering", WORLD], env=env,
                          stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
                          start_new_session=True)
    rec = Recorder()
    node = Node()
    node.subscribe(LaserScan, f"{TOPIC}/head_lidar", rec.on_scan)
    node.subscribe(Image, f"{TOPIC}/head_camera/depth_image", rec.on_depth)
    node.subscribe(Image, f"{TOPIC}/head_camera/image", rec.on_rgb)
    node.subscribe(CameraInfo, f"{TOPIC}/head_camera/camera_info", rec.on_info)
    node.subscribe(Model, f"{TOPIC}/joint_states", rec.on_joints)
    try:
        t0 = time.time()
        while not rec.done():
            if time.time() - t0 > 240 or gz.poll() is not None:
                sys.exit(f"capture incomplete: {len(rec.scans)} scans, {len(rec.depth)} depth "
                         f"images (sim time {rec.sim_time:.1f} s)")
            time.sleep(0.2)
    finally:
        os.killpg(gz.pid, signal.SIGTERM)          # only the simulator started above
        try:
            gz.wait(timeout=10)
        except subprocess.TimeoutExpired:
            os.killpg(gz.pid, signal.SIGKILL)
    s0 = rec.scans[0]
    names = sorted(rec.joints)
    depth = np.stack([d for _, d in rec.depth])
    os.makedirs(os.path.dirname(OUT), exist_ok=True)
    np.savez_compressed(
        OUT,
        scan_t=np.array([s["t"] for s in rec.scans]),
        scan_ranges=np.stack([s["ranges"] for s in rec.scans]),
        scan_pose=np.stack([s["pose"] for s in rec.scans]),
        scan_h=np.array(s0["h"]), scan_v=np.array(s0["v"]), scan_range_limits=np.array(s0["rng"]),
        depth_t=np.array([t for t, _ in rec.depth]),
        depth_mean=depth.mean(0).astype(np.float32), depth_std=depth.std(0).astype(np.float32),
        depth_first=depth[0], rgb=rec.rgb,
        K=rec.info["K"], P=rec.info["P"], image_size=np.array([rec.info["width"], rec.info["height"]]),
        joint_names=np.array(names), joint_positions=np.array([rec.joints[n] for n in names]))
    print(f"wrote {os.path.relpath(OUT, REPO)}: {len(rec.scans)} scans "
          f"({s0['v'][3]} x {s0['h'][3]}), {len(rec.depth)} depth images "
          f"{depth.shape[2]} x {depth.shape[1]}, size {os.path.getsize(OUT) / 1e6:.1f} MB")


if __name__ == "__main__":
    main()
