#!/usr/bin/env python3
"""
atlas_walker_node.py - Real-Time Synchronized Bipedal Walker for Atlas v3 in Gazebo Sim & RViz2.

Features:
  - High-performance direct in-process Gazebo Transport communication (gz.transport13)
  - Publishes /joint_states so RViz2 updates in real time
  - Commands /model/atlas_v3/joint/<name>/cmd_pos directly so Gazebo Sim moves smoothly
  - Responds to /walk_cmd topic to switch modes: "walk", "step", "stop", "reset"
"""

import sys
import time
import math
import subprocess
import numpy as np

# Try importing native Gazebo Transport Python bindings
HAS_GZ_TRANSPORT = False
try:
    from gz.transport13 import Node as GzNode
    from gz.msgs10.double_pb2 import Double as GzDouble
    HAS_GZ_TRANSPORT = True
except ImportError:
    pass

# Nominal standing joint coordinates
STAND_ANGLES = {
    # Back
    "back_bkx": 0.0, "back_bky": 0.0, "back_bkz": 0.0,
    "neck_ry": 0.0,
    # Left leg
    "l_leg_hpz": 0.0, "l_leg_hpx": 0.0, "l_leg_hpy": -0.25,
    "l_leg_kny": 0.50, "l_leg_aky": -0.25, "l_leg_akx": 0.0,
    # Right leg
    "r_leg_hpz": 0.0, "r_leg_hpx": 0.0, "r_leg_hpy": -0.25,
    "r_leg_kny": 0.50, "r_leg_aky": -0.25, "r_leg_akx": 0.0,
    # Arms
    "l_arm_shy": 0.3, "l_arm_shx": -1.2, "l_arm_ely": 1.5,
    "l_arm_elx": 0.5, "l_arm_wry": 0.0, "l_arm_wrx": 0.0,
    "r_arm_shy": 0.3, "r_arm_shx": 1.2, "r_arm_ely": 1.5,
    "r_arm_elx": -0.5, "r_arm_wry": 0.0, "r_arm_wrx": 0.0,
}

ACTIVE_JOINTS = [
    "l_leg_hpx", "l_leg_hpy", "l_leg_kny", "l_leg_aky", "l_leg_akx",
    "r_leg_hpx", "r_leg_hpy", "r_leg_kny", "r_leg_aky", "r_leg_akx",
    "l_arm_ely", "l_arm_shy", "r_arm_ely", "r_arm_shy"
]

ALL_ROBOT_JOINTS = list(STAND_ANGLES.keys())


def compute_gait(t: float, mode: str, stride_time: float, step_length: float, step_height: float):
    """Compute joint target angles at time t."""
    phase = (t % stride_time) / stride_time
    angles = dict(STAND_ANGLES)

    # 1. Lateral swaying (pelvis/ankle roll)
    sway_amp = 0.035
    sway = sway_amp * math.sin(2.0 * math.pi * phase)
    angles["l_leg_hpx"] = -sway
    angles["r_leg_hpx"] = -sway
    angles["l_leg_akx"] = sway
    angles["r_leg_akx"] = sway

    # 2. Arm counter-swing
    arm_swing = 0.40 * math.sin(2.0 * math.pi * phase)
    angles["l_arm_ely"] = STAND_ANGLES["l_arm_ely"] + arm_swing
    angles["r_arm_ely"] = STAND_ANGLES["r_arm_ely"] - arm_swing
    angles["l_arm_shy"] = STAND_ANGLES["l_arm_shy"] - arm_swing * 0.4
    angles["r_arm_shy"] = STAND_ANGLES["r_arm_shy"] + arm_swing * 0.4

    # 3. Leg swing and pitch
    forward_mod = step_length if mode == "walk" else 0.0

    if phase < 0.5:
        sub_p = phase / 0.5
        r_lift = step_height * math.sin(math.pi * sub_p)
        l_lift = 0.0
        r_pitch = forward_mod * math.sin(2.0 * math.pi * sub_p - math.pi) * 0.6
        l_pitch = -r_pitch * 0.3
    else:
        sub_p = (phase - 0.5) / 0.5
        l_lift = step_height * math.sin(math.pi * sub_p)
        r_lift = 0.0
        l_pitch = forward_mod * math.sin(2.0 * math.pi * sub_p - math.pi) * 0.6
        r_pitch = -l_pitch * 0.3

    angles["l_leg_hpy"] = STAND_ANGLES["l_leg_hpy"] - l_pitch - l_lift * 2.0
    angles["l_leg_kny"] = STAND_ANGLES["l_leg_kny"] + l_lift * 4.0
    angles["l_leg_aky"] = STAND_ANGLES["l_leg_aky"] + l_pitch - l_lift * 2.0

    angles["r_leg_hpy"] = STAND_ANGLES["r_leg_hpy"] - r_pitch - r_lift * 2.0
    angles["r_leg_kny"] = STAND_ANGLES["r_leg_kny"] + r_lift * 4.0
    angles["r_leg_aky"] = STAND_ANGLES["r_leg_aky"] + r_pitch - r_lift * 2.0

    return angles


class GazeboJointCommander:
    """Sends joint position commands to Gazebo Sim."""
    def __init__(self):
        self.use_native = HAS_GZ_TRANSPORT
        if self.use_native:
            self.gz_node = GzNode()
            self.pubs = {}
            for j in ACTIVE_JOINTS:
                topic = f"/model/atlas_v3/joint/{j}/cmd_pos"
                self.pubs[j] = self.gz_node.advertise(topic, GzDouble)
            self.double_msg = GzDouble()
        else:
            self.pubs = None

    def send_angles(self, angles_dict):
        if self.use_native:
            for j in ACTIVE_JOINTS:
                self.double_msg.data = float(angles_dict[j])
                self.pubs[j].publish(self.double_msg)
        else:
            for j in ACTIVE_JOINTS:
                topic = f"/model/atlas_v3/joint/{j}/cmd_pos"
                cmd = ["gz", "topic", "-t", topic, "-m", "gz.msgs.Double", "-p", f"data: {angles_dict[j]:.4f}"]
                subprocess.Popen(cmd, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)


def run_ros2_node():
    import rclpy
    from rclpy.node import Node
    from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
    from sensor_msgs.msg import JointState
    from std_msgs.msg import String
    from builtin_interfaces.msg import Duration

    class AtlasWalkerNode(Node):
        def __init__(self):
            super().__init__("atlas_walker_node")

            # Declare ROS 2 parameters
            self.declare_parameter("mode", "step")
            self.declare_parameter("stride_time", 1.2)
            self.declare_parameter("step_length", 0.12)
            self.declare_parameter("step_height", 0.05)
            self.declare_parameter("publish_frequency", 30.0)
            self.declare_parameter("auto_start", True)

            self.mode = self.get_parameter("mode").value
            self.stride_time = float(self.get_parameter("stride_time").value)
            self.step_length = float(self.get_parameter("step_length").value)
            self.step_height = float(self.get_parameter("step_height").value)
            self.freq = float(self.get_parameter("publish_frequency").value)
            self.active = bool(self.get_parameter("auto_start").value)

            # Gazebo direct commander
            self.gz_commander = GazeboJointCommander()

            # ROS 2 Publishers & Subscribers
            self.joint_state_pub = self.create_publisher(JointState, "/joint_states", 10)
            self.traj_pub = self.create_publisher(JointTrajectory, "/joint_trajectory", 10)
            self.status_pub = self.create_publisher(String, "/walker_status", 10)
            self.cmd_sub = self.create_subscription(String, "/walk_cmd", self.cmd_callback, 10)

            # Give Gazebo Transport a brief moment to discover topics
            time.sleep(1.0)
            self.start_time = self.get_clock().now()

            timer_period = 1.0 / self.freq
            self.timer = self.create_timer(timer_period, self.timer_callback)

            self.get_logger().info(
                f"AtlasWalkerNode running: mode='{self.mode}', stride_time={self.stride_time}s, "
                f"step_length={self.step_length}m, native_gz={self.gz_commander.use_native}"
            )

        def cmd_callback(self, msg: String):
            cmd = msg.data.strip().lower()
            if cmd in ["walk", "step"]:
                self.mode = cmd
                self.active = True
                self.get_logger().info(f"Switched mode to '{self.mode}' (active)")
            elif cmd == "stop":
                self.active = False
                self.send_nominal_stand()
                self.get_logger().info("Walker stopped, standing posture restored")
            elif cmd == "reset":
                self.start_time = self.get_clock().now()
                self.active = True
                self.get_logger().info("Walker reset")

        def send_nominal_stand(self):
            # 1. Send directly to Gazebo
            self.gz_commander.send_angles(STAND_ANGLES)

            # 2. Publish JointState for RViz
            js = JointState()
            js.header.stamp = self.get_clock().now().to_msg()
            js.name = ALL_ROBOT_JOINTS
            js.position = [float(STAND_ANGLES[j]) for j in ALL_ROBOT_JOINTS]
            self.joint_state_pub.publish(js)

        def timer_callback(self):
            now = self.get_clock().now()
            elapsed = (now - self.start_time).nanoseconds * 1e-9

            if self.active:
                angles = compute_gait(
                    t=elapsed,
                    mode=self.mode,
                    stride_time=self.stride_time,
                    step_length=self.step_length,
                    step_height=self.step_height,
                )
            else:
                angles = dict(STAND_ANGLES)

            # 1. Command Gazebo Sim physics directly
            self.gz_commander.send_angles(angles)

            # 2. Publish /joint_states for RViz2
            js = JointState()
            js.header.stamp = now.to_msg()
            js.name = ALL_ROBOT_JOINTS
            js.position = [float(angles[j]) for j in ALL_ROBOT_JOINTS]
            self.joint_state_pub.publish(js)

    rclpy.init()
    node = AtlasWalkerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.send_nominal_stand()
        node.destroy_node()
        rclpy.shutdown()


def run_standalone():
    """Standalone execution when rclpy is not present."""
    print("Running in standalone mode (direct Gazebo Sim transport)...")
    commander = GazeboJointCommander()
    time.sleep(1.0)
    start = time.time()
    stride_time = 1.2
    mode = "step"

    try:
        while True:
            t = time.time() - start
            angles = compute_gait(t, mode=mode, stride_time=stride_time, step_length=0.12, step_height=0.05)
            commander.send_angles(angles)
            time.sleep(0.033)
    except KeyboardInterrupt:
        print("\nStopping walker, returning to stand...")
        commander.send_angles(STAND_ANGLES)


if __name__ == "__main__":
    try:
        import rclpy
        run_ros2_node()
    except ImportError:
        run_standalone()
