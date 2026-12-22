#!/usr/bin/env python3
"""/joint_trajectory (trajectory_msgs/JointTrajectory) -> /joint_command (sensor_msgs/JointState).

The Gazebo simulation of this repository takes joint trajectories; the Isaac Sim
articulation controller takes JointState position targets. This node plays a
received trajectory against the simulation clock, interpolating linearly between
its points, and publishes the targets at --rate Hz, so clients written for the
Gazebo set-up (src/atlas_bringup) work with isaac/ros2_bridge.py unchanged.

    source /opt/ros/<distro>/setup.bash
    python3 isaac/ros2/joint_trajectory_relay.py --ros-args -p use_sim_time:=true

A new trajectory replaces the one being played, starting from its header stamp
(or from the moment it arrives when the stamp is zero). After the last point the
final targets are held.
"""
import bisect

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory


class Relay(Node):
    def __init__(self):
        super().__init__("joint_trajectory_relay")
        self.declare_parameter("rate", 100.0)
        self.pub = self.create_publisher(JointState, "joint_command", 10)
        self.create_subscription(JointTrajectory, "joint_trajectory", self.on_trajectory, 10)
        self.create_timer(1.0 / self.get_parameter("rate").value, self.on_timer)
        self.names, self.times, self.points, self.t0 = [], [], [], None

    def on_trajectory(self, msg):
        if not msg.points:
            return
        stamp = msg.header.stamp.sec + 1e-9 * msg.header.stamp.nanosec
        self.t0 = stamp if stamp > 0 else self.now()
        self.names = list(msg.joint_names)
        self.times = [p.time_from_start.sec + 1e-9 * p.time_from_start.nanosec for p in msg.points]
        self.points = [list(p.positions) for p in msg.points]
        self.get_logger().info(f"trajectory: {len(self.points)} points, {len(self.names)} joints, "
                               f"{self.times[-1]:.2f} s")

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_timer(self):
        if self.t0 is None:
            return
        t = self.now() - self.t0
        if t < 0:
            return
        k = bisect.bisect_right(self.times, t)
        if k == 0:                      # before the first point: go to it directly
            q = self.points[0]
        elif k >= len(self.times):
            q = self.points[-1]
        else:
            t_a, t_b = self.times[k - 1], self.times[k]
            s = (t - t_a) / (t_b - t_a) if t_b > t_a else 1.0
            q = [a + s * (b - a) for a, b in zip(self.points[k - 1], self.points[k])]
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name, msg.position = self.names, q
        self.pub.publish(msg)


def main():
    rclpy.init()
    node = Relay()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == "__main__":
    main()
