#!/usr/bin/env python3
"""
control_atlas.py - Interactive controller tool for Atlas v3 in Gazebo Sim (Harmonic).

Usage:
  python3 control_atlas.py list-joints
  python3 control_atlas.py set-joint <joint_name> <position_radians>
  python3 control_atlas.py pose <stand|crouch|wave|t_pose|zero>
  python3 control_atlas.py status
"""

import sys
import subprocess
import time
import argparse

# Atlas v3 joint limits and definitions
JOINT_LIMITS = {
    # Back
    "back_bkx":  (-0.698,  0.698),
    "back_bky":  (-0.610,  0.438),
    "back_bkz":  (-0.663,  0.663),
    # Neck
    "neck_ry":   (-0.602,  1.144),
    # Left Leg
    "l_leg_hpz": (-0.174,  1.221),
    "l_leg_hpx": (-0.523,  0.523),
    "l_leg_hpy": (-1.720,  0.524),
    "l_leg_kny": ( 0.000,  2.385),
    "l_leg_aky": (-1.000,  0.700),
    "l_leg_akx": (-0.800,  0.800),
    # Right Leg
    "r_leg_hpz": (-1.221,  0.174),
    "r_leg_hpx": (-0.523,  0.523),
    "r_leg_hpy": (-1.720,  0.524),
    "r_leg_kny": ( 0.000,  2.385),
    "r_leg_aky": (-1.000,  0.700),
    "r_leg_akx": (-0.800,  0.800),
    # Left Arm
    "l_arm_shy": (-1.570,  0.785),
    "l_arm_shx": (-1.570,  1.570),
    "l_arm_ely": ( 0.000,  3.141),
    "l_arm_elx": ( 0.000,  2.356),
    "l_arm_wry": ( 0.000,  3.141),
    "l_arm_wrx": (-1.178,  1.178),
    # Right Arm
    "r_arm_shy": (-1.570,  0.785),
    "r_arm_shx": (-1.570,  1.570),
    "r_arm_ely": ( 0.000,  3.141),
    "r_arm_elx": (-2.356,  0.000),
    "r_arm_wry": ( 0.000,  3.141),
    "r_arm_wrx": (-1.178,  1.178),
}

PREDEFINED_POSES = {
    "zero": {joint: 0.0 for joint in JOINT_LIMITS},
    "stand": {
        "back_bkx": 0.0, "back_bky": 0.0, "back_bkz": 0.0,
        "neck_ry": 0.0,
        "l_leg_hpz": 0.0, "l_leg_hpx": 0.0, "l_leg_hpy": -0.2, "l_leg_kny": 0.4, "l_leg_aky": -0.2, "l_leg_akx": 0.0,
        "r_leg_hpz": 0.0, "r_leg_hpx": 0.0, "r_leg_hpy": -0.2, "r_leg_kny": 0.4, "r_leg_aky": -0.2, "r_leg_akx": 0.0,
        "l_arm_shy": 0.3, "l_arm_shx": -1.3, "l_arm_ely": 1.5, "l_arm_elx": 0.5, "l_arm_wry": 0.0, "l_arm_wrx": 0.0,
        "r_arm_shy": 0.3, "r_arm_shx": 1.3, "r_arm_ely": 1.5, "r_arm_elx": -0.5, "r_arm_wry": 0.0, "r_arm_wrx": 0.0,
    },
    "crouch": {
        "back_bkx": 0.0, "back_bky": 0.1, "back_bkz": 0.0,
        "neck_ry": 0.1,
        "l_leg_hpz": 0.0, "l_leg_hpx": 0.0, "l_leg_hpy": -0.5, "l_leg_kny": 1.0, "l_leg_aky": -0.5, "l_leg_akx": 0.0,
        "r_leg_hpz": 0.0, "r_leg_hpx": 0.0, "r_leg_hpy": -0.5, "r_leg_kny": 1.0, "r_leg_aky": -0.5, "r_leg_akx": 0.0,
        "l_arm_shy": 0.3, "l_arm_shx": -1.2, "l_arm_ely": 1.5, "l_arm_elx": 0.8, "l_arm_wry": 0.0, "l_arm_wrx": 0.0,
        "r_arm_shy": 0.3, "r_arm_shx": 1.2, "r_arm_ely": 1.5, "r_arm_elx": -0.8, "r_arm_wry": 0.0, "r_arm_wrx": 0.0,
    },
    "t_pose": {
        "back_bkx": 0.0, "back_bky": 0.0, "back_bkz": 0.0,
        "neck_ry": 0.0,
        "l_leg_hpz": 0.0, "l_leg_hpx": 0.0, "l_leg_hpy": 0.0, "l_leg_kny": 0.0, "l_leg_aky": 0.0, "l_leg_akx": 0.0,
        "r_leg_hpz": 0.0, "r_leg_hpx": 0.0, "r_leg_hpy": 0.0, "r_leg_kny": 0.0, "r_leg_aky": 0.0, "r_leg_akx": 0.0,
        "l_arm_shy": 0.0, "l_arm_shx": -1.57, "l_arm_ely": 0.0, "l_arm_elx": 0.0, "l_arm_wry": 0.0, "l_arm_wrx": 0.0,
        "r_arm_shy": 0.0, "r_arm_shx": 1.57, "r_arm_ely": 0.0, "r_arm_elx": 0.0, "r_arm_wry": 0.0, "r_arm_wrx": 0.0,
    },
    "wave": {
        "r_arm_shy": -0.8,
        "r_arm_shx": 1.4,
        "r_arm_ely": 0.5,
        "r_arm_elx": -1.5,
        "r_arm_wrx": 0.5,
    }
}


def send_joint_command(joint_name: str, position: float) -> bool:
    """Send position command to an individual joint topic."""
    if joint_name not in JOINT_LIMITS:
        print(f"Error: Unknown joint '{joint_name}'")
        return False
    
    low, high = JOINT_LIMITS[joint_name]
    if not (low <= position <= high):
        print(f"Warning: Position {position:.3f} is outside joint limits [{low:.3f}, {high:.3f}]")

    topic = f"/model/atlas_v3/joint/{joint_name}/cmd_pos"
    payload = f"data: {position}"
    cmd = ["gz", "topic", "-t", topic, "-m", "gz.msgs.Double", "-p", payload]
    
    try:
        res = subprocess.run(cmd, capture_output=True, text=True, timeout=2)
        return res.returncode == 0
    except Exception as e:
        print(f"Error publishing to {topic}: {e}")
        return False


def apply_pose(pose_name: str):
    """Apply a predefined pose by sending commands to corresponding joints."""
    if pose_name not in PREDEFINED_POSES:
        print(f"Error: Unknown pose '{pose_name}'. Available: {list(PREDEFINED_POSES.keys())}")
        return

    pose = PREDEFINED_POSES[pose_name]
    print(f"Applying pose '{pose_name}' ({len(pose)} joints)...")
    for joint, val in pose.items():
        send_joint_command(joint, val)
    print("Done!")


def list_joints():
    """Print all joints and their angular limits in degrees and radians."""
    print("=========================================================================")
    print(f"{'Joint Name':<15} | {'Min (rad)':<10} | {'Max (rad)':<10} | Topic")
    print("=========================================================================")
    for j, (l, h) in sorted(JOINT_LIMITS.items()):
        topic = f"/model/atlas_v3/joint/{j}/cmd_pos"
        print(f"{j:<15} | {l:<10.3f} | {h:<10.3f} | {topic}")
    print("=========================================================================")


def get_status():
    """Read one snapshot from the joint_states topic."""
    topic = "/model/atlas_v3/joint_states"
    print(f"Listening to {topic}...")
    try:
        proc = subprocess.Popen(["gz", "topic", "-e", "-t", topic, "-n", "1"],
                                stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)
        stdout, stderr = proc.communicate(timeout=3)
        if stdout:
            print(stdout)
        else:
            print("No message received. Is Gazebo Sim running?")
    except subprocess.TimeoutExpired:
        proc.kill()
        print("Timeout: No message received. Ensure Gazebo Sim is actively running.")


def main():
    parser = argparse.ArgumentParser(description="Atlas v3 Gazebo Sim Controller")
    subparsers = parser.add_subparsers(dest="command", help="Command to run")

    subparsers.add_parser("list-joints", help="List all controllable joints and their limits")
    
    set_parser = subparsers.add_parser("set-joint", help="Set single joint target position")
    set_parser.add_argument("joint", type=str, help="Joint name (e.g. r_arm_ely)")
    set_parser.add_argument("position", type=float, help="Target angle in radians")

    pose_parser = subparsers.add_parser("pose", help="Apply a predefined pose")
    pose_parser.add_argument("name", choices=list(PREDEFINED_POSES.keys()), help="Pose name")

    subparsers.add_parser("status", help="Get current joint states from Gazebo")

    args = parser.parse_args()

    if args.command == "list-joints":
        list_joints()
    elif args.command == "set-joint":
        if send_joint_command(args.joint, args.position):
            print(f"Sent {args.position} rad to joint '{args.joint}' successfully.")
        else:
            print(f"Failed to send command to '{args.joint}'.")
    elif args.command == "pose":
        apply_pose(args.name)
    elif args.command == "status":
        get_status()
    else:
        parser.print_help()


if __name__ == "__main__":
    main()
