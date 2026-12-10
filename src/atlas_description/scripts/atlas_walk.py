#!/usr/bin/env python3
"""
atlas_walk.py - Bipedal Walking & Stepping Controller for Atlas v3 in Gazebo Sim.

Supports:
  - Stepping in place (rhythmic marching with lateral pelvis sway)
  - Forward walking (cycloidal foot trajectory + ZMP weight shifting)
  - Pre-generated multi-step trajectory or real-time streaming control loop

Usage:
  python3 atlas_walk.py --mode step --steps 8
  python3 atlas_walk.py --mode walk --steps 10 --step-length 0.10
"""

import sys
import time
import argparse
import subprocess
import numpy as np


# Nominal standing posture angles
STAND_ANGLES = {
    # Torso & Neck
    "back_bkx": 0.0,
    "back_bky": 0.0,
    "back_bkz": 0.0,
    "neck_ry": 0.0,
    # Left Leg (slight knee bend for compliance)
    "l_leg_hpz": 0.0,
    "l_leg_hpx": 0.0,
    "l_leg_hpy": -0.25,
    "l_leg_kny": 0.50,
    "l_leg_aky": -0.25,
    "l_leg_akx": 0.0,
    # Right Leg
    "r_leg_hpz": 0.0,
    "r_leg_hpx": 0.0,
    "r_leg_hpy": -0.25,
    "r_leg_kny": 0.50,
    "r_leg_aky": -0.25,
    "r_leg_akx": 0.0,
    # Arms relaxed by sides
    "l_arm_shy": 0.3,
    "l_arm_shx": -1.2,
    "l_arm_ely": 1.5,
    "l_arm_elx": 0.5,
    "l_arm_wry": 0.0,
    "l_arm_wrx": 0.0,
    "r_arm_shy": 0.3,
    "r_arm_shx": 1.2,
    "r_arm_ely": 1.5,
    "r_arm_elx": -0.5,
    "r_arm_wry": 0.0,
    "r_arm_wrx": 0.0,
}


def send_joint_cmd(joint: str, val: float):
    """Publish position command to individual joint topic."""
    topic = f"/model/atlas_v3/joint/{joint}/cmd_pos"
    cmd = ["gz", "topic", "-t", topic, "-m", "gz.msgs.Double", "-p", f"data: {val:.4f}"]
    subprocess.run(cmd, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)


def compute_gait_angles(t: float, mode: str = "step", T: float = 1.2, step_len: float = 0.10, step_h: float = 0.04):
    """
    Computes all joint angles for time t using biped gait kinematics:
      - Lateral weight transfer (pelvis roll / ankle roll sway)
      - Cycloidal swing foot elevation
      - Sagittal hip/knee/ankle pitch coordination
      - Arm counter-swing for angular momentum cancellation
    """
    phase = (t % T) / T  # 0.0 to 1.0 within stride cycle
    angles = dict(STAND_ANGLES)

    # 1. Lateral swaying for weight shifting onto stance foot
    # When phase in [0, 0.5]: Weight on Left foot -> pelvis shifts left (+sway)
    # When phase in [0.5, 1.0]: Weight on Right foot -> pelvis shifts right (-sway)
    sway_amp = 0.025  # radians of hip/ankle roll
    sway = sway_amp * np.sin(2.0 * np.pi * phase)

    angles["l_leg_hpx"] = -sway
    angles["r_leg_hpx"] = -sway
    angles["l_leg_akx"] = sway
    angles["r_leg_akx"] = sway

    # 2. Arm swinging (counter-phase)
    arm_swing = 0.35 * np.sin(2.0 * np.pi * phase)
    angles["l_arm_ely"] = STAND_ANGLES["l_arm_ely"] + arm_swing
    angles["r_arm_ely"] = STAND_ANGLES["r_arm_ely"] - arm_swing
    angles["l_arm_shy"] = STAND_ANGLES["l_arm_shy"] - arm_swing * 0.4
    angles["r_arm_shy"] = STAND_ANGLES["r_arm_shy"] + arm_swing * 0.4

    # 3. Leg stepping
    # Phase 0.0 -> 0.5: Right leg is swing leg, Left is stance
    # Phase 0.5 -> 1.0: Left leg is swing leg, Right is stance
    forward_mod = step_len if mode == "walk" else 0.0

    if phase < 0.5:
        # Normalized swing phase for right foot: 0 to 1
        sub_p = phase / 0.5
        # Cycloid vertical lift
        r_lift = step_h * np.sin(np.pi * sub_p)
        l_lift = 0.0

        # Sagittal pitch displacement
        r_pitch = forward_mod * np.sin(2.0 * np.pi * sub_p - np.pi) * 0.5
        l_pitch = -r_pitch * 0.3
    else:
        # Normalized swing phase for left foot: 0 to 1
        sub_p = (phase - 0.5) / 0.5
        l_lift = step_h * np.sin(np.pi * sub_p)
        r_lift = 0.0

        l_pitch = forward_mod * np.sin(2.0 * np.pi * sub_p - np.pi) * 0.5
        r_pitch = -l_pitch * 0.3

    # Left leg pitch coordinates
    angles["l_leg_hpy"] = STAND_ANGLES["l_leg_hpy"] - l_pitch - l_lift * 1.8
    angles["l_leg_kny"] = STAND_ANGLES["l_leg_kny"] + l_lift * 3.6
    angles["l_leg_aky"] = STAND_ANGLES["l_leg_aky"] + l_pitch - l_lift * 1.8

    # Right leg pitch coordinates
    angles["r_leg_hpy"] = STAND_ANGLES["r_leg_hpy"] - r_pitch - r_lift * 1.8
    angles["r_leg_kny"] = STAND_ANGLES["r_leg_kny"] + r_lift * 3.6
    angles["r_leg_aky"] = STAND_ANGLES["r_leg_aky"] + r_pitch - r_lift * 1.8

    return angles


def execute_walk_trajectory(mode="step", num_steps=6, stride_time=1.2, step_len=0.10, step_h=0.04):
    """Pre-generates a smooth multi-point trajectory and publishes it to Gazebo."""
    total_time = num_steps * stride_time
    sample_rate = 25  # points per second
    times = np.linspace(0, total_time, int(total_time * sample_rate))

    # All active walking joints
    joint_names = [
        "l_leg_hpx", "l_leg_hpy", "l_leg_kny", "l_leg_aky", "l_leg_akx",
        "r_leg_hpx", "r_leg_hpy", "r_leg_kny", "r_leg_aky", "r_leg_akx",
        "l_arm_ely", "l_arm_shy", "r_arm_ely", "r_arm_shy"
    ]

    print(f"Generating {mode} trajectory: {num_steps} steps, {total_time:.1f}s duration, {len(times)} points...")

    points_str = []
    for t_val in times:
        q_dict = compute_gait_angles(t_val, mode=mode, T=stride_time, step_len=step_len, step_h=step_h)
        positions = " ".join(f"{q_dict[j]:.4f}" for j in joint_names)
        sec = int(t_val)
        nsec = int((t_val - sec) * 1e9)
        pt = f"points {{\n  positions: [{', '.join(f'{q_dict[j]:.4f}' for j in joint_names)}]\n  time_from_start {{\n    sec: {sec}\n    nsec: {nsec}\n  }}\n}}"
        points_str.append(pt)

    j_names_str = "\n".join(f'joint_names: "{j}"' for j in joint_names)
    payload = f"{j_names_str}\n" + "\n".join(points_str)

    print("Publishing trajectory to /model/atlas_v3/joint_trajectory...")
    cmd = ["gz", "topic", "-t", "/model/atlas_v3/joint_trajectory", "-m", "gz.msgs.JointTrajectory", "-p", payload]
    res = subprocess.run(cmd, capture_output=True, text=True)
    if res.returncode == 0:
        print(f"Trajectory sent successfully! Executing for {total_time:.1f} seconds...")
    else:
        print(f"Error publishing trajectory: {res.stderr}")


def stream_walk_loop(mode="step", num_steps=6, stride_time=1.2, step_len=0.10, step_h=0.04, update_rate=30):
    """Streams walking commands continuously in real-time."""
    total_time = num_steps * stride_time
    dt = 1.0 / update_rate
    print(f"Starting real-time {mode} stream ({num_steps} steps, {total_time:.1f}s)... Press Ctrl+C to abort.")

    # Controlled joints for walking
    active_joints = [
        "l_leg_hpx", "l_leg_akx", "r_leg_hpx", "r_leg_akx",
        "l_leg_hpy", "l_leg_kny", "l_leg_aky",
        "r_leg_hpy", "r_leg_kny", "r_leg_aky",
        "l_arm_ely", "r_arm_ely", "l_arm_shy", "r_arm_shy"
    ]

    start_time = time.time()
    try:
        while True:
            elapsed = time.time() - start_time
            if num_steps > 0 and elapsed >= total_time:
                break

            target_angles = compute_gait_angles(elapsed, mode=mode, T=stride_time, step_len=step_len, step_h=step_h)

            for j in active_joints:
                send_joint_cmd(j, target_angles[j])

            time.sleep(dt)

        print("\nWalking sequence completed. Restoring stand pose...")
        for j in active_joints:
            send_joint_cmd(j, STAND_ANGLES[j])

    except KeyboardInterrupt:
        print("\nInterrupted by user. Resetting to nominal stand...")
        for j in active_joints:
            send_joint_cmd(j, STAND_ANGLES[j])


def main():
    parser = argparse.ArgumentParser(description="Atlas v3 Walking Controller for Gazebo Sim")
    parser.add_argument("--mode", choices=["step", "walk"], default="step",
                        help="'step': march in place with weight transfer, 'walk': forward walking")
    parser.add_argument("--steps", type=int, default=6,
                        help="Number of steps (strides). 0 for infinite in stream mode")
    parser.add_argument("--step-length", type=float, default=0.10,
                        help="Forward step length in meters (default 0.10m)")
    parser.add_argument("--step-height", type=float, default=0.04,
                        help="Foot clearance height in meters (default 0.04m)")
    parser.add_argument("--stride-time", type=float, default=1.2,
                        help="Duration of one full stride in seconds (default 1.2s)")
    parser.add_argument("--stream", action="store_true",
                        help="Use real-time streaming loop instead of batch trajectory")

    args = parser.parse_args()

    if args.stream:
        stream_walk_loop(
            mode=args.mode,
            num_steps=args.steps,
            stride_time=args.stride_time,
            step_len=args.step_length,
            step_h=args.step_height,
        )
    else:
        execute_walk_trajectory(
            mode=args.mode,
            num_steps=args.steps,
            stride_time=args.stride_time,
            step_len=args.step_length,
            step_h=args.step_height,
        )


if __name__ == "__main__":
    main()
