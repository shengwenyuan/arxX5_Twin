#!/usr/bin/env python3
import argparse
import time

from x5_stage2_common import (
    add_common_args,
    append_jsonl,
    create_arm,
    finite_or_raise,
    fmt,
    make_log_file,
)


def main() -> int:
    parser = argparse.ArgumentParser(description="X5 stage-2 SDK read-only status check.")
    add_common_args(parser)
    parser.add_argument("--samples", type=int, default=100, help="Number of samples, default: 100")
    parser.add_argument("--dt", type=float, default=0.1, help="Sample period in seconds, default: 0.1")
    args = parser.parse_args()

    log_file = make_log_file(args.log_dir, "sdk_readonly", args.no_log)
    print(f"log_file: {log_file if log_file else 'disabled'}")
    print(f"creating SingleArm(can={args.can}, type={args.type})")
    arm = create_arm(args.can, args.type)

    for i in range(args.samples):
        joint_pos = finite_or_raise("joint_pos", arm.get_joint_positions())
        joint_vel = finite_or_raise("joint_vel", arm.get_joint_velocities())
        joint_cur = finite_or_raise("joint_cur", arm.get_joint_currents())
        ee_pose = finite_or_raise("ee_pose", arm.get_ee_pose_xyzrpy())
        payload = {
            "t": time.time(),
            "sample": i,
            "joint_pos": joint_pos,
            "joint_vel": joint_vel,
            "joint_cur": joint_cur,
            "ee_pose_xyzrpy": ee_pose,
        }
        append_jsonl(log_file, payload)
        print(f"[{i + 1:03d}/{args.samples:03d}]")
        print(f"  joint_pos: {fmt(joint_pos)}")
        print(f"  joint_vel: {fmt(joint_vel)}")
        print(f"  joint_cur: {fmt(joint_cur)}")
        print(f"  ee_xyzrpy: {fmt(ee_pose)}")
        time.sleep(args.dt)

    print("read-only check complete")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
