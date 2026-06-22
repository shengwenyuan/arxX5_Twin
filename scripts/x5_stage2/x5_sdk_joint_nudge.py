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
    require_run_confirmation,
)


MAX_ABS_DELTA = 0.1


def main() -> int:
    parser = argparse.ArgumentParser(description="X5 stage-2 one-joint small motion check.")
    add_common_args(parser)
    parser.add_argument("--joint", type=int, default=0, help="Main joint index 0..5, default: 0")
    parser.add_argument("--delta", type=float, default=0.03, help="Target delta in rad, default: 0.03")
    parser.add_argument("--duration", type=float, default=1.0, help="Command duration in seconds, default: 1.0")
    parser.add_argument("--dt", type=float, default=0.02, help="Command period in seconds, default: 0.02")
    parser.add_argument("--yes", action="store_true", help="Skip interactive RUN confirmation")
    args = parser.parse_args()

    if not 0 <= args.joint <= 5:
        raise SystemExit("--joint must be in 0..5 for the six main joints")
    if abs(args.delta) > MAX_ABS_DELTA:
        raise SystemExit(f"--delta exceeds safety limit {MAX_ABS_DELTA} rad")

    arm = create_arm(args.can, args.type)
    start_pos_full = finite_or_raise("joint_pos", arm.get_joint_positions())
    if len(start_pos_full) < 6:
        raise SystemExit(f"Expected at least 6 joint positions, got {len(start_pos_full)}")
    target = list(start_pos_full[:6])
    target[args.joint] += args.delta

    print(f"current first 6 joints: {fmt(start_pos_full[:6])}")
    print(f"target first 6 joints:  {fmt(target)}")
    require_run_confirmation(
        f"joint {args.joint} nudge by {args.delta:+.4f} rad for {args.duration:.2f}s",
        args.yes,
    )

    log_file = make_log_file(args.log_dir, "joint_nudge", args.no_log)
    print(f"log_file: {log_file if log_file else 'disabled'}")
    start = time.time()
    i = 0
    while time.time() - start < args.duration:
        arm.set_joint_positions(target)
        now = time.time()
        observed = finite_or_raise("joint_pos", arm.get_joint_positions())
        append_jsonl(
            log_file,
            {
                "t": now,
                "sample": i,
                "joint": args.joint,
                "delta": args.delta,
                "target": target,
                "observed_joint_pos": observed,
            },
        )
        if i % max(1, int(0.2 / args.dt)) == 0:
            print(f"[{now - start:05.2f}s] observed_joint_pos={fmt(observed)}")
        i += 1
        time.sleep(args.dt)

    print("joint nudge command window complete")
    print("Observe the arm and status before sending any return or next command.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
