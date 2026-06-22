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


def main() -> int:
    parser = argparse.ArgumentParser(description="X5 stage-2 gravity compensation check.")
    add_common_args(parser)
    parser.add_argument("--duration", type=float, default=3.0, help="Run duration in seconds, default: 3.0")
    parser.add_argument("--dt", type=float, default=0.01, help="Command period in seconds, default: 0.01")
    parser.add_argument("--print-every", type=float, default=0.2, help="Print period in seconds, default: 0.2")
    parser.add_argument("--yes", action="store_true", help="Skip interactive RUN confirmation")
    args = parser.parse_args()

    require_run_confirmation(f"gravity compensation for {args.duration:.2f}s", args.yes)
    log_file = make_log_file(args.log_dir, "gravity_comp", args.no_log)
    print(f"log_file: {log_file if log_file else 'disabled'}")
    arm = create_arm(args.can, args.type)

    start = time.time()
    next_print = start
    i = 0
    while time.time() - start < args.duration:
        arm.gravity_compensation()
        now = time.time()
        if now >= next_print:
            joint_pos = finite_or_raise("joint_pos", arm.get_joint_positions())
            joint_cur = finite_or_raise("joint_cur", arm.get_joint_currents())
            append_jsonl(
                log_file,
                {"t": now, "sample": i, "mode": "gravity_comp", "joint_pos": joint_pos, "joint_cur": joint_cur},
            )
            print(f"[{now - start:05.2f}s] joint_pos={fmt(joint_pos)} joint_cur={fmt(joint_cur)}")
            next_print = now + args.print_every
        i += 1
        time.sleep(args.dt)

    print("gravity compensation check complete")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
