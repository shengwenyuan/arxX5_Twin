#!/usr/bin/env python3
import argparse
import os
import time

from x5_stage2_common import (
    add_common_args,
    append_jsonl,
    create_arm,
    make_log_file,
    require_run_confirmation,
)


def main() -> int:
    parser = argparse.ArgumentParser(description="X5-2023 SDK gripper pulse check.")
    add_common_args(parser)
    parser.add_argument("--target", type=float, required=True, help="Signed gripper pulse command")
    parser.add_argument("--hold", type=float, default=0.15, help="Pulse duration in seconds, default: 0.15")
    parser.add_argument("--min-target", type=float, default=-0.5, help="Minimum allowed target, default: -0.5")
    parser.add_argument("--max-target", type=float, default=0.5, help="Maximum allowed target, default: 0.5")
    parser.add_argument("--stop-target", type=float, default=0.0, help="Optional follow-up command after pulse")
    parser.add_argument("--stop-repeats", type=int, default=0, help="Follow-up command repeat count, default: 0")
    parser.add_argument("--stop-dt", type=float, default=0.05, help="Delay between follow-up commands")
    parser.add_argument(
        "--normal-exit",
        action="store_true",
        help="Use normal Python exit instead of os._exit; only use after SDK cleanup is known to return",
    )
    parser.add_argument("--yes", action="store_true", help="Skip interactive RUN confirmation")
    args = parser.parse_args()

    if not args.min_target <= args.target <= args.max_target:
        raise SystemExit(
            f"--target {args.target} is outside allowed safe pulse range [{args.min_target}, {args.max_target}]"
        )
    if args.type != 0:
        raise SystemExit("This gripper script is only enabled for X5-2023. Use --type 0.")

    require_run_confirmation(
        f"SDK gripper pulse {args.target:.3f} for {args.hold:.2f}s; "
        f"follow-up {args.stop_target:.3f} x{args.stop_repeats}",
        args.yes,
    )

    log_file = make_log_file(args.log_dir, "sdk_gripper_step", args.no_log)
    print(f"log_file: {log_file if log_file else 'disabled'}")
    print(f"creating SingleArm(can={args.can}, type={args.type})", flush=True)
    arm = create_arm(args.can, args.type)
    print(f"sending set_gripper_pos({args.target:.3f}) pulse", flush=True)
    append_jsonl(
        log_file,
        {
            "t": time.time(),
            "event": "before_pulse_set_gripper_pos",
            "target": args.target,
            "hold": args.hold,
            "type": args.type,
        },
    )
    arm.set_gripper_pos(args.target)
    append_jsonl(
        log_file,
        {"t": time.time(), "event": "after_pulse_set_gripper_pos", "target": args.target, "type": args.type},
    )
    print(f"pulse command returned; holding {args.hold:.2f}s", flush=True)
    time.sleep(args.hold)

    print(f"sending follow-up set_gripper_pos({args.stop_target:.3f}) x{args.stop_repeats}", flush=True)
    for i in range(args.stop_repeats):
        append_jsonl(
            log_file,
            {
                "t": time.time(),
                "event": "before_stop_set_gripper_pos",
                "target": args.stop_target,
                "repeat": i,
                "type": args.type,
            },
        )
        arm.set_gripper_pos(args.stop_target)
        append_jsonl(
            log_file,
            {
                "t": time.time(),
                "event": "after_stop_set_gripper_pos",
                "target": args.stop_target,
                "repeat": i,
                "type": args.type,
            },
        )
        time.sleep(args.stop_dt)

    if args.stop_repeats:
        print("SDK gripper pulse complete and follow-up command sent", flush=True)
    else:
        print("SDK gripper pulse complete; no follow-up command sent", flush=True)
    if not args.normal_exit:
        os._exit(0)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
