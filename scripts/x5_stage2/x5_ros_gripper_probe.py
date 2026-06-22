#!/usr/bin/env python3
import argparse
import time

from x5_stage2_common import add_common_args, append_jsonl, make_log_file, require_run_confirmation
from x5_ros_gripper_monitor import import_ros2, status_payload


def main() -> int:
    parser = argparse.ArgumentParser(description="ROS2 gripper trigger probe with /arm_status logging.")
    add_common_args(parser)
    parser.add_argument("--status-topic", default="/arm_status", help="RobotStatus topic")
    parser.add_argument("--cmd-topic", default="/arm_cmd", help="RobotCmd topic")
    parser.add_argument("--target", type=float, required=True, help="Gripper command to publish")
    parser.add_argument("--mode", type=int, default=5, help="RobotCmd mode, default: 5 position hold")
    parser.add_argument("--hold", type=float, default=0.15, help="Hold time after trigger command")
    parser.add_argument("--before", type=float, default=1.0, help="Pre-trigger status logging seconds")
    parser.add_argument("--after", type=float, default=2.0, help="Post-trigger status logging seconds")
    parser.add_argument("--min-target", type=float, default=-0.5, help="Minimum allowed target")
    parser.add_argument("--max-target", type=float, default=0.5, help="Maximum allowed target")
    parser.add_argument("--stop-target", type=float, default=0.0, help="Optional follow-up gripper command")
    parser.add_argument("--stop-repeats", type=int, default=0, help="Follow-up command repeat count, default: 0")
    parser.add_argument("--stop-dt", type=float, default=0.05, help="Follow-up command repeat period")
    parser.add_argument("--wait-timeout", type=float, default=5.0, help="Seconds to wait for first status")
    parser.add_argument("--yes", action="store_true", help="Skip interactive RUN confirmation")
    args = parser.parse_args()

    if not args.min_target <= args.target <= args.max_target:
        raise SystemExit(f"--target {args.target} outside safe range [{args.min_target}, {args.max_target}]")

    rclpy, Node, RobotStatus = import_ros2()
    from arx5_arm_msg.msg import RobotCmd

    log_file = make_log_file(args.log_dir, "ros_gripper_probe", args.no_log)
    print(f"log_file: {log_file if log_file else 'disabled'}")

    class Probe(Node):
        def __init__(self):
            super().__init__("x5_ros_gripper_probe")
            self.latest_msg = None
            self.phase = "init"
            self.sub = self.create_subscription(RobotStatus, args.status_topic, self.status_cb, 10)
            self.pub = self.create_publisher(RobotCmd, args.cmd_topic, 10)

        def status_cb(self, msg):
            self.latest_msg = msg
            append_jsonl(log_file, status_payload(msg, self.phase))

        def publish_gripper(self, gripper, label):
            if self.latest_msg is None:
                raise RuntimeError("No /arm_status received yet")
            cmd = RobotCmd()
            cmd.header.stamp = self.get_clock().now().to_msg()
            cmd.end_pos = list(self.latest_msg.end_pos)
            cmd.joint_pos = list(self.latest_msg.joint_pos[:6])
            cmd.gripper = float(gripper)
            cmd.mode = int(args.mode)
            append_jsonl(
                log_file,
                {
                    "t": time.time(),
                    "phase": self.phase,
                    "event": "publish_gripper",
                    "label": label,
                    "gripper": float(gripper),
                    "mode": int(args.mode),
                    "cmd_end_pos": list(cmd.end_pos),
                    "cmd_joint_pos": list(cmd.joint_pos),
                },
            )
            self.pub.publish(cmd)

    rclpy.init()
    node = Probe()

    def spin_for(duration, phase):
        node.phase = phase
        end = time.time() + duration
        while rclpy.ok() and time.time() < end:
            rclpy.spin_once(node, timeout_sec=0.05)

    try:
        wait_start = time.time()
        while node.latest_msg is None and time.time() - wait_start < args.wait_timeout:
            rclpy.spin_once(node, timeout_sec=0.1)
        if node.latest_msg is None:
            raise SystemExit(f"No status received from {args.status_topic}; aborting without publishing")

        print("latest gripper status before probe:")
        payload = status_payload(node.latest_msg, "latest_before_confirmation")
        print(
            f"  pos={payload['gripper_pos']:.6f} "
            f"vel={payload['gripper_vel']:.6f} "
            f"cur={payload['gripper_cur']:.6f}"
        )
        require_run_confirmation(
            f"publish /arm_cmd gripper={args.target:.3f}, mode={args.mode}; "
            f"follow-up {args.stop_target:.3f} x{args.stop_repeats}",
            args.yes,
        )

        spin_for(args.before, "before_trigger")
        node.phase = "trigger"
        node.publish_gripper(args.target, "trigger")
        spin_for(args.hold, "during_hold")
        for i in range(args.stop_repeats):
            node.phase = "stop"
            node.publish_gripper(args.stop_target, f"stop_{i}")
            spin_for(args.stop_dt, "after_stop_publish")
        spin_for(args.after, "after_probe")
    finally:
        node.destroy_node()
        rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
