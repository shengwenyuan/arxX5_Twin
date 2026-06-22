#!/usr/bin/env python3
import argparse
import time

from x5_stage2_common import add_common_args, append_jsonl, make_log_file


def import_ros2():
    try:
        import rclpy
        from rclpy.node import Node
        from arx5_arm_msg.msg import RobotStatus
    except Exception as exc:
        raise SystemExit(
            "Failed to import ROS2 packages. In this terminal run:\n"
            "  source /opt/ros/humble/setup.bash\n"
            "  cd /home/yanziwei/swy/arx_twin/ARX_X5/ROS2/X5_ws\n"
            "  source install/setup.bash"
        ) from exc
    return rclpy, Node, RobotStatus


def status_payload(msg, phase: str) -> dict:
    joint_pos = list(msg.joint_pos)
    joint_vel = list(msg.joint_vel)
    joint_cur = list(msg.joint_cur)
    return {
        "t": time.time(),
        "phase": phase,
        "ros_stamp_sec": int(msg.header.stamp.sec),
        "ros_stamp_nanosec": int(msg.header.stamp.nanosec),
        "end_pos": list(msg.end_pos),
        "joint_pos": joint_pos,
        "joint_vel": joint_vel,
        "joint_cur": joint_cur,
        "gripper_pos": joint_pos[6] if len(joint_pos) > 6 else None,
        "gripper_vel": joint_vel[6] if len(joint_vel) > 6 else None,
        "gripper_cur": joint_cur[6] if len(joint_cur) > 6 else None,
    }


def main() -> int:
    parser = argparse.ArgumentParser(description="Read-only ROS2 gripper status monitor.")
    add_common_args(parser)
    parser.add_argument("--topic", default="/arm_status", help="RobotStatus topic, default: /arm_status")
    parser.add_argument("--duration", type=float, default=10.0, help="Monitor duration in seconds")
    parser.add_argument("--print-every", type=float, default=0.5, help="Console print period in seconds")
    args = parser.parse_args()

    rclpy, Node, RobotStatus = import_ros2()
    log_file = make_log_file(args.log_dir, "ros_gripper_monitor", args.no_log)
    print(f"log_file: {log_file if log_file else 'disabled'}")

    class Monitor(Node):
        def __init__(self):
            super().__init__("x5_ros_gripper_monitor")
            self.last_print = 0.0
            self.sub = self.create_subscription(RobotStatus, args.topic, self.cb, 10)

        def cb(self, msg):
            payload = status_payload(msg, "monitor")
            append_jsonl(log_file, payload)
            now = time.time()
            if now - self.last_print >= args.print_every:
                print(
                    "gripper "
                    f"pos={payload['gripper_pos']:.6f} "
                    f"vel={payload['gripper_vel']:.6f} "
                    f"cur={payload['gripper_cur']:.6f}",
                    flush=True,
                )
                self.last_print = now

    rclpy.init()
    node = Monitor()
    end = time.time() + args.duration
    try:
        while rclpy.ok() and time.time() < end:
            rclpy.spin_once(node, timeout_sec=0.1)
    finally:
        node.destroy_node()
        rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
