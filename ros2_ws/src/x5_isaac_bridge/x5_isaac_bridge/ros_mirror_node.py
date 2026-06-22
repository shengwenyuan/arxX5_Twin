from __future__ import annotations

from typing import Sequence

from .isaac_adapter import create_sink
from .joint_mapping import (
    ARM_JOINT_NAMES,
    GRIPPER_JOINT_NAMES,
    StatusMappingError,
    format_mirror_command,
    mirror_command_from_robot_status,
)


def import_ros_dependencies():
    try:
        import rclpy
        from rclpy.node import Node
        from arx5_arm_msg.msg import RobotStatus
    except Exception as exc:
        raise SystemExit(
            "Failed to import ROS2 packages. Source ROS Humble and the ARX message workspace first:\n"
            "  source /opt/ros/humble/setup.bash\n"
            "  source /home/yanziwei/swy/arx_twin/ARX_X5/ROS2/X5_ws/install/setup.bash"
        ) from exc
    return rclpy, Node, RobotStatus


def make_node_class(
    node_base,
    robot_status_type,
    *,
    default_backend: str = "dry-run",
    default_robot_prim_path: str = "/World/X5",
    default_joint_names: Sequence[str] = ARM_JOINT_NAMES,
    default_gripper_joint_names: Sequence[str] = GRIPPER_JOINT_NAMES,
    default_enable_gripper_mirror: bool = False,
):
    class X5IsaacMirrorNode(node_base):
        def __init__(self):
            super().__init__("x5_isaac_mirror")

            self.declare_parameter("status_topic", "/arm_status")
            self.declare_parameter("backend", default_backend)
            self.declare_parameter("robot_prim_path", default_robot_prim_path)
            self.declare_parameter("apply_mode", "action")
            self.declare_parameter("arm_joint_names", list(default_joint_names))
            self.declare_parameter("gripper_joint_names", list(default_gripper_joint_names))
            self.declare_parameter("enable_gripper_mirror", bool(default_enable_gripper_mirror))
            self.declare_parameter("log_every_n", 100)

            self.status_topic = self.get_parameter("status_topic").value
            self.backend = self.get_parameter("backend").value
            self.robot_prim_path = self.get_parameter("robot_prim_path").value
            self.apply_mode = self.get_parameter("apply_mode").value
            self.arm_joint_names = tuple(self.get_parameter("arm_joint_names").value)
            self.gripper_joint_names = tuple(self.get_parameter("gripper_joint_names").value)
            self.enable_gripper_mirror = bool(self.get_parameter("enable_gripper_mirror").value)
            self.log_every_n = int(self.get_parameter("log_every_n").value)
            self.message_count = 0

            self.sink = create_sink(
                self.backend,
                robot_prim_path=self.robot_prim_path,
                joint_names=self.arm_joint_names,
                gripper_joint_names=self.gripper_joint_names,
                apply_gripper=self.enable_gripper_mirror,
                apply_mode=self.apply_mode,
            )
            self.subscription = self.create_subscription(robot_status_type, self.status_topic, self._on_status, 10)
            self.get_logger().info(
                f"X5 Isaac mirror subscribed to {self.status_topic}; backend={self.backend}; "
                f"enable_gripper_mirror={self.enable_gripper_mirror}; publishing is disabled"
            )

        def _on_status(self, msg) -> None:
            try:
                command = mirror_command_from_robot_status(
                    msg,
                    joint_names=self.arm_joint_names,
                    gripper_joint_names=self.gripper_joint_names,
                )
            except StatusMappingError as exc:
                self.get_logger().error(f"Dropping RobotStatus: {exc}")
                return

            self.sink.apply(command)
            self.message_count += 1
            if self.log_every_n > 0 and self.message_count % self.log_every_n == 0:
                self.get_logger().info(
                    format_mirror_command(command, include_gripper_targets=self.enable_gripper_mirror)
                )

    return X5IsaacMirrorNode


def main(args=None) -> int:
    rclpy, Node, RobotStatus = import_ros_dependencies()
    rclpy.init(args=args)
    node = make_node_class(Node, RobotStatus)()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
