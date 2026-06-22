from __future__ import annotations

from .joint_mapping import StatusMappingError, format_mirror_command, mirror_command_from_robot_status
from .ros_mirror_node import import_ros_dependencies
from .udp_joint_stream import DEFAULT_UDP_HOST, DEFAULT_UDP_PORT, UdpMirrorSender


def make_node_class(node_base, robot_status_type):
    class X5StatusUdpBridge(node_base):
        def __init__(self):
            super().__init__("x5_status_udp_bridge")

            self.declare_parameter("status_topic", "/arm_status")
            self.declare_parameter("udp_host", DEFAULT_UDP_HOST)
            self.declare_parameter("udp_port", DEFAULT_UDP_PORT)
            self.declare_parameter("log_every_n", 100)

            self.status_topic = self.get_parameter("status_topic").value
            self.udp_host = self.get_parameter("udp_host").value
            self.udp_port = int(self.get_parameter("udp_port").value)
            self.log_every_n = int(self.get_parameter("log_every_n").value)
            self.message_count = 0

            self.sender = UdpMirrorSender(self.udp_host, self.udp_port)
            self.subscription = self.create_subscription(robot_status_type, self.status_topic, self._on_status, 10)
            self.get_logger().info(
                f"Forwarding {self.status_topic} to udp://{self.udp_host}:{self.udp_port}; "
                "publishing to the arm is disabled"
            )

        def _on_status(self, msg) -> None:
            try:
                command = mirror_command_from_robot_status(msg)
            except StatusMappingError as exc:
                self.get_logger().error(f"Dropping RobotStatus: {exc}")
                return

            self.message_count += 1
            self.sender.send(command, sequence=self.message_count)
            if self.log_every_n > 0 and self.message_count % self.log_every_n == 0:
                self.get_logger().info(format_mirror_command(command))

        def destroy_node(self):
            self.sender.close()
            super().destroy_node()

    return X5StatusUdpBridge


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
