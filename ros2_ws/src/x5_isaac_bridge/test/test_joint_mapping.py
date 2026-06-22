import math
import sys
import unittest
from pathlib import Path


PACKAGE_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PACKAGE_ROOT))

from x5_isaac_bridge.isaac_adapter import DryRunSink
from x5_isaac_bridge.joint_mapping import (
    ARM_JOINT_NAMES,
    StatusMappingError,
    mirror_command_from_joint_positions,
    mirror_command_from_robot_status,
)
from x5_isaac_bridge.udp_joint_stream import decode_mirror_command, encode_mirror_command


class Stamp:
    sec = 12
    nanosec = 34


class Header:
    stamp = Stamp()


class RobotStatusLike:
    header = Header()

    def __init__(self, joint_pos):
        self.joint_pos = joint_pos


class JointMappingTest(unittest.TestCase):
    def test_maps_first_six_joints_and_keeps_raw_gripper(self):
        command = mirror_command_from_joint_positions([0, 1, 2, 3, 4, 5, 0.123])
        self.assertEqual(command.joint_names, ARM_JOINT_NAMES)
        self.assertEqual(command.joint_positions, (0.0, 1.0, 2.0, 3.0, 4.0, 5.0))
        self.assertEqual(command.raw_gripper_position, 0.123)

    def test_reads_stamp_from_robot_status_like_message(self):
        command = mirror_command_from_robot_status(RobotStatusLike([0, 0, 0, 0, 0, 0, 1.0]))
        self.assertEqual(command.stamp_sec, 12)
        self.assertEqual(command.stamp_nanosec, 34)

    def test_rejects_short_joint_vector(self):
        with self.assertRaises(StatusMappingError):
            mirror_command_from_joint_positions([0, 1, 2])

    def test_rejects_non_finite_joint_vector(self):
        with self.assertRaises(StatusMappingError):
            mirror_command_from_joint_positions([0, 1, 2, 3, 4, math.nan])

    def test_dry_run_sink_records_commands(self):
        sink = DryRunSink()
        command = mirror_command_from_joint_positions([0, 1, 2, 3, 4, 5, 6])
        sink.apply(command)
        self.assertIs(sink.last_command, command)
        self.assertEqual(sink.history, [command])

    def test_udp_round_trip_preserves_mirror_command(self):
        command = mirror_command_from_joint_positions(
            [0, 1, 2, 3, 4, 5, 0.4],
            stamp_sec=56,
            stamp_nanosec=78,
        )
        decoded = decode_mirror_command(encode_mirror_command(command, sequence=9))
        self.assertEqual(decoded.joint_names, command.joint_names)
        self.assertEqual(decoded.joint_positions, command.joint_positions)
        self.assertEqual(decoded.raw_gripper_position, command.raw_gripper_position)
        self.assertEqual(decoded.stamp_sec, 56)
        self.assertEqual(decoded.stamp_nanosec, 78)


if __name__ == "__main__":
    unittest.main()
