import math
import sys
import unittest
from pathlib import Path


PACKAGE_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PACKAGE_ROOT))

from x5_isaac_bridge.isaac_adapter import DryRunSink, compose_joint_targets
from x5_isaac_bridge.joint_mapping import (
    ARM_JOINT_NAMES,
    GRIPPER_JOINT_NAMES,
    X5_2023_GRIPPER_CLOSED_RAW,
    X5_2023_GRIPPER_GAP_METERS_PER_RAW,
    StatusMappingError,
    format_mirror_command,
    gripper_joint_positions_from_raw,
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
        self.assertEqual(command.gripper_joint_names, GRIPPER_JOINT_NAMES)
        self.assertEqual(command.gripper_joint_positions, (0.0, 0.0))

    def test_maps_2023_raw_gripper_to_provisional_symmetric_prismatic_joints(self):
        raw = -0.093081
        command = mirror_command_from_joint_positions([0, 1, 2, 3, 4, 5, raw])
        expected_finger = (X5_2023_GRIPPER_CLOSED_RAW - raw) * X5_2023_GRIPPER_GAP_METERS_PER_RAW * 0.5
        self.assertEqual(command.gripper_joint_names, ("joint7", "joint8"))
        self.assertAlmostEqual(command.gripper_joint_positions[0], expected_finger, places=7)
        self.assertAlmostEqual(command.gripper_joint_positions[1], expected_finger, places=7)

    def test_gripper_mapping_clamps_closed_and_limit(self):
        self.assertEqual(gripper_joint_positions_from_raw(0.0), (0.0, 0.0))
        self.assertEqual(gripper_joint_positions_from_raw(-9.0), (0.044, 0.044))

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

    def test_isaac_target_composition_omits_gripper_by_default(self):
        command = mirror_command_from_joint_positions([0, 1, 2, 3, 4, 5, -0.093081])
        positions, indices = compose_joint_targets(command, range(6), (6, 7))
        self.assertEqual(positions, list(command.joint_positions))
        self.assertEqual(indices, [0, 1, 2, 3, 4, 5])

    def test_isaac_target_composition_can_include_gripper(self):
        command = mirror_command_from_joint_positions([0, 1, 2, 3, 4, 5, -0.093081])
        positions, indices = compose_joint_targets(command, range(6), (6, 7), apply_gripper=True)
        self.assertEqual(positions, list(command.joint_positions + command.gripper_joint_positions))
        self.assertEqual(indices, [0, 1, 2, 3, 4, 5, 6, 7])

    def test_log_format_omits_provisional_gripper_targets_by_default(self):
        command = mirror_command_from_joint_positions([0, 1, 2, 3, 4, 5, -0.093081])
        line = format_mirror_command(command)
        self.assertIn("raw_gripper=-0.093081", line)
        self.assertNotIn("joint7", line)
        self.assertNotIn("provisional_gripper_targets", line)

    def test_log_format_can_include_provisional_gripper_targets(self):
        command = mirror_command_from_joint_positions([0, 1, 2, 3, 4, 5, -0.093081])
        line = format_mirror_command(command, include_gripper_targets=True)
        self.assertIn("provisional_gripper_targets=(joint7=", line)
        self.assertIn("joint8=", line)
        self.assertIn("raw_gripper=-0.093081", line)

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
        self.assertEqual(decoded.gripper_joint_names, command.gripper_joint_names)
        self.assertEqual(decoded.gripper_joint_positions, command.gripper_joint_positions)
        self.assertEqual(decoded.stamp_sec, 56)
        self.assertEqual(decoded.stamp_nanosec, 78)


if __name__ == "__main__":
    unittest.main()
