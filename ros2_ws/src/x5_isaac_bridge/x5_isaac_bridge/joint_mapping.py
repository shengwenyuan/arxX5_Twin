from __future__ import annotations

from dataclasses import dataclass
from math import isfinite
from typing import Iterable, Sequence


ARM_JOINT_NAMES = ("joint1", "joint2", "joint3", "joint4", "joint5", "joint6")
GRIPPER_JOINT_NAMES = ("joint7", "joint8")


class StatusMappingError(ValueError):
    """Raised when a RobotStatus message cannot be mirrored safely."""


@dataclass(frozen=True)
class MirrorCommand:
    joint_names: tuple[str, ...]
    joint_positions: tuple[float, ...]
    raw_gripper_position: float | None
    raw_joint_positions: tuple[float, ...]
    stamp_sec: int | None = None
    stamp_nanosec: int | None = None

    def as_log_dict(self) -> dict[str, object]:
        return {
            "joint_names": list(self.joint_names),
            "joint_positions": list(self.joint_positions),
            "raw_gripper_position": self.raw_gripper_position,
            "raw_joint_positions": list(self.raw_joint_positions),
            "stamp_sec": self.stamp_sec,
            "stamp_nanosec": self.stamp_nanosec,
        }


def _as_finite_tuple(name: str, values: Iterable[float], min_len: int) -> tuple[float, ...]:
    try:
        result = tuple(float(value) for value in values)
    except TypeError as exc:
        raise StatusMappingError(f"{name} is not iterable") from exc
    except ValueError as exc:
        raise StatusMappingError(f"{name} contains a non-numeric value") from exc

    if len(result) < min_len:
        raise StatusMappingError(f"{name} must contain at least {min_len} values, got {len(result)}")
    bad = [value for value in result if not isfinite(value)]
    if bad:
        raise StatusMappingError(f"{name} contains non-finite values: {bad}")
    return result


def _stamp_parts(msg) -> tuple[int | None, int | None]:
    header = getattr(msg, "header", None)
    stamp = getattr(header, "stamp", None)
    if stamp is None:
        return None, None
    sec = getattr(stamp, "sec", None)
    nanosec = getattr(stamp, "nanosec", None)
    return int(sec) if sec is not None else None, int(nanosec) if nanosec is not None else None


def mirror_command_from_joint_positions(
    joint_pos: Iterable[float],
    *,
    joint_names: Sequence[str] = ARM_JOINT_NAMES,
    stamp_sec: int | None = None,
    stamp_nanosec: int | None = None,
) -> MirrorCommand:
    names = tuple(str(name) for name in joint_names)
    if len(names) != 6:
        raise StatusMappingError(f"Expected 6 arm joint names, got {len(names)}")

    raw_positions = _as_finite_tuple("joint_pos", joint_pos, min_len=6)
    return MirrorCommand(
        joint_names=names,
        joint_positions=raw_positions[:6],
        raw_gripper_position=raw_positions[6] if len(raw_positions) > 6 else None,
        raw_joint_positions=raw_positions,
        stamp_sec=stamp_sec,
        stamp_nanosec=stamp_nanosec,
    )


def mirror_command_from_robot_status(
    msg,
    *,
    joint_names: Sequence[str] = ARM_JOINT_NAMES,
) -> MirrorCommand:
    stamp_sec, stamp_nanosec = _stamp_parts(msg)
    return mirror_command_from_joint_positions(
        getattr(msg, "joint_pos", ()),
        joint_names=joint_names,
        stamp_sec=stamp_sec,
        stamp_nanosec=stamp_nanosec,
    )


def format_mirror_command(command: MirrorCommand) -> str:
    pairs = ", ".join(
        f"{name}={position:.5f}" for name, position in zip(command.joint_names, command.joint_positions)
    )
    return f"{pairs}; raw_gripper={command.raw_gripper_position}"
