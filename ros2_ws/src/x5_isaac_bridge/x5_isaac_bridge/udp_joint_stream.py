from __future__ import annotations

import json
import socket
from typing import Sequence

from .joint_mapping import ARM_JOINT_NAMES, MirrorCommand, StatusMappingError, mirror_command_from_joint_positions


DEFAULT_UDP_HOST = "127.0.0.1"
DEFAULT_UDP_PORT = 5095
SCHEMA = "x5_mirror_command.v1"


def encode_mirror_command(command: MirrorCommand, *, sequence: int | None = None) -> bytes:
    payload: dict[str, object] = {
        "schema": SCHEMA,
        "joint_names": list(command.joint_names),
        "joint_positions": list(command.joint_positions),
        "raw_gripper_position": command.raw_gripper_position,
        "gripper_joint_names": list(command.gripper_joint_names),
        "gripper_joint_positions": list(command.gripper_joint_positions),
        "raw_joint_positions": list(command.raw_joint_positions),
        "stamp_sec": command.stamp_sec,
        "stamp_nanosec": command.stamp_nanosec,
    }
    if sequence is not None:
        payload["sequence"] = int(sequence)
    return json.dumps(payload, separators=(",", ":"), sort_keys=True).encode("utf-8")


def decode_mirror_command(
    packet: bytes,
    *,
    default_joint_names: Sequence[str] = ARM_JOINT_NAMES,
) -> MirrorCommand:
    try:
        payload = json.loads(packet.decode("utf-8"))
    except UnicodeDecodeError as exc:
        raise StatusMappingError("UDP packet is not UTF-8 JSON") from exc
    except json.JSONDecodeError as exc:
        raise StatusMappingError("UDP packet is not valid JSON") from exc

    if not isinstance(payload, dict):
        raise StatusMappingError("UDP packet must contain a JSON object")
    schema = payload.get("schema")
    if schema not in {None, SCHEMA}:
        raise StatusMappingError(f"Unsupported UDP schema: {schema}")

    joint_names = payload.get("joint_names", default_joint_names)
    joint_positions = payload.get("raw_joint_positions", payload.get("joint_positions"))
    if joint_positions is None:
        raise StatusMappingError("UDP packet is missing joint positions")

    return mirror_command_from_joint_positions(
        joint_positions,
        joint_names=joint_names,
        stamp_sec=payload.get("stamp_sec"),
        stamp_nanosec=payload.get("stamp_nanosec"),
    )


class UdpMirrorSender:
    def __init__(self, host: str = DEFAULT_UDP_HOST, port: int = DEFAULT_UDP_PORT) -> None:
        self._address = (host, int(port))
        self._socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)

    def send(self, command: MirrorCommand, *, sequence: int | None = None) -> None:
        self._socket.sendto(encode_mirror_command(command, sequence=sequence), self._address)

    def close(self) -> None:
        self._socket.close()


class UdpMirrorReceiver:
    def __init__(
        self,
        bind_host: str = DEFAULT_UDP_HOST,
        port: int = DEFAULT_UDP_PORT,
        *,
        max_packet_size: int = 8192,
    ) -> None:
        self._max_packet_size = int(max_packet_size)
        self._socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self._socket.bind((bind_host, int(port)))
        self._socket.setblocking(False)

    def recv_latest(self) -> MirrorCommand | None:
        latest = None
        while True:
            try:
                packet, _address = self._socket.recvfrom(self._max_packet_size)
            except BlockingIOError:
                return latest
            latest = decode_mirror_command(packet)

    def close(self) -> None:
        self._socket.close()
