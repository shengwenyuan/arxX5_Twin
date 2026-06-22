from __future__ import annotations

from dataclasses import dataclass, field
from typing import Protocol, Sequence

from .joint_mapping import ARM_JOINT_NAMES, GRIPPER_JOINT_NAMES, MirrorCommand


class MirrorSink(Protocol):
    def apply(self, command: MirrorCommand) -> None:
        ...


@dataclass
class DryRunSink:
    last_command: MirrorCommand | None = None
    history: list[MirrorCommand] = field(default_factory=list)

    def apply(self, command: MirrorCommand) -> None:
        self.last_command = command
        self.history.append(command)


def compose_joint_targets(
    command: MirrorCommand,
    joint_indices: Sequence[int],
    gripper_joint_indices: Sequence[int] = (),
    *,
    apply_gripper: bool = False,
) -> tuple[list[float], list[int]]:
    joint_positions = list(command.joint_positions)
    indices = list(joint_indices)
    if apply_gripper and command.gripper_joint_positions:
        joint_positions.extend(command.gripper_joint_positions)
        indices.extend(gripper_joint_indices)
    return joint_positions, indices


class IsaacArticulationSink:
    def __init__(
        self,
        robot_prim_path: str,
        joint_names: Sequence[str] = ARM_JOINT_NAMES,
        *,
        gripper_joint_names: Sequence[str] = GRIPPER_JOINT_NAMES,
        apply_gripper: bool = False,
        apply_mode: str = "action",
        initialize: bool = True,
    ) -> None:
        if apply_mode not in {"action", "teleport"}:
            raise ValueError(f"Unsupported apply_mode: {apply_mode}")

        import numpy as np
        from isaacsim.core.prims import SingleArticulation
        from isaacsim.core.utils.types import ArticulationAction

        self._np = np
        self._action_type = ArticulationAction
        self._apply_mode = apply_mode
        self._apply_gripper = bool(apply_gripper)
        self._articulation = SingleArticulation(prim_path=robot_prim_path, name="x5_isaac_mirror")
        if initialize:
            self._articulation.initialize()

        self._joint_names = tuple(joint_names)
        self._joint_indices = self._resolve_joint_indices(self._joint_names)
        self._gripper_joint_names = tuple(gripper_joint_names)
        self._gripper_joint_indices = (
            self._resolve_joint_indices(self._gripper_joint_names) if self._apply_gripper else ()
        )

    @property
    def joint_indices(self) -> tuple[int, ...]:
        return self._joint_indices

    @property
    def gripper_joint_indices(self) -> tuple[int, ...]:
        return self._gripper_joint_indices

    def _resolve_joint_indices(self, joint_names: Sequence[str]) -> tuple[int, ...]:
        available = tuple(self._articulation.dof_names)
        missing = [name for name in joint_names if name not in available]
        if missing:
            raise RuntimeError(f"Missing Isaac DOF names {missing}; available DOFs: {available}")
        return tuple(int(self._articulation.get_dof_index(name)) for name in joint_names)

    def apply(self, command: MirrorCommand) -> None:
        joint_positions, joint_indices = compose_joint_targets(
            command,
            self._joint_indices,
            self._gripper_joint_indices,
            apply_gripper=self._apply_gripper,
        )
        positions = self._np.array(joint_positions, dtype=self._np.float32)
        indices = self._np.array(joint_indices, dtype=self._np.int32)
        if self._apply_mode == "teleport":
            self._articulation.set_joint_positions(positions, joint_indices=indices)
            return
        action = self._action_type(joint_positions=positions, joint_indices=indices)
        self._articulation.apply_action(action)


def create_sink(
    backend: str,
    *,
    robot_prim_path: str,
    joint_names: Sequence[str] = ARM_JOINT_NAMES,
    gripper_joint_names: Sequence[str] = GRIPPER_JOINT_NAMES,
    apply_gripper: bool = False,
    apply_mode: str = "action",
) -> MirrorSink:
    if backend == "dry-run":
        return DryRunSink()
    if backend == "isaac":
        return IsaacArticulationSink(
            robot_prim_path,
            joint_names,
            gripper_joint_names=gripper_joint_names,
            apply_gripper=apply_gripper,
            apply_mode=apply_mode,
        )
    raise ValueError(f"Unsupported mirror backend: {backend}")
