from __future__ import annotations

from dataclasses import dataclass, field
from typing import Protocol, Sequence

from .joint_mapping import ARM_JOINT_NAMES, MirrorCommand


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


class IsaacArticulationSink:
    def __init__(
        self,
        robot_prim_path: str,
        joint_names: Sequence[str] = ARM_JOINT_NAMES,
        *,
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
        self._articulation = SingleArticulation(prim_path=robot_prim_path, name="x5_isaac_mirror")
        if initialize:
            self._articulation.initialize()

        self._joint_names = tuple(joint_names)
        self._joint_indices = self._resolve_joint_indices(self._joint_names)

    @property
    def joint_indices(self) -> tuple[int, ...]:
        return self._joint_indices

    def _resolve_joint_indices(self, joint_names: Sequence[str]) -> tuple[int, ...]:
        available = tuple(self._articulation.dof_names)
        missing = [name for name in joint_names if name not in available]
        if missing:
            raise RuntimeError(f"Missing Isaac DOF names {missing}; available DOFs: {available}")
        return tuple(int(self._articulation.get_dof_index(name)) for name in joint_names)

    def apply(self, command: MirrorCommand) -> None:
        positions = self._np.array(command.joint_positions, dtype=self._np.float32)
        indices = self._np.array(self._joint_indices, dtype=self._np.int32)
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
    apply_mode: str = "action",
) -> MirrorSink:
    if backend == "dry-run":
        return DryRunSink()
    if backend == "isaac":
        return IsaacArticulationSink(robot_prim_path, joint_names, apply_mode=apply_mode)
    raise ValueError(f"Unsupported mirror backend: {backend}")
