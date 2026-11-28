"""Sparse ``JointCommand`` fan-out for the Forge robot router.

A global joint command is sliced into one sparse command per owning sub-robot,
using that sub-robot's local joint names. Sub-robots that own none of the
targeted joints are not emitted at all: the router never invents a command for
an arm it was not asked to move.
"""

from __future__ import annotations

import math
from collections.abc import Sequence

from forge_msgs import JointCommand

from .config import RouterConfig

_COMMAND_CHANNELS = ("position", "velocity", "effort", "kp", "kd")


def _slice_channel(values: Sequence[float], indices: Sequence[int]) -> list[float]:
    """Slice a command channel at ``indices``; an omitted channel stays omitted."""

    if not values:
        return []
    return [values[index] for index in indices]


class ActionHandler:
    """Split one global ``JointCommand`` into per-sub-robot sparse commands."""

    def __init__(self, config: RouterConfig) -> None:
        self._sub_robots = tuple(config.sub_robots.values())
        # global joint name -> (sub_robot_id, local joint name)
        self._owners: dict[str, tuple[str, str]] = {}
        for sub_robot in self._sub_robots:
            for local_joint, global_joint in sub_robot.joint_map.items():
                self._owners[global_joint] = (sub_robot.sub_robot_id, local_joint)

    def route_command(self, cmd: JointCommand) -> dict[str, JointCommand]:
        """Return ``{sub_robot.action_output: sparse sub command}``.

        Raises:
            ValueError: the command targets an unknown joint or contains
                non-finite channel values.
        """

        if len(set(cmd.name)) != len(cmd.name):
            raise ValueError("JointCommand contains duplicate joint names")
        unknown = sorted({name for name in cmd.name if name not in self._owners})
        if unknown:
            raise ValueError(f"JointCommand targets unknown joints: {unknown}")

        for channel_name in _COMMAND_CHANNELS:
            channel = getattr(cmd, channel_name)
            if any(not math.isfinite(float(value)) for value in channel):
                raise ValueError(
                    f"JointCommand.{channel_name} contains non-finite value"
                )

        indices_by_sub_robot: dict[str, list[int]] = {}
        for index, global_joint in enumerate(cmd.name):
            sub_robot_id, _ = self._owners[global_joint]
            indices_by_sub_robot.setdefault(sub_robot_id, []).append(index)

        routes: dict[str, JointCommand] = {}
        for sub_robot in self._sub_robots:
            indices = indices_by_sub_robot.get(sub_robot.sub_robot_id)
            if not indices:
                continue
            routes[sub_robot.action_output] = JointCommand(
                name=[self._owners[cmd.name[index]][1] for index in indices],
                mode=cmd.mode,
                position=_slice_channel(cmd.position, indices),
                velocity=_slice_channel(cmd.velocity, indices),
                effort=_slice_channel(cmd.effort, indices),
                kp=_slice_channel(cmd.kp, indices),
                kd=_slice_channel(cmd.kd, indices),
            )
        return routes
