"""``proprio_state`` aggregation for the Forge robot router.

M1 section 2.1 channel invariant: every aggregated channel is either empty (``[]``) or
carries exactly ``len(name)`` floats, as required by ``forge_msgs.JointState``.

* every active sub-robot omits a channel -> keep ``[]`` so downstream consumers such as
  ``KinematicTreeBuffer`` can finite-difference the positions themselves;
* every active sub-robot provides a channel -> emit it in aggregated ``name`` order;
* heterogeneous mix -> fill the missing joints with ``0.0`` so the array stays aligned.
"""

from __future__ import annotations

from collections.abc import Callable, Mapping, Sequence
from dataclasses import dataclass

from forge_msgs import JointState

from .config import RouterConfig, SubRobotConfig


@dataclass(frozen=True, slots=True)
class _Sample:
    state: JointState
    received_mono_ns: int


def _state_channel_map(
    names: Sequence[str], channel: Sequence[float], joint_map: Mapping[str, str]
) -> dict[str, float]:
    """Map one sub-robot channel onto global joint names (empty -> empty map)."""

    if not channel:
        return {}
    return {
        joint_map[local_joint]: float(value)
        for local_joint, value in zip(names, channel, strict=True)
        if local_joint in joint_map
    }


def _aggregate_channel(
    samples: Sequence[tuple[Mapping[str, str], JointState]],
    channel_of: Callable[[JointState], Sequence[float]],
    names: Sequence[str],
) -> list[float]:
    """Aggregate one channel across the active sub-robots (M1 section 2.1)."""

    values: dict[str, float] = {}
    provided = False
    for joint_map, state in samples:
        channel = channel_of(state)
        if not channel:
            continue
        provided = True
        values.update(_state_channel_map(state.name, channel, joint_map))
    if not provided:
        return []
    return [values.get(name, 0.0) for name in names]


def _positions(state: JointState) -> Sequence[float]:
    return state.position


def _velocities(state: JointState) -> Sequence[float]:
    return state.velocity


def _efforts(state: JointState) -> Sequence[float]:
    return state.effort


def _require_mapped_joints(sub_robot: SubRobotConfig, state: JointState) -> None:
    provided = set(state.name)
    missing: list[str] = []
    for local_joint in sub_robot.local_joint_names:
        if local_joint not in provided:
            missing.append(local_joint)
    if missing:
        raise ValueError(
            f"JointState from sub robot {sub_robot.sub_robot_id!r} is missing mapped "
            f"joints: {missing}"
        )


class StateHandler:
    """Keep the latest ``JointState`` per sub-robot and build the global aggregate."""

    def __init__(self, config: RouterConfig) -> None:
        self._config = config
        self._samples: dict[str, _Sample] = {}

    def has_sample(self, sub_robot_id: str) -> bool:
        """Return whether ``sub_robot_id`` has delivered at least one sample."""

        return sub_robot_id in self._samples

    def reset(self) -> None:
        """Forget every cached sample (for example after a dataflow restart)."""

        self._samples.clear()

    def update_and_build(
        self, sub_robot_id: str, state: JointState, now_ns: int
    ) -> JointState | None:
        """Store one sample and return the aggregate, or ``None`` when not ready."""

        sub_robot = self._config.sub_robots.get(sub_robot_id)
        if sub_robot is None:
            raise ValueError(f"unknown sub_robot_id: {sub_robot_id!r}")
        _require_mapped_joints(sub_robot, state)
        self._samples[sub_robot_id] = _Sample(state=state, received_mono_ns=now_ns)

        active = self._active_sub_robots(now_ns)
        if not active:
            return None
        names = [
            global_joint
            for sub_robot_config in active
            for global_joint in sub_robot_config.global_joint_names
        ]
        samples: list[tuple[Mapping[str, str], JointState]] = []
        for sub_robot_config in active:
            sample = self._samples[sub_robot_config.sub_robot_id]
            samples.append((sub_robot_config.joint_map, sample.state))
        return JointState(
            name=names,
            position=_aggregate_channel(samples, _positions, names),
            velocity=_aggregate_channel(samples, _velocities, names),
            effort=_aggregate_channel(samples, _efforts, names),
        )

    def _active_sub_robots(self, now_ns: int) -> list[SubRobotConfig]:
        """Return the fresh sub-robots in configuration order, gated by readiness."""

        stale_after_ns = self._config.stale_after_ns
        require_all = self._config.require_all_sub_robots_before_publish
        active: list[SubRobotConfig] = []
        for sub_robot in self._config.sub_robots.values():
            sample = self._samples.get(sub_robot.sub_robot_id)
            if sample is None or now_ns - sample.received_mono_ns > stale_after_ns:
                if require_all:
                    return []
                continue
            active.append(sub_robot)
        return active
