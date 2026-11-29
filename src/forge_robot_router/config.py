"""Configuration for the Forge robot router.

The router is deliberately domain free: it only knows Dora input/output ids and how a
sub-robot's local joint names map onto the global ``proprio_state`` joint names.
"""

from __future__ import annotations

import math
from collections.abc import Mapping, Sequence
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

import yaml

DEFAULT_ACTION_INPUT = "action"
ACTION_INPUT_PREFIX = "action/"
DEFAULT_PROPRIO_OUTPUT = "proprio_state"
DEFAULT_MAX_SUB_ROBOT_STALE_MS = 500.0

_ROOT_FIELDS = frozenset(
    {
        "sub_robots",
        "action_inputs",
        "proprio_output",
        "require_all_sub_robots_before_publish",
        "max_sub_robot_stale_ms",
        "image_routes",
        "image_forward",
        "stream_routes",
        "allow_prefix_action_inputs",
    }
)
_SUB_ROBOT_FIELDS = frozenset({"state_input", "action_output", "joint_map", "joints"})


def _required_text(value: Any, label: str) -> str:
    if not isinstance(value, str) or not value.strip():
        raise ValueError(f"{label} must be a non-empty string")
    return value


def _require_bool(value: Any, label: str) -> bool:
    if not isinstance(value, bool):
        raise ValueError(f"{label} must be a boolean")
    return value


def _require_unique(values: Sequence[str], label: str) -> None:
    seen: set[str] = set()
    for value in values:
        if value in seen:
            raise ValueError(f"{label} must be unique; duplicate value: {value!r}")
        seen.add(value)


@dataclass(frozen=True, slots=True)
class SubRobotConfig:
    """One sub-robot: where its state arrives and where its sparse actions go.

    ``joint_map`` maps a sub-robot local joint name (such as ``joint1``) onto
    the global ``proprio_state`` joint name (such as ``right_joint1``).
    Insertion order defines the aggregated global joint order.
    """

    sub_robot_id: str
    state_input: str
    action_output: str
    joint_map: Mapping[str, str]

    def __post_init__(self) -> None:
        _required_text(self.sub_robot_id, "sub robot id")
        prefix = f"sub_robots.{self.sub_robot_id}"
        _required_text(self.state_input, f"{prefix}.state_input")
        _required_text(self.action_output, f"{prefix}.action_output")
        if not isinstance(self.joint_map, Mapping):
            raise ValueError(f"{prefix}.joint_map must be a mapping")
        if not self.joint_map:
            raise ValueError(f"{prefix}.joint_map must not be empty")
        for local_joint, global_joint in self.joint_map.items():
            _required_text(local_joint, f"{prefix}.joint_map key")
            _required_text(global_joint, f"{prefix}.joint_map value")
        object.__setattr__(self, "joint_map", dict(self.joint_map))

    @property
    def local_joint_names(self) -> tuple[str, ...]:
        return tuple(self.joint_map)

    @property
    def global_joint_names(self) -> tuple[str, ...]:
        return tuple(self.joint_map.values())


@dataclass(frozen=True, slots=True)
class RouterConfig:
    """Validated ``robot_router.yaml`` configuration."""

    sub_robots: Mapping[str, SubRobotConfig]
    action_inputs: Sequence[str] = (DEFAULT_ACTION_INPUT,)
    proprio_output: str = DEFAULT_PROPRIO_OUTPUT
    require_all_sub_robots_before_publish: bool = True
    max_sub_robot_stale_ms: float = DEFAULT_MAX_SUB_ROBOT_STALE_MS
    image_routes: Mapping[str, str] = field(default_factory=dict)
    allow_prefix_action_inputs: bool = True

    def __post_init__(self) -> None:
        if not isinstance(self.sub_robots, Mapping) or not self.sub_robots:
            raise ValueError("sub_robots must be a non-empty mapping")
        _required_text(self.proprio_output, "proprio_output")
        _require_bool(
            self.require_all_sub_robots_before_publish,
            "require_all_sub_robots_before_publish",
        )
        _require_bool(self.allow_prefix_action_inputs, "allow_prefix_action_inputs")
        stale_ms = self.max_sub_robot_stale_ms
        if isinstance(stale_ms, bool) or not isinstance(stale_ms, int | float):
            raise ValueError("max_sub_robot_stale_ms must be a number")
        if not math.isfinite(float(stale_ms)) or float(stale_ms) < 0.0:
            raise ValueError("max_sub_robot_stale_ms must be finite and non-negative")

        sub_robots: dict[str, SubRobotConfig] = {}
        for sub_robot_id, sub_robot in self.sub_robots.items():
            _required_text(sub_robot_id, "sub_robots key")
            if not isinstance(sub_robot, SubRobotConfig):
                raise ValueError(f"sub_robots.{sub_robot_id} must be a SubRobotConfig")
            if sub_robot.sub_robot_id != sub_robot_id:
                raise ValueError(
                    f"sub_robots.{sub_robot_id}.sub_robot_id must match its key"
                )
            sub_robots[sub_robot_id] = sub_robot
        _require_unique(
            [sub_robot.state_input for sub_robot in sub_robots.values()],
            "sub_robots state_input",
        )
        _require_unique(
            [sub_robot.action_output for sub_robot in sub_robots.values()],
            "sub_robots action_output",
        )
        _require_unique(
            [
                global_joint
                for sub_robot in sub_robots.values()
                for global_joint in sub_robot.global_joint_names
            ],
            "sub_robots global joint names",
        )

        action_inputs = self.action_inputs
        if isinstance(action_inputs, str) or not isinstance(action_inputs, Sequence):
            raise ValueError("action_inputs must be a list of input ids")
        action_input_names = tuple(
            _required_text(item, "action_inputs item") for item in action_inputs
        )
        if not action_input_names:
            raise ValueError("action_inputs must not be empty")
        _require_unique(action_input_names, "action_inputs")

        if not isinstance(self.image_routes, Mapping):
            raise ValueError("image_routes must be a mapping")
        image_routes: dict[str, str] = {}
        for input_id, output_id in self.image_routes.items():
            _required_text(input_id, "image_routes input id")
            image_routes[input_id] = _required_text(
                output_id, f"image_routes.{input_id}"
            )
        _require_unique(list(image_routes.values()), "image_routes output ids")

        state_inputs = [sub_robot.state_input for sub_robot in sub_robots.values()]
        _require_unique(
            [*state_inputs, *action_input_names, *image_routes.keys()],
            "router input ports",
        )
        if self.allow_prefix_action_inputs:
            for port in (*state_inputs, *image_routes.keys()):
                if port == DEFAULT_ACTION_INPUT or port.startswith(ACTION_INPUT_PREFIX):
                    raise ValueError(
                        f"router input port {port!r} collides with action/* inputs"
                    )
        _require_unique(
            [
                self.proprio_output,
                *(sub_robot.action_output for sub_robot in sub_robots.values()),
                *image_routes.values(),
            ],
            "router output ports",
        )

        object.__setattr__(self, "sub_robots", sub_robots)
        object.__setattr__(self, "action_inputs", action_input_names)
        object.__setattr__(self, "image_routes", image_routes)

    @property
    def stale_after_ns(self) -> int:
        """Per sub-robot staleness budget in monotonic nanoseconds."""

        return int(round(float(self.max_sub_robot_stale_ms) * 1_000_000))

    def sub_robot_for_state_input(self, input_id: str) -> SubRobotConfig | None:
        """Return the sub-robot owning ``input_id`` as its ``state_input``."""

        for sub_robot in self.sub_robots.values():
            if sub_robot.state_input == input_id:
                return sub_robot
        return None

    def is_action_input(self, input_id: str) -> bool:
        """Return whether ``input_id`` carries a ``forge_msgs.JointCommand``."""

        if input_id in self.action_inputs:
            return True
        if not self.allow_prefix_action_inputs:
            return False
        return input_id == DEFAULT_ACTION_INPUT or input_id.startswith(
            ACTION_INPUT_PREFIX
        )


def load_config(path: str | Path) -> RouterConfig:
    """Load a validated router configuration from a YAML file."""

    config_path = Path(path)
    data = yaml.safe_load(config_path.read_text(encoding="utf-8"))
    if not isinstance(data, dict):
        raise ValueError(f"robot router config {config_path} must be a YAML mapping")
    return router_config_from_mapping(data)


def router_config_from_mapping(data: Mapping[str, Any]) -> RouterConfig:
    """Build a :class:`RouterConfig` from an already parsed YAML mapping."""

    if not isinstance(data, Mapping):
        raise ValueError("robot router config must be a mapping")
    unknown = sorted(str(key) for key in data if key not in _ROOT_FIELDS)
    if unknown:
        raise ValueError(f"unknown robot router config fields: {unknown}")

    raw_sub_robots = data.get("sub_robots")
    if not isinstance(raw_sub_robots, Mapping) or not raw_sub_robots:
        raise ValueError("sub_robots must be a non-empty mapping")
    sub_robots = {
        _required_text(sub_robot_id, "sub_robots key"): _sub_robot_from_mapping(
            sub_robot_id, entry
        )
        for sub_robot_id, entry in raw_sub_robots.items()
    }

    return RouterConfig(
        sub_robots=sub_robots,
        action_inputs=_action_inputs(
            data.get("action_inputs", [DEFAULT_ACTION_INPUT])
        ),
        proprio_output=data.get("proprio_output", DEFAULT_PROPRIO_OUTPUT),
        require_all_sub_robots_before_publish=data.get(
            "require_all_sub_robots_before_publish", True
        ),
        max_sub_robot_stale_ms=data.get(
            "max_sub_robot_stale_ms", DEFAULT_MAX_SUB_ROBOT_STALE_MS
        ),
        image_routes=_image_routes(data),
        allow_prefix_action_inputs=data.get("allow_prefix_action_inputs", True),
    )


def _sub_robot_from_mapping(sub_robot_id: str, entry: Any) -> SubRobotConfig:
    prefix = f"sub_robots.{sub_robot_id}"
    if not isinstance(entry, Mapping):
        raise ValueError(f"{prefix} must be a mapping")
    unknown = sorted(str(key) for key in entry if key not in _SUB_ROBOT_FIELDS)
    if unknown:
        raise ValueError(f"unknown {prefix} fields: {unknown}")
    return SubRobotConfig(
        sub_robot_id=sub_robot_id,
        state_input=_required_text(entry.get("state_input"), f"{prefix}.state_input"),
        action_output=_required_text(
            entry.get("action_output"), f"{prefix}.action_output"
        ),
        joint_map=_joint_map(prefix, entry),
    )


def _joint_map(prefix: str, entry: Mapping[str, Any]) -> dict[str, str]:
    """Resolve ``joint_map`` (preferred) or the identity ``joints`` shorthand."""

    raw_map = entry.get("joint_map")
    raw_joints = entry.get("joints")
    joints = None if raw_joints is None else _joints_list(prefix, raw_joints)
    if raw_map is None:
        if joints is None:
            raise ValueError(f"{prefix}.joint_map or {prefix}.joints must be provided")
        return {joint: joint for joint in joints}
    if not isinstance(raw_map, Mapping) or not raw_map:
        raise ValueError(f"{prefix}.joint_map must be a non-empty mapping")
    joint_map: dict[str, str] = {}
    for local_joint, global_joint in raw_map.items():
        local_name = _required_text(local_joint, f"{prefix}.joint_map key")
        joint_map[local_name] = _required_text(
            global_joint, f"{prefix}.joint_map value"
        )
    if joints is not None and set(joints) != set(joint_map):
        raise ValueError(f"{prefix}.joints and {prefix}.joint_map must agree")
    return joint_map


def _joints_list(prefix: str, raw: Any) -> list[str]:
    if isinstance(raw, str) or not isinstance(raw, Sequence):
        raise ValueError(f"{prefix}.joints must be a list of local joint names")
    joints = [_required_text(item, f"{prefix}.joints item") for item in raw]
    if not joints:
        raise ValueError(f"{prefix}.joints must not be empty")
    _require_unique(joints, f"{prefix}.joints")
    return joints


def _action_inputs(raw: Any) -> tuple[str, ...]:
    if isinstance(raw, str) or not isinstance(raw, Sequence):
        raise ValueError("action_inputs must be a list of input ids")
    inputs = tuple(_required_text(item, "action_inputs item") for item in raw)
    if not inputs:
        raise ValueError("action_inputs must not be empty")
    return inputs


def _image_routes(data: Mapping[str, Any]) -> dict[str, str]:
    """Read ``image_routes`` (or aliases ``stream_routes`` / ``image_forward``)."""

    present = [
        key
        for key in ("image_routes", "stream_routes", "image_forward")
        if data.get(key) is not None
    ]
    if len(present) > 1:
        raise ValueError(
            "image_routes, stream_routes, and image_forward are mutually exclusive"
        )
    routes = data.get(present[0]) if present else None
    if routes is None:
        return {}
    if not isinstance(routes, Mapping):
        raise ValueError("image_routes must map input ids to output ids")
    return {
        _required_text(input_id, "image_routes input id"): _required_text(
            output_id, f"image_routes.{input_id}"
        )
        for input_id, output_id in routes.items()
    }
