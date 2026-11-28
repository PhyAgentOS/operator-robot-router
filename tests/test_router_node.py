"""End-to-end event-loop tests for the Forge robot router Dora adapter."""

from __future__ import annotations

from collections.abc import Iterator, Sequence
from pathlib import Path
from typing import Any

import pyarrow as pa
import pytest
import yaml
from forge_msgs import JointCommand, JointState

from forge_robot_router import (
    RobotRouterNode,
    RouterConfig,
    load_config,
    router_config_from_mapping,
    run_dora_router_node,
)

LOCAL_JOINTS = ("joint1", "joint2", "joint3", "joint4", "joint5", "joint6", "gripper")
RIGHT_JOINTS = tuple(f"right_{joint}" for joint in LOCAL_JOINTS)
LEFT_JOINTS = tuple(f"left_{joint}" for joint in LOCAL_JOINTS)
RIGHT_ARM = list(RIGHT_JOINTS[:6])
LEFT_ARM = list(LEFT_JOINTS[:6])
LOCAL_ARM = list(LOCAL_JOINTS[:6])


class FakeNode:
    """Minimal stand-in for ``dora.Node`` that records every ``send_output``."""

    def __init__(self, events: list[dict[str, Any]] | None = None) -> None:
        self.events = list(events or [])
        self.sent: list[tuple[str, Any, dict[str, Any] | None]] = []

    def __iter__(self) -> Iterator[dict[str, Any]]:
        return iter(self.events)

    def send_output(self, output_id: str, value: Any, **kwargs: Any) -> None:
        self.sent.append((output_id, value, kwargs.get("metadata")))

    @property
    def output_ids(self) -> list[str]:
        return [output_id for output_id, _, _ in self.sent]


def _state(
    offset: float = 0.0,
    velocity: Sequence[float] | None = None,
    effort: Sequence[float] | None = None,
) -> JointState:
    positions = [offset + 0.1 * index for index in range(1, len(LOCAL_JOINTS) + 1)]
    return JointState(
        name=list(LOCAL_JOINTS),
        position=positions,
        velocity=list(velocity or []),
        effort=list(effort or []),
    )


def _input(
    input_id: str, value: Any, metadata: dict[str, Any] | None = None
) -> dict[str, Any]:
    event: dict[str, Any] = {"type": "INPUT", "id": input_id, "value": value}
    if metadata is not None:
        event["metadata"] = metadata
    return event


@pytest.fixture
def router(dual_piper_config: RouterConfig) -> RobotRouterNode:
    return RobotRouterNode(dual_piper_config)


def test_aggregates_state_into_proprio_state(router: RobotRouterNode) -> None:
    node = FakeNode()
    right = _input("right_piper/state", _state().to_arrow())
    left = _input("left_piper/state", _state(10.0).to_arrow())

    assert router.handle_event(node, right, 0) is True
    assert node.sent == []

    assert router.handle_event(node, left, 0) is True
    assert node.output_ids == ["proprio_state"]
    aggregated = JointState.from_arrow(node.sent[0][1])
    assert aggregated.name == [*RIGHT_JOINTS, *LEFT_JOINTS]
    assert node.sent[0][2] is None


def test_forwards_velocity_and_effort(router: RobotRouterNode) -> None:
    node = FakeNode()
    right = _input("right_piper/state", _state(velocity=[0.5] * 7).to_arrow())
    left = _input("left_piper/state", _state(10.0).to_arrow())
    router.handle_event(node, right, 0)
    router.handle_event(node, left, 0)

    aggregated = JointState.from_arrow(node.sent[0][1])

    assert aggregated.velocity == [0.5] * 7 + [0.0] * 7
    assert aggregated.effort == []


def test_routes_action_prefix_inputs(router: RobotRouterNode) -> None:
    node = FakeNode()
    command = JointCommand(name=RIGHT_ARM, position=[0.1] * 6)
    event = _input("action/right_arm", command.to_arrow())

    assert router.handle_event(node, event, 0) is True

    assert node.output_ids == ["right_piper/action"]
    routed = JointCommand.from_arrow(node.sent[0][1])
    assert routed.name == LOCAL_ARM
    assert routed.position == [0.1] * 6


def test_routes_generic_action_across_both_pipers(router: RobotRouterNode) -> None:
    node = FakeNode()
    command = JointCommand(
        name=[*RIGHT_ARM[:2], *LEFT_ARM[:2]], position=[1.0, 2.0, 3.0, 4.0]
    )
    event = _input("action", command.to_arrow())

    router.handle_event(node, event, 0)

    assert node.output_ids == ["right_piper/action", "left_piper/action"]
    right = JointCommand.from_arrow(node.sent[0][1])
    left = JointCommand.from_arrow(node.sent[1][1])
    assert right.name == LOCAL_ARM[:2]
    assert right.position == [1.0, 2.0]
    assert left.name == LOCAL_ARM[:2]
    assert left.position == [3.0, 4.0]


def test_forwards_images_without_copying(router: RobotRouterNode) -> None:
    node = FakeNode()
    color = pa.array([[1, 2, 3]], type=pa.list_(pa.uint8()))
    depth = pa.array([[1000]], type=pa.list_(pa.uint16()))
    metadata = {"frame_id": "primary"}

    router.handle_event(node, _input("cam_primary/color", color, metadata), 0)
    router.handle_event(node, _input("cam_primary/depth", depth), 0)

    assert node.output_ids == ["image/primary", "depth/primary"]
    assert node.sent[0][1] is color
    assert node.sent[1][1] is depth
    assert node.sent[0][2] == metadata
    assert node.sent[1][2] is None


def test_unknown_action_joint_does_not_stop_the_node(router: RobotRouterNode) -> None:
    node = FakeNode()
    bad = JointCommand(name=["torso_joint"], position=[0.1])

    assert router.handle_event(node, _input("action", bad.to_arrow()), 0) is True
    assert node.sent == []

    good = JointCommand(name=["right_joint1"], position=[0.2])
    event = _input("action/right_arm", good.to_arrow())
    assert router.handle_event(node, event, 1) is True
    assert node.output_ids == ["right_piper/action"]


def test_malformed_payload_is_ignored(router: RobotRouterNode) -> None:
    node = FakeNode()
    event = _input("right_piper/state", b"not-arrow")

    assert router.handle_event(node, event, 0) is True

    assert node.sent == []


def test_input_without_string_id_is_ignored(router: RobotRouterNode) -> None:
    node = FakeNode()

    assert router.handle_event(node, {"type": "INPUT", "value": b""}, 0) is True

    assert node.sent == []


def test_unconfigured_input_is_ignored(router: RobotRouterNode) -> None:
    node = FakeNode()

    assert router.handle_event(node, _input("tick", b""), 0) is True

    assert node.sent == []


def test_non_input_event_is_ignored(router: RobotRouterNode) -> None:
    assert router.handle_event(FakeNode(), {"type": "OPEN"}, 0) is True


def test_stop_event_stops_the_node(router: RobotRouterNode) -> None:
    assert router.handle_event(FakeNode(), {"type": "STOP"}, 0) is False


def test_error_event_stops_the_node(router: RobotRouterNode) -> None:
    event = {"type": "ERROR", "error": "daemon vanished"}

    assert router.handle_event(FakeNode(), event, 0) is False


def test_runner_processes_events_until_stop(dual_piper_config: RouterConfig) -> None:
    events = [
        _input("right_piper/state", _state().to_arrow()),
        _input("left_piper/state", _state(10.0).to_arrow()),
        {"type": "STOP"},
    ]
    node = FakeNode(events)

    exit_code = run_dora_router_node(
        dual_piper_config, node_factory=lambda: node, clock=lambda: 0
    )

    assert exit_code == 0
    assert node.output_ids == ["proprio_state"]


def test_loads_yaml_configuration(
    tmp_path: Path, dual_piper_settings: dict[str, Any]
) -> None:
    path = tmp_path / "robot_router.yaml"
    path.write_text(
        yaml.safe_dump(dual_piper_settings, sort_keys=False), encoding="utf-8"
    )

    config = load_config(path)

    assert list(config.sub_robots) == ["right_piper", "left_piper"]
    right = config.sub_robots["right_piper"]
    assert right.state_input == "right_piper/state"
    assert right.action_output == "right_piper/action"
    assert right.joint_map["gripper"] == "right_gripper"
    assert right.local_joint_names == LOCAL_JOINTS
    assert config.proprio_output == "proprio_state"
    assert config.require_all_sub_robots_before_publish is True
    assert config.max_sub_robot_stale_ms == 500.0
    assert config.stale_after_ns == 500_000_000
    assert config.image_routes["cam_primary/color"] == "image/primary"
    assert config.action_inputs == ("action",)
    assert config.is_action_input("action/left_gripper") is True
    assert config.sub_robot_for_state_input("left_piper/state") is not None


def test_accepts_legacy_image_forward(dual_piper_settings: dict[str, Any]) -> None:
    settings = dict(dual_piper_settings)
    settings["image_forward"] = settings.pop("image_routes")

    config = router_config_from_mapping(settings)

    assert config.image_routes["cam_primary/depth"] == "depth/primary"


def test_prefix_action_inputs_can_be_disabled(
    dual_piper_settings: dict[str, Any],
) -> None:
    settings = dict(dual_piper_settings)
    settings["allow_prefix_action_inputs"] = False
    router = RobotRouterNode(router_config_from_mapping(settings))
    node = FakeNode()
    command = JointCommand(name=["right_joint1"], position=[0.1])

    prefixed = _input("action/right_arm", command.to_arrow())
    assert router.handle_event(node, prefixed, 0) is True
    assert node.sent == []

    generic = _input("action", command.to_arrow())
    assert router.handle_event(node, generic, 1) is True
    assert node.output_ids == ["right_piper/action"]


def test_custom_action_input_ids(dual_piper_settings: dict[str, Any]) -> None:
    settings = dict(dual_piper_settings)
    settings["action_inputs"] = ["joint_command"]
    router = RobotRouterNode(router_config_from_mapping(settings))
    node = FakeNode()
    command = JointCommand(name=["right_joint1"], position=[0.1])
    event = _input("joint_command", command.to_arrow())

    router.handle_event(node, event, 0)

    assert node.output_ids == ["right_piper/action"]


def test_rejects_duplicate_global_joint_names() -> None:
    settings = {
        "sub_robots": {
            "right_piper": {
                "state_input": "right_piper/state",
                "action_output": "right_piper/action",
                "joint_map": {"joint1": "shared_joint"},
            },
            "left_piper": {
                "state_input": "left_piper/state",
                "action_output": "left_piper/action",
                "joint_map": {"joint1": "shared_joint"},
            },
        }
    }

    with pytest.raises(ValueError, match="global joint names must be unique"):
        router_config_from_mapping(settings)


def test_rejects_unknown_config_fields() -> None:
    settings = {"sub_robots": {"arm": {}}, "images": {}}

    with pytest.raises(ValueError, match="unknown robot router config fields"):
        router_config_from_mapping(settings)


def test_rejects_empty_sub_robots() -> None:
    with pytest.raises(ValueError, match="sub_robots must be a non-empty mapping"):
        router_config_from_mapping({"sub_robots": {}})


def test_rejects_sub_robot_without_joint_map() -> None:
    settings = {
        "sub_robots": {
            "arm": {"state_input": "arm/state", "action_output": "arm/action"}
        }
    }

    with pytest.raises(ValueError, match="joint_map or"):
        router_config_from_mapping(settings)


def test_rejects_duplicate_local_joint_names() -> None:
    settings = {
        "sub_robots": {
            "arm": {
                "state_input": "arm/state",
                "action_output": "arm/action",
                "joints": ["j1", "j1"],
            }
        }
    }

    with pytest.raises(ValueError, match="must be unique"):
        router_config_from_mapping(settings)


def test_rejects_negative_staleness(dual_piper_settings: dict[str, Any]) -> None:
    settings = dict(dual_piper_settings)
    settings["max_sub_robot_stale_ms"] = -1.0

    with pytest.raises(ValueError, match="finite and non-negative"):
        router_config_from_mapping(settings)


def test_root_config_example_yaml_loads_cleanly() -> None:
    root = Path(__file__).resolve().parent.parent
    config = load_config(root / "config.example.yaml")

    assert list(config.sub_robots) == ["right_arm", "left_arm"]
    assert config.proprio_output == "proprio_state"
    assert config.action_inputs == ("action",)
    assert config.allow_prefix_action_inputs is True
    assert config.require_all_sub_robots_before_publish is True
    assert config.max_sub_robot_stale_ms == 500.0
    assert "cam_primary/color" in config.image_routes


def test_stream_routes_alias_parses_and_enforces_mutual_exclusivity(
    dual_piper_settings: dict[str, Any],
) -> None:
    base = {k: v for k, v in dual_piper_settings.items() if k != "image_routes"}
    config = router_config_from_mapping(
        {**base, "stream_routes": {"lidar/points": "points/primary", "imu/raw": "imu"}}
    )
    assert config.image_routes == {
        "lidar/points": "points/primary",
        "imu/raw": "imu",
    }

    with pytest.raises(ValueError, match="mutually exclusive"):
        router_config_from_mapping(
            {
                **base,
                "image_routes": {"cam/color": "image/color"},
                "stream_routes": {"lidar/points": "points/primary"},
            }
        )


@pytest.mark.parametrize(
    "override",
    [
        {"proprio_output": "   "},
        {"action_inputs": ["\t"]},
        {"image_routes": {"  ": "image/primary"}},
        {"image_routes": {"cam_primary/color": "  "}},
    ],
)
def test_rejects_whitespace_only_strings(
    dual_piper_settings: dict[str, Any],
    override: dict[str, Any],
) -> None:
    settings = {**dual_piper_settings, **override}

    with pytest.raises(ValueError, match="non-empty string"):
        router_config_from_mapping(settings)


def test_rejects_input_and_output_port_collisions(
    dual_piper_settings: dict[str, Any],
) -> None:
    state_action_collision = {
        **dual_piper_settings,
        "action_inputs": ["right_piper/state"],
    }
    with pytest.raises(ValueError, match="router input ports must be unique"):
        router_config_from_mapping(state_action_collision)

    state_image_collision = {
        **dual_piper_settings,
        "image_routes": {"right_piper/state": "image/primary"},
    }
    with pytest.raises(ValueError, match="router input ports must be unique"):
        router_config_from_mapping(state_image_collision)

    action_image_collision = {
        **dual_piper_settings,
        "allow_prefix_action_inputs": False,
        "action_inputs": ["cam_primary/color"],
    }
    with pytest.raises(ValueError, match="router input ports must be unique"):
        router_config_from_mapping(action_image_collision)

    prefix_collision = {
        **dual_piper_settings,
        "image_routes": {"action/camera": "image/primary"},
    }
    with pytest.raises(ValueError, match="collides with action/\\* inputs"):
        router_config_from_mapping(prefix_collision)

    proprio_action_collision = {
        **dual_piper_settings,
        "proprio_output": "right_piper/action",
    }
    with pytest.raises(ValueError, match="router output ports must be unique"):
        router_config_from_mapping(proprio_action_collision)

    action_image_out_collision = {
        **dual_piper_settings,
        "image_routes": {"cam_primary/color": "right_piper/action"},
    }
    with pytest.raises(ValueError, match="router output ports must be unique"):
        router_config_from_mapping(action_image_out_collision)


def test_runner_returns_exit_code_one_on_error(
    dual_piper_config: RouterConfig,
) -> None:
    node = FakeNode([{"type": "ERROR", "error": "daemon vanished"}])

    exit_code = run_dora_router_node(
        dual_piper_config, node_factory=lambda: node, clock=lambda: 0
    )

    assert exit_code == 1


def test_input_closed_evicts_sub_robot_state(router: RobotRouterNode) -> None:
    node = FakeNode()
    router.handle_event(node, _input("right_piper/state", _state().to_arrow()), 0)
    router.handle_event(node, _input("left_piper/state", _state(10.0).to_arrow()), 0)
    assert len(node.sent) == 1
    assert router.state_handler.has_sample("right_piper") is True

    closed = {"type": "INPUT_CLOSED", "id": "right_piper/state"}
    assert router.handle_event(node, closed, 1) is True
    assert router.state_handler.has_sample("right_piper") is False

    router.handle_event(node, _input("left_piper/state", _state(20.0).to_arrow()), 2)
    assert len(node.sent) == 1


def test_send_output_failure_propagates_unswallowed(
    router: RobotRouterNode,
) -> None:
    class FailingNode(FakeNode):
        def send_output(self, output_id: str, value: Any, **kwargs: Any) -> None:
            raise ValueError(f"transport broken on {output_id}")

    node = FailingNode()
    command = JointCommand(name=["right_joint1"], position=[0.1])

    with pytest.raises(ValueError, match="transport broken on right_piper/action"):
        router.handle_event(node, _input("action", command.to_arrow()), 0)
