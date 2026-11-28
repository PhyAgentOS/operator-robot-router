"""Unit tests for the sparse ``JointCommand`` fan-out contract."""

from __future__ import annotations

import pytest
from forge_msgs import JointCommand

from forge_robot_router import ActionHandler, RouterConfig, router_config_from_mapping

LOCAL_JOINTS = ("joint1", "joint2", "joint3", "joint4", "joint5", "joint6", "gripper")
RIGHT_JOINTS = tuple(f"right_{joint}" for joint in LOCAL_JOINTS)
LEFT_JOINTS = tuple(f"left_{joint}" for joint in LOCAL_JOINTS)
RIGHT_ARM = list(RIGHT_JOINTS[:6])
LEFT_ARM = list(LEFT_JOINTS[:6])
LOCAL_ARM = list(LOCAL_JOINTS[:6])


def test_right_arm_routes_only_to_right_piper(action_handler: ActionHandler) -> None:
    command = JointCommand(name=RIGHT_ARM, position=[0.1, 0.2, 0.3, 0.4, 0.5, 0.6])

    routes = action_handler.route_command(command)

    assert list(routes) == ["right_piper/action"]
    assert "left_piper/action" not in routes
    routed = routes["right_piper/action"]
    assert routed.name == LOCAL_ARM
    assert routed.position == [0.1, 0.2, 0.3, 0.4, 0.5, 0.6]
    assert routed.mode == "position"
    assert routed.velocity == []
    assert routed.effort == []
    assert routed.kp == []
    assert routed.kd == []


def test_left_gripper_routes_to_left_piper(action_handler: ActionHandler) -> None:
    command = JointCommand(name=["left_gripper"], position=[0.04])

    routes = action_handler.route_command(command)

    assert list(routes) == ["left_piper/action"]
    assert routes["left_piper/action"].name == ["gripper"]
    assert routes["left_piper/action"].position == [0.04]


def test_combined_command_splits_both_pipers(action_handler: ActionHandler) -> None:
    command = JointCommand(
        name=[*RIGHT_ARM[:3], *LEFT_ARM[:3]],
        position=[1.0, 2.0, 3.0, -1.0, -2.0, -3.0],
    )

    routes = action_handler.route_command(command)

    assert list(routes) == ["right_piper/action", "left_piper/action"]
    assert routes["right_piper/action"].name == LOCAL_ARM[:3]
    assert routes["right_piper/action"].position == [1.0, 2.0, 3.0]
    assert routes["left_piper/action"].name == LOCAL_ARM[:3]
    assert routes["left_piper/action"].position == [-1.0, -2.0, -3.0]


def test_channels_are_sliced_at_matching_indices(action_handler: ActionHandler) -> None:
    command = JointCommand(
        name=["right_joint1", "left_gripper", "right_gripper"],
        mode="hybrid",
        position=[0.1, 0.02, 0.05],
        velocity=[1.0, 2.0, 3.0],
        kp=[100.0, 200.0, 300.0],
    )

    routes = action_handler.route_command(command)

    right = routes["right_piper/action"]
    assert right.name == ["joint1", "gripper"]
    assert right.position == [0.1, 0.05]
    assert right.velocity == [1.0, 3.0]
    assert right.kp == [100.0, 300.0]
    assert right.kd == []
    assert right.effort == []

    left = routes["left_piper/action"]
    assert left.name == ["gripper"]
    assert left.position == [0.02]
    assert left.velocity == [2.0]
    assert left.kp == [200.0]
    assert left.mode == "hybrid"


def test_hybrid_mode_slices_kp_and_kd(action_handler: ActionHandler) -> None:
    command = JointCommand(
        name=RIGHT_ARM,
        mode="hybrid",
        position=[0.01 * index for index in range(1, 7)],
        velocity=[0.0] * 6,
        kp=[300.0] * 6,
        kd=[5.0] * 6,
    )

    routes = action_handler.route_command(command)

    routed = routes["right_piper/action"]
    assert routed.mode == "hybrid"
    assert routed.kp == [300.0] * 6
    assert routed.kd == [5.0] * 6
    assert routed.effort == []


def test_mode_is_propagated_verbatim(action_handler: ActionHandler) -> None:
    command = JointCommand(name=["right_joint1"], mode="velocity", velocity=[0.5])

    routes = action_handler.route_command(command)

    routed = routes["right_piper/action"]
    assert routed.mode == "velocity"
    assert routed.velocity == [0.5]
    assert routed.position == []


def test_unknown_joint_is_rejected(action_handler: ActionHandler) -> None:
    command = JointCommand(name=["right_joint1", "torso_joint"], position=[0.1, 0.2])

    with pytest.raises(ValueError, match="unknown joints") as error:
        action_handler.route_command(command)

    assert "torso_joint" in str(error.value)


def test_identity_mapping_forwards_global_names() -> None:
    config = router_config_from_mapping(
        {
            "sub_robots": {
                "arm": {
                    "state_input": "arm/state",
                    "action_output": "arm/action",
                    "joints": ["j1", "j2"],
                }
            }
        }
    )

    routes = ActionHandler(config).route_command(
        JointCommand(name=["j2"], position=[0.5])
    )

    assert list(routes) == ["arm/action"]
    assert routes["arm/action"].name == ["j2"]


def test_sub_command_keeps_the_requested_joint_order(
    action_handler: ActionHandler,
) -> None:
    command = JointCommand(
        name=["right_gripper", "right_joint1"], position=[0.05, 0.1]
    )

    routes = action_handler.route_command(command)

    assert routes["right_piper/action"].name == ["gripper", "joint1"]
    assert routes["right_piper/action"].position == [0.05, 0.1]


def test_unused_sub_robot_never_receives_a_command(
    dual_piper_config: RouterConfig,
) -> None:
    handler = ActionHandler(dual_piper_config)
    command = JointCommand(name=["right_joint2"], position=[0.3])

    routes = handler.route_command(command)

    assert set(routes) == {"right_piper/action"}


@pytest.mark.parametrize("bad_value", [float("nan"), float("inf"), float("-inf")])
@pytest.mark.parametrize("channel", ["position", "velocity", "effort", "kp", "kd"])
def test_non_finite_command_channels_are_rejected(
    action_handler: ActionHandler,
    channel: str,
    bad_value: float,
) -> None:
    kwargs = {
        "name": ["right_joint1", "left_joint1"],
        "mode": "hybrid",
        "position": [0.1, 0.2],
        "velocity": [0.0, 0.0],
        "effort": [0.0, 0.0],
        "kp": [10.0, 10.0],
        "kd": [1.0, 1.0],
    }
    kwargs[channel] = [0.1, bad_value]
    command = JointCommand.model_construct(**kwargs)

    with pytest.raises(ValueError, match="non-finite"):
        action_handler.route_command(command)


def test_duplicate_joint_names_in_single_command_frame_are_rejected(
    action_handler: ActionHandler,
) -> None:
    duplicated = JointCommand.model_construct(
        name=["right_joint1", "right_joint1"],
        mode="position",
        position=[0.1, 0.2],
        velocity=[],
        effort=[],
        kp=[],
        kd=[],
    )
    with pytest.raises(ValueError, match="duplicate joint names"):
        action_handler.route_command(duplicated)
