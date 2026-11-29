"""Unit tests for the ``proprio_state`` aggregation contract."""

from __future__ import annotations

from collections.abc import Sequence
from typing import Any

import pytest
from forge_msgs import JointState

from forge_robot_router import StateHandler, router_config_from_mapping

LOCAL_JOINTS = ("joint1", "joint2", "joint3", "joint4", "joint5", "joint6", "gripper")
RIGHT_JOINTS = tuple(f"right_{joint}" for joint in LOCAL_JOINTS)
LEFT_JOINTS = tuple(f"left_{joint}" for joint in LOCAL_JOINTS)
STALE_NS = 500 * 1_000_000


def _state(
    names: Sequence[str],
    position: Sequence[float],
    velocity: Sequence[float] | None = None,
    effort: Sequence[float] | None = None,
) -> JointState:
    return JointState(
        name=list(names),
        position=list(position),
        velocity=list(velocity or []),
        effort=list(effort or []),
    )


def _piper_positions(offset: float = 0.0) -> list[float]:
    return [offset + 0.1 * index for index in range(1, len(LOCAL_JOINTS) + 1)]


def _piper_state(
    offset: float = 0.0,
    velocity: Sequence[float] | None = None,
    effort: Sequence[float] | None = None,
) -> JointState:
    return _state(LOCAL_JOINTS, _piper_positions(offset), velocity, effort)


def test_publishes_only_after_every_sub_robot(state_handler: StateHandler) -> None:
    assert state_handler.update_and_build("right_piper", _piper_state(), 0) is None

    aggregated = state_handler.update_and_build("left_piper", _piper_state(10.0), 0)

    assert aggregated is not None
    assert aggregated.name == [*RIGHT_JOINTS, *LEFT_JOINTS]
    assert aggregated.position == pytest.approx(
        [*_piper_positions(0.0), *_piper_positions(10.0)]
    )
    assert aggregated.velocity == []
    assert aggregated.effort == []


def test_preserves_velocity_and_effort(state_handler: StateHandler) -> None:
    right = _piper_state(velocity=[0.5] * 7, effort=[1.5] * 7)
    left = _piper_state(velocity=[-0.5] * 7, effort=[-1.5] * 7)
    state_handler.update_and_build("right_piper", right, 0)

    aggregated = state_handler.update_and_build("left_piper", left, 0)

    assert aggregated is not None
    assert len(aggregated.name) == 14
    assert aggregated.velocity == [0.5] * 7 + [-0.5] * 7
    assert aggregated.effort == [1.5] * 7 + [-1.5] * 7


def test_keeps_empty_channels_empty(state_handler: StateHandler) -> None:
    state_handler.update_and_build("right_piper", _piper_state(), 0)

    aggregated = state_handler.update_and_build("left_piper", _piper_state(), 0)

    assert aggregated is not None
    assert aggregated.velocity == []
    assert aggregated.effort == []


def test_pads_missing_channels_with_zero(state_handler: StateHandler) -> None:
    right = _piper_state(velocity=[0.5] * 7, effort=[1.5] * 7)
    state_handler.update_and_build("right_piper", right, 0)

    aggregated = state_handler.update_and_build("left_piper", _piper_state(), 0)

    assert aggregated is not None
    assert len(aggregated.velocity) == len(aggregated.name) == 14
    assert aggregated.velocity == [0.5] * 7 + [0.0] * 7
    assert aggregated.effort == [1.5] * 7 + [0.0] * 7


def test_pads_channels_omitted_by_the_first(state_handler: StateHandler) -> None:
    state_handler.update_and_build("right_piper", _piper_state(), 0)
    left = _piper_state(velocity=[-0.25] * 7)

    aggregated = state_handler.update_and_build("left_piper", left, 0)

    assert aggregated is not None
    assert aggregated.velocity == [0.0] * 7 + [-0.25] * 7
    assert aggregated.effort == []


def test_missing_sub_robot_blocks_publication(state_handler: StateHandler) -> None:
    for tick in range(5):
        aggregated = state_handler.update_and_build("right_piper", _piper_state(), tick)
        assert aggregated is None

    assert state_handler.has_sample("right_piper") is True
    assert state_handler.has_sample("left_piper") is False


def test_stale_sub_robot_blocks_publication(state_handler: StateHandler) -> None:
    state_handler.update_and_build("right_piper", _piper_state(), 0)
    late_ns = STALE_NS + 1

    assert state_handler.update_and_build("left_piper", _piper_state(), late_ns) is None


def test_staleness_window_is_inclusive(state_handler: StateHandler) -> None:
    state_handler.update_and_build("right_piper", _piper_state(), 0)

    aggregated = state_handler.update_and_build(
        "left_piper", _piper_state(), STALE_NS
    )

    assert aggregated is not None


def test_publishes_a_fresh_subset(
    dual_piper_settings: dict[str, Any],
) -> None:
    settings = dict(dual_piper_settings)
    settings["require_all_sub_robots_before_publish"] = False
    handler = StateHandler(router_config_from_mapping(settings))

    first = handler.update_and_build("right_piper", _piper_state(), 0)

    assert first is not None
    assert first.name == list(RIGHT_JOINTS)
    late_ns = STALE_NS + 1
    aggregated = handler.update_and_build("left_piper", _piper_state(10.0), late_ns)
    assert aggregated is not None
    assert aggregated.name == list(LEFT_JOINTS)
    assert aggregated.position == pytest.approx(_piper_positions(10.0))


def test_drops_stale_samples(dual_piper_settings: dict[str, Any]) -> None:
    settings = dict(dual_piper_settings)
    settings["require_all_sub_robots_before_publish"] = False
    handler = StateHandler(router_config_from_mapping(settings))
    handler.update_and_build("right_piper", _piper_state(), 0)
    handler.update_and_build("left_piper", _piper_state(10.0), 0)

    late_ns = 2 * STALE_NS
    aggregated = handler.update_and_build("left_piper", _piper_state(20.0), late_ns)

    assert aggregated is not None
    assert aggregated.name == list(LEFT_JOINTS)
    assert aggregated.position == pytest.approx(_piper_positions(20.0))


def test_global_order_follows_joint_map(state_handler: StateHandler) -> None:
    reversed_local = tuple(reversed(LOCAL_JOINTS))
    right = _state(reversed_local, [float(index) for index in range(7)])
    state_handler.update_and_build("right_piper", right, 0)

    aggregated = state_handler.update_and_build("left_piper", _piper_state(), 0)

    assert aggregated is not None
    # ``gripper`` arrives first in the sample but must stay last in the aggregate.
    assert aggregated.name == [*RIGHT_JOINTS, *LEFT_JOINTS]
    assert aggregated.position[0] == 6.0
    assert aggregated.position[6] == 0.0


def test_unmapped_local_joints_are_ignored(state_handler: StateHandler) -> None:
    extended_names = (*LOCAL_JOINTS, "joint7")
    right = _state(extended_names, [0.1] * 8, velocity=[0.2] * 8)
    state_handler.update_and_build("right_piper", right, 0)

    aggregated = state_handler.update_and_build("left_piper", _piper_state(), 0)

    assert aggregated is not None
    assert aggregated.name == [*RIGHT_JOINTS, *LEFT_JOINTS]
    assert aggregated.velocity == [0.2] * 7 + [0.0] * 7


def test_unknown_sub_robot_is_rejected(state_handler: StateHandler) -> None:
    with pytest.raises(ValueError, match="unknown sub_robot_id"):
        state_handler.update_and_build("middle_piper", _piper_state(), 0)


def test_state_missing_mapped_joints_is_rejected(state_handler: StateHandler) -> None:
    partial = _state(("joint1", "joint2"), (0.1, 0.2))

    with pytest.raises(ValueError, match="missing mapped joints"):
        state_handler.update_and_build("right_piper", partial, 0)


def test_joints_list_creates_an_identity_mapping() -> None:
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
    handler = StateHandler(config)

    aggregated = handler.update_and_build("arm", _state(("j1", "j2"), (0.5, -0.5)), 0)

    assert aggregated is not None
    assert aggregated.name == ["j1", "j2"]
    assert aggregated.position == [0.5, -0.5]


def test_reset_forgets_every_sample(state_handler: StateHandler) -> None:
    state_handler.update_and_build("right_piper", _piper_state(), 0)
    state_handler.update_and_build("left_piper", _piper_state(), 0)

    state_handler.reset()

    assert state_handler.has_sample("right_piper") is False
    assert state_handler.update_and_build("right_piper", _piper_state(), 1) is None


def test_evict_forgets_only_target_sub_robot(state_handler: StateHandler) -> None:
    state_handler.update_and_build("right_piper", _piper_state(), 0)
    state_handler.update_and_build("left_piper", _piper_state(10.0), 0)

    state_handler.evict("right_piper")
    state_handler.evict("unknown")

    assert state_handler.has_sample("right_piper") is False
    assert state_handler.has_sample("left_piper") is True
    assert state_handler.update_and_build("left_piper", _piper_state(20.0), 1) is None


def test_empty_position_is_rejected_without_caching(
    state_handler: StateHandler,
) -> None:
    empty_pos = JointState(name=list(LOCAL_JOINTS), position=[])

    with pytest.raises(ValueError, match="non-empty position"):
        state_handler.update_and_build("right_piper", empty_pos, 0)

    assert state_handler.has_sample("right_piper") is False


@pytest.mark.parametrize("bad_value", [float("nan"), float("inf"), float("-inf")])
@pytest.mark.parametrize("channel", ["position", "velocity", "effort"])
def test_non_finite_state_channels_are_rejected_without_poisoning_cache(
    state_handler: StateHandler,
    channel: str,
    bad_value: float,
) -> None:
    state_handler.update_and_build("right_piper", _piper_state(0.0), 0)

    values = [0.1] * len(LOCAL_JOINTS)
    values[2] = bad_value
    kwargs: dict[str, Any] = {
        "name": list(LOCAL_JOINTS),
        "position": _piper_positions(5.0),
    }
    kwargs[channel] = values
    corrupted = JointState.model_construct(**kwargs)

    with pytest.raises(ValueError, match="non-finite"):
        state_handler.update_and_build("right_piper", corrupted, 1)

    aggregated = state_handler.update_and_build("left_piper", _piper_state(10.0), 2)
    assert aggregated is not None
    assert aggregated.position[:7] == pytest.approx(_piper_positions(0.0))


def test_duplicate_joint_names_in_single_state_frame_are_rejected(
    state_handler: StateHandler,
) -> None:
    duplicated = JointState.model_construct(
        name=[*LOCAL_JOINTS, "joint1"],
        position=[*_piper_positions(0.0), 0.99],
        velocity=[],
        effort=[],
    )
    with pytest.raises(ValueError, match="duplicate joint names"):
        state_handler.update_and_build("right_piper", duplicated, 0)
    assert state_handler.has_sample("right_piper") is False
