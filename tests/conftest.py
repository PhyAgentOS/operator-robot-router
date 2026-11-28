"""Shared fixtures for the Forge robot router unit tests.

The dual Piper layout mirrors ``profiles/piper_dual``: two ``piper_safe`` sub-robots
whose local joints ``joint1..joint6``/``gripper`` are aggregated onto the global
``proprio_state`` names ``right_joint1..right_gripper`` and
``left_joint1..left_gripper``.
"""

from __future__ import annotations

from typing import Any

import pytest

from forge_robot_router import (
    ActionHandler,
    RouterConfig,
    StateHandler,
    router_config_from_mapping,
)

LOCAL_PIPER_JOINTS: tuple[str, ...] = (
    "joint1",
    "joint2",
    "joint3",
    "joint4",
    "joint5",
    "joint6",
    "gripper",
)


def piper_joint_map(side: str) -> dict[str, str]:
    """Map ``piper_safe`` local joints onto global ``proprio_state`` names."""

    return {local_joint: f"{side}_{local_joint}" for local_joint in LOCAL_PIPER_JOINTS}


@pytest.fixture
def dual_piper_settings() -> dict[str, Any]:
    """The ``robot_router.yaml`` settings as ``yaml.safe_load`` would provide them."""

    return {
        "sub_robots": {
            "right_piper": {
                "state_input": "right_piper/state",
                "action_output": "right_piper/action",
                "joint_map": piper_joint_map("right"),
            },
            "left_piper": {
                "state_input": "left_piper/state",
                "action_output": "left_piper/action",
                "joint_map": piper_joint_map("left"),
            },
        },
        "action_inputs": ["action"],
        "proprio_output": "proprio_state",
        "require_all_sub_robots_before_publish": True,
        "max_sub_robot_stale_ms": 500.0,
        "image_routes": {
            "cam_primary/color": "image/primary",
            "cam_primary/depth": "depth/primary",
            "cam_right_wrist/color": "image/right_wrist",
            "cam_right_wrist/depth": "depth/right_wrist",
            "cam_left_wrist/color": "image/left_wrist",
            "cam_left_wrist/depth": "depth/left_wrist",
        },
    }


@pytest.fixture
def dual_piper_config(dual_piper_settings: dict[str, Any]) -> RouterConfig:
    return router_config_from_mapping(dual_piper_settings)


@pytest.fixture
def state_handler(dual_piper_config: RouterConfig) -> StateHandler:
    return StateHandler(dual_piper_config)


@pytest.fixture
def action_handler(dual_piper_config: RouterConfig) -> ActionHandler:
    return ActionHandler(dual_piper_config)
