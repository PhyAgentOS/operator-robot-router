"""Forge robot router: state aggregation, sparse action fan-out, zero-copy images."""

from __future__ import annotations

from .action_handler import ActionHandler
from .config import (
    RouterConfig,
    SubRobotConfig,
    load_config,
    router_config_from_mapping,
)
from .router_node import DoraNodeLike, RobotRouterNode, run_dora_router_node
from .state_handler import StateHandler

__version__ = "2.0.0"

__all__ = [
    "ActionHandler",
    "DoraNodeLike",
    "RobotRouterNode",
    "RouterConfig",
    "StateHandler",
    "SubRobotConfig",
    "__version__",
    "load_config",
    "router_config_from_mapping",
    "run_dora_router_node",
]
