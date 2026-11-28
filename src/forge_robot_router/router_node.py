"""Deterministic Dora transport adapter for the Forge robot router.

The router is a pure stream multiplexer: it aggregates ``JointState`` samples into one
``proprio_state``, fans a global ``JointCommand`` out to the owning sub-robots and
forwards camera payloads untouched. It contains no grasp, motion or vision logic.
"""

from __future__ import annotations

import logging
import time
from collections.abc import Callable, Iterator
from typing import Any, Protocol

from forge_msgs import JointCommand, JointState

from .action_handler import ActionHandler
from .config import RouterConfig
from .state_handler import StateHandler

logger = logging.getLogger(__name__)


class DoraNodeLike(Protocol):
    def __iter__(self) -> Iterator[dict[str, Any]]: ...

    def send_output(self, output_id: str, value: Any, **kwargs: Any) -> None: ...


class RobotRouterNode:
    """Route Dora inputs to aggregated state, sparse actions and zero-copy images."""

    def __init__(self, config: RouterConfig) -> None:
        self.config = config
        self.state_handler = StateHandler(config)
        self.action_handler = ActionHandler(config)

    def handle_event(
        self, node: DoraNodeLike, event: dict[str, Any], now_ns: int
    ) -> bool:
        """Handle one Dora event; return ``False`` when the node loop must stop."""

        event_type = event.get("type")
        if event_type == "STOP":
            logger.info("robot_router: received STOP event")
            return False
        if event_type == "ERROR":
            logger.error(
                "robot_router: Dora node error: %s", event.get("error", "unknown")
            )
            return False
        if event_type != "INPUT":
            return True

        input_id = event.get("id")
        if not isinstance(input_id, str):
            logger.warning("robot_router: ignoring INPUT event without a string id")
            return True
        try:
            self._dispatch(node, input_id, event, now_ns)
        except Exception as error:
            # Transport boundary: a malformed or unknown payload must never take the
            # whole dataflow down, so log it and keep routing.
            logger.warning(
                "robot_router: ignoring invalid %s input: %s", input_id, error
            )
        return True

    def _dispatch(
        self,
        node: DoraNodeLike,
        input_id: str,
        event: dict[str, Any],
        now_ns: int,
    ) -> None:
        sub_robot = self.config.sub_robot_for_state_input(input_id)
        if sub_robot is not None:
            self._forward_state(node, sub_robot.sub_robot_id, event, now_ns)
            return
        image_output_id = self.config.image_routes.get(input_id)
        if image_output_id is not None:
            # Zero copy: the payload Arrow object is forwarded, never re-encoded.
            node.send_output(
                image_output_id, event["value"], metadata=event.get("metadata")
            )
            return
        if self.config.is_action_input(input_id):
            self._forward_action(node, event)
            return
        logger.debug("robot_router: ignoring unconfigured input %s", input_id)

    def _forward_state(
        self,
        node: DoraNodeLike,
        sub_robot_id: str,
        event: dict[str, Any],
        now_ns: int,
    ) -> None:
        state = JointState.from_arrow(event["value"])
        aggregated = self.state_handler.update_and_build(sub_robot_id, state, now_ns)
        if aggregated is None:
            return
        node.send_output(self.config.proprio_output, aggregated.to_arrow())

    def _forward_action(self, node: DoraNodeLike, event: dict[str, Any]) -> None:
        command = JointCommand.from_arrow(event["value"])
        routes = self.action_handler.route_command(command)
        for output_id, sub_command in routes.items():
            node.send_output(output_id, sub_command.to_arrow())


def run_dora_router_node(
    config: RouterConfig,
    *,
    node_factory: Callable[[], DoraNodeLike] | None = None,
    clock: Callable[[], int] = time.monotonic_ns,
) -> int:
    """Run the router event loop against a live (or injected) Dora node."""

    factory = node_factory
    if factory is None:
        from dora import Node

        factory = Node
    node = factory()
    router = RobotRouterNode(config)
    for event in node:
        if not router.handle_event(node, event, clock()):
            break
    return 0
