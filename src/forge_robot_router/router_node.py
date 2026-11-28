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

_NO_METADATA = object()


class DoraNodeLike(Protocol):
    def __iter__(self) -> Iterator[dict[str, Any]]: ...

    def send_output(self, output_id: str, value: Any, **kwargs: Any) -> None: ...


class RobotRouterNode:
    """Route Dora inputs to aggregated state, sparse actions and zero-copy images."""

    def __init__(self, config: RouterConfig) -> None:
        self.config = config
        self.state_handler = StateHandler(config)
        self.action_handler = ActionHandler(config)
        self.exit_code: int = 0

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
            self.exit_code = 1
            return False
        if event_type == "INPUT_CLOSED":
            closed_id = event.get("id")
            if isinstance(closed_id, str):
                sub_robot = self.config.sub_robot_for_state_input(closed_id)
                if sub_robot is not None:
                    logger.info(
                        "robot_router: state input %s closed; evicting %s",
                        closed_id,
                        sub_robot.sub_robot_id,
                    )
                    self.state_handler.evict(sub_robot.sub_robot_id)
            return True
        if event_type != "INPUT":
            return True

        input_id = event.get("id")
        if not isinstance(input_id, str):
            logger.warning("robot_router: ignoring INPUT event without a string id")
            return True
        try:
            outputs = self._prepare_outputs(input_id, event, now_ns)
        except (KeyError, TypeError, ValueError) as error:
            # Transport boundary: a malformed or unknown payload must never take the
            # whole dataflow down, so log it and keep routing.
            logger.warning(
                "robot_router: ignoring invalid %s input: %s", input_id, error
            )
            return True

        for output_id, payload, metadata in outputs:
            if metadata is _NO_METADATA:
                node.send_output(output_id, payload)
            else:
                node.send_output(output_id, payload, metadata=metadata)
        return True

    def _prepare_outputs(
        self,
        input_id: str,
        event: dict[str, Any],
        now_ns: int,
    ) -> list[tuple[str, Any, Any]]:
        sub_robot = self.config.sub_robot_for_state_input(input_id)
        if sub_robot is not None:
            return self._prepare_state(sub_robot.sub_robot_id, event, now_ns)
        image_output_id = self.config.image_routes.get(input_id)
        if image_output_id is not None:
            # Zero copy: the payload Arrow object is forwarded, never re-encoded.
            return [(image_output_id, event["value"], event.get("metadata"))]
        if self.config.is_action_input(input_id):
            return self._prepare_action(event)
        logger.debug("robot_router: ignoring unconfigured input %s", input_id)
        return []

    def _prepare_state(
        self,
        sub_robot_id: str,
        event: dict[str, Any],
        now_ns: int,
    ) -> list[tuple[str, Any, Any]]:
        state = JointState.from_arrow(event["value"])
        aggregated = self.state_handler.update_and_build(sub_robot_id, state, now_ns)
        if aggregated is None:
            return []
        return [(self.config.proprio_output, aggregated.to_arrow(), _NO_METADATA)]

    def _prepare_action(
        self, event: dict[str, Any]
    ) -> list[tuple[str, Any, Any]]:
        command = JointCommand.from_arrow(event["value"])
        routes = self.action_handler.route_command(command)
        return [
            (output_id, sub_command.to_arrow(), _NO_METADATA)
            for output_id, sub_command in routes.items()
        ]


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
    return router.exit_code
