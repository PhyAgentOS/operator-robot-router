"""Command line entry point for the Forge robot router node."""

from __future__ import annotations

import argparse
import logging
from collections.abc import Sequence

from .config import load_config
from .router_node import run_dora_router_node


def main(argv: Sequence[str] | None = None) -> int:
    """Parse ``--config`` and run the Dora router loop."""

    parser = argparse.ArgumentParser(description="Forge robot router Dora node")
    parser.add_argument(
        "--config",
        required=True,
        help="Path to the robot router YAML config",
    )
    args = parser.parse_args(argv)
    logging.basicConfig(
        level=logging.INFO,
        format="%(asctime)s %(levelname)s %(name)s: %(message)s",
    )
    return run_dora_router_node(load_config(args.config))


if __name__ == "__main__":
    raise SystemExit(main())
