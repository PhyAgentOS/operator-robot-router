# Contributing to Forge Robot Router

1. Keep `forge-robot-router` strictly domain-free (proprioception aggregation, sparse `JointCommand` fan-out, and zero-copy Arrow stream forwarding).
2. Open pull requests from a personal fork against `master` using `feature/<topic>` or `fix/<topic>` branches.
3. Run `uv sync --frozen --all-groups`, `uv run ruff check .`, and `uv run pytest -q` before submitting.
4. Keep `README.md` and `README_zh.md` synchronized.
