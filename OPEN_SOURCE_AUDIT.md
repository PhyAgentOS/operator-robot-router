# Open-source release audit

Repository: `PhyAgentOS/operator-robot-router`
Package: `forge-robot-router` `2.0.0`

## Decision

The audited release is suitable for open-source publication. Project-owned
code, configuration examples, build scripts, tests, and documentation are
licensed under Apache-2.0. Zero third-party source code is vendored into this
repository; all runtime dependencies resolve from official package
distributions.

## Completed checks

- Dependency resolution succeeds with `uv sync --frozen --all-groups` against
  Forge 2.x and Dora `1.0.1` (`dora-rs>=1.0.1,<2`, `forge-msgs>=2.1.0,<3`,
  `pyarrow>=14.0`, `pyyaml>=6.0`).
- Python is pinned to `3.12` via `.python-version`, matching the CI and release
  build environments.
- All unit tests pass on Python 3.12 without physical hardware.
- `ruff check .` passes cleanly across the entire repository.
- The `forge-robot-router --help` CLI reports usage without extra environment
  setup.
- Root `config.example.yaml` documents every `RouterConfig` field and is
  covered by automated configuration validation tests.
- `detect-secrets` and public-tree grep checks report zero credentials, private
  hostnames, or machine-specific paths in the publishable source tree.
- No file approaches GitHub's 100 MiB limit; `uv.lock` is lightweight text.
- Deterministic Ubuntu 20.04 standalone binary packaging with PyInstaller is
  defined in `.github/workflows/build-ubuntu20.yml`.
- GitHub Actions CI, contribution guide, license notices, and security policy
  are included.

## License findings

- Project-owned Python source, configuration examples, scripts, tests, and
  documentation: Apache-2.0.
- Zero vendored third-party components.
- Runtime dependencies retain the licenses declared by their distributions:
  - `dora-rs`: MIT
  - `forge-msgs`: Apache-2.0
  - `numpy`: BSD-3-Clause
  - `pyarrow`: Apache-2.0
  - `PyYAML`: MIT
- PyInstaller is a build-only dependency under GPL-2.0-or-later with its
  special exception for bundled application code.

See `THIRD_PARTY_NOTICES.md` for dependency and binary-distribution notices.

## Known limitations

- This node is a domain-free L1 Dora stream multiplexer (`JointState`
  aggregator, sparse `JointCommand` router, and zero-copy Arrow image stream
  forwarder). Joint mechanical bounds, collision checking, and servo fault
  recovery must be enforced by hardware drivers, downstream controllers, and an
  operator-accessible physical emergency stop.
- CI and unit tests use fake Dora nodes and do not command physical hardware.
- PyInstaller binary releases bundle runtime and transitive native libraries
  (including NumPy and PyArrow) and require artifact-level license and security
  review prior to binary distribution.
- This audit is an engineering review, not legal advice, penetration testing,
  or safety certification.

## Publication model

This repository begins its public history as a Forge 2.x native release at
version `2.0.0`.
