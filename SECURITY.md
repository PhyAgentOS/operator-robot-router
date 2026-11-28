# Security policy

## Reporting a vulnerability

Do not open a public issue for a suspected vulnerability. Use GitHub's private
vulnerability reporting for `PhyAgentOS/operator-robot-router`. Include
affected versions, reproduction steps, impact, and any suggested mitigation.

## Deployment boundary

The Forge Robot Router Node (`forge-robot-router`) is a command-line Dora L1
stream router node: it aggregates per-sub-robot `JointState` streams into a
single `proprio_state`, routes global `JointCommand` messages as sparse
sub-robot commands, and forwards Arrow image and depth streams without copying.
It performs no authentication.

- Run router nodes only on trusted hosts within an isolated robot network.
- This node validates configured port uniqueness, joint-name mappings,
  non-empty finite `JointState` samples, sub-robot staleness windows, and
  finite `JointCommand` channel values before routing. It does not enforce
  joint position, velocity, torque, or collision bounds; mechanical safety
  limits and servo fault handling belong to downstream hardware drivers,
  safety controllers, and physical emergency stops.
- Always require an operator-accessible hardware emergency stop near physical
  robots.
- Do not expose router processes, Dora ports, or configuration files to
  untrusted networks.

Security fixes are supported on the latest released version.
