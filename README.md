# Forge Robot Router

[English](README.md) | [简体中文](README_zh.md)

`forge_robot_router` 2.0 is the L1 hardware firewall of a Forge 2 dataflow. It is the single
place where per-robot streams are aggregated into one global `proprio_state`, where one global
`JointCommand` is fanned back out to the arms that actually own the targeted joints, and where
camera payloads are forwarded unchanged.

The node is deliberately **domain free**. It performs state aggregation, sparse command
fan-out and zero-copy image/depth forwarding, and nothing else: no grasp, motion-planning or
vision logic is allowed here. Every deployment (real robot, MuJoCo twin, wheeled base) reuses
the same binary and only swaps the nodes below it.

## Node interfaces and wiring

Join the state of several robots into one named joint vector and split commands back to each robot. The profile defines the joint maps, port IDs and optional stream forwarding.

| Entry point | Inputs | Outputs | Typical upstream | Typical downstream |
| --- | --- | --- | --- | --- |
| `forge-robot-router` | `state_input`, `action`, `action/*`, configured stream inputs | `proprio_output`, `action_output`, configured stream outputs | robot / controller / sensor | robot / policy / viewer |

Declared commands · [pyproject.toml](pyproject.toml) (`forge-robot-router`)

Port definitions · [config.example.yaml](config.example.yaml) · [config.py](src/forge_robot_router/config.py) · [router_node.py](src/forge_robot_router/router_node.py)

In the example configuration, `right_arm/state` feeds the aggregate `proprio_state`. Commands arriving on `action` are split by joint name onto `right_arm/action` or `left_arm/action`.

### Endpoints and Tool bindings

This node has no Forge ToolEndpoint registration. Its Dora ports are the integration surface.

### Version lines

| Branch | Runtime family | Source for this line |
| --- | --- | --- |
| `master` | Forge 2.x | [pyproject.toml](pyproject.toml) · [interface](src/forge_robot_router/router_node.py) |

## Architecture

```text
right_piper/state ─┐                        ┌─> proprio_state (JointState)
left_piper/state  ─┤                        │
                   ├─> robot_router ────────┤
action             ─┤   (this package)      ├─> right_piper/action (sparse JointCommand)
action/right_arm   ─┤                        ├─> left_piper/action  (sparse JointCommand)
action/left_gripper─┘                        │
cam_primary/color  ──────────────────────────┴─> image/primary (zero copy)
cam_primary/depth  ─────────────────────────────> depth/primary (zero copy)
```

## Dora ports

Inputs:

- `<state_input>` per configured sub-robot, e.g. `right_piper/state`: `forge_msgs.JointState`
  carrying that sub-robot's **local** joint names (`joint1` ... `joint6`, `gripper`).
- `action` and any `action/*` input, e.g. `action/right_arm`, `action/left_gripper`:
  `forge_msgs.JointCommand` using the **global** joint names.
- `<input_id>` per `image_routes` entry, e.g. `cam_primary/color`, `cam_primary/depth`:
  opaque Arrow payloads (images or depth frames).

Outputs:

- `proprio_state` (configurable via `proprio_output`): the aggregated
  `forge_msgs.JointState` in configured global joint order.
- `<sub_robot>/action` per configured `action_output`, e.g. `right_piper/action`: a sparse
  `forge_msgs.JointCommand` with the sub-robot's local joint names.
- `<output_id>` per `image_routes` entry, e.g. `image/primary`, `depth/primary`: the exact
  Arrow object received on the input edge, with `metadata` preserved.

`STOP` exits cleanly (`0`) and `ERROR` stops the node loop with exit code `1`;
`INPUT_CLOSED` on a sub-robot `state_input` evicts its cached state; a malformed or unknown
input payload is logged and skipped without terminating the dataflow.

## Configuration

See [config.example.yaml](config.example.yaml) for a fully annotated configuration template.

```yaml
sub_robots:
  right_piper:
    state_input: right_piper/state
    action_output: right_piper/action
    joint_map:
      joint1: right_joint1
      joint2: right_joint2
      joint3: right_joint3
      joint4: right_joint4
      joint5: right_joint5
      joint6: right_joint6
      gripper: right_gripper
  left_piper:
    state_input: left_piper/state
    action_output: left_piper/action
    joint_map:
      joint1: left_joint1
      joint2: left_joint2
      joint3: left_joint3
      joint4: left_joint4
      joint5: left_joint5
      joint6: left_joint6
      gripper: left_gripper
action_inputs:
  - action
proprio_output: proprio_state
require_all_sub_robots_before_publish: true
max_sub_robot_stale_ms: 500.0
image_routes:
  cam_primary/color: image/primary
  cam_primary/depth: depth/primary
  cam_right_wrist/color: image/right_wrist
  cam_right_wrist/depth: depth/right_wrist
  cam_left_wrist/color: image/left_wrist
  cam_left_wrist/depth: depth/left_wrist
```

| Field | Default | Meaning |
| --- | --- | --- |
| `sub_robots` | required | Mapping of sub-robot id to `{state_input, action_output, joint_map, joints}`. |
| `sub_robots.<id>.joint_map` | required* | Local joint name -> global `proprio_state` joint name. Insertion order is the aggregated order. |
| `sub_robots.<id>.joints` | required* | Identity mapping shorthand: if `joint_map` is omitted, `{joint: joint for joint in joints}` is used. |
| `action_inputs` | `[action]` | Explicit list of accepted `JointCommand` input ids. |
| `allow_prefix_action_inputs` | `true` | Also accept any input whose id is `action` or starts with `action/`. |
| `proprio_output` | `proprio_state` | Aggregated `JointState` output id. |
| `require_all_sub_robots_before_publish` | `true` | Publish only once every sub-robot is present and fresh. |
| `max_sub_robot_stale_ms` | `500.0` | Per sub-robot staleness budget; the boundary is inclusive. |
| `image_routes` | `{}` | Input id -> output id for zero-copy image/depth forwarding. `image_forward` is accepted as a legacy alias. |

\* `joint_map` or `joints` must be provided for every sub-robot. Global joint names must be
unique across all sub-robots, and local joint names must be unique within a sub-robot; both
violations fail configuration loading instead of silently producing a corrupt
`proprio_state`.

## The `proprio_state` channel invariant

`forge_msgs.JointState` requires every channel to be either empty (`[]`) or exactly
`len(name)` floats. The router therefore aggregates `position`, `velocity` and `effort`
independently:

1. **All active sub-robots provide the channel** - the full ordered `list[float]` is emitted,
   so `velocity` and `effort` reach downstream consumers (stationary checks, gripper stall
   detection) instead of being hardcoded to `[]`.
2. **All active sub-robots omit the channel** - the channel stays `[]`, which is the signal
   for `KinematicTreeBuffer` to finite-difference the positions itself.
3. **Heterogeneous mix** - joints whose sub-robot omitted the channel are padded with `0.0`,
   so `len(channel) == len(name)` still holds strictly.

## Sparse fan-out

A global `JointCommand` is grouped by the sub-robot that owns each joint and re-expressed in
that sub-robot's local joint names. Every non-empty channel (`position`, `velocity`, `effort`,
`kp`, `kd`) is sliced at the matching indices while empty channels stay `[]`, and the command
`mode` is propagated verbatim. A sub-robot that owns none of the targeted joints receives
**no output at all**: commanding `action/right_arm` never touches the left arm. An unknown
joint name raises `ValueError`, which the event loop logs and skips.

## Run

```bash
forge-robot-router --config generated/robot_router.yaml
```

## Test and lint

```bash
uv run pytest
uv run ruff check .
```

The unit tests use a fake Dora node, so they need no dataflow daemon and no hardware.

## Version 2.0 notes

- Forge 2 dependency baseline: `dora-rs>=1.0.1,<2`, `forge-msgs>=2.1.0,<3`, `pyarrow>=14.0`, `pyyaml>=6.0`.
- New relative to 1.x: `velocity`/`effort` aggregation, arbitrary `action/*` inputs, and
  bilingual documentation.
- Hardware acceptance (real dual-Piper dataflow) is not covered by these unit tests.

## License

Apache-2.0.
