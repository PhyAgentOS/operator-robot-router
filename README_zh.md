# Forge 机器人路由器

[English](README.md) | [简体中文](README_zh.md)

`forge_robot_router` 2.0 是 Forge 2 Dataflow 的 L1 硬件防火墙。它是整条链路中唯一负责
**把各子机器人的状态汇聚成全局 `proprio_state`**、**把一条全局 `JointCommand` 稀疏分流回真正
拥有目标关节的机械臂**、以及**原样转发相机图像/深度**的节点。

本节点刻意保持**与业务领域解耦**：只做状态聚合、稀疏指令分流与图像/深度零拷贝转发，严禁混入
抓取、运动规划或视觉逻辑。真机、MuJoCo 数字孪生与轮式底盘的部署复用同一份二进制，只需替换
其下方被路由的驱动节点。

## 节点接口与接线

按关节名汇总多台机器人的状态，再把全局关节命令拆分到各个机器人。关节映射、端口名和可选的透传数据流由配置决定。

| 运行入口 | 输入 | 输出 | 常见上游类型 | 常见下游类型 |
| --- | --- | --- | --- | --- |
| `forge-robot-router` | `state_input`, `action`, `action/*`, 配置的透传输入 | `proprio_output`, `action_output`, 配置的透传输出 | 机器人 / 控制器 / 传感器 | 机器人 / 策略 / 显示节点 |

命令定义 · [pyproject.toml](pyproject.toml) (`forge-robot-router`)

端口定义 · [config.example.yaml](config.example.yaml) · [config.py](src/forge_robot_router/config.py) · [router_node.py](src/forge_robot_router/router_node.py)

示例配置从 `right_arm/state` 等端口汇总出 `proprio_state`，再把 `action` 中的关节按名字拆分到 `right_arm/action` 或 `left_arm/action`。

### Endpoint 注册与 Tool 映射

本仓节点通过 Dora 端口接入，未注册 Forge ToolEndpoint。

### 版本适用范围

| 分支 | 运行环境 | 对应版本源码 |
| --- | --- | --- |
| `master` | Forge 2.x | [pyproject.toml](pyproject.toml) · [接口实现](src/forge_robot_router/router_node.py) |

## 架构

```text
right_piper/state ─┐                        ┌─> proprio_state（JointState 聚合）
left_piper/state  ─┤                        │
                   ├─> robot_router ────────┤
action             ─┤   （本包）             ├─> right_piper/action（稀疏 JointCommand）
action/right_arm   ─┤                        ├─> left_piper/action （稀疏 JointCommand）
action/left_gripper─┘                        │
cam_primary/color  ──────────────────────────┴─> image/primary（零拷贝）
cam_primary/depth  ─────────────────────────────> depth/primary（零拷贝）
```

## Dora 端口

输入：

- 每个已配置子机器人的 `<state_input>`（如 `right_piper/state`）：`forge_msgs.JointState`，
  其中关节名是该子机器人的**局部**名称（`joint1` … `joint6`、`gripper`）。
- `action` 以及任意 `action/*` 输入（如 `action/right_arm`、`action/left_gripper`）：
  使用**全局**关节名的 `forge_msgs.JointCommand`。
- `image_routes` 中登记的 `<input_id>`（如 `cam_primary/color`、`cam_primary/depth`）：
  不透明的 Arrow 负载（图像帧或深度帧）。

输出：

- `proprio_state`（可由 `proprio_output` 改名）：按配置的全局关节顺序聚合出的
  `forge_msgs.JointState`。
- 每个已配置 `action_output` 对应的 `<sub_robot>/action`（如 `right_piper/action`）：使用该
  子机器人局部关节名的稀疏 `forge_msgs.JointCommand`。
- `image_routes` 中登记的 `<output_id>`（如 `image/primary`、`depth/primary`）：与输入边完全
  相同的 Arrow 对象，并保留 `metadata`。

`STOP` 事件正常退出（退出码 `0`），`ERROR` 事件以退出码 `1` 结束循环；子机器人 `state_input` 收到
`INPUT_CLOSED` 时立即驱逐缓存样本；畸形或未知输入负载只记录日志并跳过，不会终止 Dataflow。

## 配置

完整字段说明与示例参见 [config.example.yaml](config.example.yaml)。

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

| 字段 | 默认值 | 含义 |
| --- | --- | --- |
| `sub_robots` | 必填 | 子机器人 id 到 `{state_input, action_output, joint_map, joints}` 的映射。 |
| `sub_robots.<id>.joint_map` | 必填\* | 局部关节名 -> 全局 `proprio_state` 关节名；插入顺序即聚合顺序。 |
| `sub_robots.<id>.joints` | 必填\* | 恒等映射简写：省略 `joint_map` 时使用 `{joint: joint for joint in joints}`。 |
| `action_inputs` | `[action]` | 显式声明可接受的 `JointCommand` 输入 id 列表。 |
| `allow_prefix_action_inputs` | `true` | 同时接受 id 为 `action` 或以 `action/` 开头的任意输入。 |
| `proprio_output` | `proprio_state` | 聚合 `JointState` 的输出 id。 |
| `require_all_sub_robots_before_publish` | `true` | 仅当所有子机器人都已上报且未过期时才发布。 |
| `max_sub_robot_stale_ms` | `500.0` | 单个子机器人的过期预算，边界取闭区间。 |
| `image_routes` | `{}` | 图像/深度零拷贝转发的 输入 id -> 输出 id；兼容旧写法 `image_forward`。 |

\* 每个子机器人必须提供 `joint_map` 或 `joints`。全局关节名在全部子机器人之间必须唯一，局部
关节名在同一子机器人内必须唯一；两类冲突都会在配置加载阶段直接报错，而不是静默产出被污染的
`proprio_state`。

## `proprio_state` 通道不变量

`forge_msgs.JointState` 要求每个通道要么为空（`[]`），要么长度严格等于 `len(name)`。因此路由器
对 `position`、`velocity`、`effort` 分别独立聚合：

1. **所有活跃子机器人都提供该通道**：输出完整的、按 `name` 排序的 `list[float]`，使 `velocity`
   与 `effort` 真正透传到下游（静止速度检查、夹爪力矩堵转检测），而不是被硬编码为 `[]`；
2. **所有活跃子机器人都省略该通道**：保持 `[]`，这正是下游 `KinematicTreeBuffer` 自行做位置
   差分测速的信号；
3. **异构混搭**：缺失该通道的子机器人所辖关节显式补 `0.0`，严格保证
   `len(channel) == len(name)`。

## 稀疏分流

一条全局 `JointCommand` 会按「谁拥有该关节」分组，并改写为对应子机器人的局部关节名。所有非空
通道（`position`、`velocity`、`effort`、`kp`、`kd`）按匹配下标切片，空通道继续保持 `[]`，
`mode` 原样透传。**没有命中任何目标关节的子机器人完全不会收到输出**：`action/right_arm` 永远
不会触碰左臂。未知关节名会抛出 `ValueError`，由事件循环记录日志后跳过。

## 运行

```bash
forge-robot-router --config generated/robot_router.yaml
```

## 测试与静态检查

```bash
uv run pytest
uv run ruff check .
```

单元测试使用假 Dora Node，无需启动 Dataflow 守护进程，也无需任何硬件。

## 2.0 版本说明

- Forge 2 依赖基线：`dora-rs>=1.0.1,<2`、`forge-msgs>=2.1.0,<3`、`pyarrow>=14.0`、`pyyaml>=6.0`。
- 相对 1.x 新增：`velocity` / `effort` 聚合透传、任意 `action/*` 输入、中英双语文档。
- 真机验收（双 Piper 真机 Dataflow）不在本单元测试覆盖范围内。

## 许可证

Apache-2.0。
