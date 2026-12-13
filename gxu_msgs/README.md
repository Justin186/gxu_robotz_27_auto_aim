# gxu_msgs

`gxu_msgs` 是 2027 赛季 RoboMaster 哨兵机器人决策、桥接与导航穿越链路使用的 ROS 2 接口包。本包基于 `rosidl_default_generators` 生成 C++ 与 Python 消息类型，所有消息均以 `std_msgs/Header header` 作为首字段，提供时间戳与坐标系元数据。

## 目录结构与消息清单（12 条）

ROS 2 `rosidl` 生成的接口名不含子目录层级（例如 `msg/common/GameStatus.msg` 生成 `gxu_msgs/msg/GameStatus`）。

### `msg/common/`（8 条，RMUL / RMUC 公共）

| 消息 | 协议来源 / 职责 | 主要用途 |
| --- | --- | --- |
| `GameStatus` | `0x0001` | 比赛阶段（`game_progress`）与当前阶段剩余时间（`stage_remain_time`）。 |
| `RobotStatus` | `0x0201` / `0x0202` / `0x0208` | 本机当前血量、枪口热量、允许发弹量与受击标志（`is_attacked`）。 |
| `RobotBuff` | `0x0204` (`buff_t`) | 回血、射击热量冷却、防御、易伤与攻击增益。 |
| `ProjectileAllowance` | `0x0208` | 17mm 剩余发弹量、剩余金币与堡垒发弹量。 |
| `SentryDecisionStatus` | `0x020D` | 哨兵当前姿态、强化姿态状态、脱战状态、远程/累计兑弹与兑血计数、能量机关可激活状态及能量百分比下界。 |
| `SentryCmd` | `0x0120` | 哨兵自主决策下行指令：姿态目标、强化姿态请求、兑弹目标、远程兑弹/兑血触发与大能量机关激活请求。 |
| `TraverseStanceCmd` | 隧道穿越下行 | 穿越准备节点发往电控或仿真姿态适配器的姿态切换指令。 |
| `TraverseStanceStatus` | 隧道穿越反馈 | 电控或仿真姿态适配器发往穿越准备节点与 `pb_nav2_plugins` 的当前姿态状态。 |

### `msg/rmul/`（1 条，RMUL 专用）

| 消息 | 协议来源 / 职责 | 主要用途 |
| --- | --- | --- |
| `RMULFieldStatus` | `0x0101` | RMUL 中心增益区占领状态（`center_zone_status`）。 |

### `msg/rmuc/`（3 条，RMUC 专用）

| 消息 | 协议来源 / 职责 | 主要用途 |
| --- | --- | --- |
| `RMUCFieldStatus` | `0x0003` / `0x0101` 等 | 己方前哨站与基地血量、敌方前哨站状态、大能量机关激活状态。 |
| `RMUCOperatorCmd` | `0x0303` | 云台手小地图标点坐标、键盘值、目标机器人 ID 与递增序号。 |
| `RMUCEnemyTracks` | 雷达站 | 敌方目标在 `map` 坐标系下的 `enemy_x` / `enemy_y` 数组。 |

## 运行时话题契约

所有相对话题名均跟随机器人命名空间（如 `/red_standard_robot1/`）：

| 话题 | 方向 | 消息类型 | QoS | 是否参与 ADR-0015 门控 | 适用赛制 |
| --- | --- | --- | --- | --- | --- |
| `game_status` | 上行 | `gxu_msgs/msg/GameStatus` | RELIABLE / VOLATILE / KEEP_LAST(1) | 是 | RMUL / RMUC |
| `robot_status` | 上行 | `gxu_msgs/msg/RobotStatus` | RELIABLE / VOLATILE / KEEP_LAST(1) | 是 | RMUL / RMUC |
| `robot_buff` | 上行 | `gxu_msgs/msg/RobotBuff` | RELIABLE / VOLATILE / KEEP_LAST(1) | 否（可选扩展） | RMUL / RMUC |
| `projectile_allowance` | 上行 | `gxu_msgs/msg/ProjectileAllowance` | RELIABLE / VOLATILE / KEEP_LAST(1) | 否（可选扩展） | RMUL / RMUC |
| `sentry_decision_status` | 上行 | `gxu_msgs/msg/SentryDecisionStatus` | RELIABLE / VOLATILE / KEEP_LAST(1) | 否（可选扩展） | RMUL / RMUC |
| `rmul_field_status` | 上行 | `gxu_msgs/msg/RMULFieldStatus` | RELIABLE / VOLATILE / KEEP_LAST(1) | 否（可选扩展） | RMUL |
| `rmuc_field_status` | 上行 | `gxu_msgs/msg/RMUCFieldStatus` | RELIABLE / VOLATILE / KEEP_LAST(1) | 否（可选扩展） | RMUC |
| `operator_cmd` | 上行 | `gxu_msgs/msg/RMUCOperatorCmd` | RELIABLE / VOLATILE / KEEP_LAST(1) | 否（可选扩展） | RMUC |
| `radar/enemy_tracks` | 上行 | `gxu_msgs/msg/RMUCEnemyTracks` | RELIABLE / VOLATILE / KEEP_LAST(1) | 否（可选扩展） | RMUC |
| `sentry_cmd` | 下行 | `gxu_msgs/msg/SentryCmd` | RELIABLE / VOLATILE / KEEP_LAST(10) | — | RMUL / RMUC |
| `traverse_stance_cmd` | 下行 | `gxu_msgs/msg/TraverseStanceCmd` | RELIABLE / VOLATILE / KEEP_LAST(1) | — | RMUL / RMUC |
| `traverse_stance_status` | 上行 | `gxu_msgs/msg/TraverseStanceStatus` | RELIABLE / VOLATILE / KEEP_LAST(1) | — | RMUL / RMUC |

## 构建与查看接口

本包随工作空间在容器内构建：

```bash
./scripts/build.sh
```

构建完成后可通过 ROS 2 CLI 核对接口清单与字段定义：

```bash
ros2 interface list | grep gxu_msgs
ros2 interface show gxu_msgs/msg/RobotStatus
```
