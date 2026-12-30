# 27 赛季哨兵云台 · 视觉通信协议 v1.3（以代码为准）

> 版本：v1.5（2026-12-31 按电控端 vision_comm.h V1.5.0 对齐）
>
> v1.5 关键变更：帧 B 由 20 B 改为 **24 B**，末尾新增 `actual_yaw`（大 Yaw 场地角，rad）；
> 帧 A 的 stance 放开到 4 档（0 保持 / 1 普通 / 2 从家到敌 / 3 从敌到家）；
> 帧 C 的 `state` 是 **8 位状态位图**（V1.3 起，不是 0~5 枚举）；帧 E 的 `game_type` 为 `0=RMUL 1=RMUC`。
> 本文以 `io/gimbal/protocols/sentry.hpp` 与 `src/sentry.cpp` 当前代码为准。
>
> 链路：USB CDC（虚拟串口）
> 字节序：多字节一律 **小端**（CRC 字节序可由 yaml `crc_byte_order` 配成 `little` / `big`，默认 `little`）
> 校验：**所有帧统一 CRC16**，多项式 `0x1021`，初值 `0xFFFF`，不反射
> 单位：角度 **rad**，角速度 rad/s，线速度 m/s
> 坐标系：Z 向上，X 指向云台上电时的正前方；零点 = 云台上电时枪管朝向

---

## 1. 坐标系约定

```
右手系，Z 向上，X 指向云台上电时的正前方
yaw   ：绕 Z 轴，逆时针为正，范围 [-π, π]
pitch ：抬头为正、低头为负，范围 [-π/2, π/2]
零点  ：云台上电时枪管朝向
```

> 视觉内部一律按“yaw 逆时针为正、pitch 抬头为正”计算；若电控实际方向相反，用 yaml 的
> `pitch_sign: -1` 在 `io::Gimbal` 收发两端统一翻转，业务代码不再手写负号。

---

## 2. 帧总览

同一串口共五种帧，按帧头区分：

| 帧 | 方向 | 长度 | 帧头 | 频率（当前代码） | CRC 覆盖（不含 CRC 自身） |
|---|---|---|---|---|---|
| A | 视觉 → 云台（自瞄解 + 侧向来源） | **30 B** | `'S' 'P'` | 视觉决定，建议 100~200 Hz（当前控制线程 100 Hz） | 前 28 B（[0..27]） |
| B | 视觉 → 云台（导航速度 + 决策 + actual_yaw） | **24 B** | `0xA5` | 当前 `sentry.cpp` 导航线程 10 Hz | 前 22 B（[0..21]） |
| C | 云台 → 视觉（状态回传） | **52 B** | `'G' 'S'` | 云台回传（500 Hz / 2 分频） | 前 50 B（[0..49]） |
| D | 云台 → 视觉（裁判 / 决策数据） | **64 B** | `0xB5 0xA5` | 云台回传（100 Hz / 10 分频） | 前 62 B（[0..61]） |
| E | 云台 → 视觉（赛制专属数据） | **14 B** | `'S' 'G'` | 云台回传（由电控按赛制发送） | 前 12 B（[0..11]） |

- 同一串口，用帧头区分；视觉/云台两侧都是**流式解析**，允许半帧、粘包。
- 接收端先读 1 字节在帧表里找候选帧头，再核对第 2 字节；不匹配则丢弃 1 字节重新找帧头。
- CRC 不过 → 丢弃并向后挪 1 字节重找帧头（能自恢复）。
- 所有帧 CRC 都是 CCITT CRC16：多项式 `0x1021`，初值 `0xFFFF`，不反射；CRC 放在帧尾 2 字节。
- **v1.5 帧长度提醒**：A=30 B、B=24 B、C=52 B、D=64 B、E=14 B。旧文档里的 A=29 B、B=20 B、D=37 B 已过期。

---

## 3. 帧 A：视觉 → 云台（自瞄解，30 B）

| 偏移 | 大小 | 字段 | 类型 | 说明 |
|---|---|---|---|---|
| 0-1 | 2 | head | char | `'S' 'P'` |
| 2 | 1 | **mode** | u8 | 位域，见 §3.1 |
| 3-6 | 4 | **yaw** | float | 目标世界偏航 rad，逆时针为正 |
| 7-10 | 4 | yaw_vel | float | 前馈角速度（电控可按需使用） |
| 11-14 | 4 | yaw_acc | float | 前馈角加速度（电控可按需使用） |
| 15-18 | 4 | **pitch** | float | 目标世界俯仰 rad，抬头为正；云台会夹到 [−35°, +45°] |
| 19-22 | 4 | pitch_vel | float | 前馈角速度 |
| 23-26 | 4 | pitch_acc | float | 前馈角加速度 |
| **27** | **1** | **side** | u8 | **侧向转向来源：`0=左相机`，`1=右相机`，`2=无`** |
| 28-29 | 2 | crc | u16 | CRC16，覆盖 `[0..27]`，小端存放（可由 yaml 改配置） |

### 3.1 mode 位域

| bit | 名称 | 含义 |
|---|---|---|
| 0 | `VF_MODE_AIM` | 1 = 开启自瞄（大 y + 小 y + 小 p 跟随视觉） |
| 1-2 | `VF_MODE_STANCE`（`SHIFT=1`, `MASK=3<<1`） | 姿态指令：`0=保持当前姿态`，`1=普通姿态（大 p 竖直）`，`2=从家到敌过洞（大 p 水平，大 y 朝 0 rad）`，`3=从敌到家过洞（大 y 朝 ±π）` |
| 3 | `VF_MODE_FRIC_ON` | 1 = 摩擦轮起转 |
| 4 | `VF_MODE_LOADER_ON` | 1 = 允许拨弹（还要过热身 / 热量 / 到速闸门） |
| 5 | `VF_MODE_ZERO` | 1 = 锁住当前朝向（不是回机械零）；**当前视觉代码不使用，恒 0** |
| 6 | `VF_MODE_SCAN_STOP` | 1 = 停止云台自主扫描；0 = 开启云台自主扫描（反逻辑）。**当前视觉程序恒置 1**（由视觉自己做扫描，不让云台自主扫） |
| 7 | `VF_MODE_SIDE_TURN` | 1 = 正在朝侧向相机方向转向，此时 `side` 字段有效；0 = 非侧向转向 |

**当前 `tx_encode` 实际生成规则（`io/gimbal/protocols/sentry.hpp`）**：

1. `mode = 0`，按位叠加；
2. `cmd.control == true` → `VF_MODE_AIM` 置 1；
3. 姿态位：`stance = cmd.stance <= 3 ? cmd.stance : 1`，左移 1 位写入 bit1~2；
   （V1.5 起 3 档全部可用：0 保持 / 1 普通 / 2 从家到敌 / 3 从敌到家）
4. `VF_MODE_SCAN_STOP` 恒置 1；
5. `side`：`cmd.side_turn <= 1` 时原样写入并置 `VF_MODE_SIDE_TURN`，否则写 `2` 且 bit7=0；
6. `cmd.fire == true` → 同时置 `VF_MODE_FRIC_ON | VF_MODE_LOADER_ON`；否则都 0；
7. 写入 `yaw/yaw_vel/yaw_acc/pitch/pitch_vel/pitch_acc`，最后追加 CRC16。

### 3.2 侧向转向字段 `side`（v1.3）

| `side` 值 | 含义 |
|---|---|
| `0` | 左 USB 侧向相机发现目标，正在向左侧向方向转 |
| `1` | 右 USB 侧向相机发现目标，正在向右侧向方向转 |
| `2` | 无侧向转向（主相机自瞄 / 丢失保持 / 自主扫描） |

**视觉侧状态机约定（当前 `src/sentry.cpp` 实现）**：

- 左/右 USB 侧向相机各按安装偏角（默认左 `left_camera_yaw=120°`、右 `right_camera_yaw=-120°`）
  与主相机光轴约成 120°（偏差用 yaml 校正）。
- 触发转向：
  - 主相机**没有目标**，且侧向相机发现目标（且不在停转冷却内）→ 立即转向该侧向相机，`side=0/1`；
  - 主相机有目标，但侧向目标的优先级**严格高于**主相机当前目标（`side_priority < main_priority`）
    → 转向该侧向相机，`side=0/1`。
- 转向期间：
  - 每个控制周期（100 Hz）持续用最新侧向观测刷新目标角；没有新观测时保持上次目标角继续转；
  - 主相机一旦发现目标（或主相机目标优先级已经不差于侧向目标）→ **立即退出转向并锁定自瞄**，
    本帧不重新触发，随后 `side` 回到 `2`、bit7=0；
  - 超过 `side_turn_timeout`（yaml，默认 1.5 s）仍未锁定 → 停止转向，进入 `side_turn_cooldown`
    （默认 0.5 s）冷却，期间忽略侧向结果；主相机无目标则回自主扫描（视觉自身扫掠）。
- 正常自瞄、丢失保持、自主扫描、启动时：`side=2`，`VF_MODE_SIDE_TURN=0`。

> 兼容性提醒：v1.3 帧 A 长度 29 B → 30 B，CRC 覆盖范围变为前 28 B。旧电控固件按 29 B 解析会
> 发生 CRC 失败/字段错位，**电控与视觉必须同时升级到 v1.3**。

---

## 4. 帧 B：视觉 → 云台（导航速度 + 决策 + actual_yaw，24 B）

| 偏移 | 大小 | 字段 | 类型 | 说明 |
|---|---|---|---|---|
| 0 | 1 | head | u8 | `0xA5` |
| 1-4 | 4 | vx | float | 前后速度 m/s，向前为正 |
| 5-8 | 4 | vy | float | 左右速度 m/s，向左为正 |
| 9 | 1 | cmd_posture | u8 | 请求姿态：`1=进攻 / 2=防御 / 3=移动` |
| 10 | 1 | cmd_enhance_stance | u8 | 是否请求强化姿态 |
| 11-12 | 2 | cmd_allow_ammo_target | u16 | 兑换发弹量目标 |
| 13 | 1 | cmd_trigger_remote_ammo | u8 | 远程兑弹次数 |
| 14 | 1 | cmd_trigger_remote_hp | u8 | 远程兑血次数 |
| 15-17 | 3 | reserved | u8×3 | 保留，当前发 0 |
| 18-21 | 4 | **actual_yaw** | float | 大 Yaw 场地角 rad（正对敌方=0，面向己方=±π），V1.5 新增 |
| 22-23 | 2 | crc | u16 | CRC16，覆盖 `[0..21]` |

> 说明：当前 `src/sentry.cpp` 导航线程以 **10 Hz** 发送帧 B：
> - `vx = ROS2 cmd_vel.linear.x`，`vy = ROS2 cmd_vel.linear.y`；
> - `cmd_*` 来自 ROS2 `sentry_cmd`；
> - `actual_yaw` 来自 ROS2 `traverse_stance_cmd`；导航无有效 TF 时**不发布**该指令，
>   视觉侧保留上一次的值，不用 `0.0` 冒充（否则会冲掉电控 IMU 偏置）。

---

## 5. 帧 C：云台 → 视觉（状态回传，52 B，500 Hz）

| 偏移 | 大小 | 字段 | 类型 | 说明 |
|---|---|---|---|---|
| 0-1 | 2 | head | char | `'G' 'S'` |
| 2 | 1 | **state** | u8 | 8 位状态位图（**不是枚举**，见 §5.1） |
| 3-6 | 4 | yaw | float | 当前世界偏航 rad |
| 7-10 | 4 | pitch | float | 当前枪管世界俯仰 rad，抬头为正 |
| 11-14 | 4 | yaw_vel | float | rad/s |
| 15-18 | 4 | pitch_vel | float | rad/s |
| 19-22 | 4 | p1_angle | float | 大 p 关节角 rad |
| 23-26 | 4 | p2_angle | float | 小 p 关节角 rad |
| 27-30 | 4 | bullet_speed | float | 弹丸初速 m/s（裁判实测优先，否则轮速估算） |
| 31-32 | 2 | bullet_count | u16 | 允许发弹量；**`0xFFFF` = 未知**（无底盘数据） |
| 33 | 1 | posture | u8 | 规则姿态 `1 攻 / 2 防 / 3 移` |
| 34-49 | 16 | q[4] | float×4 | 姿态四元数 w,x,y,z（x 前 / y 右 / z 下）；IMU 未就绪时发 `(1,0,0,0)` |
| 50-51 | 2 | crc | u16 | CRC16，覆盖 `[0..49]` |

### 5.1 state 状态位图（各位独立，可同时为 1）

| 位 | 名称 | 含义 |
|---|---|---|
| bit0 | `VF_STATE_FAULT` | 有故障（电机故障码 / 掉线 / IMU 离线） |
| bit1 | `VF_STATE_DISABLED` | 输出无效：无力档或 boot 未完成 |
| bit2 | `VF_STATE_SCAN` | 正在扫描 |
| bit3 | `VF_STATE_MOVING` | 大 p 过渡中或过洞序列进行中 |
| bit4 | `VF_STATE_TUNNEL_RDY` | 过洞就绪（大 p 水平且过洞序列完成） |
| bit5 | `VF_STATE_AIM_RDY` | 瞄准就绪（大 p 竖直 + 小 p 到位 + aim_ready） |
| bit6 | `VF_STATE_FIRE_RDY` | 发射机构就绪（独立于瞄准就绪） |
| bit7 | `VF_STATE_STANCE_OK` | 姿态可请求（受控、非过渡、过洞序列未在跑） |

> **必须按位测试**，不能按整字节相等判断。视觉侧 → `/traverse_stance_status` 的映射：
> `FAULT` → 0；`TUNNEL_RDY` → 2；`AIM_RDY && !MOVING` → 1；其余 → 0。

---

## 6. 帧 D：云台 → 视觉（裁判 / 决策数据，64 B，100 Hz）

| 偏移 | 大小 | 字段 | 类型 | 说明 |
|---|---|---|---|---|
| 0-1 | 2 | head | u8×2 | `0xB5 0xA5` |
| 2-3 | 2 | hp | u16 | 当前血量 |
| 4-5 | 2 | heat | u16 | 枪口热量 |
| 6-7 | 2 | heat_limit | u16 | 热量上限 |
| 8-9 | 2 | ammo | u16 | 允许发弹量（17mm） |
| 10 | 1 | stage | u8 | 比赛阶段 |
| 11-12 | 2 | remain_s | u16 | 阶段剩余时间 s |
| 13-14 | 2 | exchanged_ammo | u16 | 已兑换发弹量总计 |
| 15-18 | 4 | pos_x | float | 坐标 X，m |
| 19-22 | 4 | pos_y | float | 坐标 Y，m |
| 23-26 | 4 | bullet_speed | float | 实测弹速 m/s |
| 27 | 1 | valid | u8 | 1 = 底盘/裁判数据有效 |
| 28 | 1 | is_attacked | u8 | 是否受击 |
| 29-30 | 2 | cooling_buff | u16 | 冷却增益 /s |
| 31 | 1 | recovery_buff | u8 | 回血增益 % |
| 32 | 1 | defence_buff | u8 | 防御增益 % |
| 33 | 1 | vuln_buff | u8 | 易伤 % |
| 34-35 | 2 | attack_buff | u16 | 攻击增益 % |
| 36-37 | 2 | coins | u16 | 剩余金币 |
| 38-39 | 2 | fortress_ammo | u16 | 堡垒允许发弹量 |
| 40 | 1 | remote_ammo_count | u8 | 远程兑弹次数 |
| 41 | 1 | remote_heal_count | u8 | 远程兑血次数 |
| 42 | 1 | decision_posture | u8 | 决策当前姿态 |
| 43 | 1 | enhanced_stance | u8 | 强化姿态中 |
| 44 | 1 | out_of_combat | u8 | 脱战 |
| 45-61 | 17 | reserved | u8×17 | 保留，填 0 |
| 62-63 | 2 | crc | u16 | CRC16，覆盖 `[0..61]` |

> 字段来源：底盘/裁判数据经云台转发；**底盘不发 → valid=0，其余多为 0 或兜底值**。
> 视觉侧 `Gimbal::nav_state()` 会把这些字段映射给 ROS2：
> `decision_posture → current_posture`、`stage → game_progress` 等。
> 旧版帧 D 为 37 B（无决策扩展字段），**当前 v1.3 为 64 B**，旧长度不可继续用。

---

## 7. 帧 E：云台 → 视觉（赛制专属，14 B）

| 偏移 | 大小 | 字段 | 类型 | 说明 |
|---|---|---|---|---|
| 0-1 | 2 | head | u8×2 | `'S' 'G'` |
| 2 | 1 | game_type | u8 | `0=RMUL`，`1=RMUC` |
| 3-4 | 2 | outpost_hp | u16 | RMUC：前哨站血量 |
| 5-6 | 2 | base_hp | u16 | RMUC：基地血量 |
| 7 | 1 | enemy_outpost_status | u8 | RMUC：敌方前哨站状态 |
| 8 | 1 | center_zone_status | u8 | RMUL：中心增益区状态 |
| 9 | 1 | valid | u8 | 本帧是否可信（0x103 在收） |
| 10-11 | 2 | reserved | u8×2 | 保留，填 0 |
| 12-13 | 2 | crc | u16 | CRC16，覆盖 `[0..11]` |

> 视觉侧 `sentry.cpp` 会把帧 C/D/E 的对应字段经 ROS2 转发：
> `ros2.publish_referee(gimbal.nav_state(), gimbal.game_state())`。

---

## 8. 断联与安全

| 项 | 值 |
|---|---|
| 视觉断流判定 | **400 ms**（`VISION_TIMEOUT_MS`，云台侧引用同一宏） |
| 断流后云台行为 | **保持最后目标**（大 y / 小 y / 大 p / 小 p 全部冻结）+ **立即停发射**（`shooter_stop_all`） |
| 断流后发力 | **不进无力档**，枪口不掉 |
| 恢复 | 收到新帧后自动继续自瞄 |
| 发送拥塞 | 上一帧未发完则丢弃本帧（`g_vision_tx_fail` 计数），**不覆盖正在发的帧** |
| 侧向转向超时 | 视觉端参数 `side_turn_timeout`（默认 1.5 s）／`side_turn_cooldown`（默认 0.5 s），不属于串口断流判定 |

---

## 9. 视觉端必须先对齐的事项

1. **所有角度发 rad**；内部和协议统一使用 rad（板间 0x101 若用“度×100”是电控内部换算，不要混）。
2. **符号约定**：yaw 逆时针为正，pitch 抬头为正；上机先手转云台确认同号同增。
   - yaml `pitch_sign: 1` 默认；若电控方向反了配 `-1`，`io::Gimbal` 在发送帧 A 和接收帧 C 时
     自动翻转 `pitch` / `pitch_vel` / `pitch_acc`，业务代码不改符号。
3. **帧长度**：A=30 B、B=24 B、C=52 B、D=64 B、E=14 B；按旧长度（A 29、B 20、D 37 等）解析会错位。
4. **CRC16**：统一 CCITT（0x1021 / 0xFFFF / 不反射）；覆盖范围见 §2 表格。
   - yaml `crc_byte_order: little` 默认；电控若用大端序，可配 `big`（配错时视觉接收会自动用另一种
     顺序再试一次，并在日志提示应改成什么，不需要重编译）。
5. **v1.3 帧 A 新增字段**：`side` 在偏移 27（u8），mode bit7 为 `VF_MODE_SIDE_TURN`；
   旧电控必须同步升级，否则 30 B 帧无法兼容 29 B 解析。
6. **mode 位域按新定义解析**：bit1-2 是 2 位姿态指令（`0 保持 / 1 普通 / 2 进攻过洞 / 3 防御过洞`），
   bit6 `SCAN_STOP` 当前视觉恒置 1（视觉自行扫描），bit5 `ZERO` 当前视觉不使用。
7. **帧 C 的 state 是 8 位状态位图**（不是 0~5 枚举，必须按位测试）；`bullet_count=0xFFFF` 表示未知。
8. **帧 D 是 64 B 扩展版**（含 `is_attacked`、各类 buff、金币、堡垒弹量、远程兑弹/兑血、
   决策姿态等字段）；帧 E 为 14 B 赛制专属数据。
9. **帧 B 的 `actual_yaw`（V1.5）**：只在收到新的 `TraverseStanceCmd` 时更新，导航没有有效 TF
   时不要用 `0.0` 顶替。帧 D 暂未携带裁判 `0x0201` 的 `robot_id`，`/robot_status` 里先发 0=未知。

---

## 10. 实现位置速查

| 内容 | 文件 |
|---|---|
| 协议结构体 / 编码解码 / CRC / 长度 assert | `io/gimbal/protocols/sentry.hpp` |
| 串口收发、CRC 字节序校验与自动提示、pitch_sign | `io/gimbal/gimbal.cpp`、`io/gimbal/gimbal.hpp` |
| 命令与反馈字段定义 | `io/gimbal/types.hpp` |
| 视觉控制线程、`side` 状态机、发送帧 A/B、转发帧 D/F | `src/sentry.cpp` |
| 侧向感知（左右 USB + 侧向 int8 模型） | `tasks/omniperception/perceptron.cpp` |
| 侧向优先级、角度换算、选最优结果 | `tasks/omniperception/decider.cpp` |
| 视觉端配置（相机、side、优先级模式） | `configs/sentry.yaml` |
