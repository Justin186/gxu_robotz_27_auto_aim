# 标定文档（相机内参 / 相机-云台手眼 / IMU 安装倾斜）

本文对应 `calibration/` 下的程序和 `configs/calibration.yaml` 中的标定参数。
`BUILD_CALIBRATION=ON` 时这些程序会被编译到 `build/` 下。

## 1. 标定程序一览

| 程序 | 源文件 | 作用 | 输入 | 输出 |
|---|---|---|---|---|
| `capture_gimbal` | `calibration/capture_gimbal.cpp` | 采集棋盘格图像 + 同步云台四元数 | `configs/calibration.yaml`（位置参数），`-o` 输出目录 | `1.jpg/1.txt ...`（`txt` 顺序 `w x y z`） |
| `calibrate_camera_chessboard` | `calibration/calibrate_camera_chessboard.cpp` | 相机内参（棋盘格） | `assets/img_with_q`（只用 jpg） | 打印 `重投影误差 / camera_matrix / distort_coeffs` |
| `calibrate_handeye_chessboard` | `calibration/calibrate_handeye_chessboard.cpp` | 相机-云台手眼 + IMU 安装倾斜识别 | `assets/img_with_q` + `configs/calibration.yaml` | 打印 `R_camera2gimbal / t_camera2gimbal`、倾斜报告、推荐纯偏航 `R_gimbal2imubody` |
| `calc_gimbal2imubody` | `calibration/calc_gimbal2imubody.cpp` | 由倾斜角生成 `R_gimbal2imubody` | `yaw pitch roll`（degree） | 行主序 9 元 `R_gimbal2imubody` |
| `calibrate_handeye` | `calibration/calibrate_handeye.cpp` | 圆点板手眼（遗留） | 同上 | 同上（公式已与运行时统一） |
| `calibrate_robotworld_handeye` | `calibration/calibrate_robotworld_handeye.cpp` | 棋盘/圆点板 + robotworld 联合手眼（遗留） | 同上 | 同上 |
| `ypr_to_rotation_matrix` / `split_video` | `calibration/` | 辅助工具 | — | — |

> 当前 27 赛季用棋盘格流程：`capture_gimbal` → `calibrate_camera_chessboard` →
> `calibrate_handeye_chessboard`。`calibrate_handeye*` 等圆点板程序仅保留，公式已统一。

## 2. 坐标系与配置项约定

- **W = imuabs**：绝对世界系（前左上，Z 竖直向上，X 为云台上电时 IMU 正前方）
- **B = imubody**：c-board IMU 机体系（前左上）
- **G = 云台/枪管系**：前左上，枪管轴为 X，yaw 轴为 Z，pitch 轴为 Y
- **C = 相机系**：右下前（OpenCV 光学系）；标定板系同为右下前
- 理想情况下相机与云台对齐时，相机系到云台系的旋转为
  `R_gimbal2ideal = [[0,-1,0],[0,0,-1],[1,0,0]]`

yaml 中字段含义（矩阵**行主序 9 个数**，平移单位 m）：

| 字段 | 含义 |
|---|---|
| `R_gimbal2imubody` | \(K = R_{G\to B}\)，云台系 → imu body 系。当前建议只填**纯偏航** \(R_z(k_z)\)，见 §3.2.3 |
| `R_camera2gimbal` | 相机系 → 云台系（配置里按当前 yaml 的 `R_gimbal2imubody` 配套标定） |
| `t_camera2gimbal` | 相机相对**有效旋转中心**（yaw/pitch 轴交点）的偏移，单位 m |
| `camera_matrix` / `distort_coeffs` | 内参；畸变 4 参数 `[k1, k2, p1, p2, 0]`（`CALIB_FIX_K3`） |
| `pattern_cols` / `pattern_rows` | 棋盘格**内角点**列数 / 行数（当前 11 × 8） |
| `center_distance_mm` | 相邻角点间距（格距），单位 mm（当前 40） |

### 运行时如何组合外参（`tasks/auto_aim/solver.cpp`）

```cpp
// set_R_gimbal2world(q)
R_gimbal2world_ = R_imubody2imuabs * R_gimbal2imubody_;          // :52

// solve()
xyz_in_gimbal = R_camera2gimbal_ * xyz_in_camera + t_camera2gimbal_;  // :98
xyz_in_world  = R_gimbal2world_ * xyz_in_gimbal;                 // :99
R_armor2world = R_gimbal2world_ * R_camera2gimbal_ * R_armor2camera;   // :105-106
```

- `world2pixel` / 重投影用反向 `R_camera2gimbal^T * R_gimbal2world^T`（solver.cpp:401）。
- **K 的抵消性质**：只要把 \(K\) 填进 yaml 并用同一个 \(K\) 重跑手眼标定，新的
  `R_camera2gimbal` 会变成 \(K^T R_{C\to G}^{true}\)，运行时
  \(R_{B\to W}K\cdot K^T R_{C\to G}^{true}\) 与之前完全一致。因此改 \(K\) **不改变**
  视觉世界目标位置/轨迹；它只影响标定打印的偏角、以及 `planner` 的补偿行为（§4）。
- `t_camera2gimbal` 的语义：标定里设 `t_gimbal2world = 0`，等价于默认世界原点/旋转轴
  交点在 imu body 原点（`calibrate_handeye_chessboard.cpp` 内）。实际 yaw/pitch 轴交点
  与 IMU 原点的偏移被折算进 `t_camera2gimbal`；实测平移一致性残差均值约 1.7mm，
  对瞄准影响可忽略。不要把它当作严格的“相机相对 IMU 几何位置”。
- 标定打印的「相机同理想情况的偏角」是
  `eulers(R_gimbal2ideal * R_camera2gimbal, 1, 0, 2)`：
  它等于**相机真实安装偏角 ⊕ 当前 yaml 的 `R_gimbal2imubody`**。
  用单位阵 \(K\) 时会混入 IMU 安装倾斜，不能直接当相机构型偏差。

## 3. 标定流程

### 3.1 相机内参

1. 确认 `configs/calibration.yaml` 的 `pattern_cols/pattern_rows/center_distance_mm`
   与实际棋盘一致（11×8 内角点，40mm）。
2. 采集多姿态棋盘图像（`assets/img_with_q/1.jpg` 起连续编号；也可用 `capture_gimbal`，
   会同时保存 `.txt`，内参程序忽略 `.txt`）：
   - 画面四角、中心都要覆盖，板面相对光轴倾斜（不要全部正对），包含远近几个距离；
3. 运行（需图形界面，逐张按任意键，终端输出每张 success/failure）：

```bash
./build/calibrate_camera_chessboard assets/img_with_q
```

4. 判读与回填：
   - 重投影误差参考：实测好的批次约 0.09~0.12px（<0.15px 较合理）；若明显偏大，
     检查角点检测/板是否平整/图像是否有拖影；
   - 把输出的 `camera_matrix`、`distort_coeffs` 写入 `configs/calibration.yaml`
     以及各兵种 yaml（如 `configs/sentry.yaml`）。

### 3.2 手眼标定 + IMU 安装倾斜

#### 3.2.1 采集（决定结果好坏的关键）

```bash
./build/capture_gimbal configs/calibration.yaml        # 默认输出到 assets/img_with_q
# 或指定目录： ./build/capture_gimbal configs/calibration.yaml -o assets/img_with_q
```

- 界面按 `s` 保存当前帧 `i.jpg` + `i.txt`（`w x y z`），按 `q` 退出。
  预览里画的圆点网格尺寸仅用于显示，实际标定板规格以 yaml 的 `pattern_*` 为准。
- `q` 取自 `gimbal.q(camera.read 返回的时间戳)` 的 slerp 插值（`capture_gimbal.cpp`）。

**采集要求（核心经验）**：

- **转动幅度要够大**：两轴都要扫，目标 yaw / pitch 有效范围 ≥ 30° 量级。
  - 用 ±5°（跨度 10°）的数据解过，结果在 1~3° 之间随摆位/内参/方法漂移；
  - 把跨度扩大到 yaw 14° / pitch 11°（32 张）后降到约 0.3~0.5°；
  - 数据范围越小，姿态/同步误差被放大的倍数越大（\(1/\theta\)）。
- **标定板不要全部正对**：相对光轴倾斜 30~45°，并且分 0.5m / 1.0m / 1.5m 等距离、
  画面中心 + 四角多位置采集，总共约 25~40 张。
- **停稳再拍**：每个位姿等云台静止 0.5~1s 再按 `s`。图像与四元数的时间同步误差会
  直接变成旋转误差（按键时还在动/微振会造成 0.1~1° 量级不一致）。
- 文件名必须从 `1` 连续编号，jpg/txt 成对；`.txt` 顺序为 `w x y z`。

#### 3.2.2 求解与输出解读

先确认 `configs/calibration.yaml` 里的内参与 `R_gimbal2imubody` 已按当前标定板填好，
然后运行：

```bash
./build/calibrate_handeye_chessboard assets/img_with_q
```

程序行为：

1. 逐张棋盘检测（`findChessboardCorners` + `cornerSubPix` + `SOLVEPNP_IPPE`），
   计算 `R_gimbal2world = R_imubody2imuabs * R_gimbal2imubody`；
2. `cv::calibrateHandEye(..., cv::CALIB_HAND_EYE_PARK)`（用 PARK 替代默认 TSAI；
   TSAI 在该问题上噪声最大，旧数据上和最优解差 ~1°）；
3. 打印 yaml 片段：`R_gimbal2imubody`（回显 yaml 当前值）、`R_camera2gimbal`、
   `t_camera2gimbal`（mm→m）、注释里的「相机同理想情况的偏角」；
4. 打印「从四元数识别 IMU 相对云台轴的安装倾斜」报告（见 §3.2.3）。

**结果是否可信的自检**（PARK 本身不打印残差，需看以下指标）：

- 旋转一致性残差 \(\text{RMS} = \text{rms}_i\angle(R_{g2w,i} X R_{tc,i},\,\bar C)\)：
  角点 0.1px 噪声只带来约 0.03° PnP 旋转噪声；若整批一致性残差 > 0.1°，
  说明姿态侧/同步/板侧存在不被模型容纳的误差，解会被偏置（实测当前 32 帧的该残差
  约 0.16° rms，对应外参不确定度约 0.3~0.5°）。
- 方法/子集稳定性：TSAI 与 PARK 差 > 0.5° 或按棋盘画面位置/奇偶分半求解的 ypr
  差 > 0.2~0.3° 时，说明覆盖不足，应重采（增大转动范围/板姿态）。
- 四元数噪声放大参考（32 帧、yaw 14°/pitch 11°）：给 `R_imubody2imuabs` 各加
  0.1° 噪声，解出的 ypr 标准差约 (0.27, 0.15, 0.20)°；给角点加 0.1px 噪声只有
  (0.01, 0.01, 0.04)°，说明瓶颈在姿态/数据一致性而不是图像角点。

#### 3.2.3 IMU 安装倾斜识别与 `R_gimbal2imubody` 回填

真实云台只有 yaw/pitch 两轴，理想姿态可写成 \(R_{G\to W}=R_z(\text{yaw})R_y(\text{pitch})\)。
设 \(K=R_{G\to B}\) 为 `R_gimbal2imubody`，则每帧世界竖直方向在 imu body 系里的坐标

\[
a_i = R_{B\to W,i}^{T} e_z
\]

都落在同一个平面内，该平面的**法线就是 \(K e_y\)**（云台 pitch 轴在 imu body 系的方向）。
程序对全部帧做 SVD 平面拟合（`calibrate_handeye_chessboard.cpp` 的
`print_imu_mount_tilt`），输出：

- 平面拟合残差（云台 roll 散布，实测 0.03~0.04° 视为模型成立）；
- `K*e_y` 向量、与理想 `e_y` 的夹角（分解为绕 z/偏航与绕 x/滚转）；
- 若电控以 IMU x 轴为枪管轴时的横向偏角与 yaw 指令补偿建议；
- **推荐的纯偏航 `R_gimbal2imubody` 矩阵**（行主序，可直接填 yaml）。

**辨识自由度**：该拟合只能确定 2 个自由度（pitch 轴方向）。绕 pitch 轴的第三个分量
（仰角零点 / 枪管仰角相对 IMU x 轴的偏置 \(k_y\)）与云台 pitch 零点简并，**无法**仅由
姿态数据（甚至加棋盘格手眼）分离出来，只能靠打靶、激光准直或机械测量。当前程序输出
的 K 把 pitch 分量置 0，原因见下。

**为什么 K 只带偏航（不带 roll / pitch）**：

- 运行时 `tasks/auto_aim/planner/planner.cpp:301` 有
  `v_gimbal = R_gimbal2imubody_.transpose() * v_world`，把 K 的转置当作**世界固定轴**
  旋转作用在世界系瞄准方向上。纯偏航 K（\(R_z(k_z)\)）恰好产生与目标方位/俯仰无关的
  常数 yaw 偏移 \(-k_z\)（这就是原来 `yaw_offset` 的值），效果等同；
- 若把仅由平面拟合得到的 roll 分量 \(k_x\) 放进 K，会引入随目标世界方位角变化的
  pitch 偏差（实测约 \(\mp0.5^\circ\sin\theta\)，θ 为目标方位），哨兵转动时误差会变号；
  而真实安装的 roll 倾斜在 solver 里与相机外参**严格抵消**，不需要带，故 K 中置 0；
- 若把仰角分量 \(k_y\) 放进 K，planner 会按世界 y 轴旋转，pitch 修正随目标方位
  呈 \(k_y\cos\theta\)（θ 为方位）变化（不同方位可能从 +2.5° 变到 -2.5°），不可用；
  pitch 统一交给 `pitch_offset`。

**需要其他组合/完整物理矩阵时**使用独立工具（输出行主序 yaml 行）：

```bash
./build/calc_gimbal2imubody yaw pitch roll      # 单位 degree，imu body 三轴旋转矢量分量
#   例： ./build/calc_gimbal2imubody 2.743 0 0    -> 纯偏航 Rz(2.743°)
```

**回填流程（顺序不能反）**：

1. 把生成的纯偏航 `R_gimbal2imubody` 写入 `configs/calibration.yaml`
   （行主序 9 个数，注意不要手改转置）；
2. **用这份 yaml 重跑** `calibrate_handeye_chessboard assets/img_with_q`：
   同一 K 参与手眼标定后得到的 `R_camera2gimbal` / `t_camera2gimbal` 才是配套外参。
   重标后打印的「相机同理想情况的偏角」中 yaw 应基本归零（只剩相机自身偏差与
   不可辨识的 pitch/滚转残余）；
3. 把新得到的 `R_gimbal2imubody`、`R_camera2gimbal`、`t_camera2gimbal`、内参
   **一起**同步到兵种 yaml（`configs/sentry.yaml` 等）；
4. 兵种 yaml 中把 `yaw_offset` 置 0（纯偏航 K 已通过 planner 自动补 \(-k_z\)），
   `pitch_offset` 继续使用打靶调出的值；
5. 验证：Rerun 中 `plan.yaw` 应比原世界目标 yaw 小约 \(k_z\)（当前约 2.7°）；
   若符号变成 +2.7° 或量不对，检查 K 是否转置/签反、以及 `yaw_offset` 是否重复补偿；
   然后固定目标打靶确认。

> 注意：所有运行时和标定程序必须使用**同一个 K**，且公式必须是
> `R_gimbal2world = R_imubody2imuabs * R_gimbal2imubody`。
> 圆点板标定程序、robotworld 标定程序和 `tasks/auto_buff/buff_solver.cpp`
> 的转置共轭旧公式已统一为与运行时一致的写法。

### 3.3 `yaw_offset` / `pitch_offset`（`configs/<兵种>.yaml`）

- `yaw_offset`：当 K 为纯偏航且配置了纯偏航 K 时**应置 0**（planner 的 `K^T`
  已补偿 \(-k_z\)）。若仍用单位阵 K，则等价于手动写 `yaw_offset ≈ -k_z`（如旧值 -2.5~-2.74°）。
  不要同时填 K 和 `yaw_offset`，否则双重补偿。
- `pitch_offset`：补偿的是不可由姿态数据辨识的仰角零点 \(k_y\)（枪管仰角相对 IMU x 轴）
  以及弹道模型/底层残差，**只能通过打靶确定**（或激光准直/机械测量得到 \(k_y\) 后单独标定）。
  当前是常数补偿；当俯仰较大（30~45°）时常数近似会有约 \(k_y(1-\cos\phi)\) 的残差
  （数度倾角下约 0.4~0.9°）。若要更准，可按 §5 的方式改成随当前 pitch 的
  \(k_y\cos\phi\) 补偿（修改 `planner.cpp` 需单独评审）。

## 4. 运行时链路与改动注意

- 自瞄：`tasks/auto_aim/solver.cpp` → `tracker` → `planner`。
  - `solver.set_R_gimbal2world(q)` 用 K；world 目标位置/姿态对 K 不敏感（配套重标前提下）；
  - `planner.plan()` 里的 `aim_xyz`（planner.cpp:299-304）把世界系瞄准方向乘
    `K^T` 后取 ypd 作为 yaw/pitch 基准；`get_trajectory` 的 `yaw-yaw0` 后
    `plan.yaw = traj+yaw0` 等价于直接用 `aim_xyz` 的 yaw，因此 K 的纯偏航分量起到
    yaw 补偿作用。这是当前**有意依赖**的行为，改动 planner 该行前必须同步改补偿逻辑。
- 能量机关：`tasks/auto_buff/buff_solver.cpp:52` 同样用 `R_imubody2imuabs * K`。
- debug 可视化（`src/auto_aim_debug_mpc.cpp:134`、`auto_sentry_debug_mpc.cpp:136`、
  `auto_aim_debug_offline.cpp:125`）与运行时一致。
- `configs/calibration.yaml` 是标定程序的输入（内参 + `R_gimbal2imubody`）；
  其中的 `R_camera2gimbal` / `t_camera2gimbal` 只是最近一次输出的记录，标定程序不读它们，
  但建议每轮标定后与兵种 yaml 同步，避免误用旧值。

## 5. 常见问题排查

| 现象 | 原因 | 处理 |
|---|---|---|
| 同一摆位重复拍结果差不多，换棋盘摆位/内参/方法结果差 1~3° | 转动激励太小 + 数据不自洽（姿态/同步误差、板近正对）→ 解病态 | 按 §3.2.1 重采：两轴 ≥30°、板倾 30~45°、多距离多位置；检查停稳与时间同步 |
| 角点重投影很小（0.1px）但手眼一致性残差 0.1~0.2° | PnP 随机噪声很小（0.1px→0.03°），残差来自姿态侧（IMU/滤波/同步/板非刚性） | 停稳再拍、核对相机时间戳与曝光延迟；可用残差与子集一致性判断数据是否可用 |
| TSAI 与 PARK 结果差很多 | 数据条件数差；TSAI 在低激励下偏差大 | 当前程序已固定 PARK；把两者差值当作覆盖度检查 |
| 打印偏角里 yaw 有 2~3° 大数，但相机看起来装得很正 | 单位阵 `R_gimbal2imubody` 把 IMU 安装倾斜算进了相机偏角 | 填纯偏航 K 并重跑手眼标定；看四元数倾斜报告 |
| 打靶 yaw 总是偏 2~3° | K 与 `R_camera2gimbal` 不配套；或 K 填了但 `yaw_offset` 仍保留旧值（双重补偿） | 用同一 K 重标；`yaw_offset=0`；核对 `plan.yaw` 偏移方向 |
| 目标不同方位打靶 pitch 系统性差 ±0.5° | K 里带了 roll 分量，planner 当世界轴旋转用 | K 只保留纯偏航分量（程序已如此输出） |
| 高/低俯仰打靶偏差变大 | 常数 `pitch_offset` 无法表达 \(k_y\cos\phi\)；或仰角零点未测 | 低 pitch 用常数即可；高 pitch 需要单独标定 \(k_y\) 并做姿态相关补偿 |
| 能量机关方向跑偏 | 旧代码 `buff_solver` 用了转置共轭公式，与自瞄不一致 | 已统一为 `R_imubody2imuabs * K` |
| 换 K 后视觉世界目标突然变了/轨迹偏 | 改了 yaml 的 K 却没重跑手眼标定（外参还是旧 K 的） | 用同一 K 重标 `R_camera2gimbal`/`t_camera2gimbal` |

## 6. 实测参考（32 帧、yaw 86.5°~100.9°、pitch -0.7°~10.1°、板距 1.35~1.43m）

- 重投影 0.097px；IPPE 两解差约 20°，无正对二义性；
- 手眼：TSAI yaw/pitch/roll ≈ -2.43/-1.23/-0.15°，PARK ≈ -2.67/-1.55/+0.09°；
  整批旋转一致性残差 RMS ≈ 0.16°；
- 四元数平面拟合：残差 0.041°，`K*e_y = [-0.0479, 0.9988, 0.0088]`，
  绕 z（偏航）≈ 2.74°，绕 x（滚转）≈ 0.50°，总夹角 ≈ 2.79°；
- 纯偏航 K 回填重标后打印偏角：yaw ≈ 0.07°、pitch ≈ -1.55°、roll ≈ -0.05°，
  `t_camera2gimbal ≈ [0.2284, 0.0575, -0.0112] m`；
- 同一倾斜在不同批次数据上拟合值有 ~0.4° 波动（旧 26 帧偏航 2.35°、新 32 帧 2.74°），
  本身就说明姿态/模型仍有 0.2~0.4° 级不一致，不要指望靠单次标定到 0.1° 精度。

## 7. 相关文件索引

| 路径 | 说明 |
|---|---|
| `calibration/capture_gimbal.cpp` | 采图 + 保存 wxyz 四元数（时间戳 slerp） |
| `calibration/calibrate_camera_chessboard.cpp` | 棋盘格内参标定 |
| `calibration/calibrate_handeye_chessboard.cpp` | 手眼（PARK） + `print_imu_mount_tilt` 倾斜识别 |
| `calibration/calc_gimbal2imubody.cpp` | 角度 → `R_gimbal2imubody` |
| `calibration/calibrate_handeye.cpp`、`calibrate_robotworld_handeye.cpp` | 圆点板/robotworld 遗留标定（公式已统一） |
| `configs/calibration.yaml` | 标定程序输入：图案参数、内参、`R_gimbal2imubody` |
| `configs/sentry.yaml` 等 | 运行时兵种配置：外参、`yaw_offset`、`pitch_offset`、规划参数 |
| `tasks/auto_aim/solver.cpp` | 相机/云台外参组合、世界目标解算 |
| `tasks/auto_aim/planner/planner.cpp` | 瞄准方向 yaw/pitch 生成（`aim_xyz` 的 `K^T` 补偿） |
| `tasks/auto_buff/buff_solver.cpp` | 能量机关解算（同 K 公式） |
| `tasks/auto_aim/target.cpp`、`tracker.cpp` | 世界系 EKF（对 K 不敏感） |
