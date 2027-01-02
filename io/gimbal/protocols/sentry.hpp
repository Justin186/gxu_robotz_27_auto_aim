#ifndef IO__GIMBAL_PROTOCOLS_SENTRY_HPP
#define IO__GIMBAL_PROTOCOLS_SENTRY_HPP

#include <cstddef>
#include <cstdint>
#include <cstring>

#include "io/gimbal/frame.hpp"
#include "io/gimbal/types.hpp"
#include "tools/crc.hpp"

namespace io
{
// ---------------------------------------------------------------------------
// 27 赛季哨兵协议（以电控端 vision_comm.h V1.5.0 为准）
//
//   同一串口五帧，按帧头区分，全部 CRC16（0x1021 / 0xFFFF / 不反射，小端存放）：
//     帧 A  视觉 → 云台  自瞄解       30 B  'S' 'P'（含 side 字节与 4 档姿态）
//     帧 B  视觉 → 云台  导航+决策     24 B  0xA5（V1.5 末尾新增 actual_yaw）
//     帧 C  云台 → 视觉  状态回传     52 B  'G' 'S'（state 为 8 位状态位图）
//     帧 D  云台 → 视觉  裁判/决策     64 B  0xB5 0xA5
//     帧 E  云台 → 视觉  赛制专属     14 B  'S' 'G'
// ---------------------------------------------------------------------------

// 帧 A mode 位域（视觉 → 云台）
enum : uint8_t
{
  // 保留（电控已不再使用）：自瞄由 stance=1(NORMAL) 控制
  VF_MODE_AIM                = 1 << 0,
  // bit1~2：姿态指令（2 位，共 4 档）
  VF_MODE_STANCE_SHIFT       = 1,
  VF_MODE_STANCE_MASK        = 3 << VF_MODE_STANCE_SHIFT,
  VF_STANCE_HOLD             = 0,       // 保持当前姿态（不动）
  VF_STANCE_NORMAL           = 1,       // 恢复普通姿态（大 p 竖直）
  VF_STANCE_TRAVERSE_ATTACK  = 2,       // 从家到敌过洞（大 p 水平，大 y 朝向 0 rad）
  VF_STANCE_TRAVERSE_DEFEND  = 3,       // 从敌到家过洞（大 p 水平，大 y 朝向 ±pi rad）
  VF_MODE_FRIC_ON            = 1 << 3,  // 摩擦轮起转
  VF_MODE_LOADER_ON          = 1 << 4,  // 允许拨弹
  VF_MODE_ZERO               = 1 << 5,  // 锁住当前朝向
  VF_MODE_SCAN_STOP          = 1 << 6,  // 1=停止扫描；0=开启扫描（反逻辑）
  VF_MODE_SIDE_TURN          = 1 << 7,  // 1=正朝侧向相机方向转向；此时帧 A side 字段有效
};

// 帧 C state：8 位状态位图（V1.3 起从 0~5 枚举改回位图），各位相互独立、可同时为 1，
// 视觉侧必须按位测试，不能按整字节相等判断
enum VfStateBit : uint8_t
{
  VF_STATE_FAULT      = 1 << 0,  // 故障（电机故障码 / 掉线 / IMU 离线）
  VF_STATE_DISABLED   = 1 << 1,  // 输出无效：无力档或 boot 未完成
  VF_STATE_SCAN       = 1 << 2,  // 正在扫描
  VF_STATE_MOVING     = 1 << 3,  // 大 p 过渡中 / 过洞序列进行中
  VF_STATE_TUNNEL_RDY = 1 << 4,  // 过洞就绪（大 p 水平且过洞序列完成）
  VF_STATE_AIM_RDY    = 1 << 5,  // 瞄准就绪（大 p 竖直 + 小 p 到位 + aim_ready）
  VF_STATE_FIRE_RDY   = 1 << 6,  // 发射机构就绪（独立于瞄准就绪）
  VF_STATE_STANCE_OK  = 1 << 7,  // 姿态可请求（受控、非过渡、过洞序列未在跑）
};

struct SentryProtocol
{
  static constexpr bool has_offset = false;  // 哨兵无稳态补偿偏置
  static constexpr bool has_nav = true;
  static constexpr const char * name() { return "sentry-v1.5"; }

  // 帧 C：云台 → 视觉（状态回传，52 B）
  struct __attribute__((packed)) RxFrame
  {
    uint8_t head[2] = {'G', 'S'};
    uint8_t state;          // 8 位状态位图（VfStateBit）
    float yaw;
    float pitch;
    float yaw_vel;
    float pitch_vel;
    float p1_angle;         // 大 p 关节角
    float p2_angle;         // 小 p 关节角
    float bullet_speed;     // 弹丸初速 m/s
    uint16_t bullet_count;  // 剩余允许发弹量
    uint8_t posture;        // 规则姿态 1 攻 / 2 防 / 3 移
    float q[4];             // 姿态四元数 w,x,y,z
    uint16_t crc16;
  };

  // 帧 D：云台 → 视觉（裁判/决策，64 B）
  struct __attribute__((packed)) NavRx
  {
    uint8_t head[2] = {0xB5, 0xA5};
    uint16_t hp;
    uint16_t heat;
    uint16_t heat_limit;
    uint16_t ammo;
    uint8_t stage;
    uint16_t remain_s;
    uint16_t exchanged_ammo;
    float pos_x;
    float pos_y;
    float bullet_speed;
    uint8_t valid;
    // ---- 决策扩展字段（2026-12-08）----
    uint8_t is_attacked;
    uint16_t cooling_buff;
    uint8_t recovery_buff;
    uint8_t defence_buff;
    uint8_t vuln_buff;
    uint16_t attack_buff;
    uint16_t coins;
    uint16_t fortress_ammo;
    uint8_t remote_ammo_count;
    uint8_t remote_heal_count;
    uint8_t decision_posture;
    uint8_t enhanced_stance;
    uint8_t out_of_combat;
    uint8_t reserved[17];
    uint16_t crc16;
  };

  // 帧 E：云台 → 视觉（赛制专属，14 B）
  struct __attribute__((packed)) GameRx
  {
    uint8_t head[2] = {'S', 'G'};
    uint8_t game_type;          // 0=RMUL 1=RMUC
    uint16_t outpost_hp;        // RMUC：前哨站血量
    uint16_t base_hp;           // RMUC：基地血量
    uint8_t enemy_outpost_status;  // RMUC：敌方前哨站状态
    uint8_t center_zone_status;    // RMUL：中心增益区状态
    uint8_t valid;
    uint8_t reserved[2];
    uint16_t crc16;
  };

  // 帧 A：视觉 → 云台（自瞄解，29 B）
  struct __attribute__((packed)) TxFrame
  {
    uint8_t head[2] = {'S', 'P'};
    uint8_t mode;  // VF_MODE_* 位域
    float yaw;
    float yaw_vel;
    float yaw_acc;
    float pitch;
    float pitch_vel;
    float pitch_acc;
    uint8_t side;  // 侧向转向来源：0=左相机，1=右相机，2=无（配合 mode bit7 使用）
    uint16_t crc16;
  };

  // 帧 B：视觉 → 云台（导航 + 决策 + actual_yaw，24 B）
  struct __attribute__((packed)) NavTx
  {
    uint8_t head = 0xA5;
    float vx;
    float vy;
    uint8_t cmd_posture;             // 请求姿态 1攻/2防/3移
    uint8_t cmd_enhance_stance;      // 是否请求强化姿态
    uint16_t cmd_allow_ammo_target;  // 兑换发弹量目标
    uint8_t cmd_trigger_remote_ammo; // 远程兑弹次数
    uint8_t cmd_trigger_remote_hp;   // 远程兑血次数
    uint8_t reserved[3];
    float actual_yaw;  // 大 Yaw 场地角 rad（正对敌方=0，面向己方=±pi），V1.5 新增
    uint16_t crc16;
  };

  static_assert(sizeof(RxFrame) == 52, "帧 C 必须是 52 字节");
  static_assert(sizeof(NavRx) == 64, "帧 D 必须是 64 字节");
  static_assert(sizeof(GameRx) == 14, "帧 E 必须是 14 字节");
  static_assert(sizeof(TxFrame) == 30, "帧 A 必须是 30 字节");
  static_assert(sizeof(NavTx) == 24, "帧 B 必须是 24 字节");

  static constexpr size_t max_frame_size = 64;

  static constexpr RxFrameSpec rx_frames[] = {
    {'G', 'S', sizeof(RxFrame), RxKind::Vision},
    {0xB5, 0xA5, sizeof(NavRx), RxKind::Nav},
    {'S', 'G', sizeof(GameRx), RxKind::Game},
  };
  static constexpr size_t rx_frame_count = 3;

  static bool rx_check(const RxFrameSpec & spec, const uint8_t * frame, tools::CrcByteOrder order)
  {
    return tools::check_crc16(frame, spec.size, order, tools::Crc16Kind::Ccitt);
  }

  static void rx_decode(const RxFrameSpec & spec, const uint8_t * frame, RxOut & out)
  {
    if (spec.kind == RxKind::Vision) {
      RxFrame f;
      std::memcpy(&f, frame, sizeof(f));

      auto & fb = out.vision;
      fb.q = Eigen::Quaterniond(f.q[0], f.q[1], f.q[2], f.q[3]);  // wxyz
      fb.yaw = f.yaw;
      fb.pitch = f.pitch;
      fb.yaw_vel = f.yaw_vel;
      fb.pitch_vel = f.pitch_vel;
      fb.p1_angle = f.p1_angle;
      fb.p2_angle = f.p2_angle;
      fb.bullet_speed = f.bullet_speed;
      fb.bullet_count = f.bullet_count;
      fb.posture = f.posture;
      fb.state = f.state;
      return;
    }

    if (spec.kind == RxKind::Nav) {
      NavRx f;
      std::memcpy(&f, frame, sizeof(f));

      auto & nf = out.nav;
      nf.current_hp = f.hp;
      nf.shooter_17mm_barrel_heat = f.heat;
      nf.heat_limit = f.heat_limit;
      nf.projectile_allowance_17mm = f.ammo;
      nf.game_progress = f.stage;
      nf.stage_remain_time = f.remain_s;
      nf.exchanged_ammo_total = f.exchanged_ammo;
      nf.pos_x = f.pos_x;
      nf.pos_y = f.pos_y;
      nf.bullet_speed = f.bullet_speed;
      nf.valid = f.valid;
      nf.is_attacked = f.is_attacked;
      nf.cooling_buff = f.cooling_buff;
      nf.recovery_buff = f.recovery_buff;
      nf.defence_buff = f.defence_buff;
      nf.vuln_buff = f.vuln_buff;
      nf.attack_buff = f.attack_buff;
      nf.coins = f.coins;
      nf.fortress_ammo = f.fortress_ammo;
      nf.remote_ammo_count = f.remote_ammo_count;
      nf.remote_heal_count = f.remote_heal_count;
      nf.current_posture = f.decision_posture;
      nf.enhanced_stance = f.enhanced_stance;
      nf.out_of_combat = f.out_of_combat;
      return;
    }

    // RxKind::Game（帧 E）
    GameRx f;
    std::memcpy(&f, frame, sizeof(f));

    auto & gf = out.game;
    gf.game_type = f.game_type;
    gf.outpost_hp = f.outpost_hp;
    gf.base_hp = f.base_hp;
    gf.enemy_outpost_status = f.enemy_outpost_status;
    gf.center_zone_status = f.center_zone_status;
    gf.valid = f.valid;
  }

  static constexpr size_t tx_frame_size = sizeof(TxFrame);

  static void tx_encode(const GimbalCommand & cmd, uint8_t * frame, tools::CrcByteOrder order)
  {
    TxFrame f{};
    f.mode = 0;
    if (cmd.control) f.mode |= VF_MODE_AIM;
    // 姿态指令（GimbalCommand.stance：0=保持 1=普通 2=从家到敌 3=从敌到家），
    // 夹到 0..3，默认普通姿态
    uint8_t stance = cmd.stance <= 3 ? cmd.stance : 1;
    f.mode |= static_cast<uint8_t>(stance << VF_MODE_STANCE_SHIFT);
    // 扫描开关（反逻辑）：1=停止扫描，0=开启扫描。
    // 扫描由电控自己做（角速度电控定），视觉只在没目标时打开这个开关
    if (!cmd.scan) f.mode |= VF_MODE_SCAN_STOP;
    // 侧向转向来源：0=左，1=右，2=无
    f.side = cmd.side_turn <= SIDE_RIGHT ? cmd.side_turn : SIDE_NONE;
    if (f.side != SIDE_NONE) f.mode |= VF_MODE_SIDE_TURN;
    if (cmd.fire) {
      f.mode |= VF_MODE_FRIC_ON;
      f.mode |= VF_MODE_LOADER_ON;
    }
    f.yaw = cmd.yaw;
    f.yaw_vel = cmd.yaw_vel;
    f.yaw_acc = cmd.yaw_acc;
    f.pitch = cmd.pitch;
    f.pitch_vel = cmd.pitch_vel;
    f.pitch_acc = cmd.pitch_acc;

    tools::put_crc16(
      reinterpret_cast<uint8_t *>(&f), sizeof(f) - sizeof(f.crc16), order, tools::Crc16Kind::Ccitt);
    std::memcpy(frame, &f, sizeof(f));
  }

  static constexpr size_t tx_nav_frame_size = sizeof(NavTx);

  static void tx_encode_nav(const NavCommand & cmd, uint8_t * frame, tools::CrcByteOrder order)
  {
    NavTx f{};
    f.vx = cmd.vx;
    f.vy = cmd.vy;
    f.cmd_posture = cmd.cmd_posture;
    f.cmd_enhance_stance = cmd.cmd_enhance_stance;
    f.cmd_allow_ammo_target = cmd.cmd_allow_ammo_target;
    f.cmd_trigger_remote_ammo = cmd.cmd_trigger_remote_ammo;
    f.cmd_trigger_remote_hp = cmd.cmd_trigger_remote_hp;
    f.actual_yaw = cmd.actual_yaw;

    tools::put_crc16(
      reinterpret_cast<uint8_t *>(&f), sizeof(f) - sizeof(f.crc16), order, tools::Crc16Kind::Ccitt);
    std::memcpy(frame, &f, sizeof(f));
  }
};

}  // namespace io

#endif  // IO__GIMBAL_PROTOCOLS_SENTRY_HPP
