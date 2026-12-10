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
// 27 赛季哨兵协议 v1.2（以云台侧 vision_comm.c/h 为准，见仓库根目录 p.md）
//
//   同一串口四帧，按帧头区分，全部 CRC16（0x1021 / 0xFFFF / 不反射，小端存放）：
//     帧 A  视觉 → 云台  自瞄解       29 B  'S' 'P'
//     帧 B  视觉 → 云台  导航速度     28 B  0xA5
//     帧 C  云台 → 视觉  状态回传     52 B  'G' 'S'   500 Hz
//     帧 D  云台 → 视觉  裁判数据转发 37 B  0xB5 0xA5  100 Hz
//
//   与旧协议（26 赛季标准视觉帧 45/43 B，'S' 'P'）的区别：
//     - 帧 C 帧头改为 'G' 'S'，长度 45/43 → 52
//     - 帧 C 的 mode 改为 state 位域；稳态补偿偏置两个字节被去掉，
//       新增 p1/p2 关节角与 posture，四元数 q 移到帧尾
//     - 帧 A 的 mode 由 0/1/2 改为 VF_MODE_* 位域
//     - 帧 D 由 29 → 37 字节，新增 heat_limit / bullet_speed / valid
//
//   注意：哨兵 v1.2 完全独立，不复用 / 不 include StandardProtocol，
//   标准协议（重装 / 步兵）保持 26 赛季 45/43 字节不变。
// ---------------------------------------------------------------------------

// 帧 A mode 位域（视觉 → 云台）
enum VfModeBit : uint8_t
{
  VF_MODE_AIM         = 1 << 0,  // 开启自瞄
  VF_MODE_P1_VERTICAL = 1 << 1,  // 大 p 竖直（瞄准）；0 = 大 p 水平（过洞）
  VF_MODE_FRIC_ON     = 1 << 3,  // 摩擦轮起转
  VF_MODE_LOADER_ON   = 1 << 4,  // 允许拨弹
  VF_MODE_ZERO        = 1 << 5,  // 锁住当前朝向
};

// 帧 C state 位域（云台 → 视觉）
enum VfStateBit : uint8_t
{
  VF_STATE_AIMING        = 1 << 0,  // 瞄准中
  VF_STATE_P1_VERTICAL   = 1 << 1,  // 大 p 竖直到位
  VF_STATE_TRANSITING    = 1 << 2,  // 过渡中（大 p 在动）
  VF_STATE_SHOOT_READY   = 1 << 3,  // 射击就绪（摩擦轮到速）
  VF_STATE_FAULT         = 1 << 4,  // 故障
  VF_STATE_AIM_READY     = 1 << 5,  // 瞄准就绪
  VF_STATE_HOLE_READY    = 1 << 6,  // 过洞就绪（大 p 已水平）
  VF_STATE_POSTURE_READY = 1 << 7,  // 姿态可请求（不在过渡中）
};

struct SentryProtocol
{
  static constexpr bool has_offset = false;  // v1.2 无稳态补偿偏置
  static constexpr bool has_nav = true;
  static constexpr const char * name() { return "sentry-v1.2"; }

  // 帧 C：云台 → 视觉（状态回传，52 B）
  struct __attribute__((packed)) RxFrame
  {
    uint8_t head[2] = {'G', 'S'};
    uint8_t state;          // VfStateBit 位域
    float yaw;
    float pitch;
    float yaw_vel;
    float pitch_vel;
    float p1_angle;         // 大 p 关节角
    float p2_angle;         // 小 p 关节角
    float bullet_speed;
    uint16_t bullet_count;  // 允许发弹量，0xFFFF = 未知
    uint8_t posture;        // 1 攻 / 2 防 / 3 移
    float q[4];             // 四元数 w,x,y,z
    uint16_t crc16;
  };

  // 帧 D：云台 → 视觉（裁判数据转发，37 B）
  struct __attribute__((packed)) NavRx
  {
    uint8_t head[2] = {0xB5, 0xA5};
    uint8_t vulnerability;
    uint16_t hp;
    uint16_t heat;
    uint16_t heat_limit;
    uint16_t ammo;
    uint8_t posture;
    uint8_t stage;
    uint16_t remain_s;
    uint16_t exchanged_ammo;
    uint16_t outpost_hp;
    uint16_t base_hp;
    float pos_x;
    float pos_y;
    float bullet_speed;
    uint8_t valid;
    uint8_t reserved;
    uint16_t crc16;
  };

  // 帧 A：视觉 → 云台（自瞄解，29 B）
  struct __attribute__((packed)) TxFrame
  {
    uint8_t head[2] = {'S', 'P'};
    uint8_t mode;  // VfModeBit 位域
    float yaw;
    float yaw_vel;
    float yaw_acc;
    float pitch;
    float pitch_vel;
    float pitch_acc;
    uint16_t crc16;
  };

  // 帧 B：视觉 → 云台（导航速度，28 B）
  struct __attribute__((packed)) NavTx
  {
    uint8_t head = 0xA5;
    float vx;
    float vy;
    float vz;
    float ax;  // 恒 0
    float ay;  // 恒 0
    float wz;  // 旋转角速度
    uint8_t posture;
    uint16_t crc16;
  };

  static_assert(sizeof(RxFrame) == 52, "哨兵 v1.2 帧 C 必须是 52 字节");
  static_assert(sizeof(NavRx) == 37, "哨兵 v1.2 帧 D 必须是 37 字节");
  static_assert(sizeof(TxFrame) == 29, "哨兵 v1.2 帧 A 必须是 29 字节");
  static_assert(sizeof(NavTx) == 28, "哨兵 v1.2 帧 B 必须是 28 字节");

  static constexpr size_t max_frame_size = 64;

  static constexpr RxFrameSpec rx_frames[] = {
    {'G', 'S', sizeof(RxFrame), RxKind::Vision},
    {0xB5, 0xA5, sizeof(NavRx), RxKind::Nav},
  };
  static constexpr size_t rx_frame_count = 2;

  static bool rx_check(const RxFrameSpec & spec, const uint8_t * frame, tools::CrcByteOrder order)
  {
    return tools::check_crc16(frame, spec.size, order);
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
      // v1.2 帧 C 没有 mode：哨兵业务不依赖 GimbalMode，保持默认 IDLE 即可
      return;
    }

    NavRx f;
    std::memcpy(&f, frame, sizeof(f));

    auto & nf = out.nav;
    nf.vulnerability_buff = f.vulnerability;
    nf.current_hp = f.hp;
    nf.shooter_17mm_barrel_heat = f.heat;
    nf.heat_limit = f.heat_limit;
    nf.projectile_allowance_17mm = f.ammo;
    nf.current_posture = f.posture;
    nf.game_progress = f.stage;
    nf.stage_remain_time = f.remain_s;
    nf.exchanged_ammo_total = f.exchanged_ammo;
    nf.outpost_Hp = f.outpost_hp;
    nf.base_Hp = f.base_hp;
    nf.pos_x = f.pos_x;
    nf.pos_y = f.pos_y;
    nf.bullet_speed = f.bullet_speed;
    nf.valid = f.valid;
  }

  static constexpr size_t tx_frame_size = sizeof(TxFrame);

  static void tx_encode(const GimbalCommand & cmd, uint8_t * frame, tools::CrcByteOrder order)
  {
    TxFrame f{};
    f.mode = 0;
    if (cmd.control) f.mode |= VF_MODE_AIM;
    f.mode |= VF_MODE_P1_VERTICAL;  // 视觉默认大 p 竖直（瞄准）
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

    tools::put_crc16(reinterpret_cast<uint8_t *>(&f), sizeof(f) - sizeof(f.crc16), order);
    std::memcpy(frame, &f, sizeof(f));
  }

  static constexpr size_t tx_nav_frame_size = sizeof(NavTx);

  static void tx_encode_nav(const NavCommand & cmd, uint8_t * frame, tools::CrcByteOrder order)
  {
    NavTx f{};
    f.vx = cmd.linear_x;
    f.vy = cmd.linear_y;
    f.vz = cmd.linear_z;
    f.ax = 0;  // 协议里恒 0
    f.ay = 0;  // 协议里恒 0
    f.wz = cmd.angular_z;
    f.posture = cmd.move_mode;

    tools::put_crc16(reinterpret_cast<uint8_t *>(&f), sizeof(f) - sizeof(f.crc16), order);
    std::memcpy(frame, &f, sizeof(f));
  }
};

}  // namespace io

#endif  // IO__GIMBAL_PROTOCOLS_SENTRY_HPP
