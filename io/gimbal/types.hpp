#ifndef IO__GIMBAL_TYPES_HPP
#define IO__GIMBAL_TYPES_HPP

#include <cstdint>

#include <Eigen/Geometry>

namespace io
{
// ============================================================================
// 内部约定（全项目只需要记住这一条）
//
//   yaw            机器人/云台坐标系下的朝向，rad，向左为正
//   pitch          抬头为正，rad
//   yaw_vel / pitch_vel / yaw_acc / pitch_acc   同向，rad/s、rad/s²
//   yaw_offset / pitch_offset                   电控传来的偏置，单位 0.1 度（i8）
//
// 与电控实际符号不一致的兵种（比如电控把 pitch 的正负搞反了），由 io::Gimbal
// 按 config 里的 pitch_sign 做双向翻译（收、发都翻），**业务代码一律按上面的
// 约定写，不要自己加负号**。
//
// CRC 字节序同理，由 config 里的 crc_byte_order 决定。
// ============================================================================

enum class GimbalMode
{
  IDLE,        // 空闲
  AUTO_AIM,    // 自瞄
  SMALL_BUFF,  // 小符
  BIG_BUFF     // 大符
};

// ---------------------------------------------------------------------------
// 云台反馈 / 控制量
//
// 这两个结构与串口线上的字节布局无关，各协议实现负责把自己的帧翻译成它们。
// 上层代码只认这两个结构，因此协议怎么变都不影响业务逻辑。
// ---------------------------------------------------------------------------
struct GimbalFeedback
{
  Eigen::Quaterniond q{1, 0, 0, 0};  // wxyz 顺序
  float yaw = 0;
  float yaw_vel = 0;
  float pitch = 0;  // 抬头为正（若电控相反，由 Gimbal 按 pitch_sign 翻转）
  float pitch_vel = 0;
  float bullet_speed = 0;
  uint16_t bullet_count = 0;
  int8_t yaw_offset = 0;    // 0.1 度
  int8_t pitch_offset = 0;  // 0.1 度
  GimbalMode mode = GimbalMode::IDLE;
  uint8_t raw_mode = 0;  // 线上的原始 mode，仅用于日志
  bool mode_valid = true;

  // ---- 哨兵 v1.2 新增（帧 C）----
  uint8_t state = 0;    // 状态位域，见 VfStateBit
  float p1_angle = 0;   // 大 p 关节角 rad
  float p2_angle = 0;   // 小 p 关节角 rad
  uint8_t posture = 0;  // 规则姿态 1 攻 / 2 防 / 3 移
};

struct GimbalCommand
{
  bool control = false;
  bool fire = false;
  float yaw = 0;
  float yaw_vel = 0;
  float yaw_acc = 0;
  float pitch = 0;  // 抬头为正（若电控相反，由 Gimbal 按 pitch_sign 翻转）
  float pitch_vel = 0;
  float pitch_acc = 0;
};

// ---------------------------------------------------------------------------
// 导航通道（只有哨兵那条协议有这个通道，走同一个串口、另一种帧头）
// ---------------------------------------------------------------------------
struct NavCommand
{
  float vx = 0;                        // 前后速度 m/s，向前为正
  float vy = 0;                        // 左右速度 m/s，向左为正
  uint8_t cmd_posture = 0;             // 请求姿态 1攻/2防/3移
  uint8_t cmd_enhance_stance = 0;      // 是否请求强化姿态
  uint16_t cmd_allow_ammo_target = 0;  // 兑换发弹量目标（单调递增）
  uint8_t cmd_trigger_remote_ammo = 0; // 远程兑弹次数（单调递增）
  uint8_t cmd_trigger_remote_hp = 0;   // 远程兑血次数（单调递增）
};

struct NavFeedback
{
  uint16_t current_hp = 0;                 // 当前血量
  uint16_t shooter_17mm_barrel_heat = 0;   // 枪口热量
  uint16_t heat_limit = 0;                 // 热量上限
  uint16_t projectile_allowance_17mm = 0;  // 允许发弹量（17mm）
  uint8_t game_progress = 0;               // 比赛阶段
  uint16_t stage_remain_time = 0;          // 阶段剩余时间 s
  uint16_t exchanged_ammo_total = 0;       // 已兑换发弹量
  float pos_x = 0;                         // 坐标 X m
  float pos_y = 0;                         // 坐标 Y m
  float bullet_speed = 0;                  // 实测弹速 m/s
  uint8_t valid = 0;                       // 底盘数据是否有效
  // ---- 决策扩展字段（帧 D 2026-12-08）----
  uint8_t is_attacked = 0;                 // 是否受击
  uint16_t cooling_buff = 0;               // 冷却增益 x/s
  uint8_t recovery_buff = 0;               // 回血增益 %
  uint8_t defence_buff = 0;                // 防御增益 %
  uint8_t vuln_buff = 0;                   // 易伤 %
  uint16_t attack_buff = 0;                // 攻击增益 %
  uint16_t coins = 0;                      // 剩余金币
  uint16_t fortress_ammo = 0;              // 堡垒允许发弹量
  uint8_t remote_ammo_count = 0;           // 远程兑弹次数
  uint8_t remote_heal_count = 0;           // 远程兑血次数
  uint8_t current_posture = 0;             // 决策当前姿态
  uint8_t enhanced_stance = 0;             // 强化姿态中
  uint8_t out_of_combat = 0;               // 脱战
};

// 帧 F 赛制专属数据（前哨站/基地/中心增益区，按 game_type 区分 RMUL/RMUC）
struct GameFeedback
{
  uint8_t game_type = 0;              // 1=RMUL 2=RMUC 0=未知
  uint16_t outpost_hp = 0;            // RMUC：前哨站血量
  uint16_t base_hp = 0;               // RMUC：基地血量
  uint8_t enemy_outpost_status = 0;   // RMUC：敌方前哨站状态
  uint8_t center_zone_status = 0;     // RMUL：中心增益区状态
  uint8_t valid = 0;                  // 本帧是否可信
};

// 一次上行解析的输出。按帧的 RxKind 取对应那一半，另一半保持默认值。
struct RxOut
{
  GimbalFeedback vision;
  NavFeedback nav;
  GameFeedback game;
};

}  // namespace io

#endif  // IO__GIMBAL_TYPES_HPP
