# =============================================================================
# SentryDecisionStatus.msg — 哨兵自主决策信息同步 (裁判系统 0x020D)
# =============================================================================
# 话题: sentry_decision_status（相对名，跟随命名空间）
# 方向: 裁判/串口 → 决策
# 赛制: 2027 协议 RMUL / RMUC 公共消息（复活由电控管理，不含复活字段）
# =============================================================================

std_msgs/Header header

uint8  current_posture        # 当前姿态: 1=进攻, 2=防御, 3=移动
bool   enhanced_stance_active # 当前是否为强化姿态
bool   is_out_of_combat       # 是否脱战
uint8  remote_ammo_count      # 0~15, 远程兑弹成功次数
uint8  remote_heal_count      # 0~15, 远程兑血成功次数
uint16 exchanged_ammo_total   # 0~2047, 除远程外累计成功兑换的发弹量
bool   can_activate_energy    # 己方能量机关当前是否可激活
uint8  remaining_energy_pct   # 剩余能量百分比下界（供强化姿态能量门控使用）
