# =============================================================================
# Copyright (c) 2026 chenhangwei
# 
# This file is part of the USV Workspace project.
# 
# Message definition for FormationConfig.
#
# Author: chenhangwei
# Date: 2026-02-13
# =============================================================================
# FormationConfig.msg
# 编队配置消息，用于描述编队模式的配置信息

# ==================== 编队类型常量 ====================
int8 FORMATION_V_SHAPE=0          # 人字形 (V-Shape)
int8 FORMATION_LINE=1             # 一字形 (Line)
int8 FORMATION_DIAMOND=2          # 菱形 (Diamond)
int8 FORMATION_TRIANGLE=3         # 三角形 (Triangle)
int8 FORMATION_COLUMN=4           # 纵列 (Column)
int8 FORMATION_S_SHAPE=5          # S形 (S-Shape)
int8 FORMATION_ESCORT=6           # 护卫 (Escort)
int8 FORMATION_MOTHERSHIP_ESCORT=7 # 母舰立体护航 (3D 双层环绕)
int8 FORMATION_SKY_WATER_MIRROR=8  # 天地镜像 (海空上下对称)
int8 FORMATION_HELIX_3D=9         # 3D 螺旋阶梯
int8 FORMATION_CROWN_3D=10        # 立体皇冠 / 莲花

# ==================== 航向演绎模式常量 ====================
int8 YAW_MODE_FOLLOW_LEADER=0     # 跟随领队航向 (默认)
int8 YAW_MODE_INWARD=1            # 朝向领队/中心 (仪式感阵型)
int8 YAW_MODE_OUTWARD=2           # 背离领队/中心 (放射绽放)
int8 YAW_MODE_TANGENT=3           # 沿公转切线方向

# ==================== 编队配置 ====================
string leader_id                  # 领队 USV ID (如 "usv_02")
string[] follower_ids             # 跟随者 USV ID 列表 (按编队槽位排序)
int8 formation_type               # 编队类型 (使用上述常量)
float32 spacing_along             # 前后间距 / 环绕半径 (米，沿领队航向方向)
float32 spacing_cross             # 左右间距 / 摆动振幅 (米，垂直于领队航向方向)
float32 spacing_vertical          # 垂直分层间距 (米，3D 立体编队高度差，0 表示同层)

# ==================== 动态演清算子与平滑变阵 ====================
float32 morph_duration            # 队形切换平滑过渡时长 (秒，<=0 表示立即切换，建议 4~8s)
float32 orbit_angular_vel         # 公转角速度 (rad/s，0 表示不公转)
float32 breathing_amp             # 呼吸伸缩幅度比例 (如 0.25 表示半径 ±25% 周期缩放)
float32 breathing_period          # 呼吸周期 (秒，默认 8.0)
float32 wave_3d_amp               # 3D 波浪起伏振幅 (米，0 表示关闭)
float32 wave_3d_period            # 3D 波浪周期 (秒，默认 8.0)
int8 yaw_mode                     # 航向演绎模式 (见 YAW_MODE_* 常量)
float64 sync_start_time           # 全局同步起始时间戳 (Chrony 秒，用于全群动态算子相位对齐)

# ==================== 控制参数 ====================
float32 update_rate               # 跟随者目标更新频率 (Hz，建议 5-20)
float32 leader_timeout            # 领队状态超时时间 (秒，超时后跟随者自动 HOLD)
float32 follower_speed            # 跟随者巡航速度 (m/s，0 表示使用默认)

# ==================== 状态标志 ====================
bool active                       # 编队是否激活
builtin_interfaces/Time timestamp # 配置时间戳
