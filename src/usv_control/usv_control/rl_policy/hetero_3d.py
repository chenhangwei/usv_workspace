"""3D 异构集群纯 RL 导航与避让策略契约（飞艇 / 海豚 / 飞行球 / 无人船）

设计原则：
1. 机载计算机端做端到端纯 RL 决策，输出局部速度指令 (v_fwd, vz, omega_z)，
   由 PX4 固件负责底层速度与角速度闭环跟踪（Offboard velocity + yawspeed）。
2. 训练端 (fleet_rl_lab) 与机载部署端 (policy_inference_node) 共享同一套
   VehicleSpec、3D 航线局部坐标系观测构造与 Attention Actor 网络结构，保证零偏差。
3. 异构集群混飞：每个邻机携带 3D 相对位姿/速度及等效安全包络 (radius_xy, radius_z)，
   通过椭球归一化安全裕度与 3D TCPA/DCPA 统一处理不同体量载具之间的立体避让。
"""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Dict, Iterable, Optional, Sequence, Tuple

import numpy as np
import torch
import torch.nn as nn

HETERO_3D_POLICY_FORMAT = 'hetero_3d_attention_v1'
EGO_DIM_3D = 16
WIND_OBS_DIM_3D = 3  # 机体系三维风速估计 [w_fwd/v_ref, w_lat/v_ref, w_z/vz_ref]
EGO_DIM_3D_WITH_WIND = EGO_DIM_3D + WIND_OBS_DIM_3D
NEIGHBOR_DIM_3D = 12
ACTION_DIM_3D = 3
ACTION_DIM_DOLPHIN_6D = 6  # [v_fwd, vz, omega_z, bank_roll, pitch_up, roll_rate_cmd]

# 仿生海豚 360° 翻滚一周状态信号编码 (ego[13] = roll_trigger_cue，奇函数对称)：
#   - 0.0                  : 常规巡航 / 过弯（无翻滚或已完成/已放弃）
#   - ±0.50 (CANDIDATE)    : 到达路径触发点但【尚未起滚】，由 RL 网络结合邻机/边界态势自主决策：
#                            若整段翻滚走廊无干扰 -> 输出满幅 roll_rate 正式起滚；若有干扰 -> 输出 0 主动放弃翻滚！
#   - ±[0.65, 1.60]        : 【翻滚已开始锁定态】，翻滚一旦启动绝不可中途停止，持续横滚直至满 360° 归零！
ROLL_CUE_CANDIDATE_MAG = 0.50
ROLL_CUE_COMMITTED_GATE = 0.58
ROLL_CUE_COMMITTED_MIN = 0.65
ROLL_CUE_COMMITTED_MAX = 1.60


def wrap_angle(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


@dataclass(frozen=True)
class VehicleSpec:
    """单机型动力学、安全包络与尺度归一化档案。"""
    vehicle_type: str
    is_3d: bool
    is_forward_only: bool
    radius_xy: float          # 水平安全半径 (m)
    radius_z: float           # 垂向安全半高 (m)
    v_min: float              # 最小前向速度 (m/s)
    v_max: float              # 最大前向速度 (m/s)
    v_cruise: float           # 标称巡航速度 (m/s)
    vz_max: float             # 最大垂向速度 (m/s)
    omega_max: float          # 最大偏航角速度 (rad/s)
    tau_v: float              # PX4 速度环前向响应时间常数 (s)
    tau_vz: float             # PX4 垂速响应时间常数 (s)
    tau_omega: float          # PX4 偏航角速度响应时间常数 (s)
    reach_xy: float           # 水平到点阈值 (m)
    reach_z: float            # 垂向到点阈值 (m)
    l_ref: float              # 水平观测参考尺度 (m)
    z_ref: float              # 垂向观测参考尺度 (m)
    detect_xy: float          # 水平邻机感知/归一化尺度 (m)
    detect_z: float           # 垂向邻机感知/归一化尺度 (m)
    cmd_lag: float = 0.30     # 机载 RL -> PX4 速度/角速度闭环等效纯滞后 (s)
    sway_coupling: float = 0.0  # 转弯离心侧滑耦合系数 k_sway (v_lat_ss ≈ -k_sway * v_fwd * omega)
    tau_sway: float = 0.50    # 横向气动/水动侧滑阻尼时间常数 (s)
    # === 立体错层优先 + 机架差异化避让参数 (Veteran-Flow 3D v2) ===
    z_floor: float = 0.60             # 绝对安全飞行高度底线 (m, ENU Z；低于此高度禁止继续下潜错层)
    layer_engage_s: float = 9.0       # 错层提前启动前瞻时间窗 (s): 远早于水平绕弯柔和切入上下半空间
    layer_amp_ratio: float = 0.72     # 单机标准错层目标幅值占 r_z_sum 比例 (双机反向叠加 ≈ 2*amp >= 1.35x 垂向净空)
    layer_clear_ratio: float = 1.25   # 判定“错层高度已足够”的垂向净空比 |dz|/r_z_sum (达到后完全免除水平绕弯!)
    xy_fallback_gain: float = 1.0     # 当错层高度不足时的水平无人船式绕行强度系数
    z_glide_kp: float = 0.48          # 垂向走廊贴合比例增益 (1/s)
    z_glide_kd: float = 0.24          # 垂向速度过阻尼系数 (消除垂向正弦起伏)
    yaw_base_gain: float = 0.62       # 水平航向过阻尼基础增益 (按机架惯性与延迟整定)
    body_length: float = 0.60         # 机架真实物理体长/直径 (m)
    min_turn_radius: float = 0.48     # 机架协调过弯最小半径 (m, 约 0.80~0.85 * body_length)
    turn_speed_floor_ratio: float = 0.78  # 航点后转向维持的最小前向速度比例 (占 v_cruise)
    # === 仿生海豚专属 6DoF 特技与固定翼式侧身仰头转弯参数 ===
    supports_6dof_bank_roll: bool = False  # 是否启用 6D RL 动作 [v_fwd, vz, omega_z, bank_roll, pitch_up, roll_rate]
    max_bank_angle: float = 0.7854         # <90° 侧身转弯最大横滚倾角 (rad, ~45°)
    max_pitch_up: float = 0.4887           # <90° 侧身转弯最大仰头角 (rad, ~28°)
    max_roll_rate: float = 2.60            # 路径程序触发 360° 翻滚一周最大横滚角速度 (rad/s)
    bank_turn_angle_thresh: float = 1.5708 # 侧身仰头转弯 (<90°) 与差速+矢量尾推动力转向 (>90°) 切换阈值 (rad, 90°)
    tau_roll: float = 0.28                 # 横滚角/角速度一阶响应时间常数 (s)
    tau_pitch: float = 0.32                # 俯仰仰头角一阶响应时间常数 (s)

    @property
    def action_dim(self) -> int:
        return ACTION_DIM_DOLPHIN_6D if self.supports_6dof_bank_roll else ACTION_DIM_3D

    @property
    def action_low(self) -> np.ndarray:
        if self.supports_6dof_bank_roll:
            return np.array([
                self.v_min, -self.vz_max, -self.omega_max,
                -self.max_bank_angle, -0.15, -self.max_roll_rate,
            ], dtype=np.float32)
        return np.array([self.v_min, -self.vz_max, -self.omega_max], dtype=np.float32)

    @property
    def action_high(self) -> np.ndarray:
        if self.supports_6dof_bank_roll:
            return np.array([
                self.v_max, self.vz_max, self.omega_max,
                self.max_bank_angle, self.max_pitch_up, self.max_roll_rate,
            ], dtype=np.float32)
        return np.array([self.v_max, self.vz_max, self.omega_max], dtype=np.float32)

    @classmethod
    def from_physical_airframe(
        cls,
        vehicle_type: str,
        *,
        body_length: float,
        body_height: float,
        is_3d: bool = True,
        is_forward_only: bool = True,
        v_cruise: float = 0.80,
        v_max: Optional[float] = None,
        v_min: Optional[float] = None,
        vz_max: float = 0.80,
        omega_max: float = 1.00,
        tau_v: float = 0.50,
        tau_vz: float = 0.45,
        tau_omega: float = 0.35,
        cmd_lag: float = 0.35,
        sway_coupling: float = 0.60,
        supports_6dof_bank_roll: bool = False,
    ) -> 'VehicleSpec':
        """由机架物理尺寸与一阶时间常数自动推导全部控制/感知尺度，消除人工逐项调参。"""
        scale_xy = max(1.0, float(body_length) / USV_BASE_LENGTH_M)
        r_xy = USV_BASE_COLLISION_RADIUS_M * scale_xy
        r_z = max(0.50, 0.625 * float(body_height)) if is_3d else 0.50
        v_lo = 0.0 if is_forward_only else -0.50 * float(v_cruise)
        if v_min is not None:
            v_lo = float(v_min)
        v_hi = float(v_max) if v_max is not None else (1.65 * float(v_cruise))
        r_turn = 0.82 * float(body_length)
        reach_xy_m = max(0.80, 0.83 * float(body_length) if not is_forward_only else min(0.56 * float(body_length), max(1.35 * r_turn * 0.48, 0.29 * float(body_length))))
        reach_z_m = max(0.80, 0.58 * r_z) if is_3d else 1.00
        # 过阻尼前瞻与错层启动时间由垂向爬升时间 + 水平包络前瞻时间 + 控制纯滞后共同决定
        needed_dz = 2.45 * r_z
        t_layer = (
            needed_dz / max(0.45 * float(vz_max), 0.15)
            + 0.85 * r_xy / max(float(v_cruise), 0.2)
            + float(cmd_lag)
            + 2.0 * float(tau_vz)
        ) if is_3d else 0.0
        eff_lag = float(cmd_lag) + float(tau_omega)
        yaw_gain = float(np.clip(0.76 - 0.19 * eff_lag, 0.42, 0.68))
        return cls(
            vehicle_type=vehicle_type,
            is_3d=is_3d,
            is_forward_only=is_forward_only,
            radius_xy=round(r_xy, 4),
            radius_z=round(r_z, 4),
            v_min=round(v_lo, 3),
            v_max=round(v_hi, 3),
            v_cruise=float(v_cruise),
            vz_max=float(vz_max) if is_3d else 0.0,
            omega_max=float(omega_max),
            tau_v=float(tau_v),
            tau_vz=float(tau_vz),
            tau_omega=float(tau_omega),
            reach_xy=round(reach_xy_m, 2),
            reach_z=round(reach_z_m, 2),
            l_ref=round(max(5.0, 2.4 * float(body_length) + 7.5), 1),
            z_ref=round(max(2.0, 4.0 * r_z), 1),
            detect_xy=round(max(5.0, 6.5 * (2.0 * r_xy)), 1),
            detect_z=round(max(3.0, 6.5 * r_z), 1),
            cmd_lag=float(cmd_lag),
            sway_coupling=float(sway_coupling),
            tau_sway=round(max(0.50, 1.45 * float(tau_v)), 2),
            z_floor=round(r_z + max(0.25, 0.12 * float(body_length)), 2) if is_3d else 0.0,
            layer_engage_s=round(t_layer, 2),
            layer_amp_ratio=0.80 if is_3d else 0.0,
            layer_clear_ratio=1.24 if is_3d else 99.0,
            xy_fallback_gain=round(float(np.clip(0.92 + 0.006 * float(body_length), 0.94, 1.12)), 2),
            z_glide_kp=round(float(np.clip(0.64 / max(float(tau_vz) + 0.65, 0.8), 0.32, 0.58)), 2) if is_3d else 0.0,
            z_glide_kd=round(float(np.clip(0.22 + 0.07 * float(tau_vz), 0.22, 0.32)), 2) if is_3d else 0.0,
            yaw_base_gain=round(yaw_gain, 2),
            body_length=float(body_length),
            min_turn_radius=round(r_turn, 2),
            turn_speed_floor_ratio=0.80 if is_3d else 0.72,
            supports_6dof_bank_roll=supports_6dof_bank_roll,
        )


VEHICLE_TYPE_ALIASES: Dict[str, str] = {
    'usv': 'usv_diff',
    'usv_diff': 'usv_diff',
    'boat': 'usv_diff',
    'diff_boat': 'usv_diff',
    'rover_differential': 'usv_diff',
    'flying_sphere': 'flying_sphere',
    'vector_sphere': 'flying_sphere',
    'flying_sphere_vector': 'flying_sphere',
    'sphere': 'flying_sphere',
    'uav': 'flying_sphere',
    'bionic_dolphin': 'bionic_dolphin',
    'dolphin': 'bionic_dolphin',
    'bionic_airship': 'bionic_airship',
    'airship': 'bionic_airship',
}


# 无人船 (usv_rl 分支基准): 船长 L0 = 0.60m, 碰撞中心距 D_col0 = 0.75m (单船半径 0.375m),
# 擦肩目标距 D_clear0 = 0.90m (1.20 * D_col0), DCPA 预警距 1.22m (1.63 * D_col0), 冲突检测 5.0m (6.67 * D_col0)
USV_BASE_LENGTH_M = 0.60
USV_BASE_COLLISION_RADIUS_M = 0.375  # 双船碰撞中心距 0.75m
USV_BASE_CLEARANCE_RATIO = 1.20      # 0.90 / 0.75
USV_BASE_DCPA_WARN_RATIO = 1.63      # 1.22 / 0.75


VEHICLE_SPECS: Dict[str, VehicleSpec] = {
    'usv_diff': VehicleSpec(
        vehicle_type='usv_diff',
        is_3d=False,
        is_forward_only=True,
        radius_xy=0.375,       # 1.00x 无人船基准 (0.60m 船长 -> 双船碰撞距 0.75m)
        radius_z=0.50,
        v_min=0.0,
        v_max=1.0,
        v_cruise=0.60,
        vz_max=0.0,
        omega_max=1.20,
        tau_v=0.35,
        tau_vz=0.35,
        tau_omega=0.25,
        reach_xy=0.80,         # 0.60m 差分无人船 (1.33x 船长): 兼顾厘米级收油与水面波浪/定位抖动
        reach_z=1.00,
        l_ref=5.0,
        z_ref=2.0,
        detect_xy=5.0,         # 1.00x 冲突检测 5.0m
        detect_z=3.0,
        cmd_lag=0.40,
        sway_coupling=0.58,
        tau_sway=0.85,
        z_floor=0.0,
        layer_engage_s=0.0,
        layer_amp_ratio=0.0,
        layer_clear_ratio=99.0,
        xy_fallback_gain=1.00,
        z_glide_kp=0.0,
        z_glide_kd=0.0,
        yaw_base_gain=0.64,
        body_length=0.60,
        min_turn_radius=0.48,          # 0.60m 无人船 -> 最小协调转弯半径 0.48m (0.80x 船长)
        turn_speed_floor_ratio=0.72,
    ),
    'flying_sphere': VehicleSpec(
        vehicle_type='flying_sphere',
        is_3d=True,
        is_forward_only=False,
        radius_xy=1.125,       # 3.00x 无人船基准 (1.80m 球径 -> 双球碰撞距 2.25m, 擦肩 2.70m, DCPA 3.66m)
        radius_z=1.125,        # 球形等比垂向半高 (1.80m 球高 * 0.625)
        v_min=-0.40,
        v_max=1.20,
        v_cruise=0.80,
        vz_max=0.80,
        omega_max=1.20,
        tau_v=0.45,
        tau_vz=0.40,
        tau_omega=0.30,
        reach_xy=1.50,         # 1.80m 全向飞行球 (0.83x 球径): 消除 3D 悬停刹车阻尼尾段卡滞
        reach_z=0.80,
        l_ref=12.0,
        z_ref=4.5,
        detect_xy=15.0,        # 3.00x 无人船冲突检测 (3 * 5.0m)
        detect_z=7.5,
        cmd_lag=0.30,
        sway_coupling=0.55,
        tau_sway=0.70,
        z_floor=1.15,          # 球体最低离地净空 1.15m (预留降落锁桨高度 0.25m + 0.90m 球体安全余量)
        layer_engage_s=8.5,    # 8.5s 灵巧提前错层：球体垂向敏捷，轻巧上下跃层即可零偏航擦过
        layer_amp_ratio=0.78,  # 双球反向各错 0.78*2.25m ≈ 1.75m，总垂向拉开 ~3.5m (1.55x 包络)
        layer_clear_ratio=1.22,
        xy_fallback_gain=0.95,
        z_glide_kp=0.56,
        z_glide_kd=0.24,
        yaw_base_gain=0.66,
        body_length=1.80,
        min_turn_radius=1.50,          # 1.80m 飞行球 -> 协调过弯最小半径 1.50m (0.83x 球径，拒绝倒车尖点折返)
        turn_speed_floor_ratio=0.80,
    ),
    'bionic_dolphin': VehicleSpec(
        vehicle_type='bionic_dolphin',
        is_3d=True,
        is_forward_only=True,
        radius_xy=3.125,       # 8.33x 无人船基准 (5.00m 艇长 -> 双豚碰撞距 6.25m, 擦肩 7.50m, DCPA 10.17m)
        radius_z=1.00,         # 1.0m 体高 + 上下气流裕度 (双豚垂向碰撞距 2.0m, 错层目标 2.4m+)
        v_min=0.0,
        v_max=1.80,
        v_cruise=1.00,
        vz_max=0.80,
        omega_max=0.85,
        tau_v=0.65,
        tau_vz=0.50,
        tau_omega=0.40,
        reach_xy=2.80,         # 5.00m 单向仿生海豚 (0.56x 艇长, > 最小转弯半径 ~2.0m): 防止盘旋绕圈不到点
        reach_z=1.20,
        l_ref=22.0,
        z_ref=6.0,
        detect_xy=41.7,        # 8.33x 无人船冲突检测 (8.33 * 5.0m)
        detect_z=12.0,
        cmd_lag=0.40,          # 2026-11-24 SITL 实测辨识: lag=0.4s (corr=0.988, dc_gain=0.96)
        sway_coupling=1.15,    # 2026-11-24 SITL 实测辨识: 无侧推非完整气动侧滑 corr(v_sway, -v_fwd*w)=0.948
        tau_sway=0.95,
        z_floor=2.20,          # 海豚扁平修长流线型: 2.2m 安全底高，水平 R_xy=3.125m 远大于 R_z=1.0m (3.1:1)，错层收益最高！
        layer_engage_s=11.5,   # 11.5s 远距优雅海豚跃层滑翔，水平航线保持如激光般笔直
        layer_amp_ratio=0.85,  # 双豚各错 0.85*2.0m = 1.7m (总高差 ~3.4m = 1.70x 包络)，单机补偿可达 1.38*2.0m = 2.76m
        layer_clear_ratio=1.24,
        xy_fallback_gain=1.02, # 一旦低空受限或三机拥挤错层不足，果断回退无人船式紧凑右舷擦肩
        z_glide_kp=0.52,
        z_glide_kd=0.25,
        yaw_base_gain=0.60,
        body_length=5.00,
        min_turn_radius=4.25,          # 5.00m 仿生海豚 -> 协调过弯最小半径 4.25m (0.85x 体长，杜绝 0.8m 原地死拧)
        turn_speed_floor_ratio=0.82,
        supports_6dof_bank_roll=True,  # 启用 6D 动作：<90° 侧身仰头转弯 + >90° 差速尾推动力转向 + +-360° 巡航翻滚一周
        max_bank_angle=0.7854,         # 最大侧倾角 45° (0.7854 rad)
        max_pitch_up=0.4887,           # 最大仰头角 28° (0.4887 rad)
        max_roll_rate=2.60,            # 翻滚一周角速度 2.60 rad/s (~2.4s 丝滑翻滚 360°)
        bank_turn_angle_thresh=1.5708, # 90° 模态切换角
        tau_roll=0.28,
        tau_pitch=0.32,
    ),
    'bionic_airship': VehicleSpec(
        vehicle_type='bionic_airship',
        is_3d=True,
        is_forward_only=True,
        radius_xy=17.50,       # 46.67x 无人船基准 (28.0m 艇长 -> 双艇碰撞距 35.0m, 擦肩 42.0m, DCPA 56.9m)
        radius_z=4.40,         # 7.0m 体高 * 0.625 安全系数 (双艇垂向碰撞距 8.8m, 错层目标 10.6m+)
        v_min=0.0,
        v_max=22.00,           # ~79 km/h 满推极速 (含户外抗风余量)
        v_cruise=16.67,        # 60 km/h 无风标称巡航速度 (16.67 m/s)
        vz_max=3.50,           # 16.67 m/s 下 ~12° 气动爬升/下滑角
        omega_max=0.85,        # 60 km/h 下充裕偏航权限 (v/w=19.6m < min_turn_radius=22.4m)
        tau_v=1.60,
        tau_vz=0.90,
        tau_omega=0.65,
        reach_xy=15.00,        # 28.0m 飞艇标准到达阈值 (0.54x 艇长，适配 22.4m 最小转弯半径与风扰)
        reach_z=8.00,          # ~1.14x 艇身直径 (7.0m)，兼容风扰与错层避障高度偏差，同时小于 10m 编队层间距
        l_ref=160.0,           # 60 km/h (~10s) 归一化前瞻尺度
        z_ref=18.0,
        detect_xy=320.0,       # 60 km/h 对向接近 (~33 m/s) ~10s 立体错层前瞻窗口
        detect_z=40.0,
        cmd_lag=0.40,
        sway_coupling=0.28,    # 60 km/h 大尾翼强航向静稳定，小侧滑角
        tau_sway=0.85,
        z_floor=7.50,          # 28m 巨艇离地安全底线 7.5m (体高半宽 4.4m + 地面安全裕度)
        layer_engage_s=12.0,   # 12.0s 高速提前错层: 提前缓升/缓降最省航程！
        layer_amp_ratio=0.78,  # 双艇各错 0.78*8.8m ≈ 6.9m (总高差 ~13.8m = 1.56x 包络)
        layer_clear_ratio=1.24,
        xy_fallback_gain=1.10, # 若低空无法下潜导致垂向净空不足，提前展开大半径无人船式右舷走廊平移
        z_glide_kp=0.55,
        z_glide_kd=0.30,
        yaw_base_gain=0.72,
        body_length=28.00,
        min_turn_radius=22.40,         # 28.0m 巨型飞艇 -> 协调过弯最小半径 22.40m (0.80x 艇长)
        turn_speed_floor_ratio=0.78,
    ),
}


def canonical_vehicle_type(raw: str, default: str = 'flying_sphere') -> str:
    key = str(raw or '').strip().lower()
    return VEHICLE_TYPE_ALIASES.get(key, default if key not in VEHICLE_SPECS else key)


def get_vehicle_spec(vehicle_type: str) -> VehicleSpec:
    return VEHICLE_SPECS[canonical_vehicle_type(vehicle_type)]


def get_airframe_arrival_thresholds(
    vehicle_type: str,
    platform_mode: Optional[str] = None,
) -> Tuple[float, float]:
    """返回指定机架的推荐目标到达判定阈值 `(reach_xy_m, reach_z_m)`。

    对于 2D 平台（如 `usv_diff`），`reach_z_m` 返回 `0.0`（忽略高度误差）。
    """
    spec = get_vehicle_spec(vehicle_type)
    pm = str(platform_mode or ('3d' if spec.is_3d else '2d')).strip().lower()
    if pm == '2d' or not spec.is_3d:
        return float(spec.reach_xy), 0.0
    return float(spec.reach_xy), float(spec.reach_z)


def compute_effective_turn_radius(
    spec: VehicleSpec,
    dist_xy: float,
    heading_error: float = 0.0,
) -> float:
    """计算当前目标几何下无死锁盘旋的有效最小转弯半径 `r_eff` (m)。

    常态过弯（例如到达前一航点后切向下一段长边，`dist_xy >> 2 * min_turn_radius`）
    严格执行机架物理体长对应的协调转弯半径 `spec.min_turn_radius`（~0.80~0.85 * body_length）；
    仅当自定义极密短航点落入当前最小转弯圆内部（Dubins 不可达区
    `d_chord_r = (dist_xy + 0.65 * reach_xy) / (2 * max(|sin(he)|, 0.22)) < min_turn_radius`）时，
    按几何弦圆上界平滑收紧至可达半径，杜绝近点死锁绕圈。
    """
    r_nom = max(float(spec.min_turn_radius), 0.35 * float(spec.body_length), 0.25)
    d_xy = max(0.0, float(dist_xy))
    sin_he = max(abs(math.sin(float(heading_error))), 0.22)
    d_chord_r = (d_xy + 0.65 * float(spec.reach_xy)) / (2.0 * sin_he)
    if d_chord_r >= r_nom:
        return r_nom
    r_floor = max(0.35, min(r_nom, 0.48 * float(spec.reach_xy)))
    return max(r_floor, min(r_nom, d_chord_r))


def enforce_airframe_turn_kinematics(
    spec: VehicleSpec,
    v_fwd: float,
    omega_z: float,
    *,
    dist_xy: float,
    heading_error: float = 0.0,
    actual_speed_xy: float = 0.0,
    min_sep_ratio: float = 4.0,
    actual_omega: Optional[float] = None,
) -> Tuple[float, float, float]:
    """轻量级物理运动学安全壳（仿真 / 推理共享）：

    仅做物理可行性与高速航点平滑切向保护，绝不压制 RL 策略在近点收口、避让让行或偏航受限时的自主调速：
      1) 仅当载具已处于高速巡航 (`actual_speed_xy` 充足)、远离当前目标点 (`d_xy > 6 * r_eff`) 且偏航响应健康时，
         平滑保持航段切换动量（防止高速折角瞬间误急刹）；近距、低速、会遇或偏航滞后时 100% 尊重 RL 原生速度输出；
      2) 偏航角速度满足物理协调曲率包络 `|omega_z| <= v_ref / r_eff`（全向机架近距大航向误差收口时自动放开原地转向权限）。

    返回: `(v_fwd_out, omega_z_out, r_eff)`
    """
    v_out = float(np.clip(v_fwd, spec.v_min, spec.v_max))
    w_out = float(np.clip(omega_z, -spec.omega_max, spec.omega_max))
    r_eff = compute_effective_turn_radius(spec, dist_xy, heading_error)

    if math.isfinite(float(min_sep_ratio)) and float(min_sep_ratio) < 2.45:
        urg_relax = _smoothstep(1.50, 2.45, float(min_sep_ratio))
        r_avoid_min = max(0.35, min(r_eff, float(spec.v_cruise) / max(float(spec.omega_max), 0.15)))
        r_eff = r_avoid_min + (r_eff - r_avoid_min) * urg_relax

    d_xy = max(0.0, float(dist_xy))
    he_abs = abs(float(heading_error))
    w_abs = abs(w_out)

    arrive_ramp = _smoothstep(0.55 * spec.reach_xy, 1.45 * spec.reach_xy, d_xy)
    turn_demand = max(
        _smoothstep(0.24, 0.58, he_abs),
        _smoothstep(0.12 * spec.omega_max, 0.34 * spec.omega_max, w_abs),
    )
    clear_turn_gate = _smoothstep(1.55, 2.35, float(min_sep_ratio)) if math.isfinite(float(min_sep_ratio)) else 1.0

    # 动量门控 + 距离门控 + 偏航跟踪健康度门控：仅在远距高速顺畅过弯时兜底动量，绝不在近点/低速/偏航滞后时强推油门
    momentum_gate = _smoothstep(0.30 * spec.v_cruise, 0.68 * spec.v_cruise, max(0.0, float(actual_speed_xy)))
    dist_gate = _smoothstep(3.2 * r_eff, 6.5 * r_eff, d_xy)
    yaw_health_gate = 1.0
    if (
        actual_omega is not None
        and math.isfinite(float(actual_omega))
        and he_abs > 0.70
        and w_abs > 0.20 * spec.omega_max
        and float(actual_speed_xy) > 0.35 * spec.v_cruise
        and d_xy < 1.8 * spec.l_ref
    ):
        signed_track = (math.copysign(1.0, w_out) * float(actual_omega)) / max(w_abs, 1e-3)
        yaw_health_gate = _smoothstep(0.18, 0.55, signed_track)

    active_turn = arrive_ramp * turn_demand * clear_turn_gate * momentum_gate * dist_gate * yaw_health_gate

    if active_turn > 1e-3:
        v_turn_floor = float(spec.turn_speed_floor_ratio) * float(spec.v_cruise) * active_turn
        if v_out < v_turn_floor:
            v_out = min(float(spec.v_max), v_turn_floor)

    # 曲率上限 |omega_z| <= v_ref / r_eff；全向机架近点大航向差收口时平滑放开转向角速度上限防绕圈
    omni_dock_relax = (
        (1.0 - _smoothstep(1.6 * r_eff, 3.8 * r_eff, d_xy)) * _smoothstep(0.65, 1.25, he_abs)
        if not spec.is_forward_only
        else 0.0
    )
    if d_xy > 0.50 * float(spec.reach_xy) and w_abs > 1e-4:
        v_ref = max(abs(v_out), 0.55 * max(0.0, float(actual_speed_xy)), 0.18 * float(spec.v_cruise))
        w_kin_cap = min(float(spec.omega_max), v_ref / max(r_eff, 0.25))
        # 若实测偏航角速度显著低于目标物理曲率上限（如偏航执行退化或逆风阻尼），动态放宽指令上限以补偿实际曲率，同时实测曲率绝不突破 r_eff
        w_deficit_boost = 0.0
        if actual_omega is not None and math.isfinite(float(actual_omega)) and he_abs > 0.60 and float(actual_speed_xy) > 0.30 * spec.v_cruise:
            signed_w_act = math.copysign(1.0, w_out) * float(actual_omega)
            if signed_w_act < 0.78 * w_kin_cap:
                w_deficit_boost = max(0.0, min(1.0, (0.85 * w_kin_cap - max(0.0, signed_w_act)) / max(0.85 * w_kin_cap, 1e-3)))
        w_eff_cap = min(float(spec.omega_max), w_kin_cap * (1.0 + 1.65 * w_deficit_boost))
        w_cap = w_eff_cap + (float(spec.omega_max) - w_eff_cap) * omni_dock_relax
        if w_abs > w_cap:
            w_out = math.copysign(w_cap, w_out)

    return float(np.clip(v_out, spec.v_min, spec.v_max)), float(np.clip(w_out, -spec.omega_max, spec.omega_max)), r_eff


@dataclass
class NeighborState3D:
    """邻机 3D 状态（ENU 世界坐标 + 异构安全包络）。"""
    agent_id: str
    x: float
    y: float
    z: float
    yaw: float
    vx: float
    vy: float
    vz: float
    vehicle_type: str = ''
    radius_xy: float = 0.0
    radius_z: float = 0.0


class OnlineWindEstimator3D:
    """无硬件空速计的机载在线三维风场估计器（训练端 env_3d 与机载推理端严格同构）。

    物理原理：
      1. 飞艇/浮空器无侧向推力器（Fy=0），机体系横向地速剥离转弯离心侧滑后的残差
         `w_lat_meas = v_lat_gnd - v_air_lat_model` 是高置信度的实时侧风测量；
      2. 前向地速与一阶惯性期望空速的残差 `w_fwd_meas = v_fwd_gnd - v_air_fwd_model`
         提供顺/逆风观测（配温和滤波增益，兼顾底层速度闭环与大惯性响应）；
      3. 在世界 ENU 坐标系下维护风矢量 `(wx, wy, wz)`：当航向变化时，不同航向下的高置信度
         侧风投影自动合成为完整的二维风速与风向；同时过滤急转弯瞬态侧滑干扰。
    """

    def __init__(
        self,
        spec: VehicleSpec,
        *,
        tau_lat: float = 0.75,
        tau_fwd: float = 1.60,
        tau_z: float = 1.80,
    ):
        self.spec = spec
        self.tau_lat = max(0.15, float(tau_lat))
        self.tau_fwd = max(0.25, float(tau_fwd))
        self.tau_z = max(0.25, float(tau_z))
        self.v_air_fwd: float = 0.0
        self.v_air_lat: float = 0.0
        self.v_air_z: float = 0.0
        self.wx: float = 0.0
        self.wy: float = 0.0
        self.wz: float = 0.0
        self._initialized: bool = False

    def reset(
        self,
        wx: float = 0.0,
        wy: float = 0.0,
        wz: float = 0.0,
        *,
        v_air_fwd: float = 0.0,
        v_air_lat: float = 0.0,
        v_air_z: float = 0.0,
    ) -> None:
        self.wx = float(wx)
        self.wy = float(wy)
        self.wz = float(wz)
        self.v_air_fwd = float(v_air_fwd)
        self.v_air_lat = float(v_air_lat)
        self.v_air_z = float(v_air_z)
        self._initialized = False

    @property
    def wind_world(self) -> Tuple[float, float, float]:
        return (self.wx, self.wy, self.wz)

    def wind_body(self, yaw: float) -> Tuple[float, float, float]:
        cy = math.cos(yaw)
        sy = math.sin(yaw)
        w_fwd = self.wx * cy + self.wy * sy
        w_lat = -self.wx * sy + self.wy * cy
        return (w_fwd, w_lat, self.wz)

    def update(
        self,
        *,
        dt: float,
        yaw: float,
        vel_world: Tuple[float, float, float],
        omega: float,
        cmd_v_fwd: float,
        cmd_vz: float,
        active: bool = True,
        measured_airspeed: Optional[float] = None,
    ) -> Tuple[float, float, float]:
        dt_clamped = max(1e-3, min(0.5, float(dt)))
        vx, vy, vz = float(vel_world[0]), float(vel_world[1]), float(vel_world[2])
        cy = math.cos(yaw)
        sy = math.sin(yaw)
        v_fwd_gnd = vx * cy + vy * sy
        v_lat_gnd = -vx * sy + vy * cy

        has_airspeed_sensor = (
            measured_airspeed is not None
            and math.isfinite(float(measured_airspeed))
            and -30.0 <= float(measured_airspeed) <= 45.0
        )

        if not active and not has_airspeed_sensor:
            decay = math.exp(-dt_clamped / 3.0)
            self.wx *= decay
            self.wy *= decay
            self.wz *= decay
            self.v_air_fwd = max(0.0, v_fwd_gnd) if self.spec.is_forward_only else v_fwd_gnd
            self.v_air_lat = 0.0
            self.v_air_z = vz
            return self.wind_world

        v_cmd = float(np.clip(cmd_v_fwd, self.spec.v_min, self.spec.v_max))
        vz_cmd = float(np.clip(cmd_vz, -self.spec.vz_max, self.spec.vz_max))

        if not self._initialized:
            if has_airspeed_sensor:
                self.v_air_fwd = float(np.clip(float(measured_airspeed), -2.0 * self.spec.v_max, 2.0 * self.spec.v_max))
            else:
                # 首帧以前向指令与地速折中初始化空速状态，避免冷启动瞬间产生虚假大风尖峰
                self.v_air_fwd = float(np.clip(0.5 * v_cmd + 0.5 * v_fwd_gnd, self.spec.v_min, self.spec.v_max))
            self.v_air_lat = 0.0
            self.v_air_z = vz_cmd
            self._initialized = True

        # 一阶空速惯性预测模型；若配备头部空速计，则直接以实测带符号真真空速 (TAS) 替代指令预测，彻底消除加速滞后与正反馈偏差
        if has_airspeed_sensor:
            self.v_air_fwd = float(np.clip(float(measured_airspeed), -2.0 * self.spec.v_max, 2.0 * self.spec.v_max))
        else:
            tau_v_eff = (
                1.8 * self.spec.tau_v
                if (self.spec.vehicle_type == 'bionic_airship' and v_cmd < self.v_air_fwd)
                else self.spec.tau_v
            )
            alpha_v = 1.0 - math.exp(-dt_clamped / max(tau_v_eff, 0.08))
            self.v_air_fwd += alpha_v * (v_cmd - self.v_air_fwd)
        alpha_sway = 1.0 - math.exp(-dt_clamped / max(self.spec.tau_sway, 0.10))
        alpha_vz = 1.0 - math.exp(-dt_clamped / max(self.spec.tau_vz, 0.08))

        sway_target = -float(self.spec.sway_coupling) * self.v_air_fwd * float(omega)
        sway_cap = 0.75 * float(self.spec.v_max)
        sway_target = float(np.clip(sway_target, -sway_cap, sway_cap))
        self.v_air_lat += alpha_sway * (sway_target - self.v_air_lat)
        self.v_air_z += alpha_vz * (vz_cmd - self.v_air_z)

        # 机体系瞬时风速测量残差
        w_fwd_meas = v_fwd_gnd - self.v_air_fwd
        w_lat_meas = v_lat_gnd - self.v_air_lat
        w_z_meas = vz - self.v_air_z

        # 将当前世界系风估计投影到机体系，按轴向差异化置信度更新创新量
        w_fwd_est = self.wx * cy + self.wy * sy
        w_lat_est = -self.wx * sy + self.wy * cy

        # 急转弯时适当降低瞬时残差更新速率，防止未建模瞬态侧滑污染风估计
        omega_ratio = abs(float(omega)) / max(float(self.spec.omega_max), 0.2)
        turn_trust = max(0.25, 1.0 - 0.65 * min(1.0, omega_ratio))

        # 有硬件空速计时，主要依靠高置信度的前向空速残差 (v_fwd_gnd - TAS) 沿机身前向轴更新世界风矢量；
        # 同时对横向分量保留极慢时间常数 (10.0s) 弱更新：既不会在短时侧风过弯时把已测准的风速抹零，
        # 又能避免在地面锚泊/稳态迎风悬停时把旋转阶段残留的虚假横向分量永久锁死导致风向偏 40°+。
        if has_airspeed_sensor:
            k_lat = (1.0 - math.exp(-dt_clamped / 10.0)) * turn_trust
            k_fwd = 1.0 - math.exp(-dt_clamped / 0.55)
        else:
            k_lat = (1.0 - math.exp(-dt_clamped / self.tau_lat)) * turn_trust
            k_fwd = (1.0 - math.exp(-dt_clamped / self.tau_fwd)) * turn_trust
        k_z = 1.0 - math.exp(-dt_clamped / self.tau_z)

        dw_fwd = k_fwd * (w_fwd_meas - w_fwd_est)
        dw_lat = k_lat * (w_lat_meas - w_lat_est)

        self.wx += dw_fwd * cy - dw_lat * sy
        self.wy += dw_fwd * sy + dw_lat * cy
        self.wz += k_z * (w_z_meas - self.wz)

        # 物理风速幅值安全限幅
        w_xy_cap = max(2.0, 0.90 * float(self.spec.v_cruise))
        w_xy_mag = math.hypot(self.wx, self.wy)
        if w_xy_mag > w_xy_cap:
            scale = w_xy_cap / w_xy_mag
            self.wx *= scale
            self.wy *= scale
        w_z_cap = max(0.5, 0.45 * float(self.spec.vz_max))
        self.wz = float(np.clip(self.wz, -w_z_cap, w_z_cap))
        return self.wind_world


def resolve_neighbor_radii(nb: NeighborState3D, fallback_spec: VehicleSpec) -> Tuple[float, float]:
    """根据邻机显式安全半径或机型档案确定其 (radius_xy, radius_z)。"""
    r_xy = float(nb.radius_xy) if nb.radius_xy > 1e-3 else 0.0
    r_z = float(nb.radius_z) if nb.radius_z > 1e-3 else 0.0
    if nb.vehicle_type:
        spec = get_vehicle_spec(nb.vehicle_type)
        if r_xy <= 0.0:
            r_xy = spec.radius_xy
        if r_z <= 0.0:
            r_z = spec.radius_z
    if r_xy <= 0.0:
        r_xy = fallback_spec.radius_xy
    if r_z <= 0.0:
        r_z = fallback_spec.radius_z
    return r_xy, r_z


def compute_route_frame_3d(
    pos: Tuple[float, float, float],
    route_start: Tuple[float, float, float],
    route_goal: Tuple[float, float, float],
) -> Tuple[float, float, float, float]:
    """计算 3D 航段局部坐标：(dist_xy, dz, cte_xy, cte_z, ate_remaining) 的关键量。

    返回 (dist_xy, cte_xy, cte_z, ate_remaining):
      - cte_xy > 0 表示自机偏在航段左侧 (ENU)
      - cte_z  > 0 表示自机高于航段连线对应高度
    """
    sx, sy, sz = route_start
    gx, gy, gz = route_goal
    px, py, pz = pos

    seg_dx = gx - sx
    seg_dy = gy - sy
    seg_dz = gz - sz
    seg_len_xy = math.hypot(seg_dx, seg_dy)
    dist_xy = math.hypot(gx - px, gy - py)

    if seg_len_xy < 1e-3:
        return dist_xy, 0.0, pz - gz, dist_xy

    ux = seg_dx / seg_len_xy
    uy = seg_dy / seg_len_xy
    rx = px - sx
    ry = py - sy
    along = rx * ux + ry * uy
    # ENU 左手法向 (-uy, ux)
    cte_xy = -rx * uy + ry * ux
    ate_remaining = seg_len_xy - along
    frac = max(0.0, min(1.0, along / seg_len_xy))
    ref_z = sz + frac * seg_dz
    cte_z = pz - ref_z
    return dist_xy, cte_xy, cte_z, ate_remaining


def _smoothstep(edge0: float, edge1: float, x: float) -> float:
    """C1 光滑阶跃，用于过滤伴飞/远离弱相对运动噪声（对齐 usv_rl a26+ smoothstep）。"""
    if edge1 <= edge0:
        return 1.0 if x >= edge1 else 0.0
    t = max(0.0, min(1.0, (x - edge0) / (edge1 - edge0)))
    return t * t * (3.0 - 2.0 * t)


def compute_virtual_lookahead_3d(
    pos: Tuple[float, float, float],
    route_start: Tuple[float, float, float],
    route_goal: Tuple[float, float, float],
    l_ref: float,
) -> Tuple[Tuple[float, float, float], float, float, float, float]:
    """计算 3D 弦向滑动前瞻虚拟目标点与航段误差 (对齐 usv_rl 长航段虚拟子目标机制)。

    当真实航段很长（例如 58m 五角星长边）时，若直接用远端点算 heading_error，
    4.3m 横向偏移仅产生 4.4° 航向角，策略无法像训练短航段那样紧贴真弦线收敛。
    沿真实规划弦线 `route_start -> route_goal` 取投影点前方 `L_virt = 0.85 * l_ref`
    处的虚拟锚点计算航向与垂向目标，既保证超长航段分布内一致，又消除切点跳变。

    返回: `(virt_goal_3d, true_dist_xy, cte_xy, cte_z, ate_remaining)`
    """
    sx, sy, sz = float(route_start[0]), float(route_start[1]), float(route_start[2])
    gx, gy, gz = float(route_goal[0]), float(route_goal[1]), float(route_goal[2])
    px, py, pz = float(pos[0]), float(pos[1]), float(pos[2])

    seg_dx = gx - sx
    seg_dy = gy - sy
    seg_dz = gz - sz
    seg_len_xy = math.hypot(seg_dx, seg_dy)
    true_dist_xy = math.hypot(gx - px, gy - py)

    if seg_len_xy < 1e-3:
        return (gx, gy, gz), true_dist_xy, 0.0, pz - gz, true_dist_xy

    ux = seg_dx / seg_len_xy
    uy = seg_dy / seg_len_xy
    rx = px - sx
    ry = py - sy
    along = rx * ux + ry * uy
    cte_xy = -rx * uy + ry * ux
    ate_remaining = seg_len_xy - along

    frac_now = max(0.0, min(1.0, along / seg_len_xy))
    ref_z = sz + frac_now * seg_dz
    cte_z = pz - ref_z

    # 滑动虚拟子目标前瞻距离：随横向偏航自动收紧以提供平滑纠偏攻角，末端自然收敛到真实航点
    base_lookahead = max(2.5, 0.85 * float(l_ref))
    cte_ratio = min(1.5, abs(cte_xy) / max(0.35 * float(l_ref), 1.0))
    eff_lookahead = base_lookahead / (1.0 + 0.45 * cte_ratio)
    s_target = min(seg_len_xy, max(0.0, along) + eff_lookahead)
    frac_target = s_target / seg_len_xy
    vx_g = sx + s_target * ux
    vy_g = sy + s_target * uy
    vz_g = sz + frac_target * seg_dz
    return (vx_g, vy_g, vz_g), true_dist_xy, cte_xy, cte_z, ate_remaining


def compute_layer_priority_sign(
    *,
    ego_id: str,
    nb_id: str,
    ego_pos: Tuple[float, float, float],
    nb_pos: Tuple[float, float, float],
    r_z_sum: float,
    ego_vz: float = 0.0,
    nb_vz: float = 0.0,
    tcpa_xy: float = 0.0,
) -> float:
    """计算双机错层反对称极性 `z_dir ∈ {-1.0, +1.0}`（`+1` 上攀，`-1` 下潜）。

    规则：
      1. 综合当前高度差与短期会遇垂向趋势 `eff_rel_z = (nb.z - ego.z) + (nb_vz - ego_vz) * clip(tcpa_xy, 0, 2.2)`。
         若 `|eff_rel_z| > 0.30 * r_z_sum`，顺势远离邻机，绝不在已分层或斜坡升降时反穿回同一平面！
      2. 若两机近乎共面（`|eff_rel_z| <= 0.30 * r_z_sum`），优先使用确定性 ID 全序
         (`ego_id < nb_id` -> `+1` 上攀，反之 `-1` 下潜)；若 ID 缺失或相同，退化为世界坐标字典序。
      保证对任意双机 `(A, B)` 严格满足 `sign(A, B) == -sign(B, A)`，彻底消灭共面同爬碰撞！
    """
    t_lead = max(0.0, min(float(tcpa_xy), 2.2))
    rel_z = (float(nb_pos[2]) - float(ego_pos[2])) + (float(nb_vz) - float(ego_vz)) * t_lead
    if abs(rel_z) > 0.30 * max(float(r_z_sum), 0.5):
        return -1.0 if rel_z > 0.0 else 1.0
    eid = str(ego_id or '').strip()
    nid = str(nb_id or '').strip()
    if eid and nid and eid != nid:
        return 1.0 if eid < nid else -1.0
    if abs(float(ego_pos[0]) - float(nb_pos[0])) > 1e-3:
        return 1.0 if float(ego_pos[0]) < float(nb_pos[0]) else -1.0
    if abs(float(ego_pos[1]) - float(nb_pos[1])) > 1e-3:
        return 1.0 if float(ego_pos[1]) < float(nb_pos[1]) else -1.0
    return 1.0 if float(ego_pos[2]) >= float(nb_pos[2]) else -1.0


def build_hetero_3d_observation(
    *,
    spec: VehicleSpec,
    pos: Tuple[float, float, float],
    yaw: float,
    vel_world: Tuple[float, float, float],
    omega: float,
    route_start: Tuple[float, float, float],
    route_goal: Tuple[float, float, float],
    prev_cmd: Sequence[float],
    neighbors: Sequence[NeighborState3D],
    max_neighbors: int = 6,
    ego_id: str = '',
    roll_trigger_cue: float = 0.0,
    wind_est_world: Optional[Tuple[float, float, float]] = None,
    include_wind: bool = False,
) -> np.ndarray:
    """构建固定布局的 3D 异构观测向量 [ego_dim + max_neighbors * NEIGHBOR_DIM_3D]。

    当 `include_wind=False`（默认）时，`ego_dim = EGO_DIM_3D (16)`，完全向后兼容既有模型；
    当 `include_wind=True` 时，`ego_dim = EGO_DIM_3D_WITH_WIND (19)`，在 ego 末尾追加
    机体系三维风速估计 `[w_fwd/v_ref, w_lat/v_ref, w_z/vz_ref]`。
    """
    px, py, pz = float(pos[0]), float(pos[1]), float(pos[2])
    vx, vy, vz = float(vel_world[0]), float(vel_world[1]), float(vel_world[2])

    cos_y = math.cos(yaw)
    sin_y = math.sin(yaw)
    v_fwd = vx * cos_y + vy * sin_y
    v_lat = -vx * sin_y + vy * cos_y

    (vgx, vgy, vgz), dist_xy, cte_xy, cte_z, ate_rem = compute_virtual_lookahead_3d(
        pos, route_start, route_goal, spec.l_ref
    )
    dx_v = vgx - px
    dy_v = vgy - py
    dz_v = vgz - pz
    dist_v_xy = math.hypot(dx_v, dy_v)
    heading_error = wrap_angle(math.atan2(dy_v, dx_v) - yaw) if dist_v_xy > 1e-3 else 0.0

    v_ref = max(spec.v_max, 0.5)
    vz_ref = max(spec.vz_max, 0.5)
    w_ref = max(spec.omega_max, 0.2)

    # 计算每个邻机的 3D 相对特征并按椭球安全裕度排序（最危险的优先）
    scored_neighbors: list[Tuple[float, np.ndarray]] = []
    min_sep_ratio = 4.0

    for nb in neighbors:
        r_nb_xy, r_nb_z = resolve_neighbor_radii(nb, spec)
        r_xy_sum = max(spec.radius_xy + r_nb_xy, 0.5)
        r_z_sum = max(spec.radius_z + r_nb_z, 0.5)

        rel_x_w = float(nb.x) - px
        rel_y_w = float(nb.y) - py
        rel_z = float(nb.z) - pz
        # 静态悬停/停泊防抖：过滤邻机定位/姿态微抖噪声（对齐 usv_rl _STATIC_NEIGHBOR_SPEED_MPS）
        nb_speed_xy = math.hypot(float(nb.vx), float(nb.vy))
        nb_vx_clean = 0.0 if nb_speed_xy < 0.06 * spec.v_cruise else float(nb.vx)
        nb_vy_clean = 0.0 if nb_speed_xy < 0.06 * spec.v_cruise else float(nb.vy)
        nb_vz_clean = 0.0 if abs(float(nb.vz)) < 0.05 else float(nb.vz)

        rel_vx_w = nb_vx_clean - vx
        rel_vy_w = nb_vy_clean - vy
        rel_vz = nb_vz_clean - vz

        # 旋转到自机 FLU 机体坐标系
        rel_x_b = rel_x_w * cos_y + rel_y_w * sin_y
        rel_y_b = -rel_x_w * sin_y + rel_y_w * cos_y
        rel_vx_b = rel_vx_w * cos_y + rel_vy_w * sin_y
        rel_vy_b = -rel_vx_w * sin_y + rel_vy_w * cos_y

        dist_xy_nb = math.hypot(rel_x_w, rel_y_w)
        dist_3d = math.sqrt(rel_x_w * rel_x_w + rel_y_w * rel_y_w + rel_z * rel_z)

        # 异构自适应感知范围：大载具（如飞艇）按包络半径自动放大感知尺度
        eff_detect_xy = max(spec.detect_xy, 2.8 * r_xy_sum)
        eff_detect_z = max(spec.detect_z, 2.8 * r_z_sum)
        if dist_xy_nb > eff_detect_xy * 1.5 and abs(rel_z) > eff_detect_z * 1.5:
            continue

        # 3D 椭球归一化安全裕度（<=1 表示进入安全包络）
        sep_ratio = math.sqrt((dist_xy_nb / r_xy_sum) ** 2 + (rel_z / r_z_sum) ** 2)
        if sep_ratio < min_sep_ratio:
            min_sep_ratio = sep_ratio

        # 3D TCPA & 椭球 DCPA —— 时间前瞻尺度按机架 layer_engage_s 自适应归一化（例如 28m 巨艇需要 45s 前瞻，不能卡死在 15s！）
        t_horizon_obs = max(15.0, 2.5 * float(spec.layer_engage_s))
        rel_v_sq = rel_vx_w * rel_vx_w + rel_vy_w * rel_vy_w + rel_vz * rel_vz
        dot_pv = rel_x_w * rel_vx_w + rel_y_w * rel_vy_w + rel_z * rel_vz
        closing_rate = -dot_pv / max(dist_3d, 1e-3)
        close_gate = _smoothstep(0.02 * spec.v_cruise, 0.18 * spec.v_cruise, closing_rate)
        if rel_v_sq > 1e-6 and close_gate > 1e-4:
            raw_tcpa = max(0.0, min(t_horizon_obs, -dot_pv / rel_v_sq))
            tcpa = close_gate * raw_tcpa
        else:
            tcpa = 0.0
        cpa_x = rel_x_w + rel_vx_w * tcpa
        cpa_y = rel_y_w + rel_vy_w * tcpa
        cpa_z = rel_z + rel_vz * tcpa
        dcpa_ellip = math.sqrt(
            (math.hypot(cpa_x, cpa_y) / r_xy_sum) ** 2 + (cpa_z / r_z_sum) ** 2
        )

        # 反对称错层极性特征 (+1 上攀 / -1 下潜)，前瞻覆盖全错层窗口并随水平净空平滑归零
        z_dir = compute_layer_priority_sign(
            ego_id=ego_id,
            nb_id=nb.agent_id,
            ego_pos=(px, py, pz),
            nb_pos=(float(nb.x), float(nb.y), float(nb.z)),
            r_z_sum=r_z_sum,
            ego_vz=vz,
            nb_vz=nb_vz_clean,
            tcpa_xy=tcpa,
        )
        xy_engage = max(
            _smoothstep(4.2 * r_xy_sum, 1.55 * r_xy_sum, dist_xy_nb),
            close_gate * _smoothstep(2.6 * r_xy_sum, 1.35 * r_xy_sum, math.hypot(cpa_x, cpa_y)),
        )
        z_need = _smoothstep(spec.layer_clear_ratio + 0.40, 0.80, abs(rel_z) / r_z_sum)
        layer_cue = z_dir * max(0.22, xy_engage * z_need) if spec.is_3d else 0.0

        feat = np.array([
            max(-2.0, min(2.0, rel_x_b / eff_detect_xy)),
            max(-2.0, min(2.0, rel_y_b / eff_detect_xy)),
            max(-2.0, min(2.0, rel_z / eff_detect_z)),
            max(-2.5, min(2.5, rel_vx_b / v_ref)),
            max(-2.5, min(2.5, rel_vy_b / v_ref)),
            max(-2.5, min(2.5, rel_vz / vz_ref)),
            max(1e-3, min(3.0, dist_3d / eff_detect_xy)),  # >0 作为有效 mask
            min(4.0, dist_xy_nb / r_xy_sum),
            float(max(-1.0, min(1.0, layer_cue))),         # 反对称上下错层意图信号 (+上攀 / -下潜)
            tcpa / t_horizon_obs,
            min(4.0, dcpa_ellip),
            max(-2.0, min(2.0, closing_rate / v_ref)),
        ], dtype=np.float32)

        # 按紧急度排序（当前包络裕度与预测 DCPA 综合）
        risk_key = min(sep_ratio, dcpa_ellip + 0.15 * (tcpa / 15.0))
        scored_neighbors.append((risk_key, feat))

    scored_neighbors.sort(key=lambda item: item[0])

    # Causal-clean 状态特征（对齐 usv_rl a30-a32 铁律：严禁回灌 prev_cmd！）：
    # - 槽位 [11]: 下潜净空比 z_floor_headroom = (pz - z_floor) / (2 * radius_z) ∈ [0, 3]，
    #   直接告知策略当前是否有高度余量下潜错层，若趋近 0 则必须改走上攀或无人船式水平绕行！
    # - 槽位 [12]: 归一化错层收益偏好比 radius_xy / radius_z（扁平流线海豚/巨艇错层收益远高于球体）
    # - 槽位 [13]: 路径程序触发的横滚翻滚一周状态信号 roll_trigger_cue ∈ [-2.0, +2.0]（奇函数对称）：
    #   0.0 表示常规巡航/过弯；±0.50 表示触发候选态（尚未起滚，RL 自主判定是否无干扰可起滚，有干扰则放弃）；
    #   |cue| ∈ [0.65, 1.60] 表示已起滚不可中止锁定态（随剩余圈数进度平滑回落，满 360° 归零）。
    _ = prev_cmd
    z_floor_headroom = (
        max(0.0, min(3.0, (pz - spec.z_floor) / max(2.0 * spec.radius_z, 0.5)))
        if spec.is_3d else 0.0
    )
    aspect_xy_z = (
        max(0.0, min(3.0, (spec.radius_xy / max(spec.radius_z, 0.25)) / 2.0))
        if spec.is_3d else 0.0
    )
    eff_roll_cue = (
        float(max(-2.0, min(2.0, roll_trigger_cue)))
        if spec.supports_6dof_bank_roll else 0.0
    )
    ego_vals = [
        min(4.0, dist_xy / spec.l_ref),
        max(-3.0, min(3.0, dz_v / spec.z_ref)),
        math.cos(heading_error),
        math.sin(heading_error),
        max(-2.0, min(2.0, cte_xy / spec.l_ref)),
        max(-2.0, min(2.0, cte_z / spec.z_ref)),
        max(-1.0, min(4.0, ate_rem / spec.l_ref)),
        max(-2.0, min(2.0, v_fwd / v_ref)),
        max(-2.0, min(2.0, v_lat / v_ref)),
        max(-2.0, min(2.0, vz / vz_ref)),
        max(-2.0, min(2.0, omega / w_ref)),
        float(z_floor_headroom),
        float(aspect_xy_z),
        eff_roll_cue,
        min(4.0, min_sep_ratio),
        1.0 if spec.is_forward_only else 0.0,
    ]
    if include_wind:
        wx_e, wy_e, wz_e = (0.0, 0.0, 0.0) if wind_est_world is None else (
            float(wind_est_world[0]), float(wind_est_world[1]), float(wind_est_world[2])
        )
        w_fwd_b = wx_e * cos_y + wy_e * sin_y
        w_lat_b = -wx_e * sin_y + wy_e * cos_y
        ego_vals.extend([
            max(-1.5, min(1.5, w_fwd_b / v_ref)),
            max(-1.5, min(1.5, w_lat_b / v_ref)),
            max(-1.5, min(1.5, wz_e / vz_ref)),
        ])
    ego = np.array(ego_vals, dtype=np.float32)

    nb_block = np.zeros((max_neighbors, NEIGHBOR_DIM_3D), dtype=np.float32)
    for idx, (_, feat) in enumerate(scored_neighbors[:max_neighbors]):
        nb_block[idx] = feat

    return np.concatenate([ego, nb_block.reshape(-1)], axis=0).astype(np.float32)


def encode_roll_trigger_cue(
    *,
    roll_target_rad: float,
    roll_accum_rad: float,
    roll_started: bool,
    roll_done: bool,
) -> float:
    """统一编码仿生海豚 360° 翻滚观测信号 `ego[13]`（训练与机载推理严格同构）。"""
    if roll_done or abs(float(roll_target_rad)) < 1e-3:
        return 0.0
    if not roll_started:
        return math.copysign(ROLL_CUE_CANDIDATE_MAG, float(roll_target_rad))
    rem = float(roll_target_rad) - float(roll_accum_rad)
    if (roll_target_rad > 0.0 and rem <= 0.06) or (roll_target_rad < 0.0 and rem >= -0.06):
        return 0.0
    prog_rem = min(1.0, max(0.0, abs(rem) / (math.pi / 3.0)))
    mag = ROLL_CUE_COMMITTED_MIN + (ROLL_CUE_COMMITTED_MAX - ROLL_CUE_COMMITTED_MIN) * prog_rem
    return math.copysign(mag, float(roll_target_rad))


def is_roll_corridor_clear_3d(
    *,
    spec: VehicleSpec,
    pos: Tuple[float, float, float],
    yaw: float,
    vel_world: Tuple[float, float, float],
    route_goal: Tuple[float, float, float],
    neighbors: Sequence[NeighborState3D],
    roll_horizon_s: float = 4.6,
) -> bool:
    """判定从当前位置起执行完整 360° 翻滚一周 (`~3.5~4.6s`) 的三维前飞走廊是否完全无干扰。

    判定准则（任一不满足即视为存在干扰，必须在起滚前主动放弃本航段翻滚）：
      1. 地板净空安全：`pz >= z_floor_eff + 0.65 * radius_z`，防止翻滚姿态微耦合擦碰安全底高；
      2. 瞬时安全距离：当前与任意邻机/障碍的 3D 椭球包络裕度 `sep_now >= 2.25`；
      3. 全程预测走廊净空：在整个翻滚持续窗口 `t ∈ [0, roll_horizon_s]` 内，沿前向翻滚轨迹与所有邻机外推轨迹的
         闭式最小 3D 椭球裕度 `min_sep_roll >= 2.05`，且扩展恢复期 `t ∈ [0, roll_horizon_s + 2.0]` 内 `>= 1.75`。
    """
    px, py, pz = float(pos[0]), float(pos[1]), float(pos[2])
    vx, vy, vz = float(vel_world[0]), float(vel_world[1]), float(vel_world[2])
    gz = float(route_goal[2])

    if spec.is_3d:
        z_floor_eff = min(float(spec.z_floor), max(0.35, gz - 0.15))
        if pz < z_floor_eff + 0.65 * float(spec.radius_z):
            return False
        if abs(vz) > 0.78 * max(float(spec.vz_max), 0.2):
            return False

    spd_xy = math.hypot(vx, vy)
    v_roll = max(spd_xy, 0.85 * float(spec.v_cruise))
    if spd_xy > 0.20:
        evx = 0.65 * vx + 0.35 * v_roll * math.cos(yaw)
        evy = 0.65 * vy + 0.35 * v_roll * math.sin(yaw)
    else:
        evx = v_roll * math.cos(yaw)
        evy = v_roll * math.sin(yaw)
    evz = 0.45 * vz

    t_roll = max(2.5, float(roll_horizon_s))
    t_ext = t_roll + 2.0

    for nb in neighbors:
        r_nb_xy, r_nb_z = resolve_neighbor_radii(nb, spec)
        r_xy_sum = max(float(spec.radius_xy) + r_nb_xy, 0.5)
        r_z_sum = max(float(spec.radius_z) + r_nb_z, 0.5)

        rx = float(nb.x) - px
        ry = float(nb.y) - py
        rz = float(nb.z) - pz
        nb_spd_xy = math.hypot(float(nb.vx), float(nb.vy))
        nvx = 0.0 if nb_spd_xy < 0.06 * float(spec.v_cruise) else float(nb.vx)
        nvy = 0.0 if nb_spd_xy < 0.06 * float(spec.v_cruise) else float(nb.vy)
        nvz = 0.0 if abs(float(nb.vz)) < 0.05 else float(nb.vz)

        ux, uy, uz = rx / r_xy_sum, ry / r_xy_sum, rz / r_z_sum
        sep_now = math.sqrt(ux * ux + uy * uy + uz * uz)
        if sep_now < 2.25:
            return False

        dux = (nvx - evx) / r_xy_sum
        duy = (nvy - evy) / r_xy_sum
        duz = (nvz - evz) / r_z_sum
        du2 = dux * dux + duy * duy + duz * duz
        dot_u = ux * dux + uy * duy + uz * duz

        if du2 > 1e-6:
            t_star_roll = max(0.0, min(t_roll, -dot_u / du2))
            cx, cy, cz = ux + dux * t_star_roll, uy + duy * t_star_roll, uz + duz * t_star_roll
            if math.sqrt(cx * cx + cy * cy + cz * cz) < 2.05:
                return False

            t_star_ext = max(0.0, min(t_ext, -dot_u / du2))
            ex, ey, ez = ux + dux * t_star_ext, uy + duy * t_star_ext, uz + duz * t_star_ext
            if math.sqrt(ex * ex + ey * ey + ez * ez) < 1.75:
                return False

    return True


class NeighborAttentionEncoder3D(nn.Module):
    """3D 变长邻机多头自注意力编码器（Ego -> Neighbors）。"""

    def __init__(
        self,
        ego_dim: int = EGO_DIM_3D,
        neighbor_dim: int = NEIGHBOR_DIM_3D,
        embed_dim: int = 48,
        num_heads: int = 2,
    ):
        super().__init__()
        if embed_dim % num_heads != 0:
            raise ValueError(f'embed_dim ({embed_dim}) must be divisible by num_heads ({num_heads})')
        self.ego_dim = ego_dim
        self.neighbor_dim = neighbor_dim
        self.embed_dim = embed_dim
        self.num_heads = num_heads
        self.head_dim = embed_dim // num_heads

        self.query_proj = nn.Linear(ego_dim, embed_dim)
        self.key_proj = nn.Linear(neighbor_dim, embed_dim)
        self.value_proj = nn.Linear(neighbor_dim, embed_dim)
        self.output_proj = nn.Linear(embed_dim, embed_dim)
        self._scale = math.sqrt(self.head_dim)

    def forward(
        self,
        ego: torch.Tensor,
        neighbors: torch.Tensor,
        neighbor_mask: torch.Tensor,
    ) -> torch.Tensor:
        bsz, n_nb, _ = neighbors.shape
        h = self.num_heads
        d = self.head_dim

        q = self.query_proj(ego).view(bsz, 1, h, d).transpose(1, 2)
        k = self.key_proj(neighbors).view(bsz, n_nb, h, d).transpose(1, 2)
        v = self.value_proj(neighbors).view(bsz, n_nb, h, d).transpose(1, 2)

        scores = torch.matmul(q, k.transpose(-2, -1)) / self._scale
        scores = scores.masked_fill((~neighbor_mask).unsqueeze(1).unsqueeze(2), -1e9)
        weights = torch.softmax(scores, dim=-1)

        no_nb = ~neighbor_mask.any(dim=-1)
        if no_nb.any():
            weights = weights * (~no_nb).float().view(bsz, 1, 1, 1)

        attended = torch.matmul(weights, v).transpose(1, 2).contiguous().view(bsz, self.embed_dim)
        return self.output_proj(attended)


class Hetero3DAttentionActor(nn.Module):
    """3D 异构集群端到端纯 RL 策略网络：
    - 标准 3D 机型（飞艇/飞行球）输出 3D 动作 `[v_fwd, vz, omega_z]`；
    - 仿生海豚输出 6D 动作 `[v_fwd, vz, omega_z, bank_roll, pitch_up, roll_rate_cmd]`。
    """

    def __init__(
        self,
        max_neighbors: int = 6,
        hidden_sizes: Tuple[int, ...] = (128, 128),
        embed_dim: int = 48,
        num_heads: int = 2,
        action_low: Sequence[float] = (0.0, -0.8, -1.0),
        action_high: Sequence[float] = (1.5, 0.8, 1.0),
        ego_dim: int = EGO_DIM_3D,
    ):
        super().__init__()
        low_list = list(action_low)
        high_list = list(action_high)
        if len(low_list) != len(high_list) or len(low_list) < ACTION_DIM_3D:
            raise ValueError(f'Invalid action bounds length: low={len(low_list)}, high={len(high_list)}')
        self.max_neighbors = int(max_neighbors)
        self.ego_dim = int(ego_dim)
        self.neighbor_dim = NEIGHBOR_DIM_3D
        self.action_dim = len(low_list)
        self.obs_dim = self.ego_dim + self.max_neighbors * NEIGHBOR_DIM_3D

        self.neighbor_attention = NeighborAttentionEncoder3D(
            ego_dim=self.ego_dim,
            neighbor_dim=NEIGHBOR_DIM_3D,
            embed_dim=embed_dim,
            num_heads=num_heads,
        )

        layers: list[nn.Module] = []
        cur = self.ego_dim + embed_dim
        for h in hidden_sizes:
            layers.append(nn.Linear(cur, int(h)))
            layers.append(nn.Tanh())
            cur = int(h)
        layers.append(nn.Linear(cur, self.action_dim))
        self.mlp = nn.Sequential(*layers)

        low_t = torch.tensor(low_list, dtype=torch.float32)
        high_t = torch.tensor(high_list, dtype=torch.float32)
        self.register_buffer('action_low', low_t)
        self.register_buffer('action_high', high_t)

    def forward_normalized(
        self,
        obs: torch.Tensor,
        neighbor_mask: Optional[torch.Tensor] = None,
    ) -> torch.Tensor:
        """返回 [-1, 1] 归一化动作。

        注意：若传入的 obs 已做 z-score 归一化，原先值为 0 的空邻机槽位会被变为
        -obs_mean / obs_std != 0！因此必须显式传入原始未归一化观测提取的 neighbor_mask，
        并在编码前将无效邻机槽位重新清零，彻底杜绝幻觉邻机干扰单机/稀疏编队导航！
        """
        ego = obs[:, :self.ego_dim]
        nb_flat = obs[:, self.ego_dim:self.obs_dim]
        neighbors = nb_flat.view(-1, self.max_neighbors, NEIGHBOR_DIM_3D)
        if neighbor_mask is None:
            # 未归一化原始观测回退：dist_3d_norm 在 index 6，>0 表示有效邻机
            mask = neighbors[:, :, 6] > 1e-6
        else:
            mask = neighbor_mask.to(device=obs.device, dtype=torch.bool)
        neighbors = torch.where(mask.unsqueeze(-1), neighbors, torch.zeros_like(neighbors))
        attended = self.neighbor_attention(ego, neighbors, mask)
        raw = self.mlp(torch.cat([ego, attended], dim=-1))
        return torch.tanh(raw)

    def forward(
        self,
        obs: torch.Tensor,
        neighbor_mask: Optional[torch.Tensor] = None,
    ) -> torch.Tensor:
        """返回物理尺度动作 [v_fwd, vz, omega_z]。"""
        norm_act = self.forward_normalized(obs, neighbor_mask=neighbor_mask)
        center = 0.5 * (self.action_high + self.action_low)
        half = 0.5 * (self.action_high - self.action_low)
        return center + half * norm_act


class LoadedHetero3DPolicy:
    """机载推理封装：自动做观测归一化并输出物理动作 [v_fwd, vz, omega_z]。"""

    def __init__(
        self,
        actor: Hetero3DAttentionActor,
        spec: VehicleSpec,
        obs_mean: Optional[np.ndarray],
        obs_std: Optional[np.ndarray],
        device: str = 'cpu',
        checkpoint_meta: Optional[dict] = None,
    ):
        self.device = torch.device(device)
        self.actor = actor.to(self.device).eval()
        self.spec = spec
        self.ego_dim = int(actor.ego_dim)
        self.max_neighbors = actor.max_neighbors
        self.obs_dim = actor.obs_dim
        self.action_dim = actor.action_dim
        self.action_low_np = actor.action_low.detach().cpu().numpy().astype(np.float32)
        self.action_high_np = actor.action_high.detach().cpu().numpy().astype(np.float32)
        self.obs_mean = None if obs_mean is None else np.asarray(obs_mean, dtype=np.float32)
        self.obs_std = None if obs_std is None else np.maximum(np.asarray(obs_std, dtype=np.float32), 1e-3)
        self.checkpoint_meta = checkpoint_meta or {}

    @property
    def uses_wind_obs(self) -> bool:
        return self.ego_dim >= EGO_DIM_3D_WITH_WIND

    def predict(self, obs: np.ndarray) -> np.ndarray:
        raw_vec = np.asarray(obs, dtype=np.float32)
        raw_nb = raw_vec[self.ego_dim:self.obs_dim].reshape(self.max_neighbors, NEIGHBOR_DIM_3D)
        raw_mask = torch.from_numpy((raw_nb[:, 6] > 1e-6).copy()).unsqueeze(0).to(self.device)
        vec = raw_vec
        if self.obs_mean is not None and self.obs_std is not None:
            vec = np.clip((raw_vec - self.obs_mean) / self.obs_std, -6.0, 6.0)
        tensor = torch.from_numpy(vec).unsqueeze(0).to(self.device)
        with torch.no_grad():
            act = self.actor(tensor, neighbor_mask=raw_mask).squeeze(0).cpu().numpy().astype(np.float32)
        return np.clip(act, self.action_low_np, self.action_high_np)


def is_hetero_3d_checkpoint(checkpoint: object) -> bool:
    return isinstance(checkpoint, dict) and checkpoint.get('policy_format') == HETERO_3D_POLICY_FORMAT


def load_hetero_3d_policy(
    checkpoint: dict,
    device: str = 'cpu',
    vehicle_type_override: Optional[str] = None,
) -> LoadedHetero3DPolicy:
    vtype = canonical_vehicle_type(
        vehicle_type_override or str(checkpoint.get('vehicle_type', 'flying_sphere'))
    )
    spec = get_vehicle_spec(vtype)
    ego_dim = int(checkpoint.get('ego_dim', EGO_DIM_3D))
    max_neighbors = int(checkpoint.get('max_neighbors', 6))
    hidden_sizes = tuple(int(x) for x in checkpoint.get('hidden_sizes', (128, 128)))
    embed_dim = int(checkpoint.get('embed_dim', 48))
    num_heads = int(checkpoint.get('num_heads', 2))
    action_low = checkpoint.get('action_low', spec.action_low.tolist())
    action_high = checkpoint.get('action_high', spec.action_high.tolist())

    actor = Hetero3DAttentionActor(
        max_neighbors=max_neighbors,
        hidden_sizes=hidden_sizes,
        embed_dim=embed_dim,
        num_heads=num_heads,
        action_low=action_low,
        action_high=action_high,
        ego_dim=ego_dim,
    )
    actor.load_state_dict(checkpoint['state_dict'], strict=True)

    obs_mean = checkpoint.get('obs_mean')
    obs_std = checkpoint.get('obs_std')
    return LoadedHetero3DPolicy(
        actor=actor,
        spec=spec,
        obs_mean=obs_mean,
        obs_std=obs_std,
        device=device,
        checkpoint_meta=checkpoint,
    )
