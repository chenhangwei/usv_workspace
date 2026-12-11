#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
28m 仿生飞艇（bionic_airship）专属气囊压强只读监测与升降速度/变化率(加速度)耦合控制器。

系统边界与物理背景：
- 气囊压差由飞艇独立的【专用压力控制系统】自主实时控制（鼓风机与排气阀由该子系统内部驱动）。
- 本飞控/导航系统【不输出】任何阀门或风机控制指令，仅实时读取专用压力控制系统上报的囊压 ΔP
  及其变化率 d(ΔP)/dt，动态调节飞艇的爬升/下降速度上限与速度变化率（垂直加速度 dvz/dt）：
  1. 启动爬升/下降时，限制垂直加速度 dvz/dt，给专用压力控制系统的阀门/风机留出机械响应建压时间，
     消除阶跃升降导致的瞬间超压尖峰或失压塌陷；
  2. 升降过程中，若压变率 |d(ΔP)/dt| 持续偏大（说明当前升降速率已逼近专用压控系统的充/排气流量上限），
     立即收紧同向加速变化率并平滑降低目标升降速度，使升降速度自动收敛到与压控系统流量平衡的稳态值；
  3. 若触及危急高压 (防涨破气囊) 或危急低压 (防推进器支臂耷拉失效并打坏气囊)，以更快的回撤减速度
     刹停升降并在危急低压下保护推进器推力权限。

本模块仅用于 bionic_airship 机架，其他机架不启用。
"""

from __future__ import annotations

from dataclasses import dataclass
import math


# 与 common_interfaces/msg/AirshipEnvelopeStatus.msg 枚举严格一致
PRESSURE_STATE_UNKNOWN = 0
PRESSURE_STATE_NORMAL = 1
PRESSURE_STATE_WARN_LOW = 2
PRESSURE_STATE_CRIT_LOW = 3
PRESSURE_STATE_WARN_HIGH = 4
PRESSURE_STATE_CRIT_HIGH = 5
PRESSURE_STATE_SENSOR_FAULT = 6


@dataclass
class EnvelopePressureConfig:
    """飞艇只读囊压-升降速度与变化率(dvz/dt)耦合参数。"""

    target_pa: float = 800.0              # 外部恒压系统标称基准压强 (Pa)
    warn_low_pa: float = 650.0            # 低压预警阈值 (Pa)：开始收紧下降速度与下降加速度
    crit_low_pa: float = 450.0            # 危急低压阈值 (Pa)：禁止继续下降 + 限制推进器推力防支臂耷拉打坏气囊
    warn_high_pa: float = 950.0           # 高压预警阈值 (Pa)：开始收紧爬升速度与爬升加速度
    crit_high_pa: float = 1100.0          # 危急高压阈值 (Pa)：禁止继续爬升，防涨破气囊
    emergency_descend_pa: float = 1200.0  # 极限超压阈值 (Pa)：强制缓慢微降泄压
    lead_time_s: float = 2.5              # 压变率 dΔP/dt 前瞻预测时间常数 (s)
    rate_comfort_pa_s: float = 2.5        # 压控系统可轻松跟随的舒适压变率死区 (Pa/s)
    rate_limit_pa_s: float = 8.0          # 压控系统接近饱和的压变率上限 (Pa/s，超过即把同向加速度压降至 0)
    nom_climb_speed: float = 0.80         # 囊压平稳时的标称最大爬升速度 (m/s)
    nom_descent_speed: float = 0.60       # 囊压平稳时的标称最大下降速度 (m/s)
    nom_climb_accel: float = 0.16         # 标称爬升速度变化率上限 (m/s^2，约 5s 平滑加速至满速)
    nom_descent_accel: float = 0.12       # 标称下降速度变化率上限 (m/s^2，约 5s 平滑加速至满降)
    brake_decel: float = 0.40             # 向安全方向回撤/刹停升降的减速度上限 (m/s^2)
    fault_max_vz: float = 0.20            # 压力系统通信故障/超时时的保守升降速度上限 (m/s)
    fault_max_accel: float = 0.06         # 故障/超时时的保守速度变化率上限 (m/s^2)
    emergency_descent_vz: float = 0.20    # 极限超压时的微降泄压速率 (m/s)
    min_thruster_scale: float = 0.35      # 危急低压时的推进器安全推力缩放下限 [0..1]


@dataclass
class EnvelopePressureDecision:
    """只读囊压评估出的升降速度与变化率包络决策（无阀门/风机输出）。"""

    pressure_state: int
    max_safe_climb_speed: float
    max_safe_descent_speed: float
    max_climb_accel: float
    max_descent_accel: float
    emergency_descent_speed: float
    thruster_authority_scale: float
    status_text: str


class EnvelopePressureGovernor:
    """飞艇囊压-升降速度及其变化率(加速度)耦合调节器（纯只读压力系统反馈）。"""

    def __init__(self, config: EnvelopePressureConfig | None = None):
        self.cfg = config or EnvelopePressureConfig()

    def evaluate(
        self,
        diff_pressure_pa: float,
        pressure_rate_pa_s: float = 0.0,
        sensor_valid: bool = True,
    ) -> EnvelopePressureDecision:
        """
        读取专用压力控制系统的实时差压 ΔP 与变化率 dΔP/dt，
        计算当前允许的最大爬升/下降速度，以及允许的爬升/下降速度变化率 (m/s²)。
        """
        c = self.cfg
        if (not sensor_valid) or (not math.isfinite(diff_pressure_pa)):
            return EnvelopePressureDecision(
                pressure_state=PRESSURE_STATE_SENSOR_FAULT,
                max_safe_climb_speed=c.fault_max_vz,
                max_safe_descent_speed=c.fault_max_vz,
                max_climb_accel=c.fault_max_accel,
                max_descent_accel=c.fault_max_accel,
                emergency_descent_speed=0.0,
                thruster_authority_scale=0.65,
                status_text="压力系统读数超时/无效，保守限速与限加速度",
            )

        dp = float(diff_pressure_pa)
        dp_rate = float(pressure_rate_pa_s) if math.isfinite(pressure_rate_pa_s) else 0.0

        # 预测未来 lead_time_s 内的压力趋势
        dp_pred_high = dp + c.lead_time_s * max(0.0, dp_rate)
        dp_pred_low = dp + c.lead_time_s * min(0.0, dp_rate)

        # 1) 压强裕度因子 [0, 1]
        high_span = max(10.0, c.crit_high_pa - c.warn_high_pa)
        climb_p_ratio = max(0.0, min(1.0, (c.crit_high_pa - dp_pred_high) / high_span))

        low_span = max(10.0, c.warn_low_pa - c.crit_low_pa)
        descent_p_ratio = max(0.0, min(1.0, (dp_pred_low - c.crit_low_pa) / low_span))

        # 2) 压变率裕度因子 [0, 1]：
        #    爬升时若 dp_rate > rate_comfort_pa_s，说明独立压控系统排气接近饱和；
        #    下降时若 dp_rate < -rate_comfort_pa_s，说明独立压控系统补气接近饱和。
        rate_span = max(0.5, c.rate_limit_pa_s - c.rate_comfort_pa_s)
        climb_rate_ratio = max(0.0, min(1.0, (c.rate_limit_pa_s - max(0.0, dp_rate)) / rate_span))
        descent_rate_ratio = max(0.0, min(1.0, (c.rate_limit_pa_s - max(0.0, -dp_rate)) / rate_span))

        # 3) 综合安全速度上限与速度变化率(加速度)上限
        max_climb = c.nom_climb_speed * climb_p_ratio * (0.25 + 0.75 * climb_rate_ratio)
        max_descent = c.nom_descent_speed * descent_p_ratio * (0.25 + 0.75 * descent_rate_ratio)

        # 压变率超限时立即把同向加速度压降至 0，平稳等待独立压控系统追平
        max_climb_accel = c.nom_climb_accel * climb_p_ratio * climb_rate_ratio
        max_descent_accel = c.nom_descent_accel * descent_p_ratio * descent_rate_ratio

        # 4) 极限超压强制微降泄压
        emergency_desc = 0.0
        if dp >= c.emergency_descend_pa:
            max_climb = 0.0
            max_climb_accel = 0.0
            emergency_desc = min(c.emergency_descent_vz, max(0.10, max_descent))

        # 5) 推进器防耷拉保护（危急低压时限制推进器推力，防支臂下垂打坏气囊）
        if dp >= c.warn_low_pa:
            thruster_scale = 1.0
        elif dp <= c.crit_low_pa:
            thruster_scale = c.min_thruster_scale
        else:
            frac = (dp - c.crit_low_pa) / low_span
            thruster_scale = c.min_thruster_scale + (1.0 - c.min_thruster_scale) * frac

        # 6) 状态分级
        if dp <= c.crit_low_pa:
            state = PRESSURE_STATE_CRIT_LOW
            text = f"危急低压 {dp:.0f}Pa ({dp_rate:+.1f}Pa/s)：禁降+限推力保护"
        elif dp >= c.crit_high_pa:
            state = PRESSURE_STATE_CRIT_HIGH
            text = (
                f"极限超压 {dp:.0f}Pa ({dp_rate:+.1f}Pa/s)：缓慢微降泄压"
                if emergency_desc > 0.0
                else f"危急高压 {dp:.0f}Pa ({dp_rate:+.1f}Pa/s)：禁止继续爬升"
            )
        elif dp < c.warn_low_pa:
            state = PRESSURE_STATE_WARN_LOW
            text = f"低压预警 {dp:.0f}Pa ({dp_rate:+.1f}Pa/s)：限降 {max_descent:.2f}m/s (dv/dt≤{max_descent_accel:.2f})"
        elif dp > c.warn_high_pa:
            state = PRESSURE_STATE_WARN_HIGH
            text = f"高压预警 {dp:.0f}Pa ({dp_rate:+.1f}Pa/s)：限爬 {max_climb:.2f}m/s (dv/dt≤{max_climb_accel:.2f})"
        else:
            state = PRESSURE_STATE_NORMAL
            text = f"囊压稳定 {dp:.0f}Pa ({dp_rate:+.1f}Pa/s)"

        return EnvelopePressureDecision(
            pressure_state=state,
            max_safe_climb_speed=round(max_climb, 4),
            max_safe_descent_speed=round(max_descent, 4),
            max_climb_accel=round(max_climb_accel, 4),
            max_descent_accel=round(max_descent_accel, 4),
            emergency_descent_speed=round(emergency_desc, 4),
            thruster_authority_scale=round(thruster_scale, 4),
            status_text=text,
        )

    @staticmethod
    def clamp_vertical_velocity_enu(vz_enu_cmd: float, decision: EnvelopePressureDecision) -> float:
        """瞬时速度包络限幅（ENU：正=上升，负=下降）。"""
        vz = float(vz_enu_cmd) if math.isfinite(vz_enu_cmd) else 0.0
        if decision.emergency_descent_speed > 0.0:
            return -abs(decision.emergency_descent_speed)
        if vz > 0.0:
            return min(vz, max(0.0, decision.max_safe_climb_speed))
        if vz < 0.0:
            return max(vz, -max(0.0, decision.max_safe_descent_speed))
        return 0.0

    def regulate_vertical_velocity_enu(
        self,
        vz_cmd_enu: float,
        prev_vz_enu: float,
        dt: float,
        decision: EnvelopePressureDecision,
    ) -> float:
        """
        同时约束【升降速度】与【升降速度变化率 (dvz/dt)】：
        - 向加速爬升方向 (+vz 增大)：变化率受 max_climb_accel 限制；
        - 向加速下降方向 (-vz 增大)：变化率受 max_descent_accel 限制；
        - 向减速回撤/刹停方向 (|vz| 减小或压低超限速度)：允许使用较快的 brake_decel 及时保护气囊。
        """
        dt_eff = max(0.005, min(0.5, float(dt)))
        target_vz = self.clamp_vertical_velocity_enu(vz_cmd_enu, decision)
        prev_v = float(prev_vz_enu) if math.isfinite(prev_vz_enu) else 0.0
        brake = max(0.10, float(self.cfg.brake_decel))

        dv = target_vz - prev_v
        if dv > 0.0:
            allowed_rate = brake if prev_v < -1e-4 else max(0.0, float(decision.max_climb_accel))
            out_vz = prev_v + min(dv, allowed_rate * dt_eff)
        elif dv < 0.0:
            allowed_rate = brake if prev_v > 1e-4 else max(0.0, float(decision.max_descent_accel))
            out_vz = prev_v - min(-dv, allowed_rate * dt_eff)
        else:
            out_vz = prev_v
        return out_vz

    def step_position_z_ramp_enu(
        self,
        current_z_enu: float,
        target_z_enu: float,
        ramp_z_enu: float | None,
        prev_vz_enu: float,
        dt: float,
        decision: EnvelopePressureDecision,
        max_lead_m: float = 1.5,
    ) -> tuple[float, float]:
        """
        为 Position 模式或垂向起降提供【囊压耦合速度+变化率双平滑】高度斜坡。
        返回: (new_ramp_z_enu, new_vz_enu)
        """
        dt_eff = max(0.005, min(0.5, float(dt)))
        if ramp_z_enu is None or (not math.isfinite(ramp_z_enu)):
            base_z = float(current_z_enu)
        else:
            base_z = max(current_z_enu - max_lead_m, min(current_z_enu + max_lead_m, float(ramp_z_enu)))

        diff = float(target_z_enu) - base_z
        desired_vz = max(-2.0, min(2.0, 0.55 * diff))
        reg_vz = self.regulate_vertical_velocity_enu(desired_vz, prev_vz_enu, dt_eff, decision)

        new_z = base_z + reg_vz * dt_eff
        if decision.emergency_descent_speed <= 0.0:
            if diff > 0.0:
                new_z = min(float(target_z_enu), new_z)
            elif diff < 0.0:
                new_z = max(float(target_z_enu), new_z)
        return new_z, reg_vz
