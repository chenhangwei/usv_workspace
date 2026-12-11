#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
飞艇外部恒压系统实时压强只读接入节点（仅限 bionic_airship 机架）。

架构边界：
- 气囊恒压控制系统位于本系统外部，自主维持气囊恒压；
- 本节点不控制任何阀门或风机，不包含任何压力控制系统仿真，仅读取外部恒压系统输出的当前压强值，
  将其滤波并计算压变率 d(ΔP)/dt 后发布为 `airship/envelope_status`，供飞控调节爬升/下降速度及其变化率。

支持的外部恒压系统数据输入通道（参数 sensor_source）：
- 'auto'     : 按优先级自动读取外部 ROS 话题 -> 串口 -> PX4 差压话题
- 'topic'    : 订阅外部恒压系统当前压强话题 `airship/external_pressure_pa` (std_msgs/Float32, 单位 Pa)
- 'serial'   : 串口只读接收外部恒压系统上报的当前压强值（行格式如 `502.3` 或 `PA:502.3,T:23.1`）
- 'px4_diff' : 读取飞控转发的外部差压值 `fmu/out/differential_pressure`

发布话题：
- `airship/envelope_status` (`common_interfaces/msg/AirshipEnvelopeStatus`)
"""

from __future__ import annotations

import math
import re
import time
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy, QoSDurabilityPolicy
from std_msgs.msg import Float32
from common_interfaces.msg import AirshipEnvelopeStatus
from common_utils import ParamLoader, SerialResourceManager

try:
    from px4_msgs.msg import DifferentialPressure, VehicleAirData
except ImportError:
    DifferentialPressure = None
    VehicleAirData = None

from usv_control.airship_pressure_controller import (
    EnvelopePressureConfig,
    EnvelopePressureGovernor,
)


class AirshipPressureNode(Node):
    """28m 仿生飞艇专属：外部恒压系统当前压强只读接入节点。"""

    def __init__(self):
        super().__init__('airship_pressure_node')
        loader = ParamLoader(self)

        ns_guess = self.get_namespace().lstrip('/') if self.get_namespace() else 'usv_01'
        self.usv_id = str(loader.load_param('usv_id', ns_guess))
        self.vehicle_type = str(loader.load_param('vehicle_type', 'bionic_airship')).strip().lower()
        self.enabled = bool(loader.load_param('enable_envelope_pressure_sensor', True))

        # 严格隔离：非飞艇机架不启用此节点
        self._active = (self.vehicle_type in ('bionic_airship', 'airship')) and self.enabled
        if not self._active:
            self.get_logger().info(
                f'⏸️ airship_pressure_node 仅用于飞艇机架 (当前 vehicle_type={self.vehicle_type}, '
                f'enabled={self.enabled})，保持静默关闭。'
            )
            return

        self.sensor_source = str(loader.load_param('sensor_source', 'auto')).strip().lower()
        self.external_pressure_topic = str(loader.load_param('external_pressure_topic', 'airship/external_pressure_pa'))
        self.serial_port = str(loader.load_param('pressure_serial_port', '/dev/ttyUSB2'))
        self.baud_rate = int(loader.load_param('pressure_baud_rate', 115200))
        self.publish_rate = max(2.0, float(loader.load_param('publish_rate', 10.0)))
        self.sensor_timeout_s = max(0.5, float(loader.load_param('sensor_timeout_s', 2.5)))
        self.ema_alpha = max(0.05, min(1.0, float(loader.load_param('pressure_ema_alpha', 0.35))))

        cfg = EnvelopePressureConfig(
            target_pa=float(loader.load_param('envelope_target_pa', 800.0)),
            warn_low_pa=float(loader.load_param('envelope_warn_low_pa', 650.0)),
            crit_low_pa=float(loader.load_param('envelope_crit_low_pa', 450.0)),
            warn_high_pa=float(loader.load_param('envelope_warn_high_pa', 950.0)),
            crit_high_pa=float(loader.load_param('envelope_crit_high_pa', 1100.0)),
            emergency_descend_pa=float(loader.load_param('envelope_emergency_descend_pa', 1200.0)),
            lead_time_s=float(loader.load_param('envelope_lead_time_s', 2.5)),
            nom_climb_speed=float(loader.load_param('envelope_nom_climb_speed', 0.80)),
            nom_descent_speed=float(loader.load_param('envelope_nom_descent_speed', 0.60)),
            nom_climb_accel=float(loader.load_param('envelope_nom_climb_accel', 0.16)),
            nom_descent_accel=float(loader.load_param('envelope_nom_descent_accel', 0.12)),
        )
        self.governor = EnvelopePressureGovernor(cfg)

        # 可选硬件串口只读初始化（读取外部恒压系统串口上报的当前压强值）
        self.serial_manager = None
        if self.sensor_source in ('serial', 'auto'):
            try:
                sm = SerialResourceManager(self.get_logger())
                if sm.open(self.serial_port, self.baud_rate, 0.05):
                    self.serial_manager = sm
                    self.get_logger().info(f'✅ 已连接外部恒压系统串口只读接口: {self.serial_port}')
                elif self.sensor_source == 'serial':
                    self.get_logger().warn(f'⚠️ 外部恒压系统串口打开失败: {self.serial_port}')
            except Exception as exc:
                self.get_logger().warn(f'⚠️ 初始化外部恒压系统串口异常: {exc}')

        # QoS
        qos_px4 = QoSProfile(
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            durability=QoSDurabilityPolicy.VOLATILE,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=10,
        )
        qos_reliable = QoSProfile(depth=10, reliability=QoSReliabilityPolicy.RELIABLE)

        # 发布器
        self.status_pub = self.create_publisher(AirshipEnvelopeStatus, 'airship/envelope_status', qos_reliable)

        # 外部恒压系统数据输入缓存
        self._ext_topic_pa = None
        self._ext_topic_stamp = 0.0
        self._ambient_pa = 101325.0
        self._px4_diff_pa = None
        self._px4_diff_temp_c = 22.0
        self._px4_diff_stamp = 0.0

        if self.sensor_source in ('topic', 'auto'):
            self.create_subscription(
                Float32, self.external_pressure_topic, self._ext_topic_cb, qos_reliable
            )
        if VehicleAirData is not None:
            self.create_subscription(
                VehicleAirData, 'fmu/out/vehicle_air_data', self._air_data_cb, qos_px4
            )
        if DifferentialPressure is not None and self.sensor_source in ('px4_diff', 'auto'):
            self.create_subscription(
                DifferentialPressure, 'fmu/out/differential_pressure', self._px4_diff_cb, qos_px4
            )

        # 滤波与状态缓存
        self._filtered_dp = None
        self._prev_dp = None
        self._prev_mono = time.monotonic()
        self._last_temp_c = 22.0

        self.timer = self.create_timer(1.0 / self.publish_rate, self._tick)
        self.get_logger().info(
            f'🎈 飞艇外部恒压系统只读接收节点已启动 (usv_id={self.usv_id}, source={self.sensor_source}, '
            f'topic={self.external_pressure_topic})'
        )

    def _ext_topic_cb(self, msg: Float32):
        val = float(msg.data)
        if math.isfinite(val):
            self._ext_topic_pa = val
            self._ext_topic_stamp = time.monotonic()

    def _air_data_cb(self, msg):
        p = float(getattr(msg, 'baro_pressure_pa', 0.0))
        if math.isfinite(p) and 30000.0 < p < 120000.0:
            self._ambient_pa = p

    def _px4_diff_cb(self, msg):
        dp = float(getattr(msg, 'differential_pressure_pa', float('nan')))
        if math.isfinite(dp):
            self._px4_diff_pa = dp
            t = float(getattr(msg, 'temperature', float('nan')))
            if math.isfinite(t):
                self._px4_diff_temp_c = t
            self._px4_diff_stamp = time.monotonic()

    def _read_serial_pressure(self):
        """只读解析外部恒压系统通过串口上报的当前压强值，返回 (dp_pa, temp_c) 或 None。"""
        if self.serial_manager is None or not self.serial_manager.is_open:
            return None
        try:
            raw = self.serial_manager.read_line()
            if not raw:
                return None
            line = raw.decode('utf-8', errors='ignore').strip() if isinstance(raw, (bytes, bytearray)) else str(raw).strip()
            if not line:
                return None
            m_pa = re.search(r'(?:PA|DP|PRESSURE)\s*[:=]\s*([-+]?\d+(?:\.\d+)?)', line, re.IGNORECASE)
            dp = float(m_pa.group(1)) if m_pa else None
            if dp is None:
                m_num = re.search(r'([-+]?\d+(?:\.\d+)?)', line)
                if m_num:
                    dp = float(m_num.group(1))
            if dp is None or not math.isfinite(dp):
                return None
            m_t = re.search(r'(?:T|TEMP)\s*[:=]\s*([-+]?\d+(?:\.\d+)?)', line, re.IGNORECASE)
            temp_c = float(m_t.group(1)) if m_t else self._last_temp_c
            return dp, temp_c
        except Exception:
            return None

    def _tick(self):
        now_mono = time.monotonic()
        dt = max(0.01, min(0.5, now_mono - self._prev_mono))
        self._prev_mono = now_mono

        raw_dp = None
        sensor_valid = False
        ambient_pa = self._ambient_pa
        internal_pa = ambient_pa
        dp_rate = 0.0

        # 按优先级只读读取外部恒压系统实时压强输入（绝不伪造数据）
        if self.sensor_source in ('topic', 'auto'):
            if self._ext_topic_pa is not None and (now_mono - self._ext_topic_stamp) <= self.sensor_timeout_s:
                raw_dp = self._ext_topic_pa
                sensor_valid = True

        if (not sensor_valid) and self.sensor_source in ('serial', 'auto'):
            sr = self._read_serial_pressure()
            if sr is not None:
                raw_dp, self._last_temp_c = sr
                sensor_valid = True

        if (not sensor_valid) and self.sensor_source in ('px4_diff', 'auto'):
            if self._px4_diff_pa is not None and (now_mono - self._px4_diff_stamp) <= self.sensor_timeout_s:
                raw_dp = self._px4_diff_pa
                self._last_temp_c = self._px4_diff_temp_c
                sensor_valid = True

        # 低通滤波与差压变化率 d(ΔP)/dt 计算
        if sensor_valid and raw_dp is not None:
            if self._filtered_dp is None:
                self._filtered_dp = float(raw_dp)
            else:
                self._filtered_dp = self.ema_alpha * float(raw_dp) + (1.0 - self.ema_alpha) * self._filtered_dp
            if self._prev_dp is not None:
                dp_rate = (self._filtered_dp - self._prev_dp) / dt
            internal_pa = ambient_pa + self._filtered_dp
            self._prev_dp = self._filtered_dp
            dp_out = self._filtered_dp
        else:
            dp_out = float('nan')

        # 依据外部恒压系统实时压强评估允许的升降速度与速度变化率 (dvz/dt)
        decision = self.governor.evaluate(
            diff_pressure_pa=dp_out,
            pressure_rate_pa_s=dp_rate,
            sensor_valid=sensor_valid,
        )

        # 发布 AirshipEnvelopeStatus
        msg = AirshipEnvelopeStatus()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'base_link'
        msg.usv_id = self.usv_id
        msg.differential_pressure_pa = float(dp_out) if math.isfinite(dp_out) else 0.0
        msg.pressure_rate_pa_s = float(dp_rate)
        msg.internal_pressure_pa = float(internal_pa)
        msg.ambient_pressure_pa = float(ambient_pa)
        msg.envelope_temperature_c = float(self._last_temp_c)
        msg.pressure_state = int(decision.pressure_state)
        msg.max_safe_climb_speed = float(decision.max_safe_climb_speed)
        msg.max_safe_descent_speed = float(decision.max_safe_descent_speed)
        msg.max_climb_accel = float(decision.max_climb_accel)
        msg.max_descent_accel = float(decision.max_descent_accel)
        msg.thruster_authority_scale = float(decision.thruster_authority_scale)
        msg.sensor_valid = bool(sensor_valid)
        msg.status_text = decision.status_text
        self.status_pub.publish(msg)

    def destroy_node(self):
        if self.serial_manager is not None:
            try:
                self.serial_manager.close()
            except Exception:
                pass
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = AirshipPressureNode()
    try:
        if getattr(node, '_active', False):
            rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
