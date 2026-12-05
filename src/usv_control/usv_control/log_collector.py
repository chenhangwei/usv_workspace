#!/usr/bin/env python3
# -*- coding: utf-8 -*-
#
# Copyright (c) 2026 chenhangwei
#
# This file is part of the USV Workspace project.
#
# Evolved v21 PX4 uXRCE-DDS + Heterogeneous 2D/3D Navigation Log Collector.
"""
异构集群 2D/3D 导航与 RL 避让日志收集节点 (v21 — PX4 uXRCE-DDS 进化版)

相比 usv_rl 分支 v20 的进化点：
1. 原生适配 PX4 uXRCE-DDS 与当前分支话题契约（移除对 mavros_msgs 的硬依赖）：
   - 订阅 `local_position/pose_from_gps`、`local_position/velocity_local`、`usv_state` (`UsvStatus`)
   - 同时兼容 `navigation/goal` 与 `set_usv_nav_goal`、`navigation/feedback` 与 `navigation_feedback`、
     `navigation/result` 与 `navigation_result`、`navigation/clear_target` 与 `stop_navigation`
   - 订阅 `velocity_controller/final_cmd` + `rl_policy/cmd_vel` + `rl_policy/model_info`
   - 订阅 `flight_state` 与 `telemetry/status`（实时采集 3D 起飞/降落状态、电机保护锁止、有效到达阈值）
2. 完整兼容 v20 2D CSV 列名（供老脚本无缝读取），并扩展 v21 3D 异构立体字段：
   - 3D 位姿/姿态/速度：`pose_z`, `pose_roll_deg`, `pose_pitch_deg`, `velocity_vz`, `velocity_speed_3d`
   - 3D 目标与机架自适应阈值：`target_z`, `dz_to_goal`, `distance_3d`, `vehicle_type`, `platform_mode`,
     `reach_xy_threshold`, `reach_z_threshold`, `flight_action`, `takeoff_ready`, `protection_locked`
   - 3D RL 动作与航线实时真值：`rl_cmd_vz`, `cmd_vz`, `true_cte_xy`, `route_progress`
   - 异构立体避让指标：`min_neighbor_xy_dist`, `min_neighbor_3d_dist`, `min_neighbor_dz`,
     `min_ellipsoid_sep_ratio`（按异构安全椭球半径归一化：<1.0 碰撞，1.0~1.3 近失，>=1.3 安全擦肩）,
     以及每个邻居槽位的 `z`, `vz`, `vehicle_type`, `safety_radius`。
"""

from __future__ import annotations

import csv
import gzip
import json
import math
import shutil
from datetime import datetime
from pathlib import Path
from typing import Dict, Optional, Tuple

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSDurabilityPolicy, QoSProfile, QoSReliabilityPolicy

from common_interfaces.msg import (
    FleetNeighborPoses,
    NavigationFeedback,
    NavigationGoal,
    NavigationResult,
    UsvStatus,
)
from geometry_msgs.msg import PoseStamped, TwistStamped
from std_msgs.msg import Bool, Int8, String

try:
    from common_interfaces.msg import MpcDebug
except ImportError:
    MpcDebug = None

try:
    from common_utils import ParamLoader, ParamValidator
except ImportError:
    ParamLoader = None
    ParamValidator = None

from usv_control.rl_policy.hetero_3d import (
    canonical_vehicle_type,
    get_airframe_arrival_thresholds,
    get_vehicle_spec,
)


def _quat_to_euler(qx: float, qy: float, qz: float, qw: float) -> Tuple[float, float, float]:
    """四元数转欧拉角 (roll, pitch, yaw) [rad]。"""
    sinr_cosp = 2.0 * (qw * qx + qy * qz)
    cosr_cosp = 1.0 - 2.0 * (qx * qx + qy * qy)
    roll = math.atan2(sinr_cosp, cosr_cosp)

    sinp = 2.0 * (qw * qy - qz * qx)
    if abs(sinp) >= 1.0:
        pitch = math.copysign(math.pi / 2.0, sinp)
    else:
        pitch = math.asin(sinp)

    siny_cosp = 2.0 * (qw * qz + qx * qy)
    cosy_cosp = 1.0 - 2.0 * (qy * qy + qz * qz)
    yaw = math.atan2(siny_cosp, cosy_cosp)
    return roll, pitch, yaw


def _wrap_pi(rad: float) -> float:
    return math.atan2(math.sin(rad), math.cos(rad))


class LogCollectorNode(Node):
    """异构 2D/3D 导航与 RL 避让日志收集节点 (v21)。"""

    def __init__(self):
        super().__init__('log_collector')

        # ==================== 参数加载 ====================
        if ParamLoader is not None and ParamValidator is not None:
            loader = ParamLoader(self)
            log_rate = loader.load_param('log_rate', 10.0, ParamValidator.frequency, 'Hz')
            idle_timeout = loader.load_param('idle_timeout', 30.0, ParamValidator.positive, 's')
            default_vtype = str(loader.load_param('vehicle_type', 'usv_diff'))
            default_pmode = str(loader.load_param('platform_mode', 'auto'))
            log_dir_str = str(loader.load_param('log_dir', str(Path.home() / 'usv_logs')))
        else:
            self.declare_parameter('log_rate', 10.0)
            self.declare_parameter('idle_timeout', 30.0)
            self.declare_parameter('vehicle_type', 'usv_diff')
            self.declare_parameter('platform_mode', 'auto')
            self.declare_parameter('log_dir', str(Path.home() / 'usv_logs'))
            log_rate = float(self.get_parameter('log_rate').value or 10.0)
            idle_timeout = float(self.get_parameter('idle_timeout').value or 30.0)
            default_vtype = str(self.get_parameter('vehicle_type').value or 'usv_diff')
            default_pmode = str(self.get_parameter('platform_mode').value or 'auto')
            log_dir_str = str(self.get_parameter('log_dir').value or str(Path.home() / 'usv_logs'))

        qos_best_effort = QoSProfile(
            depth=10,
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
        )
        qos_reliable = QoSProfile(
            depth=10,
            reliability=QoSReliabilityPolicy.RELIABLE,
        )
        qos_model_info = QoSProfile(
            depth=1,
            reliability=QoSReliabilityPolicy.RELIABLE,
            durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
        )

        # ==================== 身份与机架状态 ====================
        ns = self.get_namespace()
        self._usv_id = ns.strip('/') if ns and ns != '/' else ''
        self._vehicle_type = canonical_vehicle_type(default_vtype, default='usv_diff')
        spec = get_vehicle_spec(self._vehicle_type)
        if default_pmode.strip().lower() in ('', 'auto', '__auto__'):
            self._platform_mode = '3d' if spec.is_3d else '2d'
        else:
            self._platform_mode = default_pmode.strip().lower()
        def_rxy, def_rz = get_airframe_arrival_thresholds(self._vehicle_type, self._platform_mode)
        self._reach_xy_threshold = def_rxy
        self._reach_z_threshold = def_rz
        self._flight_action = 'idle'
        self._takeoff_ready = (self._platform_mode == '2d')
        self._protection_locked = False

        # ==================== 3D 位姿 / 速度 / 姿态状态 ====================
        self._pose_x = 0.0
        self._pose_y = 0.0
        self._pose_z = 0.0
        self._pose_roll = 0.0
        self._pose_pitch = 0.0
        self._pose_yaw = 0.0
        self._magnetometer_yaw = 0.0

        self._velocity_vx = 0.0
        self._velocity_vy = 0.0
        self._velocity_vz = 0.0
        self._velocity_speed = 0.0
        self._velocity_speed_3d = 0.0
        self._velocity_yaw = 0.0
        self._omega_actual = 0.0

        # ==================== 导航目标与航线真值状态 ====================
        self._target_x = 0.0
        self._target_y = 0.0
        self._target_z = 0.0
        self._route_start: Optional[Tuple[float, float, float]] = None
        self._prev_goal_target: Optional[Tuple[float, float, float]] = None
        self._prev_goal_id: Optional[int] = None
        self._goal_id = 0
        self._nav_mode = 0
        self._distance_to_goal = 0.0
        self._dz_to_goal = 0.0
        self._distance_3d = 0.0
        self._heading_error_rad = 0.0

        # ==================== 控制与 RL 指令状态 ====================
        self._cmd_vx = 0.0
        self._cmd_vy = 0.0
        self._cmd_vz = 0.0
        self._cmd_omega = 0.0
        self._omega_cmd = 0.0
        self._raw_cmd_vx = 0.0
        self._raw_cmd_vy = 0.0
        self._raw_cmd_vz = 0.0
        self._raw_cmd_omega = 0.0
        self._raw_cmd_age_s = -1.0
        self._raw_cmd_stamp_s = 0.0

        self._rl_cmd_vx = 0.0
        self._rl_cmd_vy = 0.0
        self._rl_cmd_vz = 0.0
        self._rl_cmd_omega = 0.0
        self._rl_cmd_age_s = -1.0
        self._rl_cmd_stamp_s = 0.0
        self._rl_cmd_active = False
        self._rl_encounter_type_index = -1
        self._rl_model_info: dict = {}

        # ==================== 兼容历史 v20 调试与状态字段 ====================
        self._mpc_solve_time = 0.0
        self._mpc_cost = 0.0
        self._mpc_pred_theta = 0.0
        self._active_controller = 'px4_rl'
        self._cross_track_error = 0.0
        self._path_theta = 0.0
        self._current_tau_omega = spec.tau_omega
        self._ampc_enabled = False
        self._ampc_tau_estimated = 0.0
        self._ampc_tau_confidence = 0.0
        self._ampc_omega_measured = 0.0
        self._ampc_saturation_ratio = 0.0
        self._ampc_heading_noise = 0.0
        self._ampc_rebuild_count = 0
        self._ampc_converged = False

        self._orca_active = False
        self._orca_closest_distance = -1.0
        self._orca_encounter_type = 'none'
        self._orca_encounter_type_raw = 'none'
        self._orca_commit_side = 0
        self._orca_linear_correction = 0.0
        self._orca_angular_correction = 0.0
        self._orca_hard_brake_active = False
        self._apf_neighbor_count = 0
        self._orca_rel_bearing_deg = -1.0
        self._orca_rel_course_deg = -1.0
        self._orca_rel_speed = -1.0
        self._orca_tcpa = -1.0
        self._orca_dcpa = -1.0
        self._orca_primary_neighbor_id = ''
        self._orca_escape_active = False
        self._orca_escape_phase = 0
        self._orca_escape_direction = 0
        self._orca_escape_count = 0

        self._wifi_rssi_dbm = -100
        self._wifi_link_quality = 0
        self._battery_voltage = 0.0
        self._battery_percentage = 0.0

        self._flight_mode = ''
        self._is_armed = False
        self._in_air = False
        self._mode_change_events = []
        self._nav_event = ''

        # 邻居 3D 状态: {uid: dict(x,y,z,yaw,vx,vy,vz,vehicle_type,safety_radius)}
        self._neighbor_data: Dict[str, dict] = {}
        self._max_neighbor_slots = 5

        # ==================== 任务文件句柄 ====================
        self._is_navigating = False
        self._is_armed_recording = False
        self._is_paused = False
        self._last_goal_time = 0.0
        self._idle_timeout = float(idle_timeout)
        self._record_count = 0
        self._goal_count = 0
        self._current_task_name: Optional[str] = None

        self._log_dir = Path(log_dir_str).expanduser()
        self._log_dir.mkdir(parents=True, exist_ok=True)
        self._csv_file = None
        self._csv_writer = None
        self._current_log_path: Optional[Path] = None
        self._max_log_files = 80
        self._max_log_total_mb = 800

        # ==================== 订阅者（双栈兼容 PX4 与旧话题） ====================
        self.create_subscription(PoseStamped, 'local_position/pose_from_gps', self._pose_callback, qos_best_effort)
        self.create_subscription(TwistStamped, 'local_position/velocity_local', self._velocity_callback, qos_best_effort)
        self.create_subscription(UsvStatus, 'usv_state', self._usv_status_callback, qos_best_effort)
        self.create_subscription(String, 'flight_state', self._flight_state_callback, qos_reliable)
        self.create_subscription(String, 'telemetry/status', self._telemetry_status_callback, qos_reliable)

        self.create_subscription(NavigationGoal, 'navigation/goal', self._nav_goal_callback, qos_reliable)
        self.create_subscription(NavigationGoal, 'set_usv_nav_goal', self._nav_goal_callback, qos_reliable)
        self.create_subscription(NavigationFeedback, 'navigation/feedback', self._feedback_callback, qos_reliable)
        self.create_subscription(NavigationFeedback, 'navigation_feedback', self._feedback_callback, qos_best_effort)
        self.create_subscription(NavigationResult, 'navigation/result', self._result_callback, qos_reliable)
        self.create_subscription(NavigationResult, 'navigation_result', self._result_callback, qos_reliable)

        self.create_subscription(Bool, 'cancel_navigation', self._cancel_navigation_callback, qos_reliable)
        self.create_subscription(Bool, 'stop_navigation', self._stop_navigation_callback, qos_reliable)
        self.create_subscription(Bool, 'clear_target', self._stop_navigation_callback, qos_reliable)
        self.create_subscription(Bool, 'navigation/clear_target', self._stop_navigation_callback, qos_reliable)

        self.create_subscription(TwistStamped, 'velocity_controller/raw_cmd', self._raw_cmd_callback, qos_best_effort)
        self.create_subscription(TwistStamped, 'velocity_controller/final_cmd', self._final_cmd_callback, qos_best_effort)
        self.create_subscription(TwistStamped, 'rl_policy/cmd_vel', self._rl_cmd_callback, qos_best_effort)
        self.create_subscription(Int8, 'rl_policy/encounter_type', self._rl_encounter_type_callback, qos_best_effort)
        self.create_subscription(String, 'rl_policy/model_info', self._rl_model_info_callback, qos_model_info)
        self.create_subscription(FleetNeighborPoses, 'apf/neighbors', self._fleet_neighbors_callback, qos_best_effort)

        if MpcDebug is not None:
            self.create_subscription(MpcDebug, 'velocity_controller/debug', self._debug_callback, qos_best_effort)

        # ==================== 定时器 ====================
        self.create_timer(1.0 / max(1.0, float(log_rate)), self._log_data)
        self.create_timer(5.0, self._flush_file)

        self.get_logger().info('=' * 58)
        self.get_logger().info('📊 异构 2D/3D 导航日志收集节点已启动 (v21 PX4 进化版)')
        self.get_logger().info(f'   载具身份 : {self._usv_id or "default"} ({self._vehicle_type}, {self._platform_mode})')
        self.get_logger().info(f'   日志目录 : {self._log_dir}')
        self.get_logger().info(f'   采样频率 : {log_rate:.1f} Hz | 空闲关档: {self._idle_timeout:.0f}s')
        self.get_logger().info('=' * 58)

    # =========================================================================
    # 文件生命周期管理
    # =========================================================================
    def _rotate_logs(self):
        log_files = sorted(
            [
                f for f in self._log_dir.iterdir()
                if f.name.startswith('nav_log_') and (f.suffix == '.gz' or f.suffix == '.csv')
            ],
            key=lambda f: f.stat().st_mtime,
        )
        while len(log_files) > self._max_log_files:
            oldest = log_files.pop(0)
            oldest.unlink(missing_ok=True)
        total_mb = sum(f.stat().st_size for f in log_files if f.exists()) / (1024 * 1024)
        while total_mb > self._max_log_total_mb and log_files:
            oldest = log_files.pop(0)
            if oldest.exists():
                total_mb -= oldest.stat().st_size / (1024 * 1024)
                oldest.unlink(missing_ok=True)

    def _start_new_log(self, goal_id: int, task_name: Optional[str] = None):
        self._close_current_log()
        self._rotate_logs()

        timestamp = datetime.now().strftime('%Y%m%d_%H%M%S')
        usv_prefix = f'{self._usv_id}_' if self._usv_id else ''
        if task_name:
            safe_name = ''.join(c for c in str(task_name) if c.isalnum() or c in (' ', '_', '-')).strip().replace(' ', '_')
            filename = f'nav_log_{usv_prefix}{timestamp}_{safe_name}.csv'
        else:
            filename = f'nav_log_{usv_prefix}{timestamp}_goal_{goal_id}.csv'

        self._current_log_path = self._log_dir / filename
        spec = get_vehicle_spec(self._vehicle_type)

        try:
            self._csv_file = open(self._current_log_path, 'w', newline='', buffering=8192, encoding='utf-8')
            self._csv_writer = csv.writer(self._csv_file)

            self._csv_file.write('# Navigation Log Configuration (v21)\n')
            self._csv_file.write('# Log Version: v21\n')
            self._csv_file.write('# Log Schema: px4_hetero_3d_rl_navigation\n')
            self._csv_file.write('# Log Schema Label: PX4 uXRCE-DDS 异构 2D/3D 纯 RL 导航与立体避让日志\n')
            self._csv_file.write('# Log Description: 同时兼容 v20 2D 指标与 v21 3D 异构机架高度分层、椭球安全裕度及机架自适应到达阈值审计\n')
            self._csv_file.write('# Log Features: base_navigation, hetero_3d_pose, flight_phase, rl_policy_3d_cmd, final_control_cmd, ellipsoid_safety, neighbor_3d_context\n')
            self._csv_file.write(f'# USV ID: {self._usv_id}\n')
            self._csv_file.write(f'# Vehicle Type: {self._vehicle_type}\n')
            self._csv_file.write(f'# Platform Mode: {self._platform_mode}\n')
            self._csv_file.write(f'# Safety Radius XY: {spec.radius_xy:.3f}\n')
            self._csv_file.write(f'# Safety Radius Z: {spec.radius_z:.3f}\n')
            self._csv_file.write(f'# Reach XY Threshold: {self._reach_xy_threshold:.3f}\n')
            self._csv_file.write(f'# Reach Z Threshold: {self._reach_z_threshold:.3f}\n')
            self._csv_file.write(f'# w_max (max angular velocity): {spec.omega_max:.3f} rad/s\n')
            if task_name:
                self._csv_file.write(f'# Task Name: {task_name}\n')

            if self._rl_model_info:
                self._csv_file.write('# --- v19 RL Model Metadata ---\n')
                self._csv_file.write(f'# rl_model_name: {self._rl_model_info.get("model_name", "")}\n')
                self._csv_file.write(f'# rl_model_path: {self._rl_model_info.get("model_path", "")}\n')
                self._csv_file.write(f'# rl_policy_type: {self._rl_model_info.get("policy_type", "")}\n')
                if 'checkpoint_step' in self._rl_model_info:
                    self._csv_file.write(f'# rl_checkpoint_step: {self._rl_model_info["checkpoint_step"]}\n')
                if 'obs_dim' in self._rl_model_info:
                    self._csv_file.write(f'# rl_obs_dim: {self._rl_model_info["obs_dim"]}\n')
                if 'action_dim' in self._rl_model_info:
                    self._csv_file.write(f'# rl_action_dim: {self._rl_model_info["action_dim"]}\n')
                if 'action_bounds' in self._rl_model_info:
                    ab = self._rl_model_info['action_bounds']
                    self._csv_file.write(f'# rl_action_bound_linear: {ab.get("linear", "")}\n')
                    self._csv_file.write(f'# rl_action_bound_angular: {ab.get("angular", "")}\n')
                self._csv_file.write(f'# rl_model_info_json: {json.dumps(self._rl_model_info, ensure_ascii=False)}\n')

            header_cols = [
                # === v20 完全兼容基础列 ===
                'timestamp',
                'pose_x', 'pose_y', 'pose_yaw_deg',
                'velocity_vx', 'velocity_vy', 'velocity_speed', 'velocity_yaw_deg',
                'magnetometer_yaw_deg',
                'target_x', 'target_y', 'goal_id',
                'cmd_vx', 'cmd_vy', 'cmd_omega',
                'raw_cmd_vx', 'raw_cmd_vy', 'raw_cmd_omega', 'raw_cmd_age_s',
                'rl_cmd_vx', 'rl_cmd_vy', 'rl_cmd_omega', 'rl_cmd_age_s', 'rl_cmd_active',
                'rl_delta_vx', 'rl_delta_vy', 'rl_delta_omega',
                'rl_encounter_type_index',
                'distance_to_goal', 'heading_error_deg',
                'yaw_diff_deg',
                'mpc_solve_time_ms', 'mpc_cost', 'mpc_pred_theta_deg', 'active_ctrl',
                'omega_actual', 'omega_cmd', 'cross_track_error', 'path_theta_deg',
                'flight_mode', 'armed',
                'current_tau_omega',
                'ampc_enabled', 'ampc_tau_estimated', 'ampc_tau_confidence',
                'ampc_omega_measured', 'ampc_saturation_ratio',
                'ampc_heading_noise', 'ampc_rebuild_count', 'ampc_converged',
                'nav_mode',
                'orca_active', 'orca_closest_distance', 'orca_encounter_type',
                'orca_encounter_type_raw',
                'orca_commit_side', 'orca_linear_correction', 'orca_angular_correction',
                'orca_hard_brake', 'apf_neighbor_count',
                'orca_rel_bearing_deg', 'orca_rel_course_deg', 'orca_rel_speed',
                'orca_tcpa', 'orca_dcpa',
                'orca_primary_neighbor_id', 'orca_escape_active', 'orca_escape_phase',
                'orca_escape_direction', 'orca_escape_count',
                'wifi_rssi_dbm', 'wifi_link_quality',
                'nav_event',
                'neighbor_1_id', 'neighbor_1_x', 'neighbor_1_y', 'neighbor_1_yaw', 'neighbor_1_vx', 'neighbor_1_vy',
                'neighbor_2_id', 'neighbor_2_x', 'neighbor_2_y', 'neighbor_2_yaw', 'neighbor_2_vx', 'neighbor_2_vy',
                'neighbor_3_id', 'neighbor_3_x', 'neighbor_3_y', 'neighbor_3_yaw', 'neighbor_3_vx', 'neighbor_3_vy',
                'neighbor_4_id', 'neighbor_4_x', 'neighbor_4_y', 'neighbor_4_yaw', 'neighbor_4_vx', 'neighbor_4_vy',
                'neighbor_5_id', 'neighbor_5_x', 'neighbor_5_y', 'neighbor_5_yaw', 'neighbor_5_vx', 'neighbor_5_vy',
                # === v21 异构 2D/3D 进化列 ===
                'vehicle_type', 'platform_mode',
                'pose_z', 'pose_roll_deg', 'pose_pitch_deg',
                'velocity_vz', 'velocity_speed_3d',
                'target_z', 'dz_to_goal', 'distance_3d',
                'reach_xy_threshold', 'reach_z_threshold',
                'flight_action', 'takeoff_ready', 'protection_locked', 'in_air',
                'rl_cmd_vz', 'cmd_vz',
                'route_progress',
                'min_neighbor_xy_dist', 'min_neighbor_3d_dist', 'min_neighbor_dz', 'min_ellipsoid_sep_ratio',
                'battery_voltage', 'battery_percentage',
                'neighbor_1_z', 'neighbor_1_vz', 'neighbor_1_type', 'neighbor_1_radius',
                'neighbor_2_z', 'neighbor_2_vz', 'neighbor_2_type', 'neighbor_2_radius',
                'neighbor_3_z', 'neighbor_3_vz', 'neighbor_3_type', 'neighbor_3_radius',
                'neighbor_4_z', 'neighbor_4_vz', 'neighbor_4_type', 'neighbor_4_radius',
                'neighbor_5_z', 'neighbor_5_vz', 'neighbor_5_type', 'neighbor_5_radius',
            ]
            self._csv_writer.writerow(header_cols)
            self._mode_change_events = []
            self._record_count = 0
            self.get_logger().info(f'📝 新建 v21 导航日志文件: {filename}')
        except Exception as exc:
            self.get_logger().error(f'创建日志文件失败: {exc}')
            self._csv_file = None
            self._csv_writer = None

    def _close_current_log(self):
        if not self._csv_file:
            return
        log_path = self._current_log_path
        try:
            if self._mode_change_events:
                self._csv_file.write('\n# ==================== 模式切换事件 ====================\n')
                for event in self._mode_change_events:
                    self._csv_file.write(
                        f'# {event["timestamp"]:.3f}: {event["from_mode"]} -> {event["to_mode"]} '
                        f'(armed={event["armed"]})\n'
                    )
                self._csv_file.write(f'# 共 {len(self._mode_change_events)} 次模式切换\n')
            self._csv_file.flush()
            self._csv_file.close()
            saved_name = log_path.name if log_path is not None else 'unknown'
            self.get_logger().info(
                f'📁 日志已保存: {saved_name} ({self._record_count} 条, {len(self._mode_change_events)} 次模式切换)'
            )
            if log_path and log_path.exists():
                gz_path = log_path.with_suffix('.csv.gz')
                try:
                    with open(log_path, 'rb') as f_in, gzip.open(gz_path, 'wb') as f_out:
                        shutil.copyfileobj(f_in, f_out)
                    log_path.unlink(missing_ok=True)
                    self.get_logger().info(f'🗜️ 已压缩: {gz_path.name}')
                except Exception as exc:
                    self.get_logger().warn(f'压缩失败，保留原始 CSV: {exc}')
        except Exception as exc:
            self.get_logger().error(f'关闭日志文件失败: {exc}')
        finally:
            self._csv_file = None
            self._csv_writer = None
            self._current_log_path = None
            self._mode_change_events = []

    # =========================================================================
    # ROS 2 话题回调
    # =========================================================================
    @staticmethod
    def _stamp_to_seconds(stamp) -> float:
        if stamp is None:
            return 0.0
        sec = float(getattr(stamp, 'sec', 0.0) or 0.0)
        nanosec = float(getattr(stamp, 'nanosec', 0.0) or 0.0)
        return sec + nanosec * 1e-9

    def _pose_callback(self, msg: PoseStamped):
        self._pose_x = float(msg.pose.position.x)
        self._pose_y = float(msg.pose.position.y)
        self._pose_z = float(msg.pose.position.z)
        q = msg.pose.orientation
        self._pose_roll, self._pose_pitch, self._pose_yaw = _quat_to_euler(q.x, q.y, q.z, q.w)
        self._magnetometer_yaw = self._pose_yaw

    def _velocity_callback(self, msg: TwistStamped):
        self._velocity_vx = float(msg.twist.linear.x)
        self._velocity_vy = float(msg.twist.linear.y)
        self._velocity_vz = float(msg.twist.linear.z)
        self._omega_actual = float(msg.twist.angular.z)
        self._velocity_speed = math.hypot(self._velocity_vx, self._velocity_vy)
        self._velocity_speed_3d = math.sqrt(
            self._velocity_vx ** 2 + self._velocity_vy ** 2 + self._velocity_vz ** 2
        )
        if self._velocity_speed > 0.05:
            self._velocity_yaw = math.atan2(self._velocity_vy, self._velocity_vx)

    def _usv_status_callback(self, msg: UsvStatus):
        if msg.usv_id and not self._usv_id:
            self._usv_id = str(msg.usv_id)
        self._wifi_rssi_dbm = int(getattr(msg, 'wifi_rssi_dbm', -100))
        self._wifi_link_quality = int(getattr(msg, 'wifi_link_quality', 0))
        self._battery_voltage = float(getattr(msg, 'battery_voltage', 0.0))
        self._battery_percentage = float(getattr(msg, 'battery_percentage', 0.0))
        self._in_air = bool(getattr(msg, 'in_air', False))

        new_mode = str(getattr(msg, 'mode', '') or '')
        new_armed = bool(getattr(msg, 'armed', False))
        if self._flight_mode and new_mode and new_mode != self._flight_mode:
            now_s = self.get_clock().now().nanoseconds / 1e9
            self._mode_change_events.append({
                'timestamp': now_s,
                'from_mode': self._flight_mode,
                'to_mode': new_mode,
                'armed': new_armed,
            })
        if new_mode:
            self._flight_mode = new_mode
        self._handle_armed_state_transition(new_armed)

    def _handle_armed_state_transition(self, new_armed: bool):
        """
        分阶段自动归档：
        - 解锁 (False -> True) 且未在执行导航任务时：自动开启 `armed_flight` 日志记录起飞/爬升/盘旋全过程；
        - 上锁 (True -> False) 时：立即封存并压缩当前日志，确保降落收尾不丢数据。
        """
        prev_armed = self._is_armed
        self._is_armed = bool(new_armed)
        if self._is_armed and not prev_armed:
            if not self._is_navigating and not self._is_armed_recording:
                self._is_armed_recording = True
                self._goal_id = 0
                self._record_count = 0
                self._goal_count = 0
                self._start_new_log(0, 'armed_flight')
                self.get_logger().info('🟢 检测到解锁，自动开启起飞/盘旋阶段飞行日志 (armed_flight)')
        elif (not self._is_armed) and prev_armed:
            if self._is_armed_recording or self._is_navigating:
                self._is_armed_recording = False
                self._is_navigating = False
                self._is_paused = False
                self.get_logger().info('🔒 检测到上锁，自动封存飞行日志')
                self._close_current_log()

    def _flight_state_callback(self, msg: String):
        try:
            data = json.loads(msg.data) if msg and msg.data else {}
            vt = str(data.get('vehicle_type', '')).strip().lower()
            if vt:
                self._vehicle_type = canonical_vehicle_type(vt, default=self._vehicle_type)
            pm = str(data.get('platform_mode', '')).strip().lower()
            if pm in ('2d', '3d'):
                self._platform_mode = pm
            if 'flight_action' in data:
                self._flight_action = str(data['flight_action'] or 'idle')
            if 'takeoff_ready' in data:
                self._takeoff_ready = bool(data['takeoff_ready'])
            if 'protection_locked' in data:
                self._protection_locked = bool(data['protection_locked'])
            if 'reach_xy_threshold' in data and data['reach_xy_threshold'] is not None:
                self._reach_xy_threshold = float(data['reach_xy_threshold'])
            if 'reach_z_threshold' in data and data['reach_z_threshold'] is not None:
                self._reach_z_threshold = float(data['reach_z_threshold'])
        except Exception:
            pass

    def _telemetry_status_callback(self, msg: String):
        try:
            data = json.loads(msg.data) if msg and msg.data else {}
            vt = str(data.get('vehicle_type', '')).strip().lower()
            if vt:
                self._vehicle_type = canonical_vehicle_type(vt, default=self._vehicle_type)
            pm = str(data.get('platform_mode', '')).strip().lower()
            if pm in ('2d', '3d'):
                self._platform_mode = pm
            mode = str(data.get('mode', '') or '')
            if mode and not self._flight_mode:
                self._flight_mode = mode
            if 'armed' in data:
                self._handle_armed_state_transition(bool(data['armed']))
        except Exception:
            pass

    def _nav_goal_callback(self, msg: NavigationGoal):
        tx = float(msg.target_pose.pose.position.x)
        ty = float(msg.target_pose.pose.position.y)
        tz = float(msg.target_pose.pose.position.z)
        gid = int(getattr(msg, 'goal_id', 0))
        is_new_goal = (gid != self._goal_id)

        if is_new_goal:
            anchor_tol = max(3.0, 2.5 * self._reach_xy_threshold)
            if (
                self._prev_goal_target is not None
                and self._prev_goal_id is not None
                and gid == self._prev_goal_id + 1
                and math.hypot(self._pose_x - self._prev_goal_target[0], self._pose_y - self._prev_goal_target[1]) <= anchor_tol
                and math.hypot(tx - self._prev_goal_target[0], ty - self._prev_goal_target[1]) > 1.0
            ):
                self._route_start = self._prev_goal_target
            else:
                self._route_start = (self._pose_x, self._pose_y, self._pose_z)
            self._prev_goal_target = (tx, ty, tz)
            self._prev_goal_id = gid

        self._target_x = tx
        self._target_y = ty
        self._target_z = tz
        self._goal_id = gid
        self._nav_mode = int(getattr(msg, 'nav_mode', 0))
        task_name = getattr(msg, 'task_name', None)
        now_s = self.get_clock().now().nanoseconds / 1e9

        if self._is_paused:
            self._is_paused = False

        if not self._is_navigating:
            # 若此前处于解锁起飞/盘旋记录态，先封存 armed_flight 日志，再独立开启正式任务日志（互不污染评分）
            if self._is_armed_recording:
                self._is_armed_recording = False
                self._close_current_log()
            self._is_navigating = True
            self._is_paused = False
            self._record_count = 0
            self._goal_count = 1
            self._start_new_log(self._goal_id, task_name)
        elif is_new_goal:
            self._goal_count += 1
            self._nav_event = f'new_goal:{gid}'

        self._current_task_name = task_name
        self._last_goal_time = now_s

    def _raw_cmd_callback(self, msg: TwistStamped):
        self._raw_cmd_vx = float(msg.twist.linear.x)
        self._raw_cmd_vy = float(msg.twist.linear.y)
        self._raw_cmd_vz = float(msg.twist.linear.z)
        self._raw_cmd_omega = float(msg.twist.angular.z)
        self._raw_cmd_stamp_s = self._stamp_to_seconds(msg.header.stamp) or (self.get_clock().now().nanoseconds / 1e9)

    def _final_cmd_callback(self, msg: TwistStamped):
        self._cmd_vx = float(msg.twist.linear.x)
        self._cmd_vy = float(msg.twist.linear.y)
        self._cmd_vz = float(msg.twist.linear.z)
        self._cmd_omega = float(msg.twist.angular.z)
        self._omega_cmd = self._cmd_omega

    def _rl_cmd_callback(self, msg: TwistStamped):
        self._rl_cmd_vx = float(msg.twist.linear.x)
        self._rl_cmd_vy = float(msg.twist.linear.y)
        self._rl_cmd_vz = float(msg.twist.linear.z)
        self._rl_cmd_omega = float(msg.twist.angular.z)
        self._rl_cmd_stamp_s = self._stamp_to_seconds(msg.header.stamp) or (self.get_clock().now().nanoseconds / 1e9)
        if abs(self._cmd_vx) < 1e-6 and abs(self._cmd_omega) < 1e-6:
            self._cmd_vx = self._rl_cmd_vx
            self._cmd_vz = self._rl_cmd_vz
            self._cmd_omega = self._rl_cmd_omega
            self._omega_cmd = self._rl_cmd_omega

    def _rl_encounter_type_callback(self, msg: Int8):
        self._rl_encounter_type_index = int(msg.data)

    def _rl_model_info_callback(self, msg: String):
        try:
            self._rl_model_info = json.loads(msg.data)
            vt = str(self._rl_model_info.get('vehicle_type', '')).strip().lower()
            if vt:
                self._vehicle_type = canonical_vehicle_type(vt, default=self._vehicle_type)
        except Exception:
            pass

    def _feedback_callback(self, msg: NavigationFeedback):
        self._distance_to_goal = float(msg.distance_to_goal)
        self._heading_error_rad = float(getattr(msg, 'heading_error', 0.0))
        if self._is_navigating:
            self._last_goal_time = self.get_clock().now().nanoseconds / 1e9

    def _debug_callback(self, msg):
        self._mpc_solve_time = float(getattr(msg, 'solve_time_ms', 0.0))
        self._mpc_cost = float(getattr(msg, 'cost', 0.0))
        self._mpc_pred_theta = float(getattr(msg, 'mpc_pred_theta', 0.0))
        self._active_controller = str(getattr(msg, 'active_controller', self._active_controller))

    def _fleet_neighbors_callback(self, msg: FleetNeighborPoses):
        if msg.target_usv_id and self._usv_id and msg.target_usv_id != self._usv_id:
            return
        updated: Dict[str, dict] = {}
        for nb in msg.neighbors:
            if not nb.usv_id or nb.usv_id == self._usv_id:
                continue
            updated[str(nb.usv_id)] = {
                'x': float(nb.x),
                'y': float(nb.y),
                'z': float(getattr(nb, 'z', 0.0) or 0.0),
                'yaw': float(nb.yaw),
                'vx': float(nb.vx),
                'vy': float(nb.vy),
                'vz': float(getattr(nb, 'vz', 0.0) or 0.0),
                'vehicle_type': str(getattr(nb, 'vehicle_type', '') or ''),
                'safety_radius': float(getattr(nb, 'safety_radius', 0.0) or 0.0),
            }
        self._neighbor_data = updated
        self._apf_neighbor_count = len(updated)

    def _cancel_navigation_callback(self, msg: Bool):
        if msg.data and self._is_navigating:
            self._is_paused = True

    def _stop_navigation_callback(self, msg: Bool):
        if msg.data and self._is_navigating:
            self._is_navigating = False
            self._is_paused = False
            self._close_current_log()

    def _result_callback(self, msg: NavigationResult):
        message = str(getattr(msg, 'message', '') or '')
        goal_id = int(getattr(msg, 'goal_id', 0))
        success = bool(getattr(msg, 'success', False))

        if ('已暂停' in message or '等待恢复' in message) and self._is_navigating:
            self._is_paused = True
        elif ('已停止' in message or '任务停止' in message) and self._is_navigating:
            self._is_navigating = False
            self._is_paused = False
            self._close_current_log()
        elif (success or '成功到达' in message or '已到达' in message) and self._is_navigating:
            self._last_goal_time = self.get_clock().now().nanoseconds / 1e9
            self._nav_event = f'arrived:{goal_id}:{message}'
        elif '已通过' in message and self._is_navigating:
            self._last_goal_time = self.get_clock().now().nanoseconds / 1e9
            self._nav_event = f'passed:{goal_id}:{message}'

    # =========================================================================
    # 10Hz 采样与立体几何计算
    # =========================================================================
    def _compute_route_and_neighbor_metrics(self) -> Tuple[float, float, float, float, float, float]:
        """返回 `(cte_signed, path_theta, route_progress, min_xy, min_3d, min_dz, min_ellip)`。"""
        cte_signed = 0.0
        path_theta = 0.0
        route_progress = 0.0
        if self._route_start is not None and self._goal_id > 0:
            sx, sy, _ = self._route_start
            rdx = self._target_x - sx
            rdy = self._target_y - sy
            rlen = math.hypot(rdx, rdy)
            if rlen > 1e-4:
                path_theta = math.atan2(rdy, rdx)
                ux, uy = rdx / rlen, rdy / rlen
                rx, ry = self._pose_x - sx, self._pose_y - sy
                cte_signed = (rx * rdy - ry * rdx) / rlen
                route_progress = max(0.0, min(1.0, (rx * ux + ry * uy) / rlen))

        own_spec = get_vehicle_spec(self._vehicle_type)
        min_xy = -1.0
        min_3d = -1.0
        min_dz = -1.0
        min_ellip = -1.0
        primary_nb_id = ''

        for nid, nb in self._neighbor_data.items():
            dx = float(nb['x']) - self._pose_x
            dy = float(nb['y']) - self._pose_y
            dz = abs(float(nb['z']) - self._pose_z)
            d_xy = math.hypot(dx, dy)
            d_3d = math.sqrt(d_xy * d_xy + dz * dz)

            nb_vt = nb.get('vehicle_type', '')
            nb_spec = get_vehicle_spec(nb_vt) if nb_vt else own_spec
            nb_r_xy = float(nb.get('safety_radius', 0.0)) or nb_spec.radius_xy
            nb_r_z = nb_spec.radius_z
            sum_r_xy = max(own_spec.radius_xy + nb_r_xy, 1e-3)
            sum_r_z = max(own_spec.radius_z + nb_r_z, 1e-3)

            if self._platform_mode == '2d' or not own_spec.is_3d:
                ellip = d_xy / sum_r_xy
            else:
                ellip = math.sqrt((d_xy / sum_r_xy) ** 2 + (dz / sum_r_z) ** 2)

            if min_xy < 0.0 or d_xy < min_xy:
                min_xy = d_xy
            if min_3d < 0.0 or d_3d < min_3d:
                min_3d = d_3d
            if min_ellip < 0.0 or ellip < min_ellip:
                min_ellip = ellip
                min_dz = dz
                primary_nb_id = nid

        self._orca_closest_distance = min_xy
        self._orca_primary_neighbor_id = primary_nb_id
        return cte_signed, path_theta, route_progress, min_xy, min_3d, min_dz, min_ellip

    def _log_data(self):
        now_s = self.get_clock().now().nanoseconds / 1e9
        if self._is_navigating:
            if not self._is_paused:
                idle_time = now_s - self._last_goal_time
                if idle_time > self._idle_timeout:
                    self._is_navigating = False
                    self._is_paused = False
                    self.get_logger().info(
                        f'⏹️ 空闲 {idle_time:.1f}s 自动封存导航日志 ({self._record_count} 条, {self._goal_count} 个航点)'
                    )
                    self._close_current_log()
                    # 任务完成后若仍在空中解锁盘旋/待降落，无缝续记 armed_flight 日志直到上锁
                    if self._is_armed:
                        self._is_armed_recording = True
                        self._goal_id = 0
                        self._record_count = 0
                        self._start_new_log(0, 'armed_flight')
                    return
        elif not self._is_armed_recording:
            return

        if self._csv_writer is None:
            return

        self._raw_cmd_age_s = (now_s - self._raw_cmd_stamp_s) if self._raw_cmd_stamp_s > 0.0 else -1.0
        self._rl_cmd_age_s = (now_s - self._rl_cmd_stamp_s) if self._rl_cmd_stamp_s > 0.0 else -1.0
        self._rl_cmd_active = 0.0 <= self._rl_cmd_age_s <= 0.5

        if self._goal_id > 0:
            dx = self._target_x - self._pose_x
            dy = self._target_y - self._pose_y
            dz = self._target_z - self._pose_z
            self._distance_to_goal = math.hypot(dx, dy)
            self._dz_to_goal = dz
            self._distance_3d = math.sqrt(dx * dx + dy * dy + dz * dz)
            if self._distance_to_goal > 1e-3:
                self._heading_error_rad = _wrap_pi(math.atan2(dy, dx) - self._pose_yaw)

        cte_signed, path_theta, route_progress, min_xy, min_3d, min_dz, min_ellip = (
            self._compute_route_and_neighbor_metrics()
        )
        self._cross_track_error = cte_signed
        self._path_theta = path_theta
        yaw_diff = _wrap_pi(self._velocity_yaw - self._magnetometer_yaw)

        # 为了兼容 nav_report_html 对 GUIDED 巡航段的筛选：PX4 OFFBOARD 任务执行期等价映射为 OFFBOARD
        flight_mode_str = self._flight_mode or ('OFFBOARD' if self._is_navigating else 'HOLD')

        row_data = [
            f'{now_s:.3f}',
            f'{self._pose_x:.4f}',
            f'{self._pose_y:.4f}',
            f'{math.degrees(self._pose_yaw):.2f}',
            f'{self._velocity_vx:.4f}',
            f'{self._velocity_vy:.4f}',
            f'{self._velocity_speed:.4f}',
            f'{math.degrees(self._velocity_yaw):.2f}',
            f'{math.degrees(self._magnetometer_yaw):.2f}',
            f'{self._target_x:.4f}',
            f'{self._target_y:.4f}',
            f'{self._goal_id}',
            f'{self._cmd_vx:.4f}',
            f'{self._cmd_vy:.4f}',
            f'{self._cmd_omega:.4f}',
            f'{self._raw_cmd_vx:.4f}',
            f'{self._raw_cmd_vy:.4f}',
            f'{self._raw_cmd_omega:.4f}',
            f'{self._raw_cmd_age_s:.3f}',
            f'{self._rl_cmd_vx:.4f}',
            f'{self._rl_cmd_vy:.4f}',
            f'{self._rl_cmd_omega:.4f}',
            f'{self._rl_cmd_age_s:.3f}',
            f'{1 if self._rl_cmd_active else 0}',
            f'{self._cmd_vx - self._raw_cmd_vx:.4f}',
            f'{self._cmd_vy - self._raw_cmd_vy:.4f}',
            f'{self._cmd_omega - self._raw_cmd_omega:.4f}',
            f'{self._rl_encounter_type_index}',
            f'{self._distance_to_goal:.4f}',
            f'{math.degrees(self._heading_error_rad):.2f}',
            f'{math.degrees(yaw_diff):.2f}',
            f'{self._mpc_solve_time:.2f}',
            f'{self._mpc_cost:.4f}',
            f'{math.degrees(self._mpc_pred_theta):.2f}',
            f'{self._active_controller}',
            f'{self._omega_actual:.4f}',
            f'{self._omega_cmd:.4f}',
            f'{self._cross_track_error:.4f}',
            f'{math.degrees(self._path_theta):.2f}',
            f'{flight_mode_str}',
            f'{1 if self._is_armed else 0}',
            f'{self._current_tau_omega:.3f}',
            f'{1 if self._ampc_enabled else 0}',
            f'{self._ampc_tau_estimated:.4f}',
            f'{self._ampc_tau_confidence:.3f}',
            f'{self._ampc_omega_measured:.4f}',
            f'{self._ampc_saturation_ratio:.3f}',
            f'{self._ampc_heading_noise:.4f}',
            f'{self._ampc_rebuild_count}',
            f'{1 if self._ampc_converged else 0}',
            f'{self._nav_mode}',
            f'{1 if self._orca_active else 0}',
            f'{self._orca_closest_distance:.3f}',
            f'{self._orca_encounter_type}',
            f'{self._orca_encounter_type_raw}',
            f'{self._orca_commit_side}',
            f'{self._orca_linear_correction:.4f}',
            f'{self._orca_angular_correction:.4f}',
            f'{1 if self._orca_hard_brake_active else 0}',
            f'{self._apf_neighbor_count}',
            f'{self._orca_rel_bearing_deg:.2f}',
            f'{self._orca_rel_course_deg:.2f}',
            f'{self._orca_rel_speed:.3f}',
            f'{self._orca_tcpa:.3f}',
            f'{self._orca_dcpa:.3f}',
            f'{self._orca_primary_neighbor_id}',
            f'{1 if self._orca_escape_active else 0}',
            f'{self._orca_escape_phase}',
            f'{self._orca_escape_direction}',
            f'{self._orca_escape_count}',
            f'{self._wifi_rssi_dbm}',
            f'{self._wifi_link_quality}',
            f'{self._nav_event}',
        ]

        sorted_neighbors = sorted(self._neighbor_data.items(), key=lambda x: x[0])
        for i in range(self._max_neighbor_slots):
            if i < len(sorted_neighbors):
                nid, nb = sorted_neighbors[i]
                row_data.extend([
                    f'{nid}',
                    f'{nb["x"]:.4f}', f'{nb["y"]:.4f}',
                    f'{math.degrees(nb["yaw"]):.2f}',
                    f'{nb["vx"]:.4f}', f'{nb["vy"]:.4f}',
                ])
            else:
                row_data.extend(['', '0', '0', '0', '0', '0'])

        # === v21 异构 2D/3D 进化列 ===
        row_data.extend([
            f'{self._vehicle_type}',
            f'{self._platform_mode}',
            f'{self._pose_z:.4f}',
            f'{math.degrees(self._pose_roll):.2f}',
            f'{math.degrees(self._pose_pitch):.2f}',
            f'{self._velocity_vz:.4f}',
            f'{self._velocity_speed_3d:.4f}',
            f'{self._target_z:.4f}',
            f'{self._dz_to_goal:.4f}',
            f'{self._distance_3d:.4f}',
            f'{self._reach_xy_threshold:.3f}',
            f'{self._reach_z_threshold:.3f}',
            f'{self._flight_action}',
            f'{1 if self._takeoff_ready else 0}',
            f'{1 if self._protection_locked else 0}',
            f'{1 if self._in_air else 0}',
            f'{self._rl_cmd_vz:.4f}',
            f'{self._cmd_vz:.4f}',
            f'{route_progress:.4f}',
            f'{min_xy:.3f}',
            f'{min_3d:.3f}',
            f'{min_dz:.3f}',
            f'{min_ellip:.4f}',
            f'{self._battery_voltage:.2f}',
            f'{self._battery_percentage:.1f}',
        ])

        for i in range(self._max_neighbor_slots):
            if i < len(sorted_neighbors):
                _, nb = sorted_neighbors[i]
                row_data.extend([
                    f'{nb["z"]:.4f}',
                    f'{nb["vz"]:.4f}',
                    f'{nb["vehicle_type"]}',
                    f'{nb["safety_radius"]:.3f}',
                ])
            else:
                row_data.extend(['0', '0', '', '0'])

        self._csv_writer.writerow(row_data)
        self._record_count += 1
        self._nav_event = ''

    def _flush_file(self):
        if self._csv_file:
            self._csv_file.flush()

    def destroy_node(self):
        self._close_current_log()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = LogCollectorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
