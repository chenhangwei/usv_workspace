#!/usr/bin/env python3
# -*- coding: utf-8 -*-
#
# Copyright (c) 2026 chenhangwei
# 
# This file is part of the USV Workspace project.
# 
# Implementation of formation controller.
#
# Author: chenhangwei
# Date: 2026-02-13
"""
编队控制器模块

实现 Leader-Follower 编队控制：
- 领队按正常导航任务运动
- 跟随者根据领队实时位置+航向+编队偏移量自动计算目标坐标
- 支持 人字形(V-Shape)、一字形(Line)、菱形(Diamond)、三角形(Triangle)、S形(S-Shape)

坐标系说明：
- 沿领队航向方向为 "along" (前后)
- 垂直于领队航向方向为 "cross" (左右)
- 左侧为负 cross，右侧为正 cross
- 跟随者在领队后方，along 为负值
"""

import math
from dataclasses import dataclass, field
from enum import IntEnum
from typing import Any, Dict, List, Optional, Tuple

from common_utils import (
    FormationCalculator,
    FormationOffset,
    FormationType,
    FormationYawMode,
    ThreadSafeDict,
    assign_followers_to_slots,
    local_offset_to_enu,
    validate_heterogeneous_spacing,
)


@dataclass
class FormationState:
    """编队状态"""
    group_id: str = "default"
    active: bool = False
    leader_id: str = ""
    follower_ids: List[str] = field(default_factory=list)
    formation_type: FormationType = FormationType.V_SHAPE
    spacing_along: float = 1.0      # 前后间距 / 环绕半径 (m)
    spacing_cross: float = 1.0      # 左右间距 / 摆动振幅 (m)
    spacing_vertical: float = 0.0   # 垂直分层间距 (m, 3D 立体编队)
    morph_duration: float = 5.0     # 队形切换平滑过渡时长 (s)
    orbit_angular_vel: float = 0.0  # 公转角速度 (rad/s)
    breathing_amp: float = 0.0      # 呼吸伸缩幅度比例
    breathing_period: float = 8.0   # 呼吸周期 (s)
    wave_3d_amp: float = 0.0        # 3D 垂直波浪振幅 (m)
    wave_3d_period: float = 8.0     # 3D 垂直波浪周期 (s)
    yaw_mode: FormationYawMode = FormationYawMode.FOLLOW_LEADER
    sync_start_time: float = 0.0    # 全局同步起始时间戳 (Chrony 秒)
    update_rate: float = 10.0       # 更新频率 (Hz)
    leader_timeout: float = 3.0     # 领队超时 (s)
    follower_speed: float = 0.0     # 跟随者速度 (0=使用默认)

    # 运行时状态
    last_leader_update: float = 0.0
    leader_position: Optional[Tuple[float, float]] = None
    leader_yaw: float = 0.0
    leader_velocity: float = 0.0


class FormationController:
    """
    编队控制器
    
    负责：
    1. 管理编队配置状态
    2. 订阅领队状态并计算跟随者目标点
    3. 通过 NavigationGoal 话题下发跟随者目标
    4. 安全保护 (领队超时/跟随者偏差过大)
    """

    # 安全距离 (m)：跟随者间距小于此值时警告
    SAFETY_DISTANCE = 0.5
    # 偏差阈值 (m)：跟随者与目标偏差超过此值时警告
    DEVIATION_THRESHOLD = 5.0
    # 目标更新最小距离阈值 (m)：新目标与上次发送目标距离低于此值时跳过发送，防止刷屏
    TARGET_UPDATE_THRESHOLD = 0.05
    # 偏差警告限频间隔 (s)：同一跟随者偏差过大警告最小打印间隔
    DEVIATION_WARN_INTERVAL = 5.0
    # S形编队参数
    S_SHAPE_PERIOD = 10.0        # S形摆动周期 (秒)，一个完整正弦周期
    S_SHAPE_PHASE_STEP = math.pi / 2  # 相邻跟随者之间的相位差 (rad)

    # 跟随者动态调速参数
    SPEED_GAIN_DEVIATION = 0.15    # 偏差追赶增益: 每米偏差增加的速度 (m/s per m)
    SPEED_MAX_MULTIPLIER = 2.0     # 最大速度倍率 (相对于领队速度)
    SPEED_MIN = 0.10               # 最小巡航速度 (m/s)
    SPEED_UPDATE_INTERVAL = 0.5    # 速度更新最小间隔 (s)
    YAW_RATE_SMOOTHING = 0.3       # 航向变化率平滑系数 (EMA alpha)

    def __init__(self, node, group_id: str = "default"):
        """
        初始化编队控制器
        
        Args:
            node: GroundStationNode 实例
            group_id: 编队组 ID
        """
        self.node = node
        self.group_id = group_id
        self.state = FormationState(group_id=group_id)
        self._offsets: List[FormationOffset] = []  # 缓存的偏移量
        self._timer = None  # 领队状态中转定时器
        self._follower_deviation = ThreadSafeDict()  # 跟随者偏差 (来自 follower_status)
        self._s_shape_start_time: float = 0.0  # S形编队启动时间

        # ===== 方案 A: USV 端计算 — GS 仅做配置下发 + 领队状态中转 =====
        # 编队配置发布者 (per follower): /{follower_id}/formation/config
        self._config_pubs: Dict = {}
        # 领队状态中转发布者 (per follower): /{follower_id}/formation/leader_state
        self._leader_relay_pubs: Dict = {}
        # 领队状态订阅 (订阅 /{leader_id}/usv_state)
        self._leader_state_sub = None
        # 跟随者状态订阅 (per follower): /{follower_id}/formation/follower_status
        self._follower_status_subs: Dict = {}
        # 领队状态监控
        self._last_leader_yaw: Optional[float] = None
        self._last_yaw_time: float = 0.0
        self._leader_yaw_rate: float = 0.0

    def configure(
        self,
        leader_id: str,
        follower_ids: List[str],
        formation_type: FormationType,
        spacing_along: float = 1.0,
        spacing_cross: float = 1.0,
        update_rate: float = 10.0,
        leader_timeout: float = 3.0,
        follower_speed: float = 0.0,
        spacing_vertical: float = 0.0,
        morph_duration: float = 5.0,
        orbit_angular_vel: float = 0.0,
        breathing_amp: float = 0.0,
        breathing_period: float = 8.0,
        wave_3d_amp: float = 0.0,
        wave_3d_period: float = 8.0,
        yaw_mode: int = 0,
        optimize_slots: bool = True,
    ) -> bool:
        """配置 3D 异构编队参数（含最优无交叉指派与安全包络校验）。"""
        if not leader_id:
            self.node.get_logger().error("编队配置失败：未指定领队")
            return False
        if not follower_ids:
            self.node.get_logger().error("编队配置失败：无跟随者")
            return False
        if leader_id in follower_ids:
            self.node.get_logger().error("编队配置失败：领队不能同时是跟随者")
            return False

        self.state.leader_id = leader_id
        self.state.follower_ids = list(follower_ids)
        self.state.formation_type = FormationType(formation_type)
        self.state.spacing_along = max(0.3, float(spacing_along))
        self.state.spacing_cross = max(0.3, float(spacing_cross))
        self.state.spacing_vertical = float(spacing_vertical)
        self.state.morph_duration = max(0.0, float(morph_duration))
        self.state.orbit_angular_vel = float(orbit_angular_vel)
        self.state.breathing_amp = max(0.0, min(0.6, float(breathing_amp)))
        self.state.breathing_period = max(1.0, float(breathing_period))
        self.state.wave_3d_amp = max(0.0, float(wave_3d_amp))
        self.state.wave_3d_period = max(1.0, float(wave_3d_period))
        self.state.yaw_mode = FormationYawMode(int(yaw_mode))
        self.state.update_rate = max(1.0, min(20.0, float(update_rate)))
        self.state.leader_timeout = max(1.0, float(leader_timeout))
        self.state.follower_speed = max(0.0, float(follower_speed))
        self.state.sync_start_time = self._now()

        # 预计算 3D 偏移量
        self._offsets = FormationCalculator.compute_offsets(
            self.state.formation_type,
            len(self.state.follower_ids),
            self.state.spacing_along,
            self.state.spacing_cross,
            self.state.spacing_vertical,
        )

        # 最优无交叉槽位指派（基于当前在线位置与机型 2D/3D 约束）
        if optimize_slots:
            self._optimize_follower_slot_order()

        # 异构安全包络校验
        self._check_heterogeneous_safety()

        self.node.get_logger().info(
            f"编队配置完成: 领队={leader_id}, "
            f"跟随者={self.state.follower_ids}, "
            f"队形={self.state.formation_type.name}, "
            f"3D间距=({self.state.spacing_along}m, {self.state.spacing_cross}m, dz={self.state.spacing_vertical}m), "
            f"morph={self.state.morph_duration}s"
        )
        return True

    def _optimize_follower_slot_order(self) -> None:
        """按最小总位移与 2D/3D 高度兼容自动重排 follower_ids 对应槽位。"""
        usv_states = getattr(self.node, 'usv_states', {}) or {}
        leader_st = usv_states.get(self.state.leader_id)
        if not leader_st or not self._offsets:
            return
        lpos = leader_st.get('position', {}) or {}
        lx, ly, lz = float(lpos.get('x', 0.0)), float(lpos.get('y', 0.0)), float(lpos.get('z', 0.0))
        lyaw = float(leader_st.get('yaw', 0.0))

        slot_world = [local_offset_to_enu(lx, ly, lz, lyaw, off) for off in self._offsets]
        current_pos: Dict[str, Tuple[float, float, float]] = {}
        pmodes: Dict[str, str] = {}
        for fid in self.state.follower_ids:
            st = usv_states.get(fid, {}) or {}
            pos = st.get('position', {}) or {}
            if 'x' in pos and 'y' in pos:
                current_pos[fid] = (float(pos.get('x', 0.0)), float(pos.get('y', 0.0)), float(pos.get('z', 0.0)))
            pmodes[fid] = str(st.get('platform_mode', '3d')).lower()

        if current_pos:
            self.state.follower_ids = assign_followers_to_slots(
                self.state.follower_ids, current_pos, slot_world, pmodes
            )

    def _check_heterogeneous_safety(self) -> None:
        """校验异构载具安全包络间距，若过近则输出建议放大倍率警告。"""
        usv_states = getattr(self.node, 'usv_states', {}) or {}
        leader_r = float((usv_states.get(self.state.leader_id, {}) or {}).get('safety_radius', 0.5) or 0.5)
        follower_radii = [
            float((usv_states.get(fid, {}) or {}).get('safety_radius', 0.5) or 0.5)
            for fid in self.state.follower_ids
        ]
        ok, scale = validate_heterogeneous_spacing(self._offsets, follower_radii, leader_radius=leader_r)
        if not ok:
            self.node.get_logger().warn(
                f"⚠️ 异构编队间距小于安全包络！建议将间距放大至少 {scale:.2f}x "
                f"(leader_r={leader_r:.2f}m, follower_r={[round(r, 2) for r in follower_radii]})"
            )

    def set_leader_path(self, waypoints: List[Dict]) -> bool:
        """
        设置领队导航路径 (已废弃，领队现由集群任务控制)
        
        保留填充方法以兼容旧调用，无实际效果。
        """
        self.node.get_logger().info("编队模式：领队路径已由集群导航任务控制，忽略 set_leader_path 调用")
        return False

    def start(self) -> bool:
        """
        启动编队跟随 (方案 A: USV 端计算)
        
        GS 端仅执行:
        1. 向每个跟随者 USV 发布 FormationConfig
        2. 启动领队 usv_state → follower formation/leader_state 的中转
        3. 订阅跟随者的 formation/follower_status 用于监控
        
        Returns:
            是否成功启动
        """
        if self.state.active:
            self.node.get_logger().warn("编队已在运行中")
            return False

        if not self.state.leader_id or not self.state.follower_ids:
            self.node.get_logger().error("编队未配置，无法启动")
            return False

        # 检查领队是否在线
        leader_status = self.node.usv_states.get(self.state.leader_id)
        if not leader_status or not leader_status.get('connected', False):
            self.node.get_logger().error(f"领队 {self.state.leader_id} 不在线，无法启动编队")
            return False

        self.state.active = True
        self.state.last_leader_update = self._now()
        self._follower_deviation.clear()
        self._last_leader_yaw = None
        self._leader_yaw_rate = 0.0
        self._s_shape_start_time = self._now()

        # ========== 1. 创建 FormationConfig 发布者并发送配置 ==========
        from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
        from common_interfaces.msg import FormationConfig as FormationConfigMsg

        qos_transient = QoSProfile(depth=1)
        qos_transient.reliability = ReliabilityPolicy.RELIABLE
        qos_transient.durability = DurabilityPolicy.TRANSIENT_LOCAL

        for fid in self.state.follower_ids:
            config_topic = f'/{fid}/formation/config'
            if fid not in self._config_pubs:
                self._config_pubs[fid] = self.node.create_publisher(
                    FormationConfigMsg, config_topic, qos_transient
                )
        # 所有发布者就绪后统一发送一次配置
        self._publish_formation_config(active=True)

        # ========== 2. 创建领队状态中转: leader usv_state → follower leader_state ==========
        from common_interfaces.msg import UsvStatus
        from rclpy.qos import HistoryPolicy

        qos_relay = QoSProfile(depth=10)
        qos_relay.reliability = ReliabilityPolicy.RELIABLE

        # 订阅领队的 usv_state (已通过 domain_bridge 到达 Domain 99)
        leader_topic = f'/{self.state.leader_id}/usv_state'
        if self._leader_state_sub is not None:
            self.node.destroy_subscription(self._leader_state_sub)
        self._leader_state_sub = self.node.create_subscription(
            UsvStatus,
            leader_topic,
            self._relay_leader_state_callback,
            qos_relay,
        )

        # 为每个跟随者创建 leader_state 发布者
        for fid in self.state.follower_ids:
            relay_topic = f'/{fid}/formation/leader_state'
            if fid not in self._leader_relay_pubs:
                self._leader_relay_pubs[fid] = self.node.create_publisher(
                    UsvStatus, relay_topic, qos_relay
                )

        # ========== 3. 订阅跟随者的编队状态反馈 ==========
        from std_msgs.msg import String
        for fid in self.state.follower_ids:
            status_topic = f'/{fid}/formation/follower_status'
            if fid not in self._follower_status_subs:
                self._follower_status_subs[fid] = self.node.create_subscription(
                    String,
                    status_topic,
                    lambda msg, f=fid: self._follower_status_callback(f, msg),
                    10,
                )

        # ========== 4. 启动领队超时监控定时器 (1Hz) ==========
        if self._timer is not None:
            self._timer.cancel()
            self.node.destroy_timer(self._timer)
        self._timer = self.node.create_timer(
            1.0,
            self._leader_timeout_check,
        )

        self.node.get_logger().info(
            f"🚀 编队模式启动 (USV端计算): {self.state.formation_type.name}, "
            f"领队={self.state.leader_id}, "
            f"跟随者={list(self.state.follower_ids)}, "
            f"配置已下发, 领队状态中转已启动"
        )

        # 更新跟随者的导航状态显示为 "跟随中"
        for fid in self.state.follower_ids:
            self.node.ros_signal.nav_status_update.emit(fid, "跟随中")

        self._emit_formation_status("running")
        return True

    def stop(self, reason: str = "手动停止") -> None:
        """停止编队跟随 (方案 A: 通知 USV 端停止)"""
        if not self.state.active:
            return

        self.state.active = False

        # 1. 向跟随者发送 active=false 的配置 (USV 端收到后自动停止)
        self._publish_formation_config(active=False)

        # 2. 停止领队超时监控定时器
        if self._timer is not None:
            self._timer.cancel()
            self.node.destroy_timer(self._timer)
            self._timer = None

        # 3. 停止领队状态中转
        if self._leader_state_sub is not None:
            self.node.destroy_subscription(self._leader_state_sub)
            self._leader_state_sub = None

        # 4. 清理中转发布者
        for pub in self._leader_relay_pubs.values():
            self.node.destroy_publisher(pub)
        self._leader_relay_pubs.clear()

        # 5. 清理配置发布者
        for pub in self._config_pubs.values():
            self.node.destroy_publisher(pub)
        self._config_pubs.clear()

        # 6. 清理跟随者状态订阅
        for sub in self._follower_status_subs.values():
            self.node.destroy_subscription(sub)
        self._follower_status_subs.clear()

        self._follower_deviation.clear()

        # 恢复跟随者的导航状态显示为 "空闲"
        for fid in self.state.follower_ids:
            self.node.ros_signal.nav_status_update.emit(fid, "空闲")

        self.node.get_logger().info(f"编队模式已停止: {reason}")
        self._emit_formation_status("stopped")

    def update_formation_type(self, formation_type: FormationType, morph_duration: Optional[float] = None) -> None:
        """运行中平滑切换队形（自动重排最优无交叉槽位）。"""
        self.state.formation_type = FormationType(formation_type)
        if morph_duration is not None:
            self.state.morph_duration = max(0.0, float(morph_duration))
        self._offsets = FormationCalculator.compute_offsets(
            self.state.formation_type,
            len(self.state.follower_ids),
            self.state.spacing_along,
            self.state.spacing_cross,
            self.state.spacing_vertical,
        )
        self._optimize_follower_slot_order()
        self._check_heterogeneous_safety()
        if self.state.active:
            self._publish_formation_config(active=True)
        self.node.get_logger().info(
            f"编队队形切换为: {self.state.formation_type.name} (morph={self.state.morph_duration}s)"
        )
        self._emit_formation_status("running")

    def update_spacing(
        self,
        spacing_along: float,
        spacing_cross: float,
        spacing_vertical: Optional[float] = None,
    ) -> None:
        """运行中平滑调整 3D 间距"""
        self.state.spacing_along = max(0.3, float(spacing_along))
        self.state.spacing_cross = max(0.3, float(spacing_cross))
        if spacing_vertical is not None:
            self.state.spacing_vertical = float(spacing_vertical)
        self._offsets = FormationCalculator.compute_offsets(
            self.state.formation_type,
            len(self.state.follower_ids),
            self.state.spacing_along,
            self.state.spacing_cross,
            self.state.spacing_vertical,
        )
        self._check_heterogeneous_safety()
        if self.state.active:
            self._publish_formation_config(active=True)
        self.node.get_logger().info(
            f"编队间距更新: along={self.state.spacing_along}m, "
            f"cross={self.state.spacing_cross}m, dz={self.state.spacing_vertical}m"
        )

    def update_dynamic_params(
        self,
        orbit_angular_vel: Optional[float] = None,
        breathing_amp: Optional[float] = None,
        breathing_period: Optional[float] = None,
        wave_3d_amp: Optional[float] = None,
        wave_3d_period: Optional[float] = None,
        yaw_mode: Optional[int] = None,
    ) -> None:
        """运行中动态调整公转/呼吸/3D波浪/航向演绎算子。"""
        if orbit_angular_vel is not None:
            self.state.orbit_angular_vel = float(orbit_angular_vel)
        if breathing_amp is not None:
            self.state.breathing_amp = max(0.0, min(0.6, float(breathing_amp)))
        if breathing_period is not None:
            self.state.breathing_period = max(1.0, float(breathing_period))
        if wave_3d_amp is not None:
            self.state.wave_3d_amp = max(0.0, float(wave_3d_amp))
        if wave_3d_period is not None:
            self.state.wave_3d_period = max(1.0, float(wave_3d_period))
        if yaw_mode is not None:
            self.state.yaw_mode = FormationYawMode(int(yaw_mode))
        self.state.sync_start_time = self._now()
        if self.state.active:
            self._publish_formation_config(active=True)
        self._emit_formation_status("running")

    def is_active(self) -> bool:
        """编队是否在运行"""
        return self.state.active

    def get_state(self) -> FormationState:
        """获取编队状态"""
        return self.state

    def get_formation_info(self) -> Dict:
        """获取编队信息 (用于 GUI 显示)"""
        type_names = {
            FormationType.V_SHAPE: "人字形",
            FormationType.LINE: "一字形",
            FormationType.COLUMN: "纵列",
            FormationType.DIAMOND: "菱形",
            FormationType.TRIANGLE: "三角形",
            FormationType.S_SHAPE: "S形",
            FormationType.ESCORT: "护卫",
            FormationType.MOTHERSHIP_ESCORT: "母舰立体护航",
            FormationType.SKY_WATER_MIRROR: "天地镜像",
            FormationType.HELIX_3D: "3D螺旋阶梯",
            FormationType.CROWN_3D: "立体皇冠",
        }
        return {
            'group_id': self.group_id,
            'active': self.state.active,
            'leader_id': self.state.leader_id,
            'follower_ids': list(self.state.follower_ids),
            'formation_type': self.state.formation_type,
            'formation_type_name': type_names.get(self.state.formation_type, "未知"),
            'spacing_along': self.state.spacing_along,
            'spacing_cross': self.state.spacing_cross,
            'spacing_vertical': self.state.spacing_vertical,
            'morph_duration': self.state.morph_duration,
            'orbit_angular_vel': self.state.orbit_angular_vel,
            'breathing_amp': self.state.breathing_amp,
            'wave_3d_amp': self.state.wave_3d_amp,
            'yaw_mode': int(self.state.yaw_mode),
            'follower_count': len(self.state.follower_ids),
            'offsets': [(o.along, o.cross, o.vertical) for o in self._offsets],
            'deviations': dict(self._follower_deviation),
        }

    # ==================== 内部方法 ====================

    def _now(self) -> float:
        """当前 ROS 时钟秒值"""
        return self.node.get_clock().now().nanoseconds / 1e9

    def _formation_update_callback(self) -> None:
        """
        [已废弃] 原 GS 端编队计算循环，已迁移到 USV 端 formation_follower_node。
        保留空方法以兼容旧代码引用。
        """
        pass

    def _relay_leader_state_callback(self, msg) -> None:
        """
        领队状态中转回调

        订阅领队的 usv_state，原样转发到每个跟随者的 formation/leader_state 话题。
        GS 不做任何计算，仅作为 Domain Bridge 的补充中转。
        """
        # 更新 GS 端监控用的领队状态（兼容 PX4 UsvStatus 的 pose / twist 结构）
        pos = msg.pose.position
        vel = msg.twist.linear
        self.state.leader_position = (float(pos.x), float(pos.y))
        self.state.leader_yaw = float(msg.yaw)
        self.state.leader_velocity = math.sqrt(float(vel.x) ** 2 + float(vel.y) ** 2)
        self.state.last_leader_update = self._now()

        # 转发到每个跟随者
        for fid, pub in self._leader_relay_pubs.items():
            try:
                pub.publish(msg)
            except Exception as e:
                self.node.get_logger().warn(f"领队状态中转失败 → {fid}: {e}")

    def _leader_timeout_check(self) -> None:
        """
        领队超时监控 (1Hz)

        如果领队状态长时间未更新，通知 USV 端停止编队。
        USV 端也有独立的超时检测，这里是 GS 端的冗余保护。
        """
        if not self.state.active:
            return

        now = self._now()
        if self.state.last_leader_update > 0:
            elapsed = now - self.state.last_leader_update
            if elapsed > self.state.leader_timeout * 2:
                self.node.get_logger().warn(
                    f"⚠️ 领队 {self.state.leader_id} 超时 "
                    f"({elapsed:.1f}s)，GS 端主动停止编队"
                )
                self.stop("领队超时 (GS 端检测)")

    def _publish_formation_config(self, active: bool) -> None:
        """
        向所有跟随者发布/更新 FormationConfig

        使用 TRANSIENT_LOCAL QoS，确保后加入的跟随者也能收到最新配置。
        """
        from common_interfaces.msg import FormationConfig as FormationConfigMsg

        config = FormationConfigMsg()
        config.leader_id = self.state.leader_id
        config.follower_ids = list(self.state.follower_ids)
        config.formation_type = int(self.state.formation_type)
        config.spacing_along = float(self.state.spacing_along)
        config.spacing_cross = float(self.state.spacing_cross)
        config.spacing_vertical = float(self.state.spacing_vertical)
        config.morph_duration = float(self.state.morph_duration)
        config.orbit_angular_vel = float(self.state.orbit_angular_vel)
        config.breathing_amp = float(self.state.breathing_amp)
        config.breathing_period = float(self.state.breathing_period)
        config.wave_3d_amp = float(self.state.wave_3d_amp)
        config.wave_3d_period = float(self.state.wave_3d_period)
        config.yaw_mode = int(self.state.yaw_mode)
        config.sync_start_time = float(self.state.sync_start_time or self._now())
        config.update_rate = float(self.state.update_rate)
        config.leader_timeout = float(self.state.leader_timeout)
        config.follower_speed = float(self.state.follower_speed)
        config.active = active
        config.timestamp = self.node.get_clock().now().to_msg()

        for fid, pub in self._config_pubs.items():
            try:
                pub.publish(config)
                self.node.get_logger().info(
                    f"编队配置{'下发' if active else '停止'} → {fid}: "
                    f"type={self.state.formation_type.name}, "
                    f"spacing=({self.state.spacing_along}m, {self.state.spacing_cross}m)"
                )
            except Exception as e:
                self.node.get_logger().error(f"编队配置发布失败 → {fid}: {e}")

    def _follower_status_callback(self, follower_id: str, msg) -> None:
        """
        跟随者编队状态反馈回调

        解析跟随者报告的偏差等信息，更新 GS 端监控状态。
        """
        import json
        try:
            info = json.loads(msg.data)
            dev = info.get('deviation', 0.0)
            self._follower_deviation[follower_id] = dev
            status = info.get('status', '')
            if status == 'stopped':
                self.node.get_logger().info(f"跟随者 {follower_id} 报告编队已停止")
        except (json.JSONDecodeError, Exception) as e:
            self.node.get_logger().warn(f"解析跟随者 {follower_id} 状态失败: {e}")

    def _emit_formation_status(self, status: str) -> None:
        """向 GUI 发送编队状态"""
        info = self.get_formation_info()
        info['status'] = status
        info['group_id'] = self.group_id
        self.node.ros_signal.formation_status_update.emit(info)

    # ==================== 队形预览 (静态方法，供 UI 使用) ====================

    @staticmethod
    def get_formation_preview(
        formation_type: FormationType,
        num_followers: int,
        spacing_along: float,
        spacing_cross: float,
    ) -> List[Tuple[float, float]]:
        """
        获取编队预览坐标 (领队在原点)
        
        Returns:
            坐标列表 [(x,y), ...]，第一个为领队 (0,0)，后续为跟随者
        """
        offsets = FormationCalculator.compute_offsets(
            formation_type, num_followers, spacing_along, spacing_cross
        )
        # 在预览中，along 对应 Y 轴 (向上为前), cross 对应 X 轴 (向右为正)
        result = [(0.0, 0.0)]  # 领队
        for idx, off in enumerate(offsets):
            cross = off.cross
            # S形预览：在静态列基础上叠加正弦波快照，让用户看到S形效果
            if formation_type == FormationType.S_SHAPE:
                phase = idx * (math.pi / 2)
                cross = spacing_cross * math.sin(phase)
            result.append((cross, off.along))
        return result


class FormationManager:
    """
    多编队组管理器
    
    管理多个独立的编队组，每组有自己的领队、跟随者、队形和路径。
    每个组使用独立的 FormationController 实例。
    一个 USV 只能属于一个组（作为领队或跟随者）。
    """

    def __init__(self, node):
        self.node = node
        self._groups: Dict[str, FormationController] = {}  # group_id → controller

    def configure_groups(self, group_configs: List[Dict]) -> bool:
        """
        配置所有编队组
        
        Args:
            group_configs: 编队组配置列表，每个元素为 dict，包含:
                group_id, leader_id, follower_ids, formation_type,
                spacing_along, spacing_cross, update_rate, leader_timeout,
                follower_speed
        
        Returns:
            是否所有组配置成功
        """
        # 验证：每个 USV 只能属于一个组
        usv_assignments: Dict[str, str] = {}  # usv_id → group_id
        for cfg in group_configs:
            group_id = cfg.get('group_id', '')
            leader = cfg.get('leader_id', '')
            followers = cfg.get('follower_ids', [])
            for usv_id in [leader] + followers:
                if usv_id in usv_assignments:
                    self.node.get_logger().error(
                        f"USV {usv_id} 同时在编队组 '{usv_assignments[usv_id]}' "
                        f"和 '{group_id}' 中，配置失败"
                    )
                    return False
                usv_assignments[usv_id] = group_id

        # 停止现有组
        self.stop_all("重新配置")
        self._groups.clear()

        # 创建各组控制器
        for cfg in group_configs:
            group_id = cfg.get('group_id', f"group_{len(self._groups) + 1}")
            controller = FormationController(self.node, group_id=group_id)
            success = controller.configure(
                leader_id=cfg.get('leader_id', ''),
                follower_ids=cfg.get('follower_ids', []),
                formation_type=cfg.get('formation_type', 0),
                spacing_along=cfg.get('spacing_along', 1.0),
                spacing_cross=cfg.get('spacing_cross', 1.0),
                update_rate=cfg.get('update_rate', 10.0),
                leader_timeout=cfg.get('leader_timeout', 3.0),
                follower_speed=cfg.get('follower_speed', 0.0),
                spacing_vertical=cfg.get('spacing_vertical', 0.0),
                morph_duration=cfg.get('morph_duration', 5.0),
                orbit_angular_vel=cfg.get('orbit_angular_vel', 0.0),
                breathing_amp=cfg.get('breathing_amp', 0.0),
                breathing_period=cfg.get('breathing_period', 8.0),
                wave_3d_amp=cfg.get('wave_3d_amp', 0.0),
                wave_3d_period=cfg.get('wave_3d_period', 8.0),
                yaw_mode=cfg.get('yaw_mode', 0),
            )
            if not success:
                self.node.get_logger().error(f"编队组 '{group_id}' 配置失败")
                return False

            self._groups[group_id] = controller

        self.node.get_logger().info(
            f"多编队配置完成: {len(self._groups)} 个组, "
            f"共 {len(usv_assignments)} 艘 USV"
        )
        return True

    def start_all(self) -> bool:
        """启动所有编队组"""
        success = True
        for gid, ctrl in self._groups.items():
            if not ctrl.start():
                self.node.get_logger().error(f"编队组 '{gid}' 启动失败")
                success = False
        return success

    def stop_all(self, reason: str = "手动停止") -> None:
        """停止所有编队组"""
        for ctrl in self._groups.values():
            if ctrl.is_active():
                ctrl.stop(reason)

    def stop_group(self, group_id: str, reason: str = "手动停止") -> None:
        """停止指定编队组"""
        if group_id in self._groups:
            self._groups[group_id].stop(reason)

    def is_any_active(self) -> bool:
        """是否有任何编队组在运行"""
        return any(ctrl.is_active() for ctrl in self._groups.values())

    def get_active_count(self) -> int:
        """获取活跃组数"""
        return sum(1 for ctrl in self._groups.values() if ctrl.is_active())

    def get_group_count(self) -> int:
        """获取总组数"""
        return len(self._groups)

    def get_group(self, group_id: str) -> Optional[FormationController]:
        """获取指定编队组控制器"""
        return self._groups.get(group_id)

    def get_all_groups_info(self) -> List[Dict]:
        """获取所有组信息"""
        return [ctrl.get_formation_info() for ctrl in self._groups.values()]

    def update_formation_type_all(self, formation_type: FormationType) -> None:
        """所有活跃组切换队形"""
        for ctrl in self._groups.values():
            if ctrl.is_active():
                ctrl.update_formation_type(formation_type)

    def update_spacing_all(self, along: float, cross: float) -> None:
        """所有活跃组调整间距"""
        for ctrl in self._groups.values():
            if ctrl.is_active():
                ctrl.update_spacing(along, cross)

    def get_all_follower_ids(self) -> set:
        """获取所有编队组的跟随者 ID 集合"""
        result = set()
        for ctrl in self._groups.values():
            result.update(ctrl.state.follower_ids)
        return result

    def get_all_leader_ids(self) -> set:
        """获取所有编队组的领队 ID 集合"""
        result = set()
        for ctrl in self._groups.values():
            if ctrl.state.leader_id:
                result.add(ctrl.state.leader_id)
        return result

