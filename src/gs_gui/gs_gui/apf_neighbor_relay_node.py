#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import json
import math
import os
import re
import time
import importlib
from typing import Dict, List, Set

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSDurabilityPolicy, QoSProfile, QoSReliabilityPolicy

from geometry_msgs.msg import PoseStamped
from geometry_msgs.msg import TwistStamped
from std_msgs.msg import String

import yaml

_common_msgs = importlib.import_module('common_interfaces.msg')
FleetNeighborPoses = getattr(_common_msgs, 'FleetNeighborPoses')
NeighborPose = getattr(_common_msgs, 'NeighborPose')

_VEHICLE_TYPE_ALIASES = {
    'usv': 'usv_diff',
    'usv_diff': 'usv_diff',
    'boat': 'usv_diff',
    'diff_boat': 'usv_diff',
    'rover_differential': 'usv_diff',
    'flying_sphere': 'flying_sphere',
    'vector_sphere': 'vector_sphere',
    'sphere': 'flying_sphere',
    'uav': 'flying_sphere',
    'bionic_dolphin': 'bionic_dolphin',
    'dolphin': 'bionic_dolphin',
    'bionic_airship': 'bionic_airship',
    'airship': 'bionic_airship',
}

_VEHICLE_SAFETY_RADIUS = {
    'bionic_airship': 17.5,
    'bionic_dolphin': 3.125,
    'flying_sphere': 1.125,
    'vector_sphere': 1.125,
    'usv_diff': 0.375,
    'usv': 0.375,
}
_VEHICLE_DETECT_RADIUS = {
    'bionic_airship': 220.0,
    'bionic_dolphin': 45.0,
    'flying_sphere': 25.0,
    'vector_sphere': 25.0,
    'usv_diff': 12.0,
    'usv': 12.0,
}


def _infer_vehicle_type_from_model_name(model_name: str) -> str:
    low = str(model_name or '').strip().lower()
    if 'airship' in low:
        return 'bionic_airship'
    if 'dolphin' in low:
        return 'bionic_dolphin'
    if 'vector_sphere' in low:
        return 'vector_sphere'
    if 'sphere' in low:
        return 'flying_sphere'
    if 'usv_rl' in low or 'usv_diff' in low or 'boat' in low:
        return 'usv_diff'
    return ''


class ApfNeighborRelayNode(Node):
    """GS 侧统一邻船位姿聚合节点。"""

    def __init__(self):
        super().__init__('apf_neighbor_relay_node')

        self.declare_parameter('fleet_config_file', '')
        self.declare_parameter('usv_ids', [])
        self.declare_parameter('source_pose_topic_suffix', 'local_position/pose_from_gps')
        self.declare_parameter('source_velocity_topic_suffix', 'local_position/velocity_local')
        self.declare_parameter('apf_neighbors_topic_suffix', 'apf/neighbors')
        self.declare_parameter('publish_rate', 10.0)
        self.declare_parameter('neighbor_timeout', 0.8)
        self.declare_parameter('max_neighbor_distance', 60.0)
        self.declare_parameter('layer_separation_z', 0.0)
        self.declare_parameter('prefer_velocity_topic', True)
        self.declare_parameter('velocity_estimation_min_dt', 0.05)
        self.declare_parameter('velocity_smoothing_alpha', 0.35)
        self.declare_parameter('max_estimated_speed', 3.0)

        self._fleet_config_file = str(self.get_parameter('fleet_config_file').value or '')
        self._usv_ids = [str(x) for x in (self.get_parameter('usv_ids').value or []) if str(x)]
        self._source_pose_topic_suffix = str(
            self.get_parameter('source_pose_topic_suffix').value or 'local_position/pose_from_gps'
        )
        self._source_velocity_topic_suffix = str(
            self.get_parameter('source_velocity_topic_suffix').value or 'local_position/velocity_local'
        )
        self._neighbors_topic_suffix = str(
            self.get_parameter('apf_neighbors_topic_suffix').value or 'apf/neighbors'
        )
        self._publish_rate = float(self.get_parameter('publish_rate').value or 10.0)
        self._neighbor_timeout = float(self.get_parameter('neighbor_timeout').value or 0.8)
        self._max_neighbor_distance = float(self.get_parameter('max_neighbor_distance').value or 60.0)
        self._layer_separation_z = float(self.get_parameter('layer_separation_z').value or 0.0)
        self._prefer_velocity_topic = bool(self.get_parameter('prefer_velocity_topic').value)
        self._safety_radius: Dict[str, float] = {}
        self._vel_min_dt = float(self.get_parameter('velocity_estimation_min_dt').value or 0.05)
        self._vel_alpha = float(self.get_parameter('velocity_smoothing_alpha').value or 0.35)
        self._max_estimated_speed = float(self.get_parameter('max_estimated_speed').value or 3.0)

        self._qos_best_effort = QoSProfile(depth=10, reliability=QoSReliabilityPolicy.BEST_EFFORT)
        self._qos_reliable = QoSProfile(depth=10, reliability=QoSReliabilityPolicy.RELIABLE)
        self._qos_transient = QoSProfile(
            depth=1,
            reliability=QoSReliabilityPolicy.RELIABLE,
            durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
        )

        self._registered_ids: Set[str] = set()
        self._vehicle_type: Dict[str, str] = {}
        self._latest_pose: Dict[str, Dict[str, float]] = {}
        self._pose_subs = []
        self._vel_subs = []
        self._tele_subs = []
        self._fs_subs = []
        self._model_subs = []
        self._neighbor_pubs = {}

        if not self._usv_ids:
            self._usv_ids = self._load_usv_ids_from_fleet_config(self._fleet_config_file)

        for usv_id in self._usv_ids:
            self._register_usv(usv_id)

        # 动态自动发现任意独立启动的 usv_N 实例
        self._discovery_timer = self.create_timer(2.0, self._discover_dynamic_usvs)

        if self._publish_rate > 0.0:
            self._timer = self.create_timer(1.0 / self._publish_rate, self._publish_neighbors)

        self.get_logger().info(
            f'APF邻船聚合已启动: 初始 usv_ids={sorted(self._registered_ids)} (支持动态发现), '
            f'pose_suffix={self._source_pose_topic_suffix}, '
            f'vel_suffix={self._source_velocity_topic_suffix}, neighbors_suffix={self._neighbors_topic_suffix}, '
            f'rate={self._publish_rate:.1f}Hz'
        )

    def _register_usv(self, usv_id: str):
        if not usv_id or usv_id in self._registered_ids:
            return
        self._registered_ids.add(usv_id)
        if usv_id not in self._usv_ids:
            self._usv_ids.append(usv_id)

        pose_topic = f'/{usv_id}/{self._source_pose_topic_suffix}'.replace('//', '/')
        sub = self.create_subscription(
            PoseStamped,
            pose_topic,
            lambda msg, uid=usv_id: self._pose_callback(msg, uid),
            self._qos_best_effort,
        )
        self._pose_subs.append(sub)

        vel_topic = f'/{usv_id}/{self._source_velocity_topic_suffix}'.replace('//', '/')
        vel_sub = self.create_subscription(
            TwistStamped,
            vel_topic,
            lambda msg, uid=usv_id: self._velocity_callback(msg, uid),
            self._qos_best_effort,
        )
        self._vel_subs.append(vel_sub)

        tele_topic = f'/{usv_id}/telemetry/status'.replace('//', '/')
        tele_sub = self.create_subscription(
            String,
            tele_topic,
            lambda msg, uid=usv_id: self._telemetry_status_callback(msg, uid),
            self._qos_reliable,
        )
        self._tele_subs.append(tele_sub)

        fs_topic = f'/{usv_id}/flight_state'.replace('//', '/')
        fs_sub = self.create_subscription(
            String,
            fs_topic,
            lambda msg, uid=usv_id: self._flight_state_callback(msg, uid),
            self._qos_reliable,
        )
        self._fs_subs.append(fs_sub)

        model_topic = f'/{usv_id}/rl_policy/model_info'.replace('//', '/')
        model_sub = self.create_subscription(
            String,
            model_topic,
            lambda msg, uid=usv_id: self._model_info_callback(msg, uid),
            self._qos_transient,
        )
        self._model_subs.append(model_sub)

        pub_topic = f'/{usv_id}/{self._neighbors_topic_suffix}'.replace('//', '/')
        self._neighbor_pubs[usv_id] = self.create_publisher(FleetNeighborPoses, pub_topic, self._qos_best_effort)

    def _apply_live_vehicle_type(self, usv_id: str, raw_vt: str, source: str):
        vt = _VEHICLE_TYPE_ALIASES.get(str(raw_vt or '').strip().lower(), str(raw_vt or '').strip().lower())
        if not vt:
            return
        prev_vt = self._vehicle_type.get(usv_id, '')
        prev_r = self._safety_radius.get(usv_id)
        self._vehicle_type[usv_id] = vt
        if vt in _VEHICLE_SAFETY_RADIUS:
            new_r = _VEHICLE_SAFETY_RADIUS[vt]
            self._safety_radius[usv_id] = new_r
            if prev_vt != vt or (prev_r is not None and abs(prev_r - new_r) > 1e-4):
                self.get_logger().info(
                    f'🔄 动态同步 {usv_id} 真实机架 ({source}): '
                    f'{prev_vt or "unknown"}->{vt}, safety_radius={prev_r}->{new_r}m'
                )

    def _telemetry_status_callback(self, msg: String, usv_id: str):
        """动态同步机载真实 vehicle_type 与对应物理碰撞半径，避免读取静态 usv_fleet.yaml 错配。"""
        try:
            data = json.loads(msg.data) if msg and msg.data else {}
            vt = str(data.get('vehicle_type', '')).strip().lower()
            if vt:
                self._apply_live_vehicle_type(usv_id, vt, 'telemetry/status')
        except Exception:
            pass

    def _flight_state_callback(self, msg: String, usv_id: str):
        """从 usv_control_node 发布的高频 flight_state 中同步真实机架类型。"""
        try:
            data = json.loads(msg.data) if msg and msg.data else {}
            vt = str(data.get('vehicle_type', '')).strip().lower()
            if vt:
                self._apply_live_vehicle_type(usv_id, vt, 'flight_state')
        except Exception:
            pass

    def _model_info_callback(self, msg: String, usv_id: str):
        """从 policy_inference_node (transient_local) 同步机架类型与 RL 模型。"""
        try:
            data = json.loads(msg.data) if msg and msg.data else {}
            vt = str(data.get('vehicle_type', '')).strip().lower()
            if not vt:
                vt = _infer_vehicle_type_from_model_name(data.get('model_name', ''))
            if vt:
                self._apply_live_vehicle_type(usv_id, vt, 'rl_policy/model_info')
        except Exception:
            pass

    def _discover_dynamic_usvs(self):
        suffix = '/' + self._source_pose_topic_suffix.lstrip('/')
        pattern = re.compile(r'^/(usv_\w+)' + re.escape(suffix) + r'$')
        for topic_name, _ in self.get_topic_names_and_types():
            m = pattern.match(topic_name)
            if m:
                uid = m.group(1)
                if uid not in self._registered_ids:
                    self._register_usv(uid)
                    self.get_logger().info(f'动态发现并接入邻船载具: {uid}')

    def _velocity_callback(self, msg, usv_id: str):
        now_sec = time.time()
        state = self._latest_pose.get(usv_id, {})

        vx = float(msg.twist.linear.x)
        vy = float(msg.twist.linear.y)
        vz = float(msg.twist.linear.z)
        speed = math.hypot(vx, vy)
        if self._max_estimated_speed > 0.0 and speed > self._max_estimated_speed:
            scale = self._max_estimated_speed / max(speed, 1e-6)
            vx *= scale
            vy *= scale

        state['vx'] = vx
        state['vy'] = vy
        state['vz'] = vz
        state['vel_stamp_sec'] = now_sec
        self._latest_pose[usv_id] = state

    def _load_usv_ids_from_fleet_config(self, config_path: str) -> List[str]:
        candidate_paths = []
        if config_path:
            candidate_paths.append(config_path)
        candidate_paths.append(os.path.expanduser('~/usv_workspace/src/gs_bringup/config/usv_fleet.yaml'))

        for path in candidate_paths:
            if not path or not os.path.exists(path):
                continue
            try:
                with open(path, 'r', encoding='utf-8') as f:
                    cfg = yaml.safe_load(f) or {}
                fleet = cfg.get('usv_fleet', {})
                ids = [uid for uid, item in fleet.items() if isinstance(item, dict) and item.get('enabled', True)]
                for uid, item in fleet.items():
                    if isinstance(item, dict):
                        if 'safety_radius' in item:
                            try:
                                self._safety_radius[uid] = float(item['safety_radius'])
                            except Exception:
                                pass
                        if 'vehicle_type' in item:
                            try:
                                self._vehicle_type[uid] = str(item['vehicle_type']).strip().lower()
                            except Exception:
                                pass
                if ids:
                    self.get_logger().info(f'已从 fleet 配置加载 USV 列表: {ids}, 安全半径: {self._safety_radius}')
                    return sorted(ids)
            except Exception as exc:
                self.get_logger().warn(f'读取 fleet 配置失败: {path}, {exc}')

        return []

    def _pose_callback(self, msg, usv_id: str):
        now_sec = time.time()
        prev = self._latest_pose.get(usv_id)
        
        # DEBUG
        self.get_logger().debug(f"Received pose from {usv_id}")

        q = msg.pose.orientation
        siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        yaw = math.atan2(siny_cosp, cosy_cosp)

        x = float(msg.pose.position.x)
        y = float(msg.pose.position.y)
        z = float(msg.pose.position.z)
        vx = 0.0
        vy = 0.0
        vz = 0.0

        use_diff_fallback = True
        if prev is not None and self._prefer_velocity_topic:
            vel_stamp = float(prev.get('vel_stamp_sec', 0.0))
            if (now_sec - vel_stamp) <= self._neighbor_timeout:
                vx = float(prev.get('vx', 0.0))
                vy = float(prev.get('vy', 0.0))
                vz = float(prev.get('vz', 0.0))
                use_diff_fallback = False

        if prev is not None and use_diff_fallback:
            dt = now_sec - float(prev.get('stamp_sec', now_sec))
            if dt >= self._vel_min_dt:
                raw_vx = (x - float(prev['x'])) / dt
                raw_vy = (y - float(prev['y'])) / dt
                raw_vz = (z - float(prev.get('z', z))) / dt
                speed = math.hypot(raw_vx, raw_vy)
                if self._max_estimated_speed > 0.0 and speed > self._max_estimated_speed:
                    scale = self._max_estimated_speed / max(speed, 1e-6)
                    raw_vx *= scale
                    raw_vy *= scale
                prev_vx = float(prev.get('vx', 0.0))
                prev_vy = float(prev.get('vy', 0.0))
                prev_vz = float(prev.get('vz', 0.0))
                alpha = max(0.0, min(1.0, self._vel_alpha))
                vx = (1.0 - alpha) * prev_vx + alpha * raw_vx
                vy = (1.0 - alpha) * prev_vy + alpha * raw_vy
                vz = (1.0 - alpha) * prev_vz + alpha * raw_vz
            else:
                vx = float(prev.get('vx', 0.0))
                vy = float(prev.get('vy', 0.0))
                vz = float(prev.get('vz', 0.0))

        self._latest_pose[usv_id] = {
            'x': x,
            'y': y,
            'z': z,
            'yaw': float(yaw),
            'vx': float(vx),
            'vy': float(vy),
            'vz': float(vz),
            'vel_stamp_sec': float(prev.get('vel_stamp_sec', 0.0)) if prev else 0.0,
            'stamp_sec': now_sec,
        }

    def _publish_neighbors(self):
        now_sec = time.time()

        for target_usv in self._usv_ids:
            target_pose = self._latest_pose.get(target_usv)
            if not target_pose or 'stamp_sec' not in target_pose:
                self.get_logger().debug(f"No target pose for {target_usv}")
                continue

            out = FleetNeighborPoses()
            out.header.stamp = self.get_clock().now().to_msg()
            out.header.frame_id = 'map'
            out.target_usv_id = target_usv

            neighbors = []
            for other_usv, other_pose in self._latest_pose.items():
                if other_usv == target_usv:
                    continue
                if 'stamp_sec' not in other_pose:
                    continue
                if now_sec - other_pose['stamp_sec'] > self._neighbor_timeout:
                    continue

                # 若显式配置了正的层间距则过滤，默认 0.0 保留全 3D 椭球感知由机载 3D RL 自主决策
                dz = abs(float(target_pose.get('z', 0.0)) - float(other_pose.get('z', 0.0)))
                if self._layer_separation_z > 0.0 and dz > self._layer_separation_z:
                    continue

                dx = target_pose['x'] - other_pose['x']
                dy = target_pose['y'] - other_pose['y']
                dist = math.hypot(dx, dy)
                target_vt = self._vehicle_type.get(target_usv, '')
                other_vt = self._vehicle_type.get(other_usv, '')
                r_sum = self._safety_radius.get(target_usv, 1.5) + self._safety_radius.get(other_usv, 1.5)
                vt_detect = max(
                    _VEHICLE_DETECT_RADIUS.get(target_vt, self._max_neighbor_distance),
                    _VEHICLE_DETECT_RADIUS.get(other_vt, self._max_neighbor_distance),
                )
                eff_max_dist = max(self._max_neighbor_distance, vt_detect, r_sum * 3.0 + 6.0)
                if eff_max_dist > 0.0 and dist > eff_max_dist:
                    continue

                item = NeighborPose()
                item.usv_id = other_usv
                item.x = other_pose['x']
                item.y = other_pose['y']
                if hasattr(item, 'z'):
                    item.z = float(other_pose.get('z', 0.0))
                item.yaw = other_pose['yaw']
                item.vx = float(other_pose.get('vx', 0.0))
                item.vy = float(other_pose.get('vy', 0.0))
                if hasattr(item, 'vz'):
                    item.vz = float(other_pose.get('vz', 0.0))
                if hasattr(item, 'vehicle_type'):
                    item.vehicle_type = str(self._vehicle_type.get(other_usv, ''))
                if hasattr(item, 'safety_radius'):
                    item.safety_radius = float(self._safety_radius.get(other_usv, 0.0))
                item.stamp = out.header.stamp
                neighbors.append(item)

            out.neighbors = neighbors
            pub = self._neighbor_pubs.get(target_usv)
            if pub is not None:
                self.get_logger().debug(f"Publishing {len(neighbors)} neighbors for {target_usv}")
                pub.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = ApfNeighborRelayNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
