#!/usr/bin/env python3
# -*- coding: utf-8 -*-
#
# Copyright (c) 2026 chenhangwei
#
# This file is part of the USV Workspace project.
#
# Cross-airframe target-point occupancy detection and temporary yielding coordinator.

"""
全机架目标点占用检测与临时让位协调器 (TargetOccupancyYieldManager)

解决多载体协同中的经典死锁问题：
当活跃载体 A 正在前往目标点 G_A，而另一台处于空闲驻留 / 已到点等待状态的载体 B
恰好停留在 G_A 的安全碰撞包络内（对全部机架均有 2*R_xy > reach_xy），
载体 A 的避障策略会拒绝闯入 B 的安全半径，导致 A 围绕 G_A 无限盘旋无法到点。

工作机制：
1. 实时扫描所有未到点的活跃导航目标 G_A 与所有空闲/驻留态载体 B；
2. 若 B 位于 G_A 的 2D/3D 排斥包络内且 A 已进入前瞻触发距离：
   - 记录 B 的原始驻留点 P_origin；
   - 结合机架尺度（差速船 / 飞行球 / 双矢量球 / 仿生海豚 / 仿生飞艇）、A 的来向角、
     B 的当前朝向（单向推进载体优先顺向驶离）及地理围栏/邻机净空，计算最优临时让位点 P_yield；
   - 下发隔离型临时让位导航指令（不干扰 ClusterController 的步骤确认状态机），驱动 B 通过自身 RL 安全驶离；
3. 当 A 到达并离开 P_origin（P_origin 周围连续 >= 2.5s 无活跃目标且无其他设备占据）时，
   若 B 在此期间未收到新任务，自动引导 B 平滑返回 P_origin；若 A 最终停泊在 P_origin，
   B 安静驻留在 P_yield，彻底杜绝往返抢点震荡。
"""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Dict, Optional, Tuple


YIELD_STEP_CODE = 99001
YIELD_RETURN_STEP_CODE = 99002


@dataclass(frozen=True)
class AirframeYieldProfile:
    """单机架安全包络、到点阈值与最小转弯运动学参数。"""
    vehicle_type: str
    is_3d: bool
    forward_only: bool
    r_xy: float
    r_z: float
    reach_xy: float
    reach_z: float
    min_turn_r: float
    v_cruise: float


AIRFRAME_YIELD_PROFILES: Dict[str, AirframeYieldProfile] = {
    'usv_diff': AirframeYieldProfile(
        vehicle_type='usv_diff',
        is_3d=False,
        forward_only=True,
        r_xy=0.375,
        r_z=0.50,
        reach_xy=0.80,
        reach_z=0.0,
        min_turn_r=0.48,
        v_cruise=0.60,
    ),
    'flying_sphere': AirframeYieldProfile(
        vehicle_type='flying_sphere',
        is_3d=True,
        forward_only=False,
        r_xy=1.125,
        r_z=1.125,
        reach_xy=1.50,
        reach_z=0.80,
        min_turn_r=1.50,
        v_cruise=0.80,
    ),
    'vector_sphere': AirframeYieldProfile(
        vehicle_type='vector_sphere',
        is_3d=True,
        forward_only=False,
        r_xy=1.125,
        r_z=1.125,
        reach_xy=1.50,
        reach_z=0.80,
        min_turn_r=1.50,
        v_cruise=0.80,
    ),
    'bionic_dolphin': AirframeYieldProfile(
        vehicle_type='bionic_dolphin',
        is_3d=True,
        forward_only=True,
        r_xy=3.125,
        r_z=1.00,
        reach_xy=2.80,
        reach_z=1.20,
        min_turn_r=4.25,
        v_cruise=1.00,
    ),
    'bionic_airship': AirframeYieldProfile(
        vehicle_type='bionic_airship',
        is_3d=True,
        forward_only=True,
        r_xy=17.50,
        r_z=5.50,
        reach_xy=15.00,
        reach_z=8.00,
        min_turn_r=22.40,
        v_cruise=1.60,
    ),
}

_VT_MAP = {
    'usv': 'usv_diff',
    'usv_diff': 'usv_diff',
    'usv_boat': 'usv_diff',
    'boat': 'usv_diff',
    'flying_sphere': 'flying_sphere',
    'sphere': 'flying_sphere',
    'uav': 'flying_sphere',
    'vector_sphere': 'vector_sphere',
    'flying_sphere_vector': 'vector_sphere',
    'bionic_dolphin': 'bionic_dolphin',
    'dolphin': 'bionic_dolphin',
    'bionic_airship': 'bionic_airship',
    'airship': 'bionic_airship',
}


def get_airframe_yield_profile(vehicle_type: str, platform_mode: str = '') -> AirframeYieldProfile:
    vt_norm = _VT_MAP.get(str(vehicle_type or '').strip().lower(), '')
    if vt_norm in AIRFRAME_YIELD_PROFILES:
        return AIRFRAME_YIELD_PROFILES[vt_norm]
    if str(platform_mode or '').strip().lower() == '3d':
        return AIRFRAME_YIELD_PROFILES['flying_sphere']
    return AIRFRAME_YIELD_PROFILES['usv_diff']


def _wrap_angle(ang: float) -> float:
    return math.atan2(math.sin(ang), math.cos(ang))


@dataclass
class YieldRecord:
    """记录单台正在执行“临时让位 / 待机回位”的设备上下文。"""
    usv_id: str
    yielding_for_id: str
    origin_xyz: Tuple[float, float, float]
    origin_yaw: float
    yield_xyz: Tuple[float, float, float]
    phase: str  # 'yielding' | 'holding_yield' | 'returning'
    started_sec: float
    last_cmd_sec: float
    origin_clear_since: Optional[float] = None
    preserved_cache: Optional[dict] = None


class TargetOccupancyYieldManager:
    """地面站全机架目标点占用临时让位管理器。"""

    def __init__(
        self,
        node,
        *,
        return_clear_dwell_sec: float = 2.5,
        recommand_cooldown_sec: float = 3.0,
    ):
        self.node = node
        self.return_clear_dwell_sec = float(return_clear_dwell_sec)
        self.recommand_cooldown_sec = float(recommand_cooldown_sec)
        self._records: Dict[str, YieldRecord] = {}

    @property
    def records(self) -> Dict[str, YieldRecord]:
        return self._records

    def is_yielding(self, usv_id: str) -> bool:
        return usv_id in self._records

    def cancel_yield_for(self, usv_id: str) -> None:
        """当设备收到真实任务目标、暂停、停止或降落指令时，立即释放让位状态让路给真实任务。"""
        self._records.pop(usv_id, None)
        st = getattr(self.node, 'usv_states', {}).get(usv_id)
        if isinstance(st, dict):
            st['yielding_active'] = False

    def clear_all(self) -> None:
        for uid in list(self._records.keys()):
            self.cancel_yield_for(uid)

    def on_yield_goal_result(self, usv_id: str, goal_id: int, success: bool) -> bool:
        """处理隔离型让位/回位目标的到达结果；返回 True 表示已由让位器消费，无需推进集群步骤。"""
        rec = self._records.get(usv_id)
        if rec is None:
            _, step_code = self.node._parse_goal_id(int(goal_id))
            return step_code in (YIELD_STEP_CODE, YIELD_RETURN_STEP_CODE)

        _, step_code = self.node._parse_goal_id(int(goal_id))
        if step_code == YIELD_STEP_CODE:
            if success:
                rec.phase = 'holding_yield'
                try:
                    self.node.ros_signal.nav_status_update.emit(usv_id, f"↔️已让位({rec.yielding_for_id})")
                except Exception:
                    pass
                self.node.get_logger().info(
                    f"✅ [临时让位到位] {usv_id} 已离开目标区到达让位点 "
                    f"({rec.yield_xyz[0]:.1f}, {rec.yield_xyz[1]:.1f}, {rec.yield_xyz[2]:.1f})，等待 {rec.yielding_for_id} 通行"
                )
            return True

        if step_code == YIELD_RETURN_STEP_CODE:
            # 回位完成：恢复原缓存（若有已完成的步骤记录）并彻底退出让位态
            preserved = rec.preserved_cache
            self._records.pop(usv_id, None)
            if preserved is not None:
                self.node._usv_nav_target_cache[usv_id] = preserved
            else:
                self.node._usv_nav_target_cache.pop(usv_id, None)
            st = getattr(self.node, 'usv_states', {}).get(usv_id)
            if isinstance(st, dict):
                st['yielding_active'] = False
            try:
                self.node.ros_signal.nav_status_update.emit(usv_id, "待命" if preserved is None else "成功")
            except Exception:
                pass
            self.node.get_logger().info(
                f"↩️ [让位回位完成] {usv_id} 已安全返回原驻留点 "
                f"({rec.origin_xyz[0]:.1f}, {rec.origin_xyz[1]:.1f}, {rec.origin_xyz[2]:.1f})"
            )
            return True

        return False

    # -------------------- 内部查询辅助 --------------------
    def _get_profile(self, usv_id: str) -> AirframeYieldProfile:
        st = getattr(self.node, 'usv_states', {}).get(usv_id) or {}
        vt = (
            getattr(self.node, '_usv_vehicle_type', {}).get(usv_id)
            or st.get('vehicle_type')
            or 'usv_diff'
        )
        pm = (
            getattr(self.node, '_usv_platform_mode', {}).get(usv_id)
            or st.get('platform_mode')
            or ''
        )
        prof = get_airframe_yield_profile(vt, pm)
        # 融合节点运行期可能存在的动态到达阈值覆盖
        try:
            eff_xy, eff_z = self.node.get_effective_arrival_thresholds(usv_id)
            return AirframeYieldProfile(
                vehicle_type=prof.vehicle_type,
                is_3d=prof.is_3d,
                forward_only=prof.forward_only,
                r_xy=prof.r_xy,
                r_z=prof.r_z,
                reach_xy=max(float(eff_xy), 0.2),
                reach_z=max(float(eff_z), 0.0),
                min_turn_r=prof.min_turn_r,
                v_cruise=prof.v_cruise,
            )
        except Exception:
            return prof

    def _get_pose(self, usv_id: str) -> Optional[Tuple[float, float, float, float]]:
        st = getattr(self.node, 'usv_states', {}).get(usv_id)
        if not isinstance(st, dict) or not bool(st.get('connected', False)):
            return None
        pos = st.get('position')
        if isinstance(pos, dict) and ('x' in pos) and ('y' in pos):
            x = float(pos.get('x', 0.0))
            y = float(pos.get('y', 0.0))
            z = float(pos.get('z', 0.0))
        elif ('position_x' in st) and ('position_y' in st):
            x = float(st.get('position_x', 0.0))
            y = float(st.get('position_y', 0.0))
            z = float(st.get('position_z', 0.0))
        else:
            return None
        yaw = float(st.get('yaw', 0.0) or 0.0)
        return (x, y, z, yaw)

    def _is_eligible_yielder(self, usv_id: str) -> bool:
        st = getattr(self.node, 'usv_states', {}).get(usv_id)
        if not isinstance(st, dict):
            return False
        if not bool(st.get('connected', False)) or not bool(st.get('armed', False)):
            return False
        if bool(st.get('protection_locked', False)):
            return False
        fa = str(st.get('flight_action') or 'idle').strip().lower()
        if fa in ('takeoff', 'land'):
            return False
        if bool(getattr(self.node, 'random_run_enabled', False)):
            return False
        fm = getattr(self.node, 'formation_manager', None)
        if fm is not None:
            try:
                if usv_id in set(fm.get_all_follower_ids() or []):
                    return False
            except Exception:
                pass

        # 若已在让位管理中，允许被再次调整让位点（例如第二个新目标又落在了临时让位点上）
        if usv_id in self._records:
            return True

        # 核心条件：当前没有尚未到达的真实导航任务（无缓存目标，或当前缓存目标已到达驻留中）
        cached = getattr(self.node, '_usv_nav_target_cache', {}).get(usv_id)
        if cached is None:
            return True
        if bool(cached.get('paused', False)):
            return False
        return bool(cached.get('reached', False))

    def _collect_active_claimers(self) -> Dict[str, Tuple[float, float, float, AirframeYieldProfile]]:
        """收集所有正在前往未完成真实目标点的活跃载体 {uid: (gx, gy, gz, profile)}。"""
        claimers: Dict[str, Tuple[float, float, float, AirframeYieldProfile]] = {}
        cc = getattr(self.node, 'cluster_controller', None)
        if cc is not None and hasattr(cc, 'is_cluster_task_paused') and cc.is_cluster_task_paused():
            return claimers

        cache_map = getattr(self.node, '_usv_nav_target_cache', {}) or {}
        for uid, cached in list(cache_map.items()):
            if not isinstance(cached, dict):
                continue
            if bool(cached.get('reached', False)) or bool(cached.get('paused', False)):
                continue
            if bool(cached.get('is_yield_task', False)):
                continue
            pose_a = self._get_pose(uid)
            if pose_a is None:
                continue
            st_a = getattr(self.node, 'usv_states', {}).get(uid) or {}
            if not bool(st_a.get('armed', False)) or bool(st_a.get('protection_locked', False)):
                continue
            gx = cached.get('x')
            gy = cached.get('y')
            if gx is None or gy is None:
                continue
            gz = float(cached.get('z', 0.0) or 0.0)
            claimers[uid] = (float(gx), float(gy), gz, self._get_profile(uid))
        return claimers

    @staticmethod
    def _is_blocking_goal(
        pos_b: Tuple[float, float, float],
        prof_b: AirframeYieldProfile,
        goal_a: Tuple[float, float, float],
        prof_a: AirframeYieldProfile,
    ) -> Tuple[bool, float, float]:
        """判定位于 pos_b 的载体 B 是否占据了载体 A 目标点 goal_a 的到达安全区。"""
        r_xy_sum = prof_a.r_xy + prof_b.r_xy
        r_z_sum = prof_a.r_z + prof_b.r_z
        block_xy = 1.38 * r_xy_sum + 0.65 * prof_a.reach_xy
        d_xy = math.hypot(pos_b[0] - goal_a[0], pos_b[1] - goal_a[1])
        if d_xy >= block_xy:
            return False, block_xy, 0.0

        if prof_a.is_3d or prof_b.is_3d:
            block_z = 1.40 * r_z_sum + 0.55 * max(prof_a.reach_z, 0.5)
            if abs(pos_b[2] - goal_a[2]) >= block_z:
                return False, block_xy, block_z
            return True, block_xy, block_z

        return True, block_xy, 0.0

    def _select_yield_point(
        self,
        yielder_id: str,
        pose_b: Tuple[float, float, float, float],
        prof_b: AirframeYieldProfile,
        claimer_id: str,
        pose_a: Tuple[float, float, float, float],
        goal_a: Tuple[float, float, float],
        prof_a: AirframeYieldProfile,
        all_claimers: Dict[str, Tuple[float, float, float, AirframeYieldProfile]],
    ) -> Optional[Tuple[float, float, float]]:
        """在 G_A 安全包络外搜索无碰撞、不出界、顺应 B 朝向且避开 A 来向的最优临时让位点。"""
        bx, by, bz, byaw = pose_b
        ax, ay, _, _ = pose_a
        gx, gy, gz = goal_a

        r_xy_sum = prof_a.r_xy + prof_b.r_xy
        r_z_sum = prof_a.r_z + prof_b.r_z
        clear_dist_xy = max(
            1.85 * r_xy_sum + prof_a.reach_xy,
            2.25 * prof_b.min_turn_r if prof_b.forward_only else 1.50 * prof_b.min_turn_r,
            2.50,
        )

        # 3D 载体同步叠加温和上攀错层余量，加速释放三维椭球净空且绝不触碰地面底高
        if prof_b.is_3d:
            z_step = min(3.2, 1.20 * r_z_sum)
            target_z = min(max(bz, gz) + z_step, 45.0)
        else:
            target_z = 0.0

        app_dx, app_dy = gx - ax, gy - ay
        app_dist = math.hypot(app_dx, app_dy)
        app_ang = math.atan2(app_dy, app_dx) if app_dist > 1e-3 else byaw

        # 相对 A 来向角的候选侧移偏角（优先正交左右横移 ±90°/±65°，严防迎面逆行 ±180°）
        rel_deg_candidates = (90.0, -90.0, 65.0, -65.0, 115.0, -115.0, 40.0, -40.0, 0.0, 140.0, -140.0, 180.0)

        best_score = -1e9
        best_pt: Optional[Tuple[float, float, float]] = None

        all_uids = list((getattr(self.node, 'usv_states', {}) or {}).keys())

        for dist_mul in (1.0, 1.30):
            rad = clear_dist_xy * dist_mul
            for rel_deg in rel_deg_candidates:
                cand_ang = _wrap_angle(app_ang + math.radians(rel_deg))
                cx = gx + rad * math.cos(cand_ang)
                cy = gy + rad * math.sin(cand_ang)
                cz = target_z

                # 1) 地理围栏合法性校验
                try:
                    self.node._validate_target_position(cx, cy, cz)
                except Exception:
                    continue

                # 2) 评分：远离来向走廊 + 顺应 B 当前偏置与机头朝向 + 远离其他在场设备与其他活跃目标
                abs_rel = abs(rel_deg)
                # 严禁逆着 A 的来向迎头撞上去 (180° 重罚)，优先 ±90° 正交侧让
                corridor_score = -4.5 if abs_rel > 155.0 else (2.2 - 0.015 * abs(abs_rel - 85.0))

                # 顺势方向加分（若 B 当前已在 G_A 某侧，优先往同侧外推，不横穿 G_A 中心）
                off_bx, off_by = bx - gx, by - gy
                if math.hypot(off_bx, off_by) > 0.25:
                    side_align = (off_bx * math.cos(cand_ang) + off_by * math.sin(cand_ang)) / math.hypot(off_bx, off_by)
                    corridor_score += 1.1 * side_align

                # 单向推进载体顺机头方向加分（免原地掉头，立刻前飞腾空目标点！）
                if prof_b.forward_only:
                    corridor_score += 1.65 * math.cos(_wrap_angle(cand_ang - byaw))

                # 检查与其他所有在线载体的净空
                conflict_penalty = 0.0
                hard_conflict = False
                for other_id in all_uids:
                    if other_id == yielder_id:
                        continue
                    p_o = self._get_pose(other_id)
                    if p_o is None:
                        continue
                    prof_o = self._get_profile(other_id)
                    min_safe_xy = 1.45 * (prof_b.r_xy + prof_o.r_xy)
                    d_o = math.hypot(cx - p_o[0], cy - p_o[1])
                    dz_o = abs(cz - p_o[2])
                    z_separated = (prof_b.is_3d and prof_o.is_3d and dz_o >= 1.45 * (prof_b.r_z + prof_o.r_z))
                    if d_o < min_safe_xy and not z_separated:
                        if other_id != claimer_id:
                            hard_conflict = True
                            break
                        conflict_penalty += 6.0 * (1.0 - d_o / max(min_safe_xy, 0.5))
                    elif d_o < 2.2 * min_safe_xy and not z_separated:
                        conflict_penalty += 1.5 * (1.0 - d_o / (2.2 * min_safe_xy))

                if hard_conflict:
                    continue

                # 检查与所有其他活跃导航目标点 G_C 的净空（不能让位到别人的目标点上！）
                for c_uid, (cgx, cgy, cgz, c_prof) in all_claimers.items():
                    req_g_xy = 1.45 * (prof_b.r_xy + c_prof.r_xy) + c_prof.reach_xy
                    dg_xy = math.hypot(cx - cgx, cy - cgy)
                    dg_z = abs(cz - cgz)
                    z_sep_g = (prof_b.is_3d and c_prof.is_3d and dg_z >= 1.50 * (prof_b.r_z + c_prof.r_z))
                    if dg_xy < req_g_xy and not z_sep_g:
                        hard_conflict = True
                        break
                if hard_conflict:
                    continue

                total_score = corridor_score - conflict_penalty - 0.15 * (dist_mul - 1.0)
                if total_score > best_score:
                    best_score = total_score
                    best_pt = (round(cx, 2), round(cy, 2), round(cz, 2))

            if best_pt is not None:
                break

        return best_pt

    def _dispatch_isolated_goal(
        self,
        usv_id: str,
        xyz: Tuple[float, float, float],
        yaw: float,
        *,
        is_return: bool,
        yielding_for_id: str,
    ) -> bool:
        """通过标准话题发送隔离型让位/回位导航目标（标记 is_yield_task=True 隔离集群步骤状态机）。"""
        step_code = YIELD_RETURN_STEP_CODE if is_return else YIELD_STEP_CODE
        task_label = f"yield_return" if is_return else f"yield_for_{yielding_for_id}"
        ok = self.node.send_nav_goal_via_topic(
            usv_id=usv_id,
            x=float(xyz[0]),
            y=float(xyz[1]),
            z=float(xyz[2]),
            yaw=float(yaw),
            use_yaw=False,
            step=step_code,
            nav_mode=0,
            is_lookahead=False,
            task_name=task_label,
            is_yield_task=True,
        )
        if ok:
            cached = self.node._usv_nav_target_cache.get(usv_id)
            if isinstance(cached, dict):
                cached['is_yield_task'] = True
                cached['is_yield_return'] = bool(is_return)
            st = getattr(self.node, 'usv_states', {}).get(usv_id)
            if isinstance(st, dict):
                st['yielding_active'] = True
            try:
                status_txt = "↩️让位回位中" if is_return else f"↔️临时让位({yielding_for_id})"
                self.node.ros_signal.nav_status_update.emit(usv_id, status_txt)
            except Exception:
                pass
        return bool(ok)

    def _is_origin_safe_to_return(
        self,
        usv_id: str,
        origin_xyz: Tuple[float, float, float],
        prof_b: AirframeYieldProfile,
        all_claimers: Dict[str, Tuple[float, float, float, AirframeYieldProfile]],
    ) -> bool:
        """检查原驻留点 P_origin 是否已无任何活跃目标指向，且无其他载体物理占据。"""
        # 1) 没有任何活跃未完成目标仍在占用 origin_xyz
        for c_uid, (gx, gy, gz, prof_c) in all_claimers.items():
            if c_uid == usv_id:
                continue
            blocked, _, _ = self._is_blocking_goal(origin_xyz, prof_b, (gx, gy, gz), prof_c)
            if blocked:
                return False

        # 2) 没有任何其他在线载体当前停留在 origin_xyz 安全包络内（若 A 到达后原地停泊，B 绝不抢回！）
        all_uids = list((getattr(self.node, 'usv_states', {}) or {}).keys())
        for other_id in all_uids:
            if other_id == usv_id:
                continue
            p_o = self._get_pose(other_id)
            if p_o is None:
                continue
            prof_o = self._get_profile(other_id)
            req_xy = 1.45 * (prof_b.r_xy + prof_o.r_xy)
            d_xy = math.hypot(origin_xyz[0] - p_o[0], origin_xyz[1] - p_o[1])
            if d_xy < req_xy:
                if prof_b.is_3d and prof_o.is_3d:
                    req_z = 1.45 * (prof_b.r_z + prof_o.r_z)
                    if abs(origin_xyz[2] - p_o[2]) < req_z:
                        return False
                else:
                    return False
        return True

    def tick(self, now_sec: float) -> None:
        """周期性巡检全集群目标点占用冲突并驱动临时让位与安全回位状态机。"""
        all_claimers = self._collect_active_claimers()
        all_uids = sorted((getattr(self.node, 'usv_states', {}) or {}).keys())

        # ==================== 1. 检测目标占用并触发临时让位 ====================
        for claimer_id, (gx, gy, gz, prof_a) in all_claimers.items():
            pose_a = self._get_pose(claimer_id)
            if pose_a is None:
                continue
            dist_a_to_goal = math.hypot(gx - pose_a[0], gy - pose_a[1])

            for cand_b in all_uids:
                if cand_b == claimer_id:
                    continue
                if not self._is_eligible_yielder(cand_b):
                    continue
                pose_b = self._get_pose(cand_b)
                if pose_b is None:
                    continue
                prof_b = self._get_profile(cand_b)

                is_blk, block_xy, _ = self._is_blocking_goal(
                    (pose_b[0], pose_b[1], pose_b[2]),
                    prof_b,
                    (gx, gy, gz),
                    prof_a,
                )
                if not is_blk:
                    continue

                # 前瞻触发窗：保证 B 在 A 抵达前充裕腾空目标点
                trigger_dist_xy = max(
                    4.5 * block_xy,
                    prof_a.v_cruise * 18.0 + prof_b.v_cruise * 8.0,
                    10.0,
                )
                if dist_a_to_goal > trigger_dist_xy:
                    continue

                existing = self._records.get(cand_b)
                if existing is not None:
                    # 若已在往安全的让位点移动且该让位点本身不阻挡 G_A，无需重复下发
                    still_blk_target, _, _ = self._is_blocking_goal(
                        existing.yield_xyz, prof_b, (gx, gy, gz), prof_a
                    )
                    if (
                        existing.phase in ('yielding', 'holding_yield')
                        and not still_blk_target
                        and (now_sec - existing.last_cmd_sec) < self.recommand_cooldown_sec
                    ):
                        continue
                    if existing.phase in ('yielding', 'holding_yield') and not still_blk_target:
                        continue

                yield_pt = self._select_yield_point(
                    yielder_id=cand_b,
                    pose_b=pose_b,
                    prof_b=prof_b,
                    claimer_id=claimer_id,
                    pose_a=pose_a,
                    goal_a=(gx, gy, gz),
                    prof_a=prof_a,
                    all_claimers=all_claimers,
                )
                if yield_pt is None:
                    continue

                prev_cached = getattr(self.node, '_usv_nav_target_cache', {}).get(cand_b)
                preserved = (
                    dict(prev_cached)
                    if (existing is None and isinstance(prev_cached, dict) and not prev_cached.get('is_yield_task'))
                    else (existing.preserved_cache if existing is not None else None)
                )
                origin_xyz = (
                    existing.origin_xyz
                    if existing is not None
                    else (pose_b[0], pose_b[1], pose_b[2])
                )
                origin_yaw = existing.origin_yaw if existing is not None else pose_b[3]

                ok = self._dispatch_isolated_goal(
                    cand_b,
                    yield_pt,
                    origin_yaw,
                    is_return=False,
                    yielding_for_id=claimer_id,
                )
                if ok:
                    self._records[cand_b] = YieldRecord(
                        usv_id=cand_b,
                        yielding_for_id=claimer_id,
                        origin_xyz=origin_xyz,
                        origin_yaw=origin_yaw,
                        yield_xyz=yield_pt,
                        phase='yielding',
                        started_sec=existing.started_sec if existing is not None else now_sec,
                        last_cmd_sec=now_sec,
                        origin_clear_since=None,
                        preserved_cache=preserved,
                    )
                    self.node.get_logger().info(
                        f"↔️ [目标占用临时让位] {cand_b} ({prof_b.vehicle_type}) 位于 {claimer_id} 目标点 "
                        f"({gx:.1f}, {gy:.1f}, {gz:.1f}) 安全包络内，自动临时离开至 "
                        f"({yield_pt[0]:.1f}, {yield_pt[1]:.1f}, {yield_pt[2]:.1f})"
                    )

        # ==================== 2. 检查已让位设备是否可安全返回原位 ====================
        for uid, rec in list(self._records.items()):
            pose_b = self._get_pose(uid)
            if pose_b is None:
                self.cancel_yield_for(uid)
                continue
            prof_b = self._get_profile(uid)
            st = getattr(self.node, 'usv_states', {}).get(uid)
            if isinstance(st, dict):
                st['yielding_active'] = True

            if rec.phase == 'returning':
                continue

            if self._is_origin_safe_to_return(uid, rec.origin_xyz, prof_b, all_claimers):
                if rec.origin_clear_since is None:
                    rec.origin_clear_since = now_sec
                elif (now_sec - rec.origin_clear_since) >= self.return_clear_dwell_sec:
                    ok = self._dispatch_isolated_goal(
                        uid,
                        rec.origin_xyz,
                        rec.origin_yaw,
                        is_return=True,
                        yielding_for_id=rec.yielding_for_id,
                    )
                    if ok:
                        rec.phase = 'returning'
                        rec.last_cmd_sec = now_sec
                        self.node.get_logger().info(
                            f"↩️ [目标点已腾空回位] {rec.yielding_for_id} 已离开目标区，引导 {uid} 返回原驻留点 "
                            f"({rec.origin_xyz[0]:.1f}, {rec.origin_xyz[1]:.1f}, {rec.origin_xyz[2]:.1f})"
                        )
            else:
                rec.origin_clear_since = None
