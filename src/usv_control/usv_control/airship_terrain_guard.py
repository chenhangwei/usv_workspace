#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
飞艇机载卫星定位三维地形与高塔/铁塔动态高度避障器（仅限 bionic_airship 机架）。

工作机理：
1. 由卫星定位坐标 (lat, lon, alt_amsl) 与实时地速矢量驱动；
2. 基于地面站预下载并同步至本机的离线三维地图 (OfflineTerrainManager)，
   沿“当前真实地速方向”与“目标点连线方向”进行双走廊前瞻扫描；
3. 耦合飞艇气囊气压安全门控的实时最大安全爬升速度 max_safe_climb_speed，
   动态计算前瞻距离与平滑抬高目标高度下界，从高度上错开山体、高塔、铁塔及高压线走廊；
4. 若前方障碍过陡/过近、当前安全爬升速率不足以直飞越顶，则触发山前盘旋爬高 (orbit_to_climb)。
"""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Optional, Tuple

from common_utils.geo_utils import GeoUtils
from common_utils.terrain_map import OfflineTerrainManager


@dataclass
class TerrainGuardConfig:
    """飞艇三维地形高度避障与经济前飞爬升参数。"""

    clearance_m: float = 25.0               # 相对山体/铁塔顶部的最小垂向安全净空 (m)
    body_half_height_m: float = 4.4         # 28m 飞艇垂向半高 (m)
    corridor_half_width_m: float = 60.0     # 走廊横向扫描半宽 (m，覆盖侧风偏航)
    min_lookahead_m: float = 150.0          # 最小前瞻距离 (m)
    max_lookahead_m: float = 800.0          # 最大前瞻距离 (m)
    sample_step_m: float = 30.0             # 走廊前瞻采样步长 (m)
    crest_hold_distance_m: float = 120.0    # 越顶后保持安全高度的防抖迟滞距离 (m)
    orbit_climb_margin_m: float = 65.0      # 越顶安全水平裕度 (m)
    orbit_trigger_dist_m: float = 180.0     # 仅当不可直飞越顶的陡障已逼近至该距离内，才触发盘旋爬高兜底 (m)
    econ_climb_ground_speed: float = 7.0    # 最省能量的气动抬头前飞爬升经济速度 (m/s，避开 V^3 高阻区并激发艇囊气动升力)
    min_climb_ground_speed: float = 3.5     # 顺坡前飞爬升时的最小经济前飞地速 (m/s，拉大爬升角避免呆板原地垂直拉升)
    release_descent_rate_mps: float = 0.25  # 越障解除后安全高度下界平滑回落速率 (m/s)


@dataclass
class TerrainGuardDecision:
    """单周期三维地形高度避障与节能爬升决策。"""

    active: bool = False
    min_safe_alt_amsl: float = -1e6
    recommended_climb_vz_enu: float = 0.0
    recommended_max_ground_speed: float = -1.0  # >0 时建议降速至经济前飞爬升速度 (m/s)，<=0 不限制
    climb_mode: str = 'normal'                  # 'normal' | 'eco_forward_climb' | 'orbit_climb'
    require_orbit_climb: bool = False
    obstacle_label: str = ''
    obstacle_dist_m: float = float('inf')
    obstacle_top_amsl: float = -1e6
    terrain_available: bool = False


class AirshipTerrainGuard:
    """飞艇专属卫星定位三维高度避障护盾。"""

    def __init__(
        self,
        terrain_manager: Optional[OfflineTerrainManager] = None,
        config: Optional[TerrainGuardConfig] = None,
    ):
        self.terrain = terrain_manager or OfflineTerrainManager()
        self.cfg = config or TerrainGuardConfig()
        self._held_floor_amsl: Optional[float] = None
        self._held_distance_left_m: float = 0.0
        self._last_pos_lat_lon: Optional[Tuple[float, float]] = None

    def reset(self) -> None:
        self._held_floor_amsl = None
        self._held_distance_left_m = 0.0
        self._last_pos_lat_lon = None

    def evaluate(
        self,
        cur_lat: float,
        cur_lon: float,
        cur_alt_amsl: float,
        vx_east: float = 0.0,
        vy_north: float = 0.0,
        target_lat: Optional[float] = None,
        target_lon: Optional[float] = None,
        max_safe_climb_speed: float = 0.60,
        dt: float = 0.2,
    ) -> TerrainGuardDecision:
        """
        基于实时卫星定位坐标与离线三维地图，计算当前必须维持的安全高度下界与避障策略。
        """
        if not (math.isfinite(cur_lat) and math.isfinite(cur_lon) and math.isfinite(cur_alt_amsl)):
            return TerrainGuardDecision(terrain_available=False)

        summary = self.terrain.get_summary()
        has_map = (
            int(summary.get('dem_tile_count', 0)) > 0
            or int(summary.get('point_obstacle_count', 0)) > 0
            or int(summary.get('corridor_obstacle_count', 0)) > 0
        )
        if not has_map:
            return TerrainGuardDecision(terrain_available=False)

        c = self.cfg
        v_ground = math.hypot(float(vx_east), float(vy_north))
        v_eff = max(4.0, v_ground)
        climb_cap = max(0.15, float(max_safe_climb_speed))

        # 累计已飞行距离用于越顶迟滞释放
        moved_m = 0.0
        if self._last_pos_lat_lon is not None:
            d_mv = GeoUtils.gps_to_xyz(
                cur_lat, cur_lon, 0.0, self._last_pos_lat_lon[0], self._last_pos_lat_lon[1], 0.0
            )
            moved_m = math.hypot(d_mv['x'], d_mv['y'])
        self._last_pos_lat_lon = (cur_lat, cur_lon)

        # 动态前瞻距离：速度越快、囊压允许爬升越慢，前瞻越远
        dyn_lookahead = c.min_lookahead_m + v_eff * (40.0 / climb_cap)
        lookahead_m = max(c.min_lookahead_m, min(c.max_lookahead_m, dyn_lookahead))

        # 构造最多 2 条前瞻走廊：1) 当前真实地速方向；2) 指向目标点方向
        corridors = []
        if v_ground > 1.0:
            ux, uy = vx_east / v_ground, vy_north / v_ground
            end_vel = GeoUtils.xyz_to_gps(ux * lookahead_m, uy * lookahead_m, 0.0, cur_lat, cur_lon, 0.0)
            corridors.append((end_vel['lat'], end_vel['lon']))

        if target_lat is not None and target_lon is not None and math.isfinite(target_lat) and math.isfinite(target_lon):
            d_tgt = GeoUtils.gps_to_xyz(target_lat, target_lon, 0.0, cur_lat, cur_lon, 0.0)
            dist_tgt = math.hypot(d_tgt['x'], d_tgt['y'])
            if dist_tgt > 5.0:
                scan_d = min(dist_tgt, lookahead_m)
                frac = scan_d / dist_tgt
                end_tgt = GeoUtils.xyz_to_gps(d_tgt['x'] * frac, d_tgt['y'] * frac, 0.0, cur_lat, cur_lon, 0.0)
                corridors.append((end_tgt['lat'], end_tgt['lon']))

        # 若既静止又无目标，则只扫描当前位置安全圆域
        worst_req_alt = -1e6
        worst_top_amsl = -1e6
        worst_dist_m = float('inf')
        worst_label = ''
        require_orbit = False
        best_econ_vgnd = c.econ_climb_ground_speed
        has_ahead_climb = False

        if not corridors:
            chk = self.terrain.compute_safe_waypoint_altitude(
                cur_lat, cur_lon, cur_alt_amsl,
                clearance_m=c.clearance_m,
                body_half_height_m=c.body_half_height_m,
                scan_radius_m=c.corridor_half_width_m,
            )
            if chk.terrain_available:
                surf = max(chk.ground_amsl, chk.obstacle_top_amsl)
                req = surf + c.body_half_height_m + c.clearance_m
                if req > worst_req_alt:
                    worst_req_alt = req
                    worst_top_amsl = surf
                    worst_dist_m = 0.0
                    worst_label = chk.obstacle_label or f'地形{chk.ground_amsl:.0f}m'
        else:
            for end_lat, end_lon in corridors:
                samples = self.terrain.sample_corridor_profile(
                    cur_lat, cur_lon, end_lat, end_lon,
                    half_width_m=c.corridor_half_width_m,
                    step_m=c.sample_step_m,
                )
                for s in samples:
                    surf = s.max_surface_amsl
                    req = surf + c.body_half_height_m + c.clearance_m
                    if req > worst_req_alt:
                        worst_req_alt = req
                        worst_top_amsl = surf
                        worst_dist_m = s.dist_m
                        worst_label = s.obstacle_label or f'山体{s.ground_amsl:.0f}m'

                    # 顺地形节能前飞爬升判定：
                    # 1) 只要靠降速到经济前飞速度 [min_climb_ground_speed, econ_climb_ground_speed]
                    #    能在到达该采样点前爬升到位，就边前进边靠艇囊+尾翼气动爬升（最省能）；
                    # 2) 仅当不可直飞越顶的陡障已逼近到 orbit_trigger_dist_m 内（防撞底线），才触发盘旋爬高。
                    deficit = req - cur_alt_amsl
                    if deficit > 1.5 and s.dist_m > 1.0:
                        has_ahead_climb = True
                        avail_horiz = max(0.0, s.dist_m - c.orbit_climb_margin_m)
                        t_climb = deficit / climb_cap
                        max_vgnd_to_clear = avail_horiz / max(0.5, t_climb)
                        if max_vgnd_to_clear >= c.min_climb_ground_speed:
                            # 边前进边爬升完全来得及：取经济爬升速度上限
                            best_econ_vgnd = min(best_econ_vgnd, max(c.min_climb_ground_speed, min(c.econ_climb_ground_speed, max_vgnd_to_clear)))
                        elif s.dist_m <= c.orbit_trigger_dist_m:
                            # 已逼近陡峭山壁/高塔防撞线且降到最小前飞速度也来不及越顶 -> 触发山前盘旋爬高兜底
                            require_orbit = True
                        else:
                            # 距离障碍还远 (> orbit_trigger_dist_m)：先以最小经济前飞速度一边贴近一边最大安全速率气动爬升！
                            best_econ_vgnd = min(best_econ_vgnd, c.min_climb_ground_speed)

        # 越顶迟滞保持逻辑：避免刚越过山脊/铁塔瞬间立即下坠又触发二次拉升
        if worst_req_alt > (cur_alt_amsl - 2.0):
            if self._held_floor_amsl is None or worst_req_alt > self._held_floor_amsl:
                self._held_floor_amsl = worst_req_alt
            self._held_distance_left_m = c.crest_hold_distance_m
        elif self._held_floor_amsl is not None:
            self._held_distance_left_m = max(0.0, self._held_distance_left_m - moved_m)
            if self._held_distance_left_m <= 0.0:
                self._held_floor_amsl = max(
                    worst_req_alt,
                    self._held_floor_amsl - c.release_descent_rate_mps * max(0.05, dt),
                )
                if self._held_floor_amsl <= worst_req_alt + 0.5:
                    self._held_floor_amsl = None

        eff_floor = max(worst_req_alt, self._held_floor_amsl if self._held_floor_amsl is not None else -1e6)
        active = eff_floor > (cur_alt_amsl - 1.5)
        rec_vz = 0.0
        rec_vgnd = -1.0
        climb_mode = 'normal'
        if active and eff_floor > cur_alt_amsl:
            deficit = eff_floor - cur_alt_amsl
            if require_orbit:
                climb_mode = 'orbit_climb'
                rec_vz = min(climb_cap, max(0.25, 0.45 * deficit))
            else:
                climb_mode = 'eco_forward_climb'
                rec_vgnd = best_econ_vgnd if has_ahead_climb else c.econ_climb_ground_speed
                v_plan = max(c.min_climb_ground_speed, min(v_eff, rec_vgnd))
                if worst_dist_m > 10.0:
                    t_avail = max(1.0, (worst_dist_m - 20.0) / v_plan)
                    rec_vz = min(climb_cap, max(0.25, deficit / t_avail))
                else:
                    rec_vz = min(climb_cap, max(0.25, 0.45 * deficit))

        return TerrainGuardDecision(
            active=bool(active),
            min_safe_alt_amsl=round(eff_floor, 2) if eff_floor > -1e5 else -1e6,
            recommended_climb_vz_enu=round(rec_vz, 3),
            recommended_max_ground_speed=round(rec_vgnd, 2) if rec_vgnd > 0.0 else -1.0,
            climb_mode=climb_mode,
            require_orbit_climb=bool(require_orbit and active),
            obstacle_label=worst_label,
            obstacle_dist_m=round(worst_dist_m, 1) if math.isfinite(worst_dist_m) else float('inf'),
            obstacle_top_amsl=round(worst_top_amsl, 2) if worst_top_amsl > -1e5 else -1e6,
            terrain_available=True,
        )
