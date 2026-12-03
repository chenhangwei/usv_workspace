#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
异构 2D/3D 多载具导航与立体避让航段指标工具库 (v21)
"""

from __future__ import annotations

import math
from typing import Dict, List, Optional, Tuple


AIRFRAME_PROFILES: Dict[str, dict] = {
    'usv_diff': {
        'label': '差速无人船',
        'icon': '🚤',
        'is_3d': False,
        'length_m': 0.60,
        'radius_xy': 0.375,
        'radius_z': 0.50,
        'reach_xy': 0.80,
        'reach_z': 999.0,
        'v_cruise': 0.50,
        'omega_max': 0.60,
    },
    'flying_sphere': {
        'label': '飞行球',
        'icon': '🔮',
        'is_3d': True,
        'length_m': 1.80,
        'min_turn_radius_m': 1.50,
        'radius_xy': 1.125,
        'radius_z': 1.125,
        'reach_xy': 1.50,
        'reach_z': 0.80,
        'v_cruise': 0.80,
        'omega_max': 1.20,
    },
    'vector_sphere': {
        'label': '双矢量飞行球',
        'icon': '🔮',
        'is_3d': True,
        'length_m': 1.80,
        'min_turn_radius_m': 1.50,
        'radius_xy': 1.125,
        'radius_z': 1.125,
        'reach_xy': 1.50,
        'reach_z': 0.80,
        'v_cruise': 0.80,
        'omega_max': 1.20,
    },
    'bionic_dolphin': {
        'label': '仿生海豚',
        'icon': '🐬',
        'is_3d': True,
        'length_m': 5.00,
        'min_turn_radius_m': 4.25,
        'radius_xy': 3.125,
        'radius_z': 1.00,
        'reach_xy': 2.80,
        'reach_z': 1.20,
        'v_cruise': 1.00,
        'omega_max': 0.85,
    },
    'bionic_airship': {
        'label': '仿生飞艇',
        'icon': '🎈',
        'is_3d': True,
        'length_m': 28.00,
        'min_turn_radius_m': 22.40,
        'radius_xy': 17.50,
        'radius_z': 4.40,
        'reach_xy': 8.00,
        'reach_z': 2.50,
        'v_cruise': 1.50,
        'omega_max': 0.40,
    },
}


def resolve_airframe_profile(vehicle_type: Optional[str]) -> Tuple[str, dict]:
    vt = str(vehicle_type or '').strip().lower()
    aliases = {
        'usv': 'usv_diff',
        'boat': 'usv_diff',
        'boat_diff': 'usv_diff',
        'sphere': 'flying_sphere',
        'dolphin': 'bionic_dolphin',
        'airship': 'bionic_airship',
    }
    key = aliases.get(vt, vt if vt in AIRFRAME_PROFILES else 'usv_diff')
    return key, dict(AIRFRAME_PROFILES[key])


def compute_ellipsoid_ratio(
    dx: float,
    dy: float,
    dz: float,
    prof_a: dict,
    prof_b: dict,
) -> Tuple[float, float, float, float]:
    """返回 `(d_xy, d_3d, abs_dz, ellipsoid_ratio)`。"""
    d_xy = math.hypot(dx, dy)
    abs_dz = abs(dz)
    d_3d = math.sqrt(d_xy * d_xy + abs_dz * abs_dz)
    sum_r_xy = max(float(prof_a['radius_xy']) + float(prof_b['radius_xy']), 1e-3)
    sum_r_z = max(float(prof_a['radius_z']) + float(prof_b['radius_z']), 1e-3)
    if not prof_a.get('is_3d', False) and not prof_b.get('is_3d', False):
        ellip = d_xy / sum_r_xy
    else:
        ellip = math.sqrt((d_xy / sum_r_xy) ** 2 + (abs_dz / sum_r_z) ** 2)
    return d_xy, d_3d, abs_dz, ellip


def enrich_cross_vehicle_encounters(all_report_data: List[dict]) -> List[dict]:
    """基于公共时间轴对所有载具进行 0.2s 网格对齐，重建真实 3D 异构会遇矩阵与时间序列！

    无论原始数据源是 `nav_log_*.csv(.gz)` 还是缺少邻居原始坐标的 `policy_trace_*.jsonl`，
    只要同场多机的日志一起传入，本函数即可精确恢复：
    - 每台载具的 `ts.neighbors`（供 HTML 动态回放与邻船轨迹叠加）
    - 每台载具的 `ts.min_nb_dist`（3D/XY 间距）与 `ts.min_ellipsoid_ratio`（异构安全椭球归一化裕度）
    - 全局会遇事件列表 `encounters`（区分 `3D 高度错层`、`水平安全绕行`、`贴边擦肩`、`包络侵入`）。
    """
    if len(all_report_data) < 2:
        return []

    starts = [
        rd['info'].get('start_ts')
        for rd in all_report_data
        if isinstance(rd.get('info', {}).get('start_ts'), (int, float))
    ]
    if not starts:
        return []
    global_t0 = min(starts)

    # 为每台载具构建绝对时间插值序列
    tracks = []
    for rd in all_report_data:
        ts = rd.get('ts', {})
        t_rel = ts.get('time', [])
        if len(t_rel) < 2:
            continue
        t0 = float(rd['info'].get('start_ts', global_t0))
        t_abs = [t0 + float(x) for x in t_rel]
        vt_key, prof = resolve_airframe_profile(rd['info'].get('vehicle_type'))
        tracks.append({
            'rd': rd,
            'id': str(rd['info'].get('usv_id', 'unknown')),
            'vt': vt_key,
            'prof': prof,
            't_abs': t_abs,
            'x': [float(v) for v in ts.get('pose_x', [0.0] * len(t_rel))],
            'y': [float(v) for v in ts.get('pose_y', [0.0] * len(t_rel))],
            'z': [float(v) for v in ts.get('pose_z', [0.0] * len(t_rel))],
            'yaw': [float(v) for v in ts.get('yaw_deg', [0.0] * len(t_rel))],
            'gid': [int(v) for v in ts.get('goal_id', [0] * len(t_rel))],
            'fmode': [str(v) for v in ts.get('flight_mode', [''] * len(t_rel))],
        })

    if len(tracks) < 2:
        return []

    def _interp_track(tr: dict, t_query: float) -> Optional[Tuple[float, float, float, float, int, str]]:
        ta = tr['t_abs']
        if t_query < ta[0] - 0.25 or t_query > ta[-1] + 0.25:
            return None
        if t_query <= ta[0]:
            return tr['x'][0], tr['y'][0], tr['z'][0], tr['yaw'][0], tr['gid'][0], tr['fmode'][0]
        if t_query >= ta[-1]:
            return tr['x'][-1], tr['y'][-1], tr['z'][-1], tr['yaw'][-1], tr['gid'][-1], tr['fmode'][-1]
        lo, hi = 0, len(ta) - 1
        while lo < hi - 1:
            mid = (lo + hi) >> 1
            if ta[mid] <= t_query:
                lo = mid
            else:
                hi = mid
        dt = ta[hi] - ta[lo]
        f = (t_query - ta[lo]) / dt if dt > 1e-6 else 0.0
        x = tr['x'][lo] + (tr['x'][hi] - tr['x'][lo]) * f
        y = tr['y'][lo] + (tr['y'][hi] - tr['y'][lo]) * f
        z = tr['z'][lo] + (tr['z'][hi] - tr['z'][lo]) * f
        dyaw = tr['yaw'][hi] - tr['yaw'][lo]
        if dyaw > 180.0:
            dyaw -= 360.0
        elif dyaw < -180.0:
            dyaw += 360.0
        yaw = tr['yaw'][lo] + dyaw * f
        return x, y, z, yaw, tr['gid'][lo], tr['fmode'][lo]

    # 1. 为每台载具补齐/增强基于真实同伴轨迹的邻居时间序列与实时椭球裕度
    for i, tr_a in enumerate(tracks):
        rd_a = tr_a['rd']
        ts_a = rd_a['ts']
        t0_a = float(rd_a['info'].get('start_ts', global_t0))
        min_xy_s: List[Optional[float]] = []
        min_3d_s: List[Optional[float]] = []
        min_dz_s: List[Optional[float]] = []
        min_ellip_s: List[Optional[float]] = []
        min_id_s: List[str] = []
        nb_map: Dict[str, dict] = {}

        best_ellip = None
        best_3d = None
        best_xy = None
        best_dz = None
        best_peer = ''
        best_time_rel = None
        by_peer_3d: Dict[str, float] = {}
        by_peer_ellip: Dict[str, float] = {}

        for k, t_abs_k in enumerate(tr_a['t_abs']):
            ax, ay, az = tr_a['x'][k], tr_a['y'][k], tr_a['z'][k]
            active_nav = tr_a['fmode'][k] in ('GUIDED', 'OFFBOARD') and tr_a['gid'][k] > 0
            cur_min_ellip = None
            cur_min_3d = None
            cur_min_xy = None
            cur_min_dz = None
            cur_peer = ''

            for j, tr_b in enumerate(tracks):
                if i == j:
                    continue
                pb = _interp_track(tr_b, t_abs_k)
                if pb is None:
                    continue
                bx, by, bz, byaw, bgid, bfmode = pb
                nb_entry = nb_map.setdefault(
                    tr_b['id'],
                    {'time': [], 'x': [], 'y': [], 'z': [], 'yaw': [], 'vehicle_type': tr_b['vt']},
                )
                nb_entry['time'].append(round(t_abs_k - t0_a, 3))
                nb_entry['x'].append(round(bx, 3))
                nb_entry['y'].append(round(by, 3))
                nb_entry['z'].append(round(bz, 3))
                nb_entry['yaw'].append(round(byaw, 2))

                d_xy, d_3d, abs_dz, ellip = compute_ellipsoid_ratio(
                    bx - ax, by - ay, bz - az, tr_a['prof'], tr_b['prof']
                )
                if cur_min_ellip is None or ellip < cur_min_ellip:
                    cur_min_ellip = ellip
                    cur_min_3d = d_3d
                    cur_min_xy = d_xy
                    cur_min_dz = abs_dz
                    cur_peer = tr_b['id']

                peer_active = bfmode in ('GUIDED', 'OFFBOARD') and bgid > 0
                if active_nav or peer_active:
                    if tr_b['id'] not in by_peer_3d or d_3d < by_peer_3d[tr_b['id']]:
                        by_peer_3d[tr_b['id']] = d_3d
                    if tr_b['id'] not in by_peer_ellip or ellip < by_peer_ellip[tr_b['id']]:
                        by_peer_ellip[tr_b['id']] = ellip
                    if best_ellip is None or ellip < best_ellip:
                        best_ellip = ellip
                        best_3d = d_3d
                        best_xy = d_xy
                        best_dz = abs_dz
                        best_peer = tr_b['id']
                        best_time_rel = t_abs_k - t0_a

            min_xy_s.append(round(cur_min_xy, 3) if cur_min_xy is not None else None)
            min_3d_s.append(round(cur_min_3d, 3) if cur_min_3d is not None else None)
            min_dz_s.append(round(cur_min_dz, 3) if cur_min_dz is not None else None)
            min_ellip_s.append(round(cur_min_ellip, 3) if cur_min_ellip is not None else None)
            min_id_s.append(cur_peer)

        if nb_map:
            ts_a['neighbors'] = nb_map
        is_3d_a = bool(tr_a['prof'].get('is_3d', False))
        ts_a['min_nb_dist'] = min_3d_s if is_3d_a else min_xy_s
        ts_a['min_nb_xy_dist'] = min_xy_s
        ts_a['min_nb_dz'] = min_dz_s
        ts_a['min_ellipsoid_ratio'] = min_ellip_s
        ts_a['min_nb_id'] = min_id_s

        if best_ellip is not None:
            saf = rd_a.setdefault('safety', {})
            saf['min_dist'] = best_3d if is_3d_a else best_xy
            saf['min_xy_dist'] = best_xy
            saf['min_3d_dist'] = best_3d
            saf['min_dz'] = best_dz
            saf['min_ellipsoid_ratio'] = best_ellip
            saf['peer_id'] = best_peer
            saf['time_s'] = best_time_rel
            saf['by_peer'] = {k: round(v, 3) for k, v in sorted(by_peer_3d.items())}
            saf['by_peer_ellip'] = {k: round(v, 3) for k, v in sorted(by_peer_ellip.items())}

            # 同步更新基于真实异构椭球安全比的安全分与总分
            if best_ellip >= 1.30:
                r_saf = 100.0
            elif best_ellip >= 1.00:
                r_saf = 80.0 + (best_ellip - 1.00) / 0.30 * 20.0
            elif best_ellip >= 0.70:
                r_saf = 35.0 + (best_ellip - 0.70) / 0.30 * 45.0
            else:
                r_saf = max(5.0, best_ellip / 0.70 * 35.0)
            sc = rd_a.get('scoring')
            if sc and 'radar' in sc:
                sc['radar']['safety'] = round(r_saf, 1)
                r = sc['radar']
                total = (
                    r['tracking'] * 0.22
                    + r['safety'] * 0.20
                    + r['roundness'] * 0.16
                    + r['progress'] * 0.16
                    + r['efficiency'] * 0.10
                    + r['heading'] * 0.06
                    + r['speed'] * 0.05
                    + r['smooth'] * 0.05
                )
                if best_ellip < 0.60:
                    total = min(total, 68.0)
                sc['total'] = total
                sc['grade'] = (
                    'A+' if total >= 85 else 'A' if total >= 75 else 'B' if total >= 62 else 'C' if total >= 45 else 'D'
                )

    # 2. 提取全场成对近距会遇峰值事件列表 (CPA 窗口聚类)
    encounters: List[dict] = []
    for i in range(len(tracks)):
        for j in range(i + 1, len(tracks)):
            tr_a, tr_b = tracks[i], tracks[j]
            t_start = max(tr_a['t_abs'][0], tr_b['t_abs'][0])
            t_end = min(tr_a['t_abs'][-1], tr_b['t_abs'][-1])
            if t_end <= t_start:
                continue
            sum_r_xy = float(tr_a['prof']['radius_xy']) + float(tr_b['prof']['radius_xy'])
            sum_r_z = float(tr_a['prof']['radius_z']) + float(tr_b['prof']['radius_z'])
            gate_ellip = 2.60

            win_best: Optional[dict] = None
            t_cur = t_start
            while t_cur <= t_end:
                pa = _interp_track(tr_a, t_cur)
                pb = _interp_track(tr_b, t_cur)
                t_cur += 0.20
                if pa is None or pb is None:
                    continue
                ax, ay, az, _, agid, afm = pa
                bx, by, bz, _, bgid, bfm = pb
                if not ((afm in ('GUIDED', 'OFFBOARD') and agid > 0) or (bfm in ('GUIDED', 'OFFBOARD') and bgid > 0)):
                    continue
                d_xy, d_3d, abs_dz, ellip = compute_ellipsoid_ratio(
                    bx - ax, by - ay, bz - az, tr_a['prof'], tr_b['prof']
                )
                if ellip <= gate_ellip:
                    cand = {
                        'pair': f"{tr_a['id']} ↔ {tr_b['id']}",
                        'usv_a': tr_a['id'],
                        'usv_b': tr_b['id'],
                        'time_s': round(t_cur - global_t0, 1),
                        'goal_a': agid,
                        'goal_b': bgid,
                        'd_3d': round(d_3d, 2),
                        'd_xy': round(d_xy, 2),
                        'dz': round(abs_dz, 2),
                        'za': round(az, 2),
                        'zb': round(bz, 2),
                        'ellipsoid_ratio': round(ellip, 3),
                        'sum_r_xy': round(sum_r_xy, 2),
                        'sum_r_z': round(sum_r_z, 2),
                    }
                    if win_best is None:
                        win_best = cand
                    elif t_cur - global_t0 - win_best['time_s'] <= 12.0:
                        if cand['ellipsoid_ratio'] < win_best['ellipsoid_ratio']:
                            win_best = cand
                    else:
                        encounters.append(_classify_encounter_record(win_best, tr_a['prof'], tr_b['prof']))
                        win_best = cand
                elif win_best is not None and (t_cur - global_t0 - win_best['time_s']) > 8.0:
                    encounters.append(_classify_encounter_record(win_best, tr_a['prof'], tr_b['prof']))
                    win_best = None
            if win_best is not None:
                encounters.append(_classify_encounter_record(win_best, tr_a['prof'], tr_b['prof']))

    encounters.sort(key=lambda e: (e['ellipsoid_ratio'], e['time_s']))
    return encounters


def _classify_encounter_record(rec: dict, prof_a: dict, prof_b: dict) -> dict:
    ellip = rec['ellipsoid_ratio']
    dz = rec['dz']
    d_xy = rec['d_xy']
    sum_r_xy = rec['sum_r_xy']
    sum_r_z = rec['sum_r_z']
    is_3d = bool(prof_a.get('is_3d', False) or prof_b.get('is_3d', False))

    if is_3d and dz >= 0.55 * sum_r_z and d_xy < 1.35 * sum_r_xy:
        strategy = '3D 高度错层'
    elif d_xy >= 1.15 * sum_r_xy:
        strategy = '水平横向绕行'
    else:
        strategy = '同高度近距交汇'

    if ellip >= 1.25:
        status = 'safe'
        status_label = '✅ 安全隔离'
    elif ellip >= 0.90:
        status = 'graze'
        status_label = '🟡 贴边擦肩'
    else:
        status = 'intrusion'
        status_label = '🔴 包络侵入'

    rec['strategy'] = strategy
    rec['status'] = status
    rec['status_label'] = status_label
    return rec
