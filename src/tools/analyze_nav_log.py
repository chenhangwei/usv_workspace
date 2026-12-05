#!/usr/bin/env python3
# -*- coding: utf-8 -*-
#
# Copyright (c) 2026 chenhangwei
# 
# This file is part of the USV Workspace project.
# 
# Implementation of analyze nav log.
#
# Author: chenhangwei
# Date: 2026-01-26
# Updated: 2026-02-10 - 增强: 综合仪表盘、模式着色轨迹、每航点统计、质量评分
"""
USV 导航日志分析脚本 (v4)

分析日志文件（支持 .csv 和 .csv.gz），生成可视化图表，帮助调试导航问题。

用法:
    python3 analyze_nav_log.py <log_file.csv>
    python3 analyze_nav_log.py <log_file.csv.gz>
    python3 analyze_nav_log.py <log_dir>   # 分析目录下全部日志
    python3 analyze_nav_log.py             # 自动使用最新的日志文件

输出图表:
    1. trajectory.png       - 轨迹图 (模式着色 + 目标点 + 方向箭头 + nav_event 标记)
    2. velocity.png         - 速度分析 (实际 vs 指令 + 距离)
    3. heading_comparison.png - 航向对比 (速度航向 vs 磁力计航向)
    4. control_commands.png - 控制指令图 (含 omega 跟踪对比)
    5. rl_analysis.png      - RL 策略控制分析 (v18+, v20 含 encounter type 时序)
    5. errors.png           - 误差图 (距离/航向/CTE)
    6. mpc_debug.png        - MPC 调试 (求解时间/代价/预测航向)
    7. adaptive_tau.png    - 自适应 Tau 分析
    8. ampc_analysis.png    - AMPC 在线辨识分析
    9. dashboard.png        - 综合仪表盘 (一页总览)
    10. per_goal_stats.png  - 每航点统计柱状图

作者: chenhangwei
日期: 2026-02-10
Updated: 2026-02-27 - v14 新增 nav_mode 分析
"""

import sys
import csv
import json
import math
import gzip
import io
import contextlib
from collections import Counter
from pathlib import Path
from datetime import datetime
from typing import Any, Sequence

# 机型配置与 3D 椭球会遇度量
try:
    from sitl_leg_metrics import resolve_airframe_profile as _raw_resolve_airframe
except ImportError:
    try:
        import importlib.util as _ilu
        _s_spec = _ilu.spec_from_file_location(
            'sitl_leg_metrics', Path(__file__).parent / 'sitl_leg_metrics.py')
        if _s_spec and _s_spec.loader:
            _s_mod = _ilu.module_from_spec(_s_spec)
            _s_spec.loader.exec_module(_s_mod)
            _raw_resolve_airframe = _s_mod.resolve_airframe_profile
        else:
            _raw_resolve_airframe = None
    except Exception:
        _raw_resolve_airframe = None


def _get_airframe(vehicle_type: Any = 'usv_diff', platform_mode: Any = '2d') -> dict:
    if _raw_resolve_airframe is not None:
        key, prof = _raw_resolve_airframe(vehicle_type)
        out = dict(prof)
        out['key'] = key
        out['cruise_v'] = float(out.get('v_cruise', out.get('cruise_v', 0.5)))
        out['body_scale'] = max(1.0, float(out.get('length_m', 0.6)) / 0.6)
        if str(platform_mode or '').lower() == '3d':
            out['is_3d'] = True
        return out
    vt = str(vehicle_type or 'usv_diff')
    return {
        'key': vt, 'label': vt, 'icon': '🚤', 'length_m': 0.6,
        'radius_xy': 0.375, 'radius_z': 0.5, 'reach_xy': 1.5,
        'reach_z': 0.8, 'cruise_v': 0.5, 'is_3d': (str(platform_mode) == '3d'), 'body_scale': 1.0,
    }

ACTIVE_FLIGHT_MODES = ('GUIDED', 'OFFBOARD')


def _is_active_mode(mode: Any) -> bool:
    return str(mode or '').upper() in ACTIVE_FLIGHT_MODES

# HTML 交互式报告生成器
try:
    from nav_report_html import extract_report_data, generate_html_report, generate_multi_html_report
    HAS_HTML_REPORT = True
except ImportError:
    try:
        # 当脚本从其他目录调用时，尝试相对路径导入
        import importlib.util
        _spec = importlib.util.spec_from_file_location(
            'nav_report_html', Path(__file__).parent / 'nav_report_html.py')
        if _spec and _spec.loader:
            _mod = importlib.util.module_from_spec(_spec)
            _spec.loader.exec_module(_mod)
            extract_report_data = _mod.extract_report_data
            generate_html_report = _mod.generate_html_report
            generate_multi_html_report = _mod.generate_multi_html_report
            HAS_HTML_REPORT = True
        else:
            HAS_HTML_REPORT = False
    except Exception:
        HAS_HTML_REPORT = False

# 尝试导入可视化库
try:
    import matplotlib
    matplotlib.use('Agg')  # 无头模式，适配服务器/SSH 环境
    import matplotlib.pyplot as plt
    import matplotlib.patches as patches
    from matplotlib.lines import Line2D
    import matplotlib.gridspec as gridspec
    HAS_MATPLOTLIB = True
except ImportError:
    HAS_MATPLOTLIB = False
    print("⚠️  matplotlib 未安装，将只输出文本分析")
    print("   安装: pip3 install matplotlib")

# 全局图表风格
if HAS_MATPLOTLIB:
    # 中文字体优先级：先尝试中文字体，再回退到英文字体
    # 系统已安装 WenQuanYi Micro Hei，必须排在 DejaVu Sans 前面
    _zh_fonts = ['WenQuanYi Micro Hei', 'WenQuanYi Zen Hei', 'SimHei',
                 'Noto Sans CJK SC', 'Microsoft YaHei', 'DejaVu Sans', 'Arial']
    plt.rcParams['font.sans-serif'] = _zh_fonts
    plt.rcParams['font.family'] = 'sans-serif'
    plt.rcParams['axes.unicode_minus'] = False
    plt.rcParams['figure.dpi'] = 120
    plt.rcParams['savefig.bbox'] = 'tight'
    # 清除 matplotlib 字体缓存（首次修正字体后可能需要）
    try:
        from matplotlib.font_manager import fontManager
        fontManager._load_fontmanager(try_read_cache=False) if hasattr(fontManager, '_load_fontmanager') else None
    except Exception:
        pass


VERSION_SCHEMA_INFO = {
    'v5': ('legacy_navigation', '基础导航日志'),
    'v6': ('adaptive_tau_navigation', '导航日志 + Adaptive Tau'),
    'v8': ('ampc_navigation', '导航日志 + AMPC 在线辨识'),
    'v14': ('wifi_navigation', '导航日志 + WiFi 状态'),
    'v16': ('neighbor_context_navigation', '导航日志 + 邻船回放上下文'),
    'v18': ('rl_navigation_policy', 'RL 导航日志 + pure 控制分解'),
    'v20': ('rl_navigation_policy', 'RL 导航日志 + encounter classifier'),
    'v21': ('px4_hetero_3d_rl_navigation', 'PX4 uXRCE-DDS + 异构2D/3D导航与RL避让日志'),
}

# v20: encounter type 映射 (与 usv_rl/multi_agent_types.py 保持一致)
ENCOUNTER_TYPE_NAMES = {
    -1: 'unset',
    0: 'head_on',
    1: 'crossing',
    2: 'overtaking',
}
ENCOUNTER_TYPE_COLORS = {
    -1: '#BDBDBD',   # grey - unset
    0: '#F44336',     # red - head_on
    1: '#FF9800',     # orange - crossing
    2: '#2196F3',     # blue - overtaking
}


def _refresh_version_metadata(header_info: dict):
    version = header_info.get('version', 'v5')
    default_schema_name, default_schema_label = VERSION_SCHEMA_INFO.get(
        version, ('unknown_navigation_schema', '未知导航日志')
    )
    if not header_info.get('schema_name'):
        header_info['schema_name'] = default_schema_name
    if not header_info.get('schema_label'):
        header_info['schema_label'] = default_schema_label
    header_info['version_display'] = f"{version} / {header_info['schema_label']}"


def _set_detected_version(header_info: dict, version: str):
    header_info['version'] = version
    default_schema_name, default_schema_label = VERSION_SCHEMA_INFO.get(
        version, ('unknown_navigation_schema', '未知导航日志')
    )
    if header_info.get('schema_name') in (None, '', 'unknown_navigation_schema'):
        header_info['schema_name'] = default_schema_name
    if header_info.get('schema_label') in (None, '', '未知导航日志'):
        header_info['schema_label'] = default_schema_label
    _refresh_version_metadata(header_info)


def _open_log(filepath: str):
    """打开 .csv 或 .csv.gz 日志文件，返回文本流"""
    p = Path(filepath)
    if p.suffix == '.gz' or p.name.endswith('.csv.gz'):
        return io.TextIOWrapper(gzip.open(p, 'rb'), encoding='utf-8', errors='replace', newline='')
    return open(p, 'r', errors='replace', newline='')


def _signed_cte_2d(px: float, py: float, sx: float, sy: float, gx: float, gy: float) -> float:
    dx, dy = gx - sx, gy - sy
    seg_len = math.hypot(dx, dy)
    if seg_len < 1e-4:
        return 0.0
    # 左正右负 (与控制器一致)
    return ((px - sx) * (-dy) + (py - sy) * dx) / seg_len


def parse_policy_trace_file(filepath: str) -> tuple:
    """加载 policy_trace_*.jsonl 推理轨迹文件，转换为与 load_csv 兼容的 (data, header_info)。"""
    p = Path(filepath)
    header_info: dict[str, Any] = {
        'usv_id': 'unknown',
        'version': 'v21',
        'schema_name': 'policy_trace_jsonl_v1',
        'schema_label': 'RL 策略推理轨迹 (2D/3D)',
        'schema_description': '从 policy_inference_node JSONL 轨迹重建的完整导航与避让日志',
        'schema_features': '3d_pose,3d_vel,rl_action,ellipsoid_sep_ratio',
        'version_display': 'v21 / RL 策略推理轨迹 (2D/3D)',
        'task_name': '',
        'params': {},
    }
    import re as _re
    m = _re.search(r'(usv_\d+)', p.name)
    if m:
        header_info['usv_id'] = m.group(1)

    raw_records: list[dict[str, Any]] = []
    meta_info: dict[str, Any] = {}
    opener = (lambda fp: io.TextIOWrapper(gzip.open(fp, 'rb'), encoding='utf-8', errors='replace')) \
        if p.name.endswith('.gz') else (lambda fp: open(fp, 'r', encoding='utf-8', errors='replace'))

    with opener(p) as f:
        for line in f:
            s = line.strip()
            if not s:
                continue
            try:
                rec = json.loads(s)
            except Exception:
                continue
            rtype = rec.get('type', '')
            if rtype == 'metadata':
                meta_info = rec
                ns = str(rec.get('namespace', '')).strip('/')
                if ns:
                    header_info['usv_id'] = ns
                rl_info = header_info.setdefault('rl_model', {})
                for k in ('model_name', 'model_path', 'policy_type', 'obs_dim', 'action_dim', 'device'):
                    if k in rec:
                        rl_info[k] = rec[k]
            elif rtype in ('action_3d', 'action'):
                raw_records.append(rec)

    if not raw_records:
        return [], header_info

    # 推断机型与 2D/3D 模式
    sample0 = raw_records[0]
    vt = str(sample0.get('vehicle_type') or '')
    mname = str(meta_info.get('model_name', '')).lower()
    if not vt:
        if 'dolphin' in mname:
            vt = 'bionic_dolphin'
        elif 'sphere' in mname:
            vt = 'flying_sphere'
        elif 'airship' in mname:
            vt = 'bionic_airship'
        else:
            vt = 'usv_diff' if sample0.get('type') == 'action' else 'flying_sphere'
    pm = '3d' if (sample0.get('type') == 'action_3d' or int(meta_info.get('action_dim', 2) or 2) >= 3) else '2d'
    prof = _get_airframe(vt, pm)
    header_info['vehicle_type'] = prof['key']
    header_info['platform_mode'] = '3d' if prof['is_3d'] else '2d'
    header_info['reach_xy'] = prof['reach_xy']
    header_info['reach_z'] = prof['reach_z']
    _refresh_version_metadata(header_info)

    data: list[dict[str, Any]] = []
    prev_yaw = None
    prev_ts = None

    for rec in raw_records:
        ts = float(rec.get('wall_timestamp') or rec.get('timestamp') or 0.0)
        if ts <= 0:
            continue
        gid = int(rec.get('goal_id') or 0)

        if rec.get('type') == 'action_3d':
            pos = rec.get('pos_3d') or [0.0, 0.0, 0.0]
            vel = rec.get('vel_3d') or [0.0, 0.0, 0.0]
            r_start = rec.get('route_start_3d') or pos
            r_goal = rec.get('route_goal_3d') or pos
            px, py, pz = float(pos[0]), float(pos[1]), float(pos[2])
            vx, vy, vz = float(vel[0]), float(vel[1]), float(vel[2])
            sx, sy, sz = float(r_start[0]), float(r_start[1]), float(r_start[2])
            gx, gy, gz = float(r_goal[0]), float(r_goal[1]), float(r_goal[2])
            yaw_rad = float(rec.get('yaw_rad') or 0.0)
            dist_xy = float(rec.get('distance_xy') if rec.get('distance_xy') is not None else math.hypot(gx - px, gy - py))
            dz_goal = float(rec.get('dz') if rec.get('dz') is not None else (gz - pz))
            he_rad = float(rec.get('heading_error_rad') if rec.get('heading_error_rad') is not None else 0.0)
            act_pub = rec.get('published_action_3d') or [0.0, 0.0, 0.0]
            act_raw = rec.get('actor_action_3d') or act_pub
            cmd_vx = float(act_pub[0]) if len(act_pub) > 0 else 0.0
            cmd_vz = float(act_pub[1]) if len(act_pub) > 1 else 0.0
            cmd_omega = float(act_pub[2]) if len(act_pub) > 2 else 0.0
            raw_vx = float(act_raw[0]) if len(act_raw) > 0 else cmd_vx
            raw_omega = float(act_raw[2]) if len(act_raw) > 2 else cmd_omega
            min_sep = rec.get('min_sep_ratio')
            min_ellip = float(min_sep) if isinstance(min_sep, (int, float)) and min_sep < 90.0 else ''
        else:
            pos = rec.get('pos_xy') or [0.0, 0.0]
            vel = rec.get('vel_xy') or [0.0, 0.0]
            r_start = rec.get('route_start_xy') or pos
            r_goal = rec.get('route_goal_xy') or pos
            px, py, pz = float(pos[0]), float(pos[1]), 0.0
            vx, vy, vz = float(vel[0]), float(vel[1]), 0.0
            sx, sy, sz = float(r_start[0]), float(r_start[1]), 0.0
            gx, gy, gz = float(r_goal[0]), float(r_goal[1]), 0.0
            yaw_rad = float(rec.get('yaw_rad') or 0.0)
            dist_xy = float(rec.get('distance_to_goal') if rec.get('distance_to_goal') is not None else math.hypot(gx - px, gy - py))
            dz_goal = 0.0
            he_rad = float(rec.get('heading_error_rad') if rec.get('heading_error_rad') is not None else 0.0)
            act_pub = rec.get('published_action') or [0.0, 0.0]
            act_raw = rec.get('actor_action') or act_pub
            cmd_vx = float(act_pub[0]) if len(act_pub) > 0 else 0.0
            cmd_vz = 0.0
            cmd_omega = float(act_pub[1]) if len(act_pub) > 1 else 0.0
            raw_vx = float(act_raw[0]) if len(act_raw) > 0 else cmd_vx
            raw_omega = float(act_raw[1]) if len(act_raw) > 1 else cmd_omega
            min_sep = rec.get('min_separation')
            req_xy = max(0.6, 2.0 * prof['radius_xy'])
            min_ellip = (float(min_sep) / req_xy) if isinstance(min_sep, (int, float)) and min_sep < 90.0 else ''

        spd_xy = math.hypot(vx, vy)
        vel_yaw_deg = math.degrees(math.atan2(vy, vx)) if spd_xy > 0.05 else math.degrees(yaw_rad)
        pose_yaw_deg = math.degrees(yaw_rad)
        yaw_diff = (vel_yaw_deg - pose_yaw_deg + 180.0) % 360.0 - 180.0
        cte = _signed_cte_2d(px, py, sx, sy, gx, gy)

        omega_actual = 0.0
        if prev_yaw is not None and prev_ts is not None:
            dt = ts - prev_ts
            if 0.01 <= dt <= 1.0:
                dyaw = math.atan2(math.sin(yaw_rad - prev_yaw), math.cos(yaw_rad - prev_yaw))
                omega_actual = dyaw / dt
        prev_yaw = yaw_rad
        prev_ts = ts

        enc_idx = int(rec.get('encounter_type_index', -1)) if isinstance(rec.get('encounter_type_index'), (int, float)) else -1
        row = {
            'timestamp': ts,
            'pose_x': px, 'pose_y': py, 'pose_z': pz,
            'pose_yaw_deg': pose_yaw_deg,
            'magnetometer_yaw_deg': pose_yaw_deg,
            'velocity_vx': vx, 'velocity_vy': vy, 'velocity_vz': vz,
            'velocity_x': vx, 'velocity_y': vy, 'velocity_z': vz,
            'velocity_speed': spd_xy,
            'velocity_speed_3d': math.sqrt(vx * vx + vy * vy + vz * vz),
            'velocity_yaw_deg': vel_yaw_deg,
            'yaw_diff_deg': yaw_diff,
            'target_x': gx, 'target_y': gy, 'target_z': gz,
            'goal_id': gid,
            'distance_to_goal': dist_xy,
            'dz_to_goal': dz_goal,
            'distance_3d': math.hypot(dist_xy, dz_goal),
            'distance_3d_to_goal': math.hypot(dist_xy, dz_goal),
            'reach_xy_threshold': prof['reach_xy'],
            'reach_z_threshold': prof['reach_z'],
            'target_yaw_deg': math.degrees(math.atan2(gy - py, gx - px)),
            'cmd_vx': cmd_vx, 'cmd_vy': 0.0, 'cmd_vz': cmd_vz, 'cmd_omega': cmd_omega,
            'raw_cmd_vx': raw_vx, 'raw_cmd_vy': 0.0, 'raw_cmd_omega': raw_omega,
            'rl_cmd_vx': cmd_vx, 'rl_cmd_vy': 0.0, 'rl_cmd_vz': cmd_vz, 'rl_cmd_omega': cmd_omega,
            'rl_delta_vx': cmd_vx - raw_vx, 'rl_delta_vy': 0.0, 'rl_delta_omega': cmd_omega - raw_omega,
            'rl_cmd_active': 1, 'rl_cmd_age_s': 0.0,
            'rl_encounter_type_index': enc_idx,
            'omega_cmd': cmd_omega, 'omega_actual': omega_actual,
            'flight_mode': 'OFFBOARD',
            'armed': True,
            'vehicle_type': prof['key'],
            'platform_mode': header_info['platform_mode'],
            'cross_track_error': cte,
            'heading_error_deg': math.degrees(he_rad),
            'path_theta_deg': math.degrees(math.atan2(gy - sy, gx - sx)),
            'active_ctrl': 'RL_3D' if prof['is_3d'] else 'RL_2D',
            'nav_mode': 1,
            'nav_event': '',
            'min_ellipsoid_sep_ratio': min_ellip,
        }
        data.append(row)

    # 合成航段切换时的 arrived:<gid>:<min_d> 事件，便于与 CSV 报告对齐
    reach_xy = prof['reach_xy'] * 1.05
    reach_z = prof['reach_z'] * 1.25
    i = 0
    while i < len(data):
        gid = data[i]['goal_id']
        j = i + 1
        while j < len(data) and data[j]['goal_id'] == gid:
            j += 1
        seg = data[i:j]
        if gid > 0 and seg:
            min_d = min(r['distance_to_goal'] for r in seg)
            end_dz = abs(seg[-1]['dz_to_goal'])
            if min_d <= reach_xy and (not prof['is_3d'] or end_dz <= reach_z):
                seg[-1]['nav_event'] = f"arrived:{gid}:{min_d:.2f}"
            elif j < len(data):
                seg[-1]['nav_event'] = f"switched:{gid}:{min_d:.2f}"
        i = j

    return data, header_info


def load_csv(filepath: str) -> tuple:
    """加载 CSV(.gz) 或 policy_trace JSONL 文件"""
    fp_str = str(filepath)
    if fp_str.endswith('.jsonl') or fp_str.endswith('.jsonl.gz'):
        return parse_policy_trace_file(fp_str)
    data = []
    header_info = {
        'usv_id': 'unknown',
        'version': 'v5',  # 默认 v5
        'schema_name': '',
        'schema_label': '',
        'schema_description': '',
        'schema_features': '',
        'version_display': 'v5 / 基础导航日志',
        'task_name': '',
        'params': {}
    }
    
    def _to_number(value: Any):
        if value is None:
            return None
        if isinstance(value, (int, float)):
            return float(value)
        s = str(value).strip()
        if s == "":
            return None
        try:
            return float(s)
        except ValueError:
            return s

    def _parse_header_line(line: str):
        """解析日志头注释行中的参数"""
        line = line.lstrip('#').strip()
        if ':' in line:
            key, _, value = line.partition(':')
            key = key.strip().lower().replace(' ', '_').replace('(', '').replace(')', '')
            value = value.strip()
            # 解析特定字段
            if 'usv_id' in key or key == 'usv_id':
                header_info['usv_id'] = value
            if 'task_name' in key or key == 'task_name':
                header_info['task_name'] = value
            if key in ('vehicle_type', 'airframe', 'airframe_type'):
                header_info['vehicle_type'] = value
            if key in ('platform_mode', 'mode_dim'):
                header_info['platform_mode'] = value
            if key in ('reach_xy_threshold', 'reach_xy', 'goal_reached_threshold'):
                try:
                    header_info['reach_xy'] = float(value.split()[0])
                except (ValueError, IndexError):
                    pass
            if key in ('reach_z_threshold', 'reach_z', 'goal_reached_z_threshold'):
                try:
                    header_info['reach_z'] = float(value.split()[0])
                except (ValueError, IndexError):
                    pass
            if key in ('log_schema', 'schema', 'schema_name', 'log_schema_name'):
                header_info['schema_name'] = value
            if key in ('log_schema_label', 'schema_label', 'logging_profile', 'log_profile'):
                header_info['schema_label'] = value
            if key in ('log_description', 'schema_description'):
                header_info['schema_description'] = value
            if key in ('log_features', 'schema_features'):
                header_info['schema_features'] = value
            # 通用版本检测: 从 (vXX) 格式中提取版本号
            import re as _re
            version_match = _re.search(r'\(v(\d+)\)', line)
            if version_match:
                detected_ver = int(version_match.group(1))
                current_ver = int(header_info['version'].lstrip('v') or '5')
                if detected_ver > current_ver:
                    _set_detected_version(header_info, f'v{detected_ver}')
            elif 'v8' in line.lower() or 'ampc' in line.lower():
                _set_detected_version(header_info, 'v8')
            elif 'v6' in line.lower() or 'adaptive' in line.lower():
                _set_detected_version(header_info, 'v6')
            elif 'v7' in line.lower():
                _set_detected_version(header_info, 'v7')
            # 解析数值参数
            if any(k in key for k in ['tau', 'weight', 'threshold', 'q_', 'r_', 'w_max', 'n_steps']):
                try:
                    header_info['params'][key] = float(value.split()[0])
                except (ValueError, IndexError):
                    header_info['params'][key] = value
            # v19 新增: 解析 RL 模型元数据
            if key.startswith('rl_'):
                rl_info = header_info.setdefault('rl_model', {})
                if key == 'rl_model_name':
                    rl_info['model_name'] = value
                elif key == 'rl_model_path':
                    rl_info['model_path'] = value
                elif key == 'rl_policy_type':
                    rl_info['policy_type'] = value
                elif key == 'rl_checkpoint_step':
                    try:
                        rl_info['checkpoint_step'] = int(value)
                    except ValueError:
                        rl_info['checkpoint_step'] = value
                elif key == 'rl_obs_dim':
                    try:
                        rl_info['obs_dim'] = int(value)
                    except ValueError:
                        pass
                elif key == 'rl_action_dim':
                    try:
                        rl_info['action_dim'] = int(value)
                    except ValueError:
                        pass
                elif key == 'rl_action_bound_linear':
                    try:
                        rl_info['action_bound_linear'] = float(value)
                    except ValueError:
                        pass
                elif key == 'rl_action_bound_angular':
                    try:
                        rl_info['action_bound_angular'] = float(value)
                    except ValueError:
                        pass
                elif key == 'rl_squash_actions':
                    rl_info['squash_actions'] = value.lower() in ('true', '1', 'yes')
                elif key == 'rl_model_info_json':
                    try:
                        import json as _json
                        full_info = _json.loads(value)
                        for k2, v2 in full_info.items():
                            if k2 not in rl_info:
                                rl_info[k2] = v2
                    except Exception:
                        pass
            _refresh_version_metadata(header_info)

    with _open_log(filepath) as f:
        # 兼容 v5/v6 日志：文件头可能包含若干以 # 开头的注释/参数行
        # 解析并找到第一行非注释作为 CSV header
        while True:
            pos = f.tell()
            line = f.readline()
            if not line:
                return [], header_info
            if line.strip() and not line.lstrip().startswith('#'):
                f.seek(pos)
                break
            # 解析日志头参数
            if line.lstrip().startswith('#'):
                _parse_header_line(line)

        reader = csv.DictReader(f)
        for row in reader:
            # 跳过损坏行：多余字段（csv行合并/串扰）
            if None in row:
                continue
            # 兼容：文件尾可能有 '# ...' 统计行，或不完整行
            ts = row.get('timestamp')
            ts_num = _to_number(ts)
            if not isinstance(ts_num, (int, float)):
                continue

            parsed = {}
            for key, value in row.items():
                v = _to_number(value)
                parsed[key] = v if v is not None else 0.0

            # 跳过关键字段非数值的损坏行
            if not all(isinstance(parsed.get(k), (int, float))
                       for k in ('pose_x', 'pose_y', 'velocity_speed')
                       if k in parsed):
                continue

            data.append(parsed)
    
    # 检测 v6/v8/v14 特有字段
    if data and 'current_tau_omega' in data[0]:
        if header_info['version'] == 'v5':
            _set_detected_version(header_info, 'v6')
    if data and 'ampc_tau_estimated' in data[0]:
        _set_detected_version(header_info, 'v8')
    if data and 'wifi_rssi_dbm' in data[0]:
        _set_detected_version(header_info, 'v14')
    if data and 'neighbor_1_id' in data[0]:
        _set_detected_version(header_info, 'v16')
    if data and ('raw_cmd_vx' in data[0] or 'rl_cmd_vx' in data[0]):
        _set_detected_version(header_info, 'v18')
    if data and 'rl_encounter_type_index' in data[0]:
        _set_detected_version(header_info, 'v20')
    if data and ('dz_to_goal' in data[0] or 'min_ellipsoid_sep_ratio' in data[0] or 'vehicle_type' in data[0]):
        _set_detected_version(header_info, 'v21')
        if not header_info.get('vehicle_type') and isinstance(data[0].get('vehicle_type'), str):
            header_info['vehicle_type'] = data[0]['vehicle_type']
        if not header_info.get('platform_mode') and isinstance(data[0].get('platform_mode'), str):
            header_info['platform_mode'] = data[0]['platform_mode']

    _refresh_version_metadata(header_info)

    # 从文件路径提取 USV ID (如 .../usv_02/xxx.csv)
    if header_info['usv_id'] == 'unknown':
        import re as _re
        fp = str(filepath)
        # 尝试从路径中匹配 usv_XX
        m = _re.search(r'(usv_\d+)', fp)
        if m:
            header_info['usv_id'] = m.group(1)
        else:
            # 尝试从 goal_id 推断: 200001 → usv_02, 300001 → usv_03
            m2 = _re.search(r'goal_(\d)', fp)
            if m2:
                header_info['usv_id'] = f'usv_{m2.group(1).zfill(2)}'

    return data, header_info


def _has_rl_logging(data: list) -> bool:
    return bool(data) and ('raw_cmd_vx' in data[0] or 'rl_cmd_vx' in data[0] or 'rl_delta_vx' in data[0])


def _neighbor_slot_count(sample: dict) -> int:
    count = 0
    for slot in range(1, 6):
        value = sample.get(f'neighbor_{slot}_id')
        if isinstance(value, str) and value.strip():
            count += 1
        elif isinstance(value, (int, float)) and value != 0:
            count += 1
    return count


_rl_metrics_cache = {}  # {id(data): metrics_dict}


def _compute_rl_metrics(data: list) -> dict[str, Any]:
    cache_key = id(data)
    if cache_key in _rl_metrics_cache:
        return _rl_metrics_cache[cache_key]
    result = _compute_rl_metrics_impl(data)
    _rl_metrics_cache[cache_key] = result
    return result


def _compute_rl_metrics_impl(data: list) -> dict[str, Any]:
    if not _has_rl_logging(data):
        return {'available': False}

    raw_vx = [float(d.get('raw_cmd_vx', 0.0)) for d in data if isinstance(d.get('raw_cmd_vx'), (int, float))]
    raw_omega = [float(d.get('raw_cmd_omega', 0.0)) for d in data if isinstance(d.get('raw_cmd_omega'), (int, float))]
    rl_vx = [float(d.get('rl_cmd_vx', 0.0)) for d in data if isinstance(d.get('rl_cmd_vx'), (int, float))]
    rl_omega = [float(d.get('rl_cmd_omega', 0.0)) for d in data if isinstance(d.get('rl_cmd_omega'), (int, float))]
    delta_vx = [
        float(d.get('rl_delta_vx', d.get('cmd_vx', 0.0) - d.get('raw_cmd_vx', 0.0)))
        for d in data
        if isinstance(d.get('cmd_vx'), (int, float)) and isinstance(d.get('raw_cmd_vx'), (int, float))
    ]
    delta_omega = [
        float(d.get('rl_delta_omega', d.get('cmd_omega', 0.0) - d.get('raw_cmd_omega', 0.0)))
        for d in data
        if isinstance(d.get('cmd_omega'), (int, float)) and isinstance(d.get('raw_cmd_omega'), (int, float))
    ]

    active_mask = []
    for sample in data:
        if isinstance(sample.get('rl_cmd_active'), (int, float)):
            active = int(sample.get('rl_cmd_active', 0)) == 1
        else:
            active = (
                abs(float(sample.get('rl_cmd_vx', 0.0) or 0.0)) > 1e-4
                or abs(float(sample.get('rl_cmd_omega', 0.0) or 0.0)) > 1e-4
            )
        active_mask.append(active)

    active_count = sum(1 for active in active_mask if active)
    active_indices = [index for index, active in enumerate(active_mask) if active]
    active_delta_vx = [abs(delta_vx[index]) for index in active_indices if index < len(delta_vx)]
    active_delta_omega = [abs(delta_omega[index]) for index in active_indices if index < len(delta_omega)]
    neighbor_counts = [_neighbor_slot_count(sample) for sample in data]
    active_neighbor_counts = [neighbor_counts[index] for index in active_indices]
    rl_age = [float(d.get('rl_cmd_age_s')) for d in data if isinstance(d.get('rl_cmd_age_s'), (int, float)) and d.get('rl_cmd_age_s', -1.0) >= 0.0]

    def _mean(values: Sequence[float | int]) -> float:
        return sum(values) / len(values) if values else 0.0

    def _sat_ratio(values: list[float]) -> float:
        if not values:
            return 0.0
        vmax = max(abs(value) for value in values)
        if vmax <= 1e-6:
            return 0.0
        hits = sum(1 for value in values if abs(abs(value) - vmax) <= 1e-3)
        return hits / len(values)

    # --- v19: 增强 RL 饱和/bang-bang 检测 ---
    # 绝对阈值饱和检测 (|ω| >= 95% of configured bound)
    omega_bound = 0.4  # 默认
    rl_omega_all = [float(d.get('rl_cmd_omega', 0.0)) for d in data if isinstance(d.get('rl_cmd_omega'), (int, float))]
    cmd_omega_all = [float(d.get('cmd_omega', 0.0)) for d in data if isinstance(d.get('cmd_omega'), (int, float))]
    if rl_omega_all:
        omega_bound = max(abs(v) for v in rl_omega_all) if max(abs(v) for v in rl_omega_all) > 0.1 else 0.4
    sat_threshold = omega_bound * 0.95
    omega_saturated_count = sum(1 for v in cmd_omega_all if abs(v) >= sat_threshold)
    omega_sat_abs_pct = (omega_saturated_count / len(cmd_omega_all) * 100.0) if cmd_omega_all else 0.0

    # Bang-bang detection: sign changes when |ω| is near saturation
    bang_bang_flips = 0
    for i in range(1, len(cmd_omega_all)):
        if (abs(cmd_omega_all[i]) >= sat_threshold and abs(cmd_omega_all[i-1]) >= sat_threshold
                and cmd_omega_all[i] * cmd_omega_all[i-1] < 0):
            bang_bang_flips += 1
    duration_s = data[-1]['timestamp'] - data[0]['timestamp'] if len(data) > 1 else 1.0
    bang_bang_rate = bang_bang_flips / duration_s if duration_s > 0 else 0.0

    # Heading alignment correlation with RL activity:
    # mean |heading_error| when RL active vs when inactive
    he_rl_active = []
    he_rl_inactive = []
    for idx, d in enumerate(data):
        he = d.get('heading_error_deg')
        if not isinstance(he, (int, float)):
            continue
        if idx < len(active_mask) and active_mask[idx]:
            he_rl_active.append(abs(he))
        else:
            he_rl_inactive.append(abs(he))

    # Trajectory straightness: per-goal segment deviation from straight line
    # Use simplified metric: mean instantaneous curvature (angular_velocity / speed)
    curvatures = []
    for d in data:
        spd = d.get('velocity_speed', 0.0)
        omega = d.get('cmd_omega', 0.0)
        if isinstance(spd, (int, float)) and isinstance(omega, (int, float)) and spd > 0.05:
            curvatures.append(abs(omega) / spd)

    # ω distribution bins for histogram data
    omega_hist_values = cmd_omega_all  # store for plotting

    return {
        'available': True,
        'active_count': active_count,
        'active_pct': active_count / len(data) * 100.0 if data else 0.0,
        'mean_abs_rl_vx': _mean([abs(value) for value in rl_vx]),
        'max_abs_rl_vx': max((abs(value) for value in rl_vx), default=0.0),
        'mean_abs_rl_omega': _mean([abs(value) for value in rl_omega]),
        'max_abs_rl_omega': max((abs(value) for value in rl_omega), default=0.0),
        'mean_abs_delta_vx': _mean([abs(value) for value in delta_vx]),
        'max_abs_delta_vx': max((abs(value) for value in delta_vx), default=0.0),
        'mean_abs_delta_omega': _mean([abs(value) for value in delta_omega]),
        'max_abs_delta_omega': max((abs(value) for value in delta_omega), default=0.0),
        'active_mean_abs_delta_vx': _mean(active_delta_vx),
        'active_mean_abs_delta_omega': _mean(active_delta_omega),
        'neighbor_nonzero_pct': sum(1 for count in neighbor_counts if count > 0) / len(neighbor_counts) * 100.0 if neighbor_counts else 0.0,
        'active_neighbor_mean': _mean(active_neighbor_counts),
        'rl_age_p95': sorted(rl_age)[int(len(rl_age) * 0.95)] if rl_age else None,
        'rl_vx_sat_pct': _sat_ratio(rl_vx) * 100.0,
        'rl_omega_sat_pct': _sat_ratio(rl_omega) * 100.0,
        'delta_omega_sign_flips': _count_significant_sign_flips(delta_omega),
        'raw_vx_mean': _mean(raw_vx),
        'raw_omega_mean': _mean([abs(value) for value in raw_omega]),
        # --- v19 新增指标 ---
        'omega_bound': omega_bound,
        'omega_sat_abs_pct': omega_sat_abs_pct,
        'bang_bang_flips': bang_bang_flips,
        'bang_bang_rate_hz': bang_bang_rate,
        'he_rl_active_mean': _mean(he_rl_active),
        'he_rl_inactive_mean': _mean(he_rl_inactive),
        'mean_curvature': _mean(curvatures),
        'max_curvature': max(curvatures) if curvatures else 0.0,
        'omega_hist_values': omega_hist_values,
        'rl_omega_values': rl_omega_all,
        'cmd_omega_values': cmd_omega_all,
    }


def _print_rl_stats(data: list, header_info: dict = None):
    rl_metrics = _compute_rl_metrics(data)
    if not rl_metrics.get('available'):
        return

    print(f"\n{'='*60}")
    print("🤖 RL 策略控制统计")
    print("=" * 60)

    # v19: 显示模型信息
    if header_info and header_info.get('rl_model'):
        rm = header_info['rl_model']
        model_name = rm.get('model_name', '?')
        policy_type = rm.get('policy_type', '?')
        ckpt_step = rm.get('checkpoint_step', '?')
        print(f"   🧠 模型: {model_name}")
        print(f"      类型: {policy_type}, 步数: {ckpt_step}")
        if rm.get('obs_dim'):
            print(f"      obs_dim={rm['obs_dim']}, action_dim={rm.get('action_dim', '?')}")
        if rm.get('action_bound_linear') and rm.get('action_bound_angular'):
            print(f"      action_bounds: linear={rm['action_bound_linear']}, angular={rm['action_bound_angular']}")
        if rm.get('squash_actions'):
            print(f"      squash_actions: {rm['squash_actions']}")

    print(f"\n   RL 活跃样本: {rl_metrics['active_count']}/{len(data)} ({rl_metrics['active_pct']:.1f}%)")
    print(f"   RL 输出幅值: |Δv|均值 {rl_metrics['mean_abs_rl_vx']:.3f} m/s, 最大 {rl_metrics['max_abs_rl_vx']:.3f} m/s")
    print(f"                |Δω|均值 {rl_metrics['mean_abs_rl_omega']:.3f} rad/s, 最大 {rl_metrics['max_abs_rl_omega']:.3f} rad/s")
    print(f"   Final-Raw 差值: |Δv|均值 {rl_metrics['mean_abs_delta_vx']:.3f} m/s, |Δω|均值 {rl_metrics['mean_abs_delta_omega']:.3f} rad/s")
    print(f"   RL 活跃段差值: |Δv|均值 {rl_metrics['active_mean_abs_delta_vx']:.3f} m/s, |Δω|均值 {rl_metrics['active_mean_abs_delta_omega']:.3f} rad/s")
    print(f"   RL 触顶比例: Δv {rl_metrics['rl_vx_sat_pct']:.1f}% | Δω {rl_metrics['rl_omega_sat_pct']:.1f}%")
    print(f"   角速度反转次数: {rl_metrics['delta_omega_sign_flips']} 次")
    print(f"   邻船槽位非空占比: {rl_metrics['neighbor_nonzero_pct']:.1f}%")
    print(f"   RL 活跃段平均邻船数: {rl_metrics['active_neighbor_mean']:.2f}")
    if rl_metrics.get('rl_age_p95') is not None:
        print(f"   RL 指令年龄 P95: {rl_metrics['rl_age_p95']:.3f}s")

    # v19 新增: 饱和/bang-bang/轨迹质量
    print(f"\n   --- RL 行为诊断 ---")
    omega_bound = rl_metrics.get('omega_bound', 0.4)
    print(f"   ω 饱和检测 (bound={omega_bound:.2f} rad/s):")
    print(f"     绝对饱和率: {rl_metrics['omega_sat_abs_pct']:.1f}% (|ω|≥{omega_bound*0.95:.2f})")
    bang_rate = rl_metrics.get('bang_bang_rate_hz', 0.0)
    bang_flips = rl_metrics.get('bang_bang_flips', 0)
    if rl_metrics['omega_sat_abs_pct'] > 50:
        print(f"     ⚠️  高饱和率! 策略输出可能存在 tanh 永久饱和")
    print(f"   Bang-bang 振荡: {bang_flips} 次饱和反转 ({bang_rate:.2f} Hz)")
    if bang_rate > 0.2:
        print(f"     ⚠️  高频 bang-bang 振荡! USV 将走 S 曲线")
    elif bang_rate > 0.05:
        print(f"     ⚠️  存在低频 bang-bang 振荡")
    else:
        print(f"     ✅ 无明显 bang-bang 振荡")

    # RL 效果对比
    he_active = rl_metrics.get('he_rl_active_mean', 0.0)
    he_inactive = rl_metrics.get('he_rl_inactive_mean', 0.0)
    if he_active > 0 and he_inactive > 0:
        print(f"   航向误差对比: RL活跃={he_active:.1f}° vs 非活跃={he_inactive:.1f}°")
        if he_active < he_inactive * 0.8:
            print(f"     ✅ RL 有效降低航向误差")
        elif he_active > he_inactive * 1.2:
            print(f"     ⚠️  RL 活跃时航向误差更大")

    mean_curv = rl_metrics.get('mean_curvature', 0.0)
    max_curv = rl_metrics.get('max_curvature', 0.0)
    print(f"   轨迹曲率: 均值={mean_curv:.2f} rad/m, 最大={max_curv:.2f} rad/m")
    if mean_curv < 0.5:
        print(f"     ✅ 轨迹整体较直")
    elif mean_curv < 1.5:
        print(f"     ⚠️  轨迹有一定弯曲")
    else:
        print(f"     ⚠️  轨迹弯曲严重，可能存在策略问题")


def analyze_statistics(data: list, header_info: dict = None):
    """统计分析"""
    print("\n" + "="*60)
    print("📊 统计分析")
    print("="*60)
    
    # 显示 USV ID 和版本信息 (v6+)
    if header_info:
        usv_id = header_info.get('usv_id', 'unknown')
        version = header_info.get('version_display', header_info.get('version', 'v5'))
        t_name = header_info.get('task_name', '')
        task_info = f"  任务: {t_name}" if t_name else ""
        print(f"\n🚢 USV: {usv_id}  (日志版本: {version}){task_info}")
        if header_info.get('schema_name'):
            print(f"   schema: {header_info['schema_name']}")
        if header_info.get('schema_description'):
            print(f"   说明: {header_info['schema_description']}")
        if header_info.get('schema_features'):
            print(f"   字段组: {header_info['schema_features']}")
        
        # 显示 v6 自适应参数
        params = header_info.get('params', {})
        if params:
            tau_params = {k: v for k, v in params.items() if 'tau' in k}
            if tau_params:
                print(f"\n🔧 自适应 Tau 参数:")
                for k, v in tau_params.items():
                    print(f"   {k}: {v}")
    
    # 基本信息
    duration = data[-1]['timestamp'] - data[0]['timestamp']
    print(f"\n⏱️  记录时长: {duration:.1f} 秒 ({len(data)} 条记录)")

    # 采样率统计
    if len(data) >= 3:
        dts = [data[i]['timestamp'] - data[i - 1]['timestamp'] for i in range(1, len(data))]
        dts_sorted = sorted(dts)
        dt_med = dts_sorted[len(dts_sorted) // 2]
        dt_p95 = dts_sorted[int(len(dts_sorted) * 0.95)]
        dt_max = dts_sorted[-1]
        hz = (1.0 / dt_med) if dt_med > 1e-9 else 0.0
        print(f"\n🧾 采样信息:")
        print(f"   中位 dt: {dt_med:.3f}s (~{hz:.1f} Hz)")
        print(f"   P95 dt: {dt_p95:.3f}s")
        print(f"   最大 dt: {dt_max:.3f}s")
    
    # 速度统计
    speeds = [d['velocity_speed'] for d in data
             if isinstance(d.get('velocity_speed'), (int, float))]
    avg_speed = sum(speeds) / len(speeds) if speeds else 0.0
    max_speed = max(speeds) if speeds else 0.0
    print(f"\n🚀 速度统计:")
    print(f"   平均速度: {avg_speed:.3f} m/s")
    print(f"   最大速度: {max_speed:.3f} m/s")
    
    # GUIDED / OFFBOARD 有效控制模式过滤统计 (排除 HOLD 停留数据)
    guided_data = [d for d in data if _is_active_mode(d.get('flight_mode'))]
    hold_data = [d for d in data if d.get('flight_mode') == 'HOLD']
    if guided_data:
        guided_speeds = [d['velocity_speed'] for d in guided_data
                         if isinstance(d.get('velocity_speed'), (int, float))]
        guided_pct = len(guided_data) / len(data) * 100
        hold_pct = len(hold_data) / len(data) * 100
        print(f"\n🎯 有效控制模式 (OFFBOARD/GUIDED) 统计 ({len(guided_data)} 点, {guided_pct:.1f}%):")
        if guided_speeds:
            print(f"   平均水平速度: {sum(guided_speeds)/len(guided_speeds):.3f} m/s")
            print(f"   最大水平速度: {max(guided_speeds):.3f} m/s")
        if 'pose_z' in guided_data[0]:
            zs = [float(d['pose_z']) for d in guided_data if isinstance(d.get('pose_z'), (int, float))]
            if zs and (max(zs) - min(zs) > 0.15 or max(abs(z) for z in zs) > 0.5):
                print(f"   三维高度 Z:  均值={sum(zs)/len(zs):.2f}m, 范围=[{min(zs):.2f}, {max(zs):.2f}] m")
        if 'min_ellipsoid_sep_ratio' in guided_data[0]:
            ers = [float(d['min_ellipsoid_sep_ratio']) for d in guided_data
                   if isinstance(d.get('min_ellipsoid_sep_ratio'), (int, float)) and 0 < d['min_ellipsoid_sep_ratio'] < 90]
            if ers:
                print(f"   最小 3D 椭球包络比 E: {min(ers):.3f}x ({'✅ 安全 ≥1.0x' if min(ers)>=1.0 else '⚠️ 侵入包络 <1.0x'})")
        if 'cmd_vx' in guided_data[0]:
            cmd_vxs = [d['cmd_vx'] for d in guided_data if isinstance(d.get('cmd_vx'), (int, float))]
            if cmd_vxs:
                print(f"   平均cmd_vx: {sum(cmd_vxs)/len(cmd_vxs):.3f} m/s")
        print(f"   HOLD停留: {len(hold_data)} 点 ({hold_pct:.1f}%)")
    
    # 航向差异统计
    yaw_diffs = [abs(d['yaw_diff_deg']) for d in data
                 if isinstance(d.get('velocity_speed'), (int, float)) and d['velocity_speed'] > 0.1
                 and isinstance(d.get('yaw_diff_deg'), (int, float))]
    if yaw_diffs:
        avg_diff = sum(yaw_diffs) / len(yaw_diffs)
        max_diff = max(yaw_diffs)
        print(f"\n🧭 航向差异 (速度航向 - 磁力计):")
        print(f"   平均差异: {avg_diff:.1f}°")
        print(f"   最大差异: {max_diff:.1f}°")
    
    # 距离误差统计（优先使用几何距离：target - pose）
    dist_calc = None
    if all(k in data[0] for k in ('pose_x', 'pose_y', 'target_x', 'target_y')):
        dist_calc = [
            math.hypot(d['target_x'] - d['pose_x'], d['target_y'] - d['pose_y'])
            for d in data
            if all(isinstance(d.get(k), (int, float)) for k in ('pose_x', 'pose_y', 'target_x', 'target_y'))
        ]

    dist_logged = [d.get('distance_to_goal') for d in data if isinstance(d.get('distance_to_goal'), (int, float))]
    distances = dist_calc if dist_calc else dist_logged

    if distances:
        min_dist = min(distances)
        end_dist = distances[-1]
        print(f"\n🎯 最小到达距离: {min_dist:.3f} m")
        print(f"   结束时距离: {end_dist:.3f} m")

        # 如果两者同时存在，做一致性检查（常见于 goal 切换时序不同步）
        if dist_calc and dist_logged and len(dist_calc) == len(dist_logged):
            diffs = [abs(a - b) for a, b in zip(dist_calc, dist_logged)]
            bad = sum(1 for x in diffs if x > 2.0)
            if bad:
                print(f"   ⚠️ distance_to_goal 与几何距离不一致: {bad}/{len(diffs)} 点 (最大差异 {max(diffs):.2f}m)")

        # 到达阈值（按机型自适应：usv_diff=0.8m / flying_sphere=1.5m / bionic_dolphin=2.8m / airship=8.0m）
        prof_th = _get_airframe(
            header_info.get('vehicle_type', 'usv_diff') if header_info else 'usv_diff',
            header_info.get('platform_mode', '2d') if header_info else '2d',
        )
        threshold = float((header_info or {}).get('reach_xy') or prof_th['reach_xy'] or 1.5)
        reach_idx = next((i for i, d in enumerate(distances) if d <= threshold), None)
        if reach_idx is not None:
            reach_t = data[reach_idx]['timestamp'] - data[0]['timestamp']
            print(f"   首次进入 {threshold:.1f}m 阈值: t={reach_t:.1f}s")
        else:
            print(f"   ⚠️ 未进入 {threshold:.1f}m 到达阈值")

    # 横向偏差统计
    if 'cross_track_error' in data[0]:
        ctes = [abs(d['cross_track_error']) for d in data if isinstance(d.get('cross_track_error'), (int, float))]
        if ctes:
            rms = math.sqrt(sum(x * x for x in ctes) / len(ctes))
            print(f"\n📐 横向误差 |cross_track_error|:")
            print(f"   RMS: {rms:.3f} m")
            print(f"   最大: {max(ctes):.3f} m")

    # 航向误差统计 (区分直线段与转弯段)
    # 与控制器动态路径阈值一致: |heading_error| < 45° 为直线跟踪段
    TURNING_THRESHOLD_DEG = 45.0
    if 'heading_error_deg' in data[0]:
        hes_all = [abs(d['heading_error_deg']) for d in data if isinstance(d.get('heading_error_deg'), (int, float))]
        hes_straight = [h for h in hes_all if h < TURNING_THRESHOLD_DEG]
        hes_turning = [h for h in hes_all if h >= TURNING_THRESHOLD_DEG]
        if hes_all:
            print(f"\n🧭 航向误差 |heading_error_deg| (直线/转弯阈值={TURNING_THRESHOLD_DEG:.0f}°):")
            if hes_straight:
                print(f"   直线段: 平均={sum(hes_straight)/len(hes_straight):.1f}°, 最大={max(hes_straight):.1f}°, 占比={len(hes_straight)/len(hes_all)*100:.0f}%")
            else:
                print(f"   直线段: 无数据")
            if hes_turning:
                print(f"   转弯段: 平均={sum(hes_turning)/len(hes_turning):.1f}°, 最大={max(hes_turning):.1f}° (仅供参考)")
            print(f"   全  程: 平均={sum(hes_all)/len(hes_all):.1f}°, 最大={max(hes_all):.1f}°")
    
    # 角速度统计
    omegas = [abs(d['cmd_omega']) for d in data
              if isinstance(d.get('cmd_omega'), (int, float))]
    if omegas:
        avg_omega = sum(omegas) / len(omegas)
        max_omega = max(omegas)
        print(f"\n🔄 角速度指令:")
        print(f"   平均: {avg_omega:.3f} rad/s ({math.degrees(avg_omega):.1f}°/s)")
        print(f"   最大: {max_omega:.3f} rad/s ({math.degrees(max_omega):.1f}°/s)")

    # MPC 统计
    if 'mpc_solve_time_ms' in data[0]:
        print("\n🤖 MPC 性能分析")
        solve_times = [d['mpc_solve_time_ms'] for d in data
                       if isinstance(d.get('mpc_solve_time_ms'), (int, float))]
        if not solve_times:
            solve_times = [0]
        avg_time = sum(solve_times) / len(solve_times)
        max_time = max(solve_times)
        st_sorted = sorted(solve_times)
        p95_time = st_sorted[int(len(st_sorted) * 0.95)]
        
        print(f"   平均求解时间: {avg_time:.2f} ms")
        print(f"   P95 求解时间: {p95_time:.2f} ms")
        print(f"   最大求解时间: {max_time:.2f} ms")
        if max_time > 50:
             print(f"   ⚠️  求解时间过长 (>50ms)")
             
        # 活跃控制器分布
        controllers = {}
        for d in data:
            ctrl = d.get('active_ctrl', 'unknown')
            controllers[ctrl] = controllers.get(ctrl, 0) + 1
            
        print(f"   控制器分布:")
        for ctrl, count in controllers.items():
            print(f"   - {ctrl}: {count} ({count/len(data)*100:.1f}%)")

    # 目标点/任务段统计
    goals = [int(d['goal_id']) for d in data if isinstance(d.get('goal_id'), (int, float))]
    if goals:
        unique_goals = []
        for g in goals:
            if not unique_goals or unique_goals[-1] != g:
                unique_goals.append(g)
        print(f"\n🗺️  goal_id 变化序列: {unique_goals}")

    # 控制输出范围与疑似饱和
    def _sat_ratio(values, limit, tol=1e-3):
        if not values:
            return 0.0
        hits = sum(1 for v in values if isinstance(v, (int, float)) and abs(abs(v) - limit) <= tol)
        return hits / len(values)

    vx_cmds = [d.get('cmd_vx') for d in data if isinstance(d.get('cmd_vx'), (int, float))]
    om_cmds = [d.get('cmd_omega') for d in data if isinstance(d.get('cmd_omega'), (int, float))]
    if vx_cmds:
        vmax = max(abs(v) for v in vx_cmds)
        print(f"\n🎮 指令范围:")
        print(f"   cmd_vx: [{min(vx_cmds):.3f}, {max(vx_cmds):.3f}] m/s")
        if vmax > 1e-6:
            print(f"   cmd_vx 触顶比例(~{vmax:.3f}): {_sat_ratio(vx_cmds, vmax)*100:.1f}%")
    if om_cmds:
        omax = max(abs(v) for v in om_cmds)
        print(f"   cmd_omega: [{min(om_cmds):.3f}, {max(om_cmds):.3f}] rad/s")
        if omax > 1e-6:
            print(f"   cmd_omega 触顶比例(~{omax:.3f}): {_sat_ratio(om_cmds, omax)*100:.1f}%")
        
        # 按配置的 w_max 计算真实饱和率 (v6+)
        if header_info:
            w_max_cfg = header_info.get('params', {}).get('w_max_max_angular_velocity', 0.5)
            if isinstance(w_max_cfg, (int, float)) and w_max_cfg > 0:
                true_sat = _sat_ratio(om_cmds, w_max_cfg, tol=0.01)
                print(f"   → 配置 w_max={w_max_cfg:.2f} 饱和率: {true_sat*100:.1f}%")

    _print_rl_stats(data, header_info=header_info)
    
    # v8 AMPC 统计
    if 'ampc_tau_estimated' in data[0]:
        ampc_on = [d for d in data if d.get('ampc_enabled', 0) == 1]
        if ampc_on:
            tau_ests = [d['ampc_tau_estimated'] for d in ampc_on
                        if isinstance(d.get('ampc_tau_estimated'), (int, float)) and d['ampc_tau_estimated'] > 0]
            confs = [d.get('ampc_tau_confidence', 0) for d in ampc_on
                     if isinstance(d.get('ampc_tau_confidence'), (int, float))]
            sat_ratios = [d.get('ampc_saturation_ratio', 0) for d in ampc_on
                          if isinstance(d.get('ampc_saturation_ratio'), (int, float))]
            noises = [d.get('ampc_heading_noise', 0) for d in ampc_on
                      if isinstance(d.get('ampc_heading_noise'), (int, float))]
            rebuild_counts = [d.get('ampc_rebuild_count', 0) for d in ampc_on
                              if isinstance(d.get('ampc_rebuild_count'), (int, float))]
            
            print(f"\n🧠 AMPC v8 在线辨识统计:")
            if tau_ests:
                print(f"   τ 估计范围: {min(tau_ests):.3f} ~ {max(tau_ests):.3f} s")
                print(f"   τ 最终值: {tau_ests[-1]:.3f} s")
            if confs:
                print(f"   置信度: {confs[-1]:.2f} (最终)")
            
            # 检查是否收敛
            converged_samples = [d for d in ampc_on if d.get('ampc_converged', 0) == 1]
            if converged_samples:
                first_converged_t = converged_samples[0]['timestamp'] - data[0]['timestamp']
                print(f"   收敛时间: t={first_converged_t:.1f}s")
            else:
                print(f"   ⚠️  本次任务未收敛")
            
            if sat_ratios:
                avg_sat = sum(sat_ratios) / len(sat_ratios)
                max_sat = max(sat_ratios)
                print(f"   饱和率: 平均 {avg_sat*100:.1f}%, 最大 {max_sat*100:.1f}%")
                if max_sat > 0.35:
                    print(f"   ⚠️  存在慢性饱和 (>35%)")
            
            if noises:
                avg_noise = sum(noises) / len(noises)
                print(f"   航向噪声: 平均 {avg_noise:.4f} rad/s")
                if avg_noise > 0.05:
                    print(f"   ⚠️  航向噪声偏高 (磁力计质量!)")
            
            if rebuild_counts:
                total_rebuilds = int(max(rebuild_counts))
                print(f"   求解器重建: {total_rebuilds} 次")
        else:
            print(f"\n🧠 AMPC: 未启用")

    # v6+ 振荡频率分析 (零交叉法)
    if om_cmds and len(om_cmds) > 20:
        zero_crossings = 0
        for i in range(1, len(om_cmds)):
            if om_cmds[i-1] * om_cmds[i] < 0:  # 符号变化
                zero_crossings += 1
        duration_s = data[-1]['timestamp'] - data[0]['timestamp']
        if duration_s > 0:
            osc_freq = zero_crossings / (2 * duration_s)  # 每个周期2次过零
            print(f"\n📈 振荡分析:")
            print(f"   角速度方向反转: {zero_crossings} 次")
            print(f"   估计振荡频率: {osc_freq:.2f} Hz ({1/osc_freq:.1f}s/周期)" if osc_freq > 0.01 else "   估计振荡频率: 无明显振荡")
            if osc_freq > 0.3:
                print(f"   ⚠️  振荡频率较高，可能存在 S 形轨迹问题")

    # WiFi 信号统计
    _print_wifi_stats(data)
    
    # 每航点统计
    _print_per_goal_stats(data)
    
    # v14 导航模式统计
    _print_nav_mode_stats(data)
    
    # v20 encounter type 统计
    _print_encounter_stats(data)
    
    # v15 nav_event 航点事件统计
    _print_nav_event_stats(data)
    
    # 质量评分总结
    _print_quality_score(data, header_info=header_info)


def _print_wifi_stats(data: list):
    """打印 WiFi 信号强度统计"""
    if 'wifi_rssi_dbm' not in data[0]:
        return
    
    wifi_values = [d.get('wifi_rssi_dbm', -100) for d in data
                   if isinstance(d.get('wifi_rssi_dbm'), (int, float)) and d['wifi_rssi_dbm'] > -100]
    
    if not wifi_values:
        return
    
    avg_rssi = sum(wifi_values) / len(wifi_values)
    min_rssi = min(wifi_values)
    max_rssi = max(wifi_values)
    
    # 标准差
    variance = sum((x - avg_rssi) ** 2 for x in wifi_values) / len(wifi_values)
    std_rssi = math.sqrt(variance)
    
    # 信号质量等级分布
    excellent = sum(1 for v in wifi_values if v >= -50)     # 优秀
    good = sum(1 for v in wifi_values if -60 <= v < -50)    # 良好
    fair = sum(1 for v in wifi_values if -70 <= v < -60)    # 一般
    weak = sum(1 for v in wifi_values if v < -70)           # 较弱
    total = len(wifi_values)
    
    # 链路质量
    wifi_quality = [d.get('wifi_link_quality', 0) for d in data
                    if isinstance(d.get('wifi_link_quality'), (int, float))
                    and isinstance(d.get('wifi_rssi_dbm'), (int, float))
                    and d.get('wifi_rssi_dbm', -100) > -100]
    avg_quality = sum(wifi_quality) / len(wifi_quality) if wifi_quality else 0
    
    print(f"\n{'='*60}")
    print("📶 WiFi 信号强度统计")
    print("=" * 60)
    print(f"   有效样本: {total}/{len(data)} ({total/len(data)*100:.1f}%)")
    print(f"   平均 RSSI: {avg_rssi:.1f} dBm")
    print(f"   最强信号: {max_rssi:.0f} dBm")
    print(f"   最弱信号: {min_rssi:.0f} dBm")
    print(f"   信号波动: ±{std_rssi:.1f} dBm")
    print(f"   平均链路质量: {avg_quality:.0f}%")
    print(f"\n   信号质量分布:")
    print(f"   • 优秀 (≥-50dBm): {excellent:>5} ({excellent/total*100:>5.1f}%)")
    print(f"   • 良好 (-60~-50):  {good:>5} ({good/total*100:>5.1f}%)")
    print(f"   • 一般 (-70~-60):  {fair:>5} ({fair/total*100:>5.1f}%)")
    print(f"   • 较弱 (<-70dBm): {weak:>5} ({weak/total*100:>5.1f}%)")
    
    # 信号质量评价
    if avg_rssi >= -50:
        grade = "优秀"
    elif avg_rssi >= -60:
        grade = "良好"
    elif avg_rssi >= -70:
        grade = "一般"
    else:
        grade = "较弱"
    print(f"\n   📊 信号评级: 【{grade}】")
    
    if weak / total > 0.1:
        print(f"   ⚠️  较弱信号占比 {weak/total*100:.1f}%，建议优化天线位置或缩短通信距离")
    if std_rssi > 8:
        print(f"   ⚠️  信号波动较大 (±{std_rssi:.1f}dBm)，可能存在间歇遮挡")

    # 每航点WiFi统计
    goals = {}
    for d in data:
        gid = d.get('goal_id')
        if isinstance(gid, (int, float)) and isinstance(d.get('wifi_rssi_dbm'), (int, float)) and d['wifi_rssi_dbm'] > -100:
            gid = int(gid)
            if gid not in goals:
                goals[gid] = []
            goals[gid].append(d['wifi_rssi_dbm'])
    
    if len(goals) > 1:
        print(f"\n   每航点平均信号:")
        for gid in sorted(goals.keys()):
            vals = goals[gid]
            g_avg = sum(vals) / len(vals)
            g_min = min(vals)
            print(f"   • Goal {gid:>3}: 平均 {g_avg:.1f}dBm, 最弱 {g_min:.0f}dBm")


def _print_per_goal_stats(data: list):
    """打印每个航点的详细统计信息"""
    goals = {}
    for d in data:
        gid = d.get('goal_id')
        if not isinstance(gid, (int, float)):
            continue
        gid = int(gid)
        if gid not in goals:
            goals[gid] = []
        goals[gid].append(d)
    
    if not goals:
        return
    
    has_wifi = 'wifi_rssi_dbm' in data[0]
    
    print(f"\n{'='*60}")
    print("📋 每航点详细统计")
    print("=" * 60)
    header = (f"   {'GoalID':>6} {'时长(s)':>8} {'最近距(m)':>9} {'均CTE(m)':>9} "
              f"{'航向误差°(直)':>10} {'均速(m/s)':>9} {'模式':>8}")
    if has_wifi:
        header += f" {'信号(dBm)':>10}"
    print(header)
    
    for gid in sorted(goals.keys()):
        gdata = goals[gid]
        t0 = gdata[0]['timestamp']
        t1 = gdata[-1]['timestamp']
        dur = t1 - t0
        
        dists = [d.get('distance_to_goal', 999) for d in gdata
                 if isinstance(d.get('distance_to_goal'), (int, float))]
        min_dist = min(dists) if dists else float('nan')
        
        g_guided = [d for d in gdata if _is_active_mode(d.get('flight_mode'))]
        
        ctes = [abs(d.get('cross_track_error', 0)) for d in g_guided
                if isinstance(d.get('cross_track_error'), (int, float))]
        avg_cte = sum(ctes) / len(ctes) if ctes else float('nan')
        
        hes = [abs(d.get('heading_error_deg', 0)) for d in g_guided
               if isinstance(d.get('heading_error_deg'), (int, float))]
        hes_straight = [h for h in hes if h < 45.0]
        avg_he = sum(hes_straight) / len(hes_straight) if hes_straight else (sum(hes) / len(hes) if hes else float('nan'))
        
        spds = [d.get('velocity_speed', 0) for d in g_guided
                if isinstance(d.get('velocity_speed'), (int, float))]
        avg_spd = sum(spds) / len(spds) if spds else float('nan')
        
        guided_pct = len(g_guided) / len(gdata) * 100 if gdata else 0
        mode_str = f"G{guided_pct:.0f}%"
        
        line = (f"   {gid:>6} {dur:>8.1f} {min_dist:>9.3f} {avg_cte:>9.4f} "
                f"{avg_he:>10.1f} {avg_spd:>9.3f} {mode_str:>8}")
        
        if has_wifi:
            wifi_vals = [d.get('wifi_rssi_dbm', -100) for d in gdata
                         if isinstance(d.get('wifi_rssi_dbm'), (int, float)) and d['wifi_rssi_dbm'] > -100]
            if wifi_vals:
                avg_wifi = sum(wifi_vals) / len(wifi_vals)
                line += f" {avg_wifi:>10.1f}"
            else:
                line += f" {'N/A':>10}"
        
        print(line)


def _count_significant_sign_flips(values: list[float], min_abs: float = 0.05) -> int:
    return sum(
        1
        for i in range(1, len(values))
        if values[i - 1] * values[i] < 0.0 and abs(values[i - 1]) > min_abs and abs(values[i]) > min_abs
    )


def _print_quality_score(data: list, header_info: dict = None):
    """打印质量评分总结 (v21: 异构机体尺度自适应 + RL 评分分量)"""
    guided_data = [d for d in data if _is_active_mode(d.get('flight_mode'))]
    if not guided_data:
        return
    prof_q = _get_airframe(
        (header_info or {}).get('vehicle_type', 'usv_diff'),
        (header_info or {}).get('platform_mode', '2d'),
    )
    bscale = max(1.0, float(prof_q.get('body_scale', 1.0)))
    cruise_v = max(0.3, float(prof_q.get('cruise_v', 0.5)))
    
    print(f"\n{'='*60}")
    print(f"⭐ 质量评分总结 [{prof_q['icon']} {prof_q['label']} · 机体尺度 {bscale:.1f}x]")
    print("=" * 60)
    
    # CTE 评分 (按机体长度自适应缩放)
    ctes = [abs(d.get('cross_track_error', 0)) for d in guided_data
            if isinstance(d.get('cross_track_error'), (int, float))]
    avg_cte = sum(ctes) / len(ctes) if ctes else 999
    max_cte = max(ctes) if ctes else 999
    cte_rms = math.sqrt(sum(x*x for x in ctes) / len(ctes)) if ctes else 999
    norm_cte = avg_cte / bscale
    cte_grade = "优秀" if norm_cte < 0.25 else "良好" if norm_cte < 0.6 else "一般" if norm_cte < 1.2 else "较差"
    
    # 航向误差评分 (仅直线段, 与控制器 45° 动态路径阈值一致)
    TURNING_THRESHOLD_DEG = 45.0
    hes_all = [abs(d.get('heading_error_deg', 0)) for d in guided_data
               if isinstance(d.get('heading_error_deg'), (int, float))]
    hes = [h for h in hes_all if h < TURNING_THRESHOLD_DEG]  # 只用直线段评分
    avg_he = sum(hes) / len(hes) if hes else 999
    he_grade = "优秀" if avg_he < 8 else "良好" if avg_he < 15 else "一般" if avg_he < 25 else "较差"
    straight_pct = len(hes) / len(hes_all) * 100 if hes_all else 0
    
    # MPC 性能评分 (纯 RL 模式无 MPC 耗时则默认满分)
    solve_times = [d.get('mpc_solve_time_ms', 0) for d in data
                   if isinstance(d.get('mpc_solve_time_ms'), (int, float)) and d.get('mpc_solve_time_ms', 0) > 0]
    avg_mpc = sum(solve_times) / len(solve_times) if solve_times else 0.0
    mpc_grade = "纯RL直控" if not solve_times else ("优秀" if avg_mpc < 15 else "正常" if avg_mpc < 30 else "偏高" if avg_mpc < 50 else "过高")
    
    # 速度评分
    guided_speeds = [d['velocity_speed'] for d in guided_data
                     if isinstance(d.get('velocity_speed'), (int, float))]
    avg_speed = sum(guided_speeds) / len(guided_speeds) if guided_speeds else 0
    
    print(f"   横向跟踪 (CTE):   均值={avg_cte:.3f}m  最大={max_cte:.3f}m  RMSE={cte_rms:.3f}m → 【{cte_grade}】")
    print(f"   航向误差(直线段):  均值={avg_he:.1f}° (直线占比{straight_pct:.0f}%) → 【{he_grade}】")
    print(f"   控制求解耗时:      {mpc_grade if not solve_times else f'均值={avg_mpc:.1f}ms → 【{mpc_grade}】'}")
    print(f"   有效控制均速:      {avg_speed:.3f} m/s (标称 {cruise_v:.2f} m/s)")
    
    # v19: RL 行为质量评分
    rl_metrics = _compute_rl_metrics(data)
    has_rl = rl_metrics.get('available', False)
    score_rl = 100.0  # 无 RL 时默认满分（不影响总分）
    rl_weight = 0.0
    if has_rl:
        rl_weight = 0.15  # RL 占 15% 权重
        sat_pct = rl_metrics.get('omega_sat_abs_pct', 0)
        bb_rate = rl_metrics.get('bang_bang_rate_hz', 0)
        mean_curv = rl_metrics.get('mean_curvature', 0)
        score_sat = max(0.0, 100.0 - sat_pct * 2.0)
        score_bb = max(0.0, 100.0 - bb_rate * 200.0)
        score_curv = max(0.0, 100.0 - mean_curv * 50.0 * min(1.0, bscale * 0.3))
        score_rl = score_sat * 0.4 + score_bb * 0.4 + score_curv * 0.2
        rl_grade = "优秀" if score_rl >= 80 else "良好" if score_rl >= 60 else "一般" if score_rl >= 40 else "较差"
        print(f"   RL行为质量:        饱和={sat_pct:.0f}% bb={bb_rate:.2f}Hz 曲率={mean_curv:.2f} → 【{rl_grade}】")
    
    score_cte = max(0, 100 - norm_cte * 65.0)
    score_he = max(0, 100 - avg_he * 2.2)
    score_mpc = 100.0 if not solve_times else max(0, 100 - avg_mpc * 1.5)
    score_spd = min(100, avg_speed / (cruise_v * 0.85) * 100)
    
    if has_rl:
        total = (score_cte * 0.30 + score_he * 0.30 + score_mpc * 0.10
                 + score_spd * 0.15 + score_rl * rl_weight)
    else:
        total = score_cte * 0.4 + score_he * 0.4 + score_mpc * 0.1 + score_spd * 0.1
    
    total_grade = "优秀" if total >= 80 else "良好" if total >= 60 else "一般" if total >= 40 else "较差"
    print(f"\n   📊 综合评分: {total:.0f}/100 → 【{total_grade}】")


def _print_nav_mode_stats(data: list):
    """打印导航模式统计 (v14+)"""
    if 'nav_mode' not in data[0]:
        return
    
    mode_names = {0: 'async(异步)', 1: 'sync(同步)', 2: 'rotate(旋转)', 3: 'terminal(末端)'}
    modes = {}
    for d in data:
        m = d.get('nav_mode')
        if isinstance(m, (int, float)):
            m = int(m)
            modes[m] = modes.get(m, 0) + 1
    
    if not modes or (len(modes) == 1 and 0 in modes):
        return  # 全部是 async(0)，不用特意显示
    
    total = len(data)
    print(f"\n{'='*60}")
    print("🔄 导航模式统计 (v14)")
    print("=" * 60)
    for m in sorted(modes.keys()):
        name = mode_names.get(m, f'unknown({m})')
        count = modes[m]
        print(f"   {name}: {count} ({count/total*100:.1f}%)")

    # 同步模式等待时间分析
    if 1 in modes:
        # 找同步模式的航点段，估算等待时间（HOLD期间的时长）
        sync_goals = {}
        for d in data:
            nm = d.get('nav_mode', 0)
            if not isinstance(nm, (int, float)):
                continue
            if int(nm) == 1 and isinstance(d.get('goal_id'), (int, float)):
                gid = int(d['goal_id'])
                if gid not in sync_goals:
                    sync_goals[gid] = []
                sync_goals[gid].append(d)

        if sync_goals:
            print(f"\n   同步航点详情:")
            for gid in sorted(sync_goals.keys()):
                gdata = sync_goals[gid]
                hold_time = sum(1 for d in gdata if d.get('flight_mode') == 'HOLD') * 0.1
                total_time = gdata[-1]['timestamp'] - gdata[0]['timestamp'] if len(gdata) > 1 else 0
                print(f"   - Goal {gid}: 总时长={total_time:.1f}s, HOLD等待={hold_time:.1f}s")


def _print_encounter_stats(data: list):
    """打印 RL encounter type 分布统计 (v20+)"""
    if 'rl_encounter_type_index' not in data[0]:
        return

    enc_values = [int(d['rl_encounter_type_index']) for d in data
                  if isinstance(d.get('rl_encounter_type_index'), (int, float))]
    if not enc_values:
        return

    total = len(enc_values)
    counter = Counter(enc_values)

    print(f"\n{'='*60}")
    print("🔍 RL Encounter Type 统计 (v20)")
    print("=" * 60)

    for etype in sorted(counter.keys()):
        name = ENCOUNTER_TYPE_NAMES.get(etype, f'unknown({etype})')
        count = counter[etype]
        print(f"   {name:>12}: {count:>6} ({count/total*100:>5.1f}%)")

    # 有效 encounter (非 unset) 的占比
    active_enc = sum(c for e, c in counter.items() if e >= 0)
    print(f"\n   有效 encounter: {active_enc}/{total} ({active_enc/total*100:.1f}%)")

    # 类型切换次数
    transitions = 0
    for i in range(1, len(enc_values)):
        if enc_values[i] != enc_values[i - 1]:
            transitions += 1
    duration_s = data[-1]['timestamp'] - data[0]['timestamp'] if len(data) > 1 else 1.0
    print(f"   类型切换次数: {transitions} ({transitions/duration_s:.2f}/s)")

    # 每个 encounter type 的持续时间段统计
    if active_enc > 0:
        print(f"\n   各类型连续段统计:")
        for etype in sorted(counter.keys()):
            if etype < 0:
                continue
            name = ENCOUNTER_TYPE_NAMES.get(etype, f'unknown({etype})')
            # 统计连续段
            segments = []
            seg_start = None
            for i, ev in enumerate(enc_values):
                if ev == etype:
                    if seg_start is None:
                        seg_start = i
                else:
                    if seg_start is not None:
                        seg_len = i - seg_start
                        seg_dur = data[i]['timestamp'] - data[seg_start]['timestamp'] if i < len(data) else 0
                        segments.append(seg_dur)
                        seg_start = None
            if seg_start is not None:
                seg_dur = data[-1]['timestamp'] - data[seg_start]['timestamp']
                segments.append(seg_dur)
            if segments:
                avg_dur = sum(segments) / len(segments)
                max_dur = max(segments)
                print(f"   {name:>12}: {len(segments)} 段, 平均={avg_dur:.1f}s, 最长={max_dur:.1f}s")

    # 每个 goal 对应的主要 encounter type
    goals_enc = {}
    for d in data:
        gid = d.get('goal_id')
        enc = d.get('rl_encounter_type_index')
        if isinstance(gid, (int, float)) and isinstance(enc, (int, float)):
            gid = int(gid)
            enc = int(enc)
            if gid not in goals_enc:
                goals_enc[gid] = Counter()
            goals_enc[gid][enc] += 1

    if len(goals_enc) > 1:
        print(f"\n   每航点主要 encounter type:")
        for gid in sorted(goals_enc.keys()):
            gc = goals_enc[gid]
            # 找出非 unset 的最常见类型
            active_types = {e: c for e, c in gc.items() if e >= 0}
            if active_types:
                dominant = max(active_types, key=active_types.get)
                dominant_name = ENCOUNTER_TYPE_NAMES.get(dominant, '?')
                dominant_pct = active_types[dominant] / sum(gc.values()) * 100
                print(f"   Goal {gid:>3}: {dominant_name} ({dominant_pct:.0f}%)")
            else:
                print(f"   Goal {gid:>3}: unset (100%)")


def _parse_nav_events(data: list) -> list:
    """从 nav_event 列解析航点事件列表。

    返回: [(timestamp_offset, event_type, goal_id, message, data_index), ...]
    event_type: 'arrived' | 'passed'
    """
    events = []
    t0 = data[0]['timestamp'] if data else 0
    for i, d in enumerate(data):
        raw = d.get('nav_event')
        if not raw or not isinstance(raw, str) or not raw.strip():
            continue
        raw = raw.strip()
        parts = raw.split(':', 2)
        if len(parts) < 2:
            continue
        event_type = parts[0]  # arrived / passed
        goal_id = parts[1]
        message = parts[2] if len(parts) > 2 else ''
        events.append((d['timestamp'] - t0, event_type, goal_id, message, i))
    return events


def _print_nav_event_stats(data: list):
    """打印 nav_event 航点事件统计 (v15+)"""
    if 'nav_event' not in data[0]:
        return

    events = _parse_nav_events(data)
    if not events:
        return

    arrived = [e for e in events if e[1] == 'arrived']
    passed = [e for e in events if e[1] == 'passed']

    print(f"\n{'='*60}")
    print("📍 航点事件统计 (nav_event)")
    print("=" * 60)
    print(f"   总事件数: {len(events)} (arrived={len(arrived)}, passed={len(passed)})")

    if events:
        print(f"\n   事件时间线:")
        for t_off, etype, gid, msg, _ in events:
            icon = '🏁' if etype == 'arrived' else '➡️'
            msg_str = f' [{msg}]' if msg else ''
            print(f"   {icon} t={t_off:>7.1f}s  {etype:>8}  Goal {gid}{msg_str}")

    # 相邻 arrived 事件间隔（每航段用时）
    if len(arrived) >= 2:
        print(f"\n   航段用时 (arrived → arrived):")
        for i in range(1, len(arrived)):
            dt = arrived[i][0] - arrived[i - 1][0]
            print(f"   Goal {arrived[i-1][2]} → {arrived[i][2]}: {dt:.1f}s")


def _add_reading_guide(fig, text: str, bottom: float = 0.10):
    """在图表底部添加阅读指南说明框"""
    fig.subplots_adjust(bottom=bottom)
    fig.text(
        0.5, 0.005, text,
        ha='center', va='bottom', fontsize=7.5,
        color='#444444', linespacing=1.6,
        bbox=dict(boxstyle='round,pad=0.5', facecolor='#FFFDE7',
                  alpha=0.95, edgecolor='#E0E0E0'),
    )


def plot_neighbor_distances(data: list, output_path: Path, header_info: dict = None):
    """绘制邻居USV距离变化图 — 展示本USV与各邻居的距离随时间变化"""
    if not HAS_MATPLOTLIB:
        return
    
    if 'neighbor_1_id' not in data[0]:
        return
    
    usv_id = header_info.get('usv_id', 'unknown') if header_info else 'unknown'
    
    # 收集每个邻居的距离时间序列
    neighbor_distances = {}  # {usv_id: [(t, dist), ...]}
    t0 = data[0]['timestamp']
    
    for d in data:
        t = d['timestamp'] - t0
        px, py = d['pose_x'], d['pose_y']
        for slot in range(1, 6):
            nid = d.get(f'neighbor_{slot}_id')
            if not nid or (isinstance(nid, str) and not nid.strip()):
                continue
            if isinstance(nid, (int, float)) and nid == 0:
                continue
            nx = d.get(f'neighbor_{slot}_x', 0)
            ny = d.get(f'neighbor_{slot}_y', 0)
            if isinstance(nx, (int, float)) and isinstance(ny, (int, float)):
                dist = math.sqrt((px - nx) ** 2 + (py - ny) ** 2)
                neighbor_distances.setdefault(nid, []).append((t, dist))
    
    if not neighbor_distances:
        return
    
    colors = ['#E91E63', '#9C27B0', '#00BCD4', '#FF9800', '#4CAF50']
    
    fig, ax = plt.subplots(figsize=(14, 5))
    
    for idx, (nid, pts) in enumerate(sorted(neighbor_distances.items())):
        ts = [p[0] for p in pts]
        ds = [p[1] for p in pts]
        ax.plot(ts, ds, color=colors[idx % len(colors)], linewidth=1.0,
                alpha=0.8, label=f'{nid}')
    
    # 安全距离线
    ax.axhline(y=3.0, color='red', linestyle=':', alpha=0.5, label='安全距离 3m')
    
    ax.set_xlabel('时间 (s)')
    ax.set_ylabel('距离 (m)')
    ax.set_title(f'邻居USV距离变化 - {usv_id}')
    ax.legend(loc='upper right', fontsize=9)
    ax.grid(True, alpha=0.3)
    ax.set_ylim(bottom=0)
    
    _add_reading_guide(fig,
        '【阅读指南】各彩色曲线表示本USV与不同邻居USV的距离随时间变化。\n'
        '红色虚线=3m安全距离。曲线持续低于安全线表示存在碰撞风险。', bottom=0.08)
    plt.savefig(output_path / 'neighbor_distances.png', dpi=150)
    plt.close()
    print(f"   📈 邻居距离分析图: {output_path / 'neighbor_distances.png'}")


def plot_wifi_signal(data: list, output_path: Path, header_info: dict = None):
    """绘制 WiFi 信号强度分析图"""
    if not HAS_MATPLOTLIB:
        return
    
    if 'wifi_rssi_dbm' not in data[0]:
        return
    
    # 检查是否有有效 WiFi 数据
    wifi_valid = [d for d in data if isinstance(d.get('wifi_rssi_dbm'), (int, float)) and d['wifi_rssi_dbm'] > -100]
    if not wifi_valid:
        return
    
    usv_id = header_info.get('usv_id', 'unknown') if header_info else 'unknown'
    t = [d['timestamp'] - data[0]['timestamp'] for d in data]
    t0 = data[0]['timestamp']
    
    fig, axes = plt.subplots(3, 1, figsize=(14, 12), sharex=False)
    fig.suptitle(f'WiFi Signal Analysis - {usv_id}', fontsize=14, fontweight='bold')
    
    # ─── 1. WiFi RSSI 时序图 + 模式背景 ───
    ax = axes[0]
    # 模式着色背景
    i = 0
    while i < len(data):
        mode = data[i].get('flight_mode', '')
        j = i
        while j < len(data) and data[j].get('flight_mode', '') == mode:
            j += 1
        if mode == 'HOLD':
            ax.axvspan(t[i], t[min(j-1, len(t)-1)], alpha=0.08, color='red')
        i = j
    
    rssi = [d.get('wifi_rssi_dbm', -100) for d in data]
    rssi_plot = [r if r > -100 else float('nan') for r in rssi]
    ax.plot(t, rssi_plot, 'b-', linewidth=1.0, alpha=0.8, label='WiFi RSSI')
    
    # 信号质量参考线
    ax.axhline(y=-50, color='green', linestyle='--', linewidth=0.8, alpha=0.6, label='优秀 (-50dBm)')
    ax.axhline(y=-60, color='#FFC107', linestyle='--', linewidth=0.8, alpha=0.6, label='良好 (-60dBm)')
    ax.axhline(y=-70, color='orange', linestyle='--', linewidth=0.8, alpha=0.6, label='一般 (-70dBm)')
    ax.axhline(y=-80, color='red', linestyle='--', linewidth=0.8, alpha=0.6, label='较弱 (-80dBm)')
    
    # 标注目标点切换时刻
    prev_gid = None
    for idx, d in enumerate(data):
        gid = d.get('goal_id')
        if isinstance(gid, (int, float)) and gid != prev_gid and prev_gid is not None:
            ax.axvline(x=t[idx], color='gray', linestyle=':', linewidth=0.8, alpha=0.5)
            ax.text(t[idx], ax.get_ylim()[1], f'G{int(gid)}', fontsize=7, ha='left', va='top', color='gray')
        prev_gid = gid
    
    ax.set_ylabel('RSSI (dBm)')
    ax.set_xlabel('Time (s)')
    ax.set_title('WiFi Signal Strength Over Time')
    ax.legend(loc='lower left', fontsize=7, ncol=2)
    ax.grid(True, alpha=0.3)
    
    # ─── 2. WiFi RSSI 分布直方图 ───
    ax = axes[1]
    valid_rssi = [r for r in rssi if r > -100]
    if valid_rssi:
        n, bins, patches_hist = ax.hist(valid_rssi, bins=30, color='#42A5F5', alpha=0.7, edgecolor='white')
        # 按信号质量着色
        for patch, left_edge in zip(patches_hist, bins[:-1]):
            if left_edge >= -50:
                patch.set_facecolor('#4CAF50')  # 绿色-优秀
            elif left_edge >= -60:
                patch.set_facecolor('#8BC34A')  # 浅绿-良好
            elif left_edge >= -70:
                patch.set_facecolor('#FFC107')  # 黄色-一般
            else:
                patch.set_facecolor('#F44336')  # 红色-较弱
        
        avg_rssi = sum(valid_rssi) / len(valid_rssi)
        ax.axvline(x=avg_rssi, color='blue', linestyle='-', linewidth=2, label=f'均值 {avg_rssi:.1f}dBm')
    
    ax.set_xlabel('RSSI (dBm)')
    ax.set_ylabel('Count')
    ax.set_title('WiFi Signal Distribution')
    ax.legend(fontsize=8)
    ax.grid(True, alpha=0.3)
    
    # ─── 3. 每航点 WiFi 信号柱状图 ───
    ax = axes[2]
    goals = {}
    for d in data:
        gid = d.get('goal_id')
        if isinstance(gid, (int, float)) and isinstance(d.get('wifi_rssi_dbm'), (int, float)) and d['wifi_rssi_dbm'] > -100:
            gid = int(gid)
            if gid not in goals:
                goals[gid] = []
            goals[gid].append(d['wifi_rssi_dbm'])
    
    if len(goals) >= 2:
        gids = sorted(goals.keys())
        avg_rssis = [sum(goals[g]) / len(goals[g]) for g in gids]
        min_rssis = [min(goals[g]) for g in gids]
        max_rssis = [max(goals[g]) for g in gids]
        
        x_pos = range(len(gids))
        labels = [f'G{g}' for g in gids]
        
        # 绘制柱状图 + 误差线
        errors_low = [avg - mn for avg, mn in zip(avg_rssis, min_rssis)]
        errors_high = [mx - avg for avg, mx in zip(avg_rssis, max_rssis)]
        bars = ax.bar(x_pos, avg_rssis, color='#42A5F5', alpha=0.8,
                      yerr=[errors_low, errors_high], capsize=4, error_kw={'linewidth': 1})
        
        # 按信号质量着色
        for bar, v in zip(bars, avg_rssis):
            if v >= -50:
                bar.set_facecolor('#4CAF50')
            elif v >= -60:
                bar.set_facecolor('#8BC34A')
            elif v >= -70:
                bar.set_facecolor('#FFC107')
            else:
                bar.set_facecolor('#F44336')
        
        ax.axhline(y=-50, color='green', linestyle='--', linewidth=0.8, alpha=0.5)
        ax.axhline(y=-70, color='orange', linestyle='--', linewidth=0.8, alpha=0.5)
        ax.set_xticks(x_pos)
        ax.set_xticklabels(labels, rotation=45, fontsize=8)
        ax.set_ylabel('RSSI (dBm)')
        ax.set_xlabel('Goal ID')
        ax.set_title('WiFi Signal per Waypoint (mean ± min/max)')
        ax.grid(True, alpha=0.3, axis='y')
    else:
        ax.text(0.5, 0.5, 'Single waypoint - no per-goal comparison',
                transform=ax.transAxes, ha='center', va='center', fontsize=12, color='gray')
        ax.axis('off')
    
    _add_reading_guide(fig,
        '【阅读指南】上图: 蓝线=WiFi信号强度(RSSI)随时间变化，绿线≥-50dBm优秀，黄≥-60良好，橙≥-70一般，红<-80较弱。\n'
        '中图: 信号分布直方图，绿色占比越高信号越好，蓝罄1线=均值。\n'
        '下图: 每航点WiFi均值±极值，黄/红柱体的航点可能存在信号盲区。')
    plt.savefig(output_path / 'wifi_signal.png', dpi=150)
    plt.close()
    print(f"   📈 WiFi 信号图: {output_path / 'wifi_signal.png'}")


def plot_errors(data: list, output_path: Path):
    """绘制误差相关曲线"""
    if not HAS_MATPLOTLIB:
        return

    fig, axes = plt.subplots(3, 1, figsize=(12, 9), sharex=True)
    t = [d['timestamp'] - data[0]['timestamp'] for d in data]

    ax = axes[0]
    _num_keys = ('pose_x', 'pose_y', 'target_x', 'target_y')
    if all(k in data[0] for k in _num_keys):
        dist = [math.hypot(d['target_x'] - d['pose_x'], d['target_y'] - d['pose_y'])
                if all(isinstance(d.get(k), (int, float)) for k in _num_keys)
                else 0.0 for d in data]
    else:
        dist = [d.get('distance_to_goal', 0) for d in data]
    ax.plot(t, dist, 'purple', label='Distance to Goal')
    # 到达阈值（默认 1.5m，请与 usv_params.yaml 保持一致）
    ax.axhline(y=1.5, color='r', linestyle='--', label='Arrival Threshold (1.5m)')
    ax.set_ylabel('Distance (m)')
    ax.set_title('Errors')
    ax.legend(loc='upper right')
    ax.grid(True, alpha=0.3)

    ax = axes[1]
    he = [d.get('heading_error_deg', 0) for d in data]
    ax.plot(t, he, 'b-', label='Heading Error (deg)', alpha=0.9)
    # 标注转弯段区域 (|heading_error| >= 45°)
    TURNING_THRESHOLD_DEG = 45.0
    i = 0
    labeled_turning = False
    while i < len(he):
        if abs(he[i]) >= TURNING_THRESHOLD_DEG:
            j = i
            while j < len(he) and abs(he[j]) >= TURNING_THRESHOLD_DEG:
                j += 1
            lbl = 'Turning (≥45°)' if not labeled_turning else ''
            ax.axvspan(t[i], t[min(j-1, len(t)-1)], alpha=0.15, color='red', label=lbl)
            labeled_turning = True
            i = j
        else:
            i += 1
    ax.axhline(y=0, color='k', linewidth=0.5)
    ax.set_ylabel('deg')
    ax.legend(loc='upper right', fontsize=7)
    ax.grid(True, alpha=0.3)

    ax = axes[2]
    cte = [d.get('cross_track_error', 0) for d in data]
    ax.plot(t, cte, 'g-', label='Cross Track Error (m)')
    ax.axhline(y=0, color='k', linewidth=0.5)
    ax.set_ylabel('m')
    ax.set_xlabel('Time (s)')
    ax.legend(loc='upper right')
    ax.grid(True, alpha=0.3)

    _add_reading_guide(fig,
        '【阅读指南】上图: 紫线=到目标距离，降至红虚线(1.5m)以下表示到达航点。\n'
        '中图: 蓝线=航向误差(度)，红色背景=转弯段(≥45°, 仅供参考)，白色区域=直线跟踪段。\n'
        '下图: 绿线=横向偏差 CTE(m)，接近0表示紧贴航线，偏大说明路径跟踪精度不足。')
    plt.savefig(output_path / 'errors.png', dpi=150)
    plt.close()
    print(f"   📈 误差图: {output_path / 'errors.png'}")


def find_yaw_offset(data: list) -> float:
    """查找稳定的航向偏移"""
    # 只取速度足够大的数据点
    valid_diffs = []
    for d in data:
        if isinstance(d.get('velocity_speed'), (int, float)) and d['velocity_speed'] > 0.15:
            if isinstance(d.get('yaw_diff_deg'), (int, float)):
                valid_diffs.append(d['yaw_diff_deg'])
    
    if not valid_diffs:
        return 0.0
    
    # 简单统计
    avg = sum(valid_diffs) / len(valid_diffs)
    
    # 计算标准差
    variance = sum((x - avg) ** 2 for x in valid_diffs) / len(valid_diffs)
    std_dev = math.sqrt(variance)
    
    print(f"\n🔍 航向偏移分析:")
    print(f"   样本数: {len(valid_diffs)}")
    print(f"   平均偏移: {avg:.1f}°")
    print(f"   标准差: {std_dev:.1f}°")
    
    if std_dev < 20:
        print(f"   ✅ 偏移较稳定，可以考虑补偿 {avg:.0f}°")
    else:
        print(f"   ⚠️  偏移波动较大，可能坐标系已对齐")
    
    return avg


class TeeStdout:
    """将 stdout 同时写入多个流"""

    def __init__(self, *streams):
        self._streams = streams

    def write(self, text: str) -> int:
        for stream in self._streams:
            stream.write(text)
        return len(text)

    def flush(self) -> None:
        for stream in self._streams:
            stream.flush()


def analyze_log_file(log_file: Path, batch_mode: bool = False) -> bool:
    if not log_file.exists():
        print(f"❌ 文件不存在: {log_file}")
        return False

    # .csv.gz / .jsonl.gz 文件的 stem 需要再去掉一层扩展名
    stem = log_file.stem
    if stem.endswith('.csv'):
        stem = stem[:-4]
    elif stem.endswith('.jsonl'):
        stem = stem[:-6]
    output_path = log_file.parent / stem
    output_path.mkdir(parents=True, exist_ok=True)

    report_path = output_path / 'analysis_report.txt'
    report_buffer = io.StringIO()
    report_buffer.write("USV nav log analysis report\n")
    report_buffer.write(f"Log file: {log_file}\n")
    report_buffer.write(f"Generated: {datetime.now().strftime('%Y-%m-%d %H:%M:%S')}\n")
    report_buffer.write(f"Output dir: {output_path}\n")
    report_buffer.write("\n")

    print(f"\n📖 加载日志: {log_file}")
    _rl_metrics_cache.clear()
    data, header_info = load_csv(str(log_file))
    print(f"   记录数: {len(data)}")
    report_buffer.write(f"Records: {len(data)}\n\n")

    if len(data) < 10:
        print("⚠️  数据量太少，无法分析")
        if batch_mode:
            report_buffer.write("Data too small, analysis skipped.\n")
            report_path.write_text(report_buffer.getvalue(), encoding='utf-8')
            print(f"   📝 说明文件: {report_path}")
            return False
        return False

    with contextlib.redirect_stdout(TeeStdout(sys.stdout, report_buffer)):
        analyze_statistics(data, header_info)
        find_yaw_offset(data)

        if HAS_MATPLOTLIB:
            print("\n📊 生成图表...")
            plot_trajectory(data, output_path, header_info)
            plot_velocity(data, output_path, header_info)
            plot_heading_comparison(data, output_path)
            plot_control_commands(data, output_path, header_info)
            plot_rl_analysis(data, output_path, header_info)
            plot_mpc_debug(data, output_path)
            plot_errors(data, output_path)
            plot_v6_adaptive_tau(data, output_path, header_info)
            plot_v8_ampc(data, output_path, header_info)
            plot_neighbor_distances(data, output_path, header_info)
            plot_wifi_signal(data, output_path, header_info)
            plot_altitude_3d(data, output_path, header_info)
            plot_dashboard(data, output_path, header_info)
            plot_per_goal_stats(data, output_path, header_info)
            print(f"\n✅ 图表已保存到: {output_path}")

    report_path.write_text(report_buffer.getvalue(), encoding='utf-8')
    print(f"   📝 说明文件: {report_path}")

    # 提取 HTML 报告数据 (单文件模式下直接生成, 多文件模式下由 main 统一生成)
    report_data = None
    if HAS_HTML_REPORT:
        try:
            report_data = extract_report_data(data, header_info)
            report_data['csv_name'] = log_file.name
            if not batch_mode:
                # 单文件模式: 直接生成独立 HTML 报告
                _cli_lang = 'en' if ('--lang' in sys.argv and sys.argv[sys.argv.index('--lang') + 1].lower().startswith('en')) else 'zh'
                html_path = generate_html_report(report_data, output_path, csv_name=log_file.name, lang=_cli_lang)
                print(f"   🌐 HTML报告: {html_path}")
                print(f"   💡 浏览器打开: file://{html_path.resolve()}")
        except Exception as e:
            print(f"   ⚠️  HTML报告数据提取失败: {e}")
            report_data = None

    return True, report_data


def plot_trajectory(data: list, output_path: Path, header_info: dict = None):
    """绘制轨迹图 - 含模式着色和方向箭头"""
    fig, ax = plt.subplots(figsize=(10, 10))
    
    usv_id = header_info.get('usv_id', 'unknown') if header_info else 'unknown'
    task_name = header_info.get('task_name', '') if header_info else ''
    title_suffix = f' - {usv_id}'
    if task_name:
        title_suffix += f' [{task_name}]'
    
    x_all = [d['pose_x'] for d in data]
    y_all = [d['pose_y'] for d in data]
    
    # 按飞行模式分段着色绘制
    i = 0
    while i < len(data):
        mode = data[i].get('flight_mode', '')
        is_act = _is_active_mode(mode)
        color = '#2196F3' if is_act else '#9E9E9E'
        alpha = 0.9 if is_act else 0.4
        lw = 1.5 if is_act else 1.0
        j = i
        while j < len(data) and data[j].get('flight_mode', '') == mode:
            j += 1
        end = min(j + 1, len(data))
        seg_x = [d['pose_x'] for d in data[i:end]]
        seg_y = [d['pose_y'] for d in data[i:end]]
        ax.plot(seg_x, seg_y, color=color, linewidth=lw, alpha=alpha)
        i = j
    
    # 起终点
    ax.scatter(x_all[0], y_all[0], c='green', s=150, marker='o', label='Start', zorder=5, edgecolors='black')
    ax.scatter(x_all[-1], y_all[-1], c='red', s=150, marker='s', label='End', zorder=5, edgecolors='black')
    
    # 方向箭头 (有效控制模式下每隔一定距离画一个)
    arrow_step = max(1, len(data) // 20)
    for idx in range(0, len(data) - 1, arrow_step):
        d = data[idx]
        spd = d.get('velocity_speed', 0)
        if not _is_active_mode(d.get('flight_mode')) or not isinstance(spd, (int, float)) or spd < 0.05:
            continue
        yaw_rad = math.radians(d.get('pose_yaw_deg', 0))
        dx = math.cos(yaw_rad) * 0.3
        dy = math.sin(yaw_rad) * 0.3
        ax.annotate('', xy=(d['pose_x'] + dx, d['pose_y'] + dy),
                    xytext=(d['pose_x'], d['pose_y']),
                    arrowprops=dict(arrowstyle='->', color='#1565C0', lw=1.5))
    
    # 目标点
    targets = []
    for d in data:
        if isinstance(d.get('goal_id'), (int, float)) and d['goal_id'] > 0:
            target = (d['target_x'], d['target_y'], int(d['goal_id']))
            if target not in targets:
                targets.append(target)
    
    for tx, ty, gid in targets:
        ax.scatter(tx, ty, c='orange', s=200, marker='*', zorder=4, edgecolors='darkorange')
        ax.annotate(f'G{gid}', (tx, ty), textcoords='offset points',
                   xytext=(5, 5), fontsize=9, fontweight='bold', color='darkorange')
    
    # 图例
    legend_elements = [
        Line2D([0], [0], color='#2196F3', lw=2, label='GUIDED'),
        Line2D([0], [0], color='#9E9E9E', lw=1, alpha=0.5, label='HOLD'),
        Line2D([0], [0], marker='o', color='w', markerfacecolor='green', markersize=10, label='Start'),
        Line2D([0], [0], marker='s', color='w', markerfacecolor='red', markersize=10, label='End'),
        Line2D([0], [0], marker='*', color='w', markerfacecolor='orange', markersize=12, label='Goal'),
    ]
    # v16: 绘制邻居USV轨迹 (虚线，不同颜色)
    neighbor_colors = ['#E91E63', '#9C27B0', '#00BCD4', '#FF9800', '#4CAF50']
    neighbor_ids_plotted = set()
    for slot in range(1, 6):
        id_key = f'neighbor_{slot}_id'
        x_key = f'neighbor_{slot}_x'
        y_key = f'neighbor_{slot}_y'
        if id_key not in data[0] or x_key not in data[0]:
            continue
        # 按邻居ID分组绘制
        segments = {}  # {usv_id: [(x, y), ...]}
        for d in data:
            nid = d.get(id_key)
            if isinstance(nid, str) and nid.startswith('usv_'):
                pass
            elif isinstance(nid, (int, float)) and nid == 0:
                continue
            else:
                if not nid or (isinstance(nid, str) and not nid.strip()):
                    continue
            nx = d.get(x_key, 0)
            ny = d.get(y_key, 0)
            if isinstance(nx, (int, float)) and isinstance(ny, (int, float)):
                if abs(nx) > 0.01 or abs(ny) > 0.01:
                    segments.setdefault(nid, []).append((nx, ny))
        for nid, pts in segments.items():
            if nid in neighbor_ids_plotted or len(pts) < 5:
                continue
            neighbor_ids_plotted.add(nid)
            color_idx = len(neighbor_ids_plotted) - 1
            color = neighbor_colors[color_idx % len(neighbor_colors)]
            nx_list = [p[0] for p in pts]
            ny_list = [p[1] for p in pts]
            ax.plot(nx_list, ny_list, color=color, linewidth=1.0, alpha=0.5,
                    linestyle='--', label=f'{nid}')

    # 更新图例以包含邻居
    if neighbor_ids_plotted:
        for nid in sorted(neighbor_ids_plotted):
            color_idx = sorted(neighbor_ids_plotted).index(nid)
            color = neighbor_colors[color_idx % len(neighbor_colors)]
            legend_elements.append(
                Line2D([0], [0], color=color, lw=1.0, linestyle='--',
                       alpha=0.5, label=f'{nid}'))

    # v20: nav_event 航点事件标记
    if 'nav_event' in data[0]:
        events = _parse_nav_events(data)
        for t_off, etype, gid, msg, didx in events:
            if didx >= len(data):
                continue
            ex, ey = data[didx]['pose_x'], data[didx]['pose_y']
            marker = 'D' if etype == 'arrived' else '>'
            mcolor = '#4CAF50' if etype == 'arrived' else '#FF5722'
            ax.scatter(ex, ey, c=mcolor, s=80, marker=marker, zorder=6,
                       edgecolors='black', linewidths=0.5)
            ax.annotate(f'{etype[0].upper()}{gid}', (ex, ey),
                        textcoords='offset points', xytext=(4, -8),
                        fontsize=6, color=mcolor, fontweight='bold')
        if events:
            legend_elements.append(
                Line2D([0], [0], marker='D', color='w', markerfacecolor='#4CAF50',
                       markersize=7, label='Arrived'))
            legend_elements.append(
                Line2D([0], [0], marker='>', color='w', markerfacecolor='#FF5722',
                       markersize=7, label='Passed'))

    ax.legend(handles=legend_elements, loc='upper right', fontsize=9)
    
    ax.set_xlabel('X (m)')
    ax.set_ylabel('Y (m)')
    ax.set_title(f'USV Navigation Trajectory{title_suffix}')
    ax.grid(True, alpha=0.3)
    ax.set_aspect('equal')
    
    _add_reading_guide(fig,
        '【阅读指南】蓝色线=自动导航(GUIDED)轨迹，灰色线=悬停等待(HOLD)阶段；\n'
        '绿●=起点，红■=终点，橙★=目标航点(G1,G2...)，蓝色箭头=USV航向方向。\n'
        '虚线=其他USV轨迹（邻居），颜色区分不同USV。\n'
        '理想状态：轨迹平滑且紧贴各目标点连线，弯道处无大幅振荡。', bottom=0.08)
    plt.savefig(output_path / 'trajectory.png', dpi=150)
    plt.close()
    print(f"   📈 轨迹图: {output_path / 'trajectory.png'}")


def plot_velocity(data: list, output_path: Path, header_info: dict = None):
    """绘制速度图 - 含指令对比和模式背景"""
    fig, axes = plt.subplots(3, 1, figsize=(14, 9), sharex=True)
    
    usv_id = header_info.get('usv_id', 'unknown') if header_info else 'unknown'
    t = [d['timestamp'] - data[0]['timestamp'] for d in data]
    
    # 模式着色背景辅助函数
    def _shade_modes(ax):
        i = 0
        while i < len(data):
            mode = data[i].get('flight_mode', '')
            j = i
            while j < len(data) and data[j].get('flight_mode', '') == mode:
                j += 1
            if mode == 'HOLD':
                ax.axvspan(t[i], t[min(j-1, len(t)-1)], alpha=0.08, color='red')
            i = j
    
    # 1. 速度: 实际 vs 指令
    ax = axes[0]
    _shade_modes(ax)
    speed = [d['velocity_speed'] if isinstance(d.get('velocity_speed'), (int, float)) else 0.0 for d in data]
    ax.plot(t, speed, 'b-', label='Actual Speed', linewidth=1.2)
    if 'cmd_vx' in data[0]:
        cmd_vx = [d.get('cmd_vx', 0) for d in data]
        ax.plot(t, cmd_vx, 'r--', label='Cmd Vx', alpha=0.7, linewidth=1.0)
    ax.set_ylabel('Speed (m/s)')
    ax.set_title(f'Velocity Analysis - {usv_id}')
    ax.legend(loc='upper right')
    ax.grid(True, alpha=0.3)
    
    # 2. 速度分量
    ax = axes[1]
    _shade_modes(ax)
    vx = [d['velocity_vx'] for d in data]
    vy = [d['velocity_vy'] for d in data]
    ax.plot(t, vx, 'r-', label='Vx (East)', alpha=0.7)
    ax.plot(t, vy, 'g-', label='Vy (North)', alpha=0.7)
    ax.set_ylabel('Velocity (m/s)')
    ax.legend(loc='upper right')
    ax.grid(True, alpha=0.3)
    
    # 3. 距离目标
    ax = axes[2]
    _shade_modes(ax)
    _num_keys2 = ('pose_x', 'pose_y', 'target_x', 'target_y')
    if all(k in data[0] for k in _num_keys2):
        dist = [math.hypot(d['target_x'] - d['pose_x'], d['target_y'] - d['pose_y'])
                if all(isinstance(d.get(k), (int, float)) for k in _num_keys2)
                else 0.0 for d in data]
    else:
        dist = [d.get('distance_to_goal', 0) if isinstance(d.get('distance_to_goal'), (int, float)) else 0.0 for d in data]
    ax.plot(t, dist, 'purple', label='Distance to Goal')
    ax.axhline(y=1.5, color='r', linestyle='--', label='Arrival Threshold (1.5m)')
    ax.set_ylabel('Distance (m)')
    ax.set_xlabel('Time (s)')
    ax.legend()
    ax.grid(True, alpha=0.3)
    
    _add_reading_guide(fig,
        '【阅读指南】上图: 蓝线=实际速度，红虚线=指令速度，两者越重合说明速度跟踪越准确。\n'
        '中图: 红Vx=东向分量，绿Vy=北向分量，用于分析运动方向。\n'
        '下图: 紫线=到目标距离，降至红虚线(1.5m)以下=已到达。 淡红背景=HOLD悬停模式。')
    plt.savefig(output_path / 'velocity.png', dpi=150)
    plt.close()
    print(f"   📈 速度图: {output_path / 'velocity.png'}")


def plot_heading_comparison(data: list, output_path: Path):
    """绘制航向对比图"""
    fig, axes = plt.subplots(2, 1, figsize=(12, 6), sharex=True)
    
    t = [d['timestamp'] - data[0]['timestamp'] for d in data]
    
    # Heading comparison
    ax = axes[0]
    vel_yaw = [d['velocity_yaw_deg'] for d in data]
    mag_yaw = [d['magnetometer_yaw_deg'] for d in data]
    ax.plot(t, vel_yaw, 'b-', label='Velocity Heading', alpha=0.7)
    ax.plot(t, mag_yaw, 'r-', label='Magnetometer Heading', alpha=0.7)
    ax.set_ylabel('Heading (deg)')
    ax.set_title('Heading Comparison: Velocity vs Magnetometer')
    ax.legend()
    ax.grid(True, alpha=0.3)
    
    # Heading difference
    ax = axes[1]
    yaw_diff = [d['yaw_diff_deg'] if isinstance(d.get('yaw_diff_deg'), (int, float)) else 0.0 for d in data]
    speed = [d['velocity_speed'] if isinstance(d.get('velocity_speed'), (int, float)) else 0.0 for d in data]
    
    # Color by speed
    colors = ['blue' if s > 0.1 else 'gray' for s in speed]
    ax.scatter(t, yaw_diff, c=colors, s=2, alpha=0.5)
    ax.axhline(y=0, color='k', linestyle='-', linewidth=0.5)
    ax.set_ylabel('Heading Diff (deg)')
    ax.set_xlabel('Time (s)')
    ax.set_title('Heading Difference (Blue=Moving, Gray=Low Speed)')
    ax.grid(True, alpha=0.3)
    
    _add_reading_guide(fig,
        '【阅读指南】上图: 蓝线=速度方向推算航向，红线=磁力计航向，运动时两者应一致。\n'
        '下图: 蓝点=运动中的航向差(可信)，灰点=低速时航向差(速度航向不可靠)。\n'
        '差值长期偏离0°说明磁力计可能需要校准。')
    plt.savefig(output_path / 'heading_comparison.png', dpi=150)
    plt.close()
    print(f"   📈 航向对比图: {output_path / 'heading_comparison.png'}")


def plot_control_commands(data: list, output_path: Path, header_info: dict = None):
    """绘制控制指令图 - 含 omega 跟踪对比"""
    usv_id = header_info.get('usv_id', 'unknown') if header_info else 'unknown'
    has_omega = 'omega_actual' in data[0] and 'omega_cmd' in data[0]
    has_rl = _has_rl_logging(data)
    nrows = 4 if has_omega else 3
    fig, axes = plt.subplots(nrows, 1, figsize=(14, 3 * nrows), sharex=True)
    
    t = [d['timestamp'] - data[0]['timestamp'] for d in data]
    
    # Vx command vs actual speed
    ax = axes[0]
    cmd_vx = [d['cmd_vx'] for d in data]
    speed = [d['velocity_speed'] for d in data]
    ax.plot(t, cmd_vx, 'r-', label='Final Cmd Vx' if has_rl else 'Cmd Vx', linewidth=1.2)
    ax.plot(t, speed, 'b-', label='Actual Speed', alpha=0.6, linewidth=1.0)
    if has_rl:
        raw_cmd_vx = [d.get('raw_cmd_vx', 0.0) for d in data]
        rl_delta_vx = [d.get('rl_delta_vx', d.get('cmd_vx', 0.0) - d.get('raw_cmd_vx', 0.0)) for d in data]
        ax.plot(t, raw_cmd_vx, color='#FF9800', linestyle='--', label='Raw Cmd Vx', linewidth=1.0)
        ax.plot(t, rl_delta_vx, color='#00BCD4', linestyle=':', label='RL ΔVx', linewidth=1.0)
    ax.set_ylabel('Vx (m/s)')
    ax.set_title(f'Control Commands - {usv_id}')
    ax.legend(loc='upper right')
    ax.grid(True, alpha=0.3)
    
    # Vy command
    ax = axes[1]
    cmd_vy = [d['cmd_vy'] for d in data]
    ax.plot(t, cmd_vy, 'g-', label='Final Cmd Vy' if has_rl else 'Cmd Vy')
    if has_rl:
        raw_cmd_vy = [d.get('raw_cmd_vy', 0.0) for d in data]
        rl_delta_vy = [d.get('rl_delta_vy', d.get('cmd_vy', 0.0) - d.get('raw_cmd_vy', 0.0)) for d in data]
        ax.plot(t, raw_cmd_vy, color='#FF9800', linestyle='--', label='Raw Cmd Vy', linewidth=1.0)
        ax.plot(t, rl_delta_vy, color='#00BCD4', linestyle=':', label='RL ΔVy', linewidth=1.0)
    ax.set_ylabel('Cmd Vy (m/s)')
    ax.axhline(y=0, color='k', linewidth=0.5)
    if has_rl:
        ax.legend(loc='upper right')
    ax.grid(True, alpha=0.3)
    
    # cmd_omega
    ax = axes[2]
    cmd_omega = [d['cmd_omega'] for d in data]
    ax.plot(t, cmd_omega, 'r-', label='Final Cmd Omega' if has_rl else 'Cmd Omega')
    if has_rl:
        raw_cmd_omega = [d.get('raw_cmd_omega', 0.0) for d in data]
        rl_delta_omega = [d.get('rl_delta_omega', d.get('cmd_omega', 0.0) - d.get('raw_cmd_omega', 0.0)) for d in data]
        ax.plot(t, raw_cmd_omega, color='#FF9800', linestyle='--', label='Raw Cmd Omega', linewidth=1.0)
        ax.plot(t, rl_delta_omega, color='#00BCD4', linestyle=':', label='RL ΔOmega', linewidth=1.0)
    ax.axhline(y=0, color='k', linewidth=0.5)
    ax.set_ylabel('Cmd Omega (rad/s)')
    ax.legend(loc='upper right')
    ax.grid(True, alpha=0.3)
    
    # omega_actual vs omega_cmd 跟踪对比 (v5+)
    if has_omega:
        ax = axes[3]
        omega_cmd = [d.get('omega_cmd', 0) for d in data]
        omega_actual = [d.get('omega_actual', 0) for d in data]
        ax.plot(t, omega_cmd, 'r-', label='ω_cmd (MPC)', alpha=0.7, linewidth=1.0)
        ax.plot(t, omega_actual, 'b-', label='ω_actual (estimated)', linewidth=1.2)
        ax.axhline(y=0, color='k', linewidth=0.5)
        ax.set_ylabel('ω (rad/s)')
        ax.legend(loc='upper right')
        ax.grid(True, alpha=0.3)
    
    axes[-1].set_xlabel('Time (s)')
    
    _add_reading_guide(fig,
        '【阅读指南】第1行: 红=最终速度指令，蓝=实际速度；若有 RL 日志，橙=导航原始指令，青=RL 策略动作。\n'
        '第2行: 横向速度指令；若有 RL 日志，可直接看 raw/final/policy 的合成关系。\n'
        '第3行: 角速度指令；RL 场景下重点看 raw 与 RL ΔOmega 谁在主导转向。\n'
        '第4行(若有): 红=角速度指令ω_cmd，蓝=实际角速度ω_actual，跟踪越紧密转弯控制越好。')
    plt.savefig(output_path / 'control_commands.png', dpi=150)
    plt.close()
    print(f"   📈 控制指令图: {output_path / 'control_commands.png'}")


def plot_rl_analysis(data: list, output_path: Path, header_info: dict = None):
    """绘制 RL 策略控制分析图 (v18+)"""
    if not HAS_MATPLOTLIB or not _has_rl_logging(data):
        return

    usv_id = header_info.get('usv_id', 'unknown') if header_info else 'unknown'
    t = [d['timestamp'] - data[0]['timestamp'] for d in data]
    rl_active = [int(d.get('rl_cmd_active', 0)) if isinstance(d.get('rl_cmd_active'), (int, float)) else 0 for d in data]
    raw_vx = [d.get('raw_cmd_vx', 0.0) for d in data]
    final_vx = [d.get('cmd_vx', 0.0) for d in data]
    rl_vx = [d.get('rl_cmd_vx', 0.0) for d in data]
    delta_vx = [d.get('rl_delta_vx', d.get('cmd_vx', 0.0) - d.get('raw_cmd_vx', 0.0)) for d in data]
    raw_omega = [d.get('raw_cmd_omega', 0.0) for d in data]
    final_omega = [d.get('cmd_omega', 0.0) for d in data]
    rl_omega = [d.get('rl_cmd_omega', 0.0) for d in data]
    delta_omega = [d.get('rl_delta_omega', d.get('cmd_omega', 0.0) - d.get('raw_cmd_omega', 0.0)) for d in data]
    rl_age = [d.get('rl_cmd_age_s', -1.0) for d in data]
    neighbor_count = [_neighbor_slot_count(d) for d in data]
    distance = [d.get('distance_to_goal', 0.0) for d in data]

    rl_metrics = _compute_rl_metrics(data)
    heading_err = [abs(d.get('heading_error_deg', 0.0))
                   if isinstance(d.get('heading_error_deg'), (int, float)) else 0.0 for d in data]

    has_encounter = 'rl_encounter_type_index' in data[0]
    n_subplots = 7 if has_encounter else 6
    fig, axes = plt.subplots(n_subplots, 1, figsize=(14, 4 * n_subplots), sharex=False)
    fig.suptitle(f'RL Policy Control Analysis - {usv_id}', fontsize=14, fontweight='bold')

    # ---- 子图 1: 距离 vs RL 激活 ----
    ax = axes[0]
    ax.plot(t, distance, color='purple', linewidth=1.2, label='Distance to Goal')
    ax2 = ax.twinx()
    ax2.step(t, rl_active, where='post', color='#00BCD4', linewidth=1.0, label='RL Active')
    ax.set_ylabel('Distance (m)')
    ax2.set_ylabel('RL Active')
    ax.set_title('Distance vs RL Activation')
    ax.grid(True, alpha=0.3)
    ax.legend(loc='upper left')
    ax2.legend(loc='upper right')

    # ---- 子图 2: ω 时序 + 饱和带 ----
    ax = axes[1]
    omega_bound = rl_metrics.get('omega_bound', 0.4)
    sat_thresh = omega_bound * 0.95
    ax.plot(t, final_omega, color='#F44336', linewidth=1.2, label='Final ω')
    ax.plot(t, raw_omega, color='#FF9800', linestyle='--', linewidth=1.0, label='Raw ω')
    ax.plot(t, rl_omega, color='#00BCD4', linestyle=':', linewidth=1.0, label='RL Cmd ω')
    ax.axhline(y=sat_thresh, color='red', linewidth=0.6, linestyle=':')
    ax.axhline(y=-sat_thresh, color='red', linewidth=0.6, linestyle=':')
    ax.axhspan(sat_thresh, omega_bound * 1.1, alpha=0.12, color='red', label=f'饱和带 (|ω|≥{sat_thresh:.2f})')
    ax.axhspan(-omega_bound * 1.1, -sat_thresh, alpha=0.12, color='red')
    # 标注 bang-bang 翻转点
    cmd_omega_arr = rl_metrics.get('cmd_omega_values', [])
    if len(cmd_omega_arr) == len(t):
        for i in range(1, len(cmd_omega_arr)):
            if (abs(cmd_omega_arr[i]) >= sat_thresh and abs(cmd_omega_arr[i-1]) >= sat_thresh
                    and cmd_omega_arr[i] * cmd_omega_arr[i-1] < 0):
                ax.axvline(x=t[i], color='red', linewidth=0.4, alpha=0.5)
    sat_pct = rl_metrics.get('omega_sat_abs_pct', 0)
    bb_rate = rl_metrics.get('bang_bang_rate_hz', 0)
    ax.set_ylabel('ω (rad/s)')
    ax.set_title(f'ω Time Series + Saturation Band (sat={sat_pct:.1f}%, bb={bb_rate:.2f}Hz)')
    ax.legend(loc='upper right', fontsize=8)
    ax.grid(True, alpha=0.3)

    # ---- 子图 3: 线速度 Raw/RL/Final ----
    ax = axes[2]
    ax.plot(t, raw_vx, color='#FF9800', linestyle='--', linewidth=1.0, label='Raw Vx')
    ax.plot(t, final_vx, color='#F44336', linewidth=1.2, label='Final Vx')
    ax.plot(t, rl_vx, color='#00BCD4', linestyle=':', linewidth=1.0, label='RL Cmd Vx')
    ax.plot(t, delta_vx, color='#4CAF50', linewidth=1.0, alpha=0.8, label='Final-Raw ΔVx')
    ax.axhline(y=0, color='k', linewidth=0.5)
    ax.set_ylabel('Linear (m/s)')
    ax.set_title('Raw / RL / Final Linear Command')
    ax.legend(loc='upper right', fontsize=8)
    ax.grid(True, alpha=0.3)

    # ---- 子图 4: ω 动作分布直方图 ----
    ax = axes[3]
    rl_omega_vals = rl_metrics.get('rl_omega_values', [])
    cmd_omega_vals = rl_metrics.get('cmd_omega_values', [])
    if rl_omega_vals:
        bins = 50
        ax.hist(rl_omega_vals, bins=bins, alpha=0.6, color='#00BCD4', label='RL ω', density=True)
    if cmd_omega_vals:
        ax.hist(cmd_omega_vals, bins=50, alpha=0.5, color='#F44336', label='Final ω', density=True)
    ax.axvline(x=sat_thresh, color='red', linewidth=0.8, linestyle=':', label=f'+sat {sat_thresh:.2f}')
    ax.axvline(x=-sat_thresh, color='red', linewidth=0.8, linestyle=':')
    ax.set_xlabel('ω (rad/s)')
    ax.set_ylabel('Density')
    ax.set_title('ω Action Distribution (bimodal = bang-bang indicator)')
    ax.legend(loc='upper right', fontsize=8)
    ax.grid(True, alpha=0.3)

    # ---- 子图 5: 航向误差 vs RL 活跃 ----
    ax = axes[4]
    ax.plot(t, heading_err, color='#607D8B', linewidth=0.8, alpha=0.7, label='|Heading Error|')
    # 用彩色 fill 标出 RL 活跃段
    rl_he = [heading_err[i] if rl_active[i] else float('nan') for i in range(len(heading_err))]
    ax.fill_between(t, 0, rl_he, alpha=0.3, color='#00BCD4', label='RL Active Period')
    he_active = rl_metrics.get('he_rl_active_mean', 0.0)
    he_inactive = rl_metrics.get('he_rl_inactive_mean', 0.0)
    if he_active > 0:
        ax.axhline(y=he_active, color='#00BCD4', linewidth=0.8, linestyle='--',
                    label=f'RL Active Mean={he_active:.1f}°')
    if he_inactive > 0:
        ax.axhline(y=he_inactive, color='#FF9800', linewidth=0.8, linestyle='--',
                    label=f'Inactive Mean={he_inactive:.1f}°')
    ax.set_ylabel('|Heading Error| (°)')
    ax.set_title('Heading Error vs RL Activation')
    ax.legend(loc='upper right', fontsize=8)
    ax.grid(True, alpha=0.3)

    # ---- 子图 6: RL 新鲜度 + 邻船上下文 ----
    ax = axes[5]
    ax.plot(t, rl_age, color='#607D8B', linewidth=1.0, label='RL Cmd Age')
    ax.axhline(y=0.5, color='#EF5350', linestyle='--', linewidth=0.8, label='Active Timeout 0.5s')
    ax2 = ax.twinx()
    ax2.plot(t, neighbor_count, color='#9C27B0', linewidth=1.0, alpha=0.85, label='Neighbor Slots')
    ax.set_ylabel('Age (s)')
    ax2.set_ylabel('Neighbor Count')
    ax.set_xlabel('Time (s)')
    ax.set_title('RL Freshness vs Neighbor Context')
    ax.grid(True, alpha=0.3)
    ax.legend(loc='upper left')
    ax2.legend(loc='upper right')

    # ---- 子图 7: Encounter Type 时序 (v20, 条件显示) ----
    if has_encounter:
        ax = axes[6]
        enc_raw = [int(d.get('rl_encounter_type_index', -1))
                   if isinstance(d.get('rl_encounter_type_index'), (int, float)) else -1
                   for d in data]
        # 用彩色填充段表示不同 encounter type
        i = 0
        legend_added = set()
        while i < len(enc_raw):
            etype = enc_raw[i]
            j = i
            while j < len(enc_raw) and enc_raw[j] == etype:
                j += 1
            color = ENCOUNTER_TYPE_COLORS.get(etype, '#BDBDBD')
            name = ENCOUNTER_TYPE_NAMES.get(etype, f'unknown({etype})')
            lbl = name if name not in legend_added else ''
            ax.axvspan(t[i], t[min(j - 1, len(t) - 1)], alpha=0.5, color=color, label=lbl)
            legend_added.add(name)
            i = j
        # 叠加 RL active 作为参考线
        ax.step(t, rl_active, where='post', color='black', linewidth=0.8, alpha=0.5, label='RL Active')
        ax.set_ylabel('Encounter')
        ax.set_xlabel('Time (s)')
        ax.set_yticks([])
        ax.set_title('Encounter Type Timeline (v20)')
        ax.legend(loc='upper right', fontsize=8, ncol=5)
        ax.grid(True, alpha=0.3)

    guide_lines = (
        '【阅读指南】图1: RL 介入时机与距离关系。图2: ω 三路指令 + 红色饱和带(|ω|≥95%边界)，竖线=bang-bang 翻转。\n'
        '图3: 线速度三路指令。图4: ω 动作分布(双峰=bang-bang 模式)。图5: 航向误差随时间变化，青色=RL 活跃段。\n'
        '图6: RL 指令是否过期 + 邻船上下文。'
    )
    if has_encounter:
        guide_lines += '\n图7: Encounter type 时序 (红=head_on, 橙=crossing, 蓝=overtaking, 灰=unset)。'
    _add_reading_guide(fig, guide_lines, bottom=0.05)
    plt.savefig(output_path / 'rl_analysis.png', dpi=150)
    plt.close()
    print(f"   📈 RL 策略控制分析图: {output_path / 'rl_analysis.png'}")


def plot_mpc_debug(data: list, output_path: Path):
    """绘制 MPC 调试信息"""
    if 'mpc_solve_time_ms' not in data[0]:
        return

    fig, axes = plt.subplots(3, 1, figsize=(12, 10), sharex=True)
    t = [d['timestamp'] - data[0]['timestamp'] for d in data]
    
    # 1. 求解时间
    ax = axes[0]
    times = [d.get('mpc_solve_time_ms', 0) for d in data]
    ax.plot(t, times, 'b-', label='Solve Time')
    ax.axhline(y=50, color='r', linestyle='--', label='Warning (50ms)')
    ax.set_ylabel('Time (ms)')
    ax.set_title('MPC Performance')
    ax.legend(loc='upper right')
    ax.grid(True, alpha=0.3)
    
    # 2. 代价函数 (自动对数缩放)
    ax = axes[1]
    costs = [d.get('mpc_cost', 0) if isinstance(d.get('mpc_cost'), (int, float)) else 0 for d in data]
    ax.plot(t, costs, 'g-', label='Optimization Cost')
    ax.set_ylabel('Cost')
    # 如果代价范围跨越2个数量级以上，使用对数缩放
    cost_min = min(c for c in costs if c > 0) if any(c > 0 for c in costs) else 1
    cost_max = max(costs) if costs else 1
    if cost_max / max(cost_min, 1e-6) > 100:
        ax.set_yscale('symlog', linthresh=max(cost_min, 1))
    ax.legend(loc='upper right')
    ax.grid(True, alpha=0.3)
    
    # 3. 预测航向 vs 实际航向
    ax = axes[2]
    pred_yaw = [d.get('mpc_pred_theta_deg', 0) for d in data]
    real_yaw = [d['pose_yaw_deg'] for d in data]
    
    ax.plot(t, real_yaw, 'k-', label='Actual Yaw', alpha=0.5)
    ax.plot(t, pred_yaw, 'r--', label='MPC Ref Yaw', alpha=0.8)
    ax.set_ylabel('Yaw (deg)')
    ax.set_xlabel('Time (s)')
    ax.legend(loc='upper right')
    ax.grid(True, alpha=0.3)
    
    _add_reading_guide(fig,
        '【阅读指南】上图: 蓝线=MPC求解时间(ms)，超过红虚线(50ms)警戒线说明计算负荷过高。\n'
        '中图: 绿线=优化代价函数，值越低控制效果越优，突然飙升可能表示控制困难。\n'
        '下图: 黑=实际航向，红虚线=MPC参考航向，重合度反映航向预测准确性。')
    plt.savefig(output_path / 'mpc_debug.png', dpi=150)
    plt.close()
    print(f"   📈 MPC 调试图: {output_path / 'mpc_debug.png'}")


def plot_v6_adaptive_tau(data: list, output_path: Path, header_info: dict = None):
    """绘制 V6 自适应 tau_omega 分析图"""
    if not HAS_MATPLOTLIB:
        return
    
    # 检查是否有 v6 字段
    if 'current_tau_omega' not in data[0]:
        return
    
    fig, axes = plt.subplots(3, 1, figsize=(12, 10), sharex=True)
    t = [d['timestamp'] - data[0]['timestamp'] for d in data]
    
    # 获取 USV ID 用于标题
    usv_id = header_info.get('usv_id', 'unknown') if header_info else 'unknown'
    
    # 1. 当前 tau_omega vs 速度
    ax = axes[0]
    tau = [d.get('current_tau_omega', 0) for d in data]
    speed = [d.get('velocity_speed', 0) for d in data]
    
    ax2 = ax.twinx()
    ln1 = ax.plot(t, tau, 'b-', label='current_tau_omega', linewidth=1.5)
    ln2 = ax2.plot(t, speed, 'g-', alpha=0.5, label='speed')
    
    ax.set_ylabel('tau_omega (s)', color='blue')
    ax2.set_ylabel('speed (m/s)', color='green')
    ax.set_title(f'V6 Adaptive Tau Analysis - {usv_id}')
    
    # 绘制配置的阈值线
    if header_info:
        params = header_info.get('params', {})
        tau_low = params.get('tau_omega_low_speed', 0.8)
        tau_high = params.get('tau_omega_high_speed', 0.4)
        if isinstance(tau_low, (int, float)):
            ax.axhline(y=tau_low, color='b', linestyle='--', alpha=0.5, label=f'tau_low={tau_low:.1f}')
        if isinstance(tau_high, (int, float)):
            ax.axhline(y=tau_high, color='b', linestyle=':', alpha=0.5, label=f'tau_high={tau_high:.1f}')
    
    lns = ln1 + ln2
    labs = [l.get_label() for l in lns]
    ax.legend(lns, labs, loc='upper right')
    ax.grid(True, alpha=0.3)
    
    # 2. 角速度命令 vs 实际角速度
    ax = axes[1]
    omega_cmd = [d.get('omega_cmd', 0) for d in data]
    omega_actual = [d.get('omega_actual', 0) for d in data]
    
    ax.plot(t, omega_cmd, 'r-', label='omega_cmd', alpha=0.7)
    ax.plot(t, omega_actual, 'b-', label='omega_actual', linewidth=1.5)
    ax.axhline(y=0, color='k', linewidth=0.5)
    ax.set_ylabel('Angular Velocity (rad/s)')
    ax.legend(loc='upper right')
    ax.grid(True, alpha=0.3)
    
    # 3. 横向偏差 CTE
    ax = axes[2]
    cte = [d.get('cross_track_error', 0) for d in data]
    ax.plot(t, cte, 'purple', label='Cross Track Error')
    ax.axhline(y=0, color='k', linewidth=0.5)
    ax.fill_between(t, cte, alpha=0.3, color='purple')
    ax.set_ylabel('CTE (m)')
    ax.set_xlabel('Time (s)')
    ax.legend(loc='upper right')
    ax.grid(True, alpha=0.3)
    
    _add_reading_guide(fig,
        '【阅读指南】上图: 蓝线=当前tau_omega(转弯响应时间常数)，绿线=速度; tau随速度自动调节，虚线=配置阈值。\n'
        '中图: 红=角速度指令，蓝=实际角速度，跟踪延迟越小转弯控制越好。\n'
        '下图: 紫色填充=横向偏差(CTE)，填充面积越小表示航迹越精确，负值=偏左，正值=偏右。')
    plt.savefig(output_path / 'adaptive_tau.png', dpi=150)
    plt.close()
    print(f"   📈 自适应 Tau 图: {output_path / 'adaptive_tau.png'}")


def plot_v8_ampc(data: list, output_path: Path, header_info: dict = None):
    """绘制 V8 AMPC 在线辨识分析图"""
    if not HAS_MATPLOTLIB:
        return
    
    # 检查是否有 v8 字段
    if 'ampc_tau_estimated' not in data[0]:
        return
    
    fig, axes = plt.subplots(4, 1, figsize=(14, 14), sharex=True)
    t = [d['timestamp'] - data[0]['timestamp'] for d in data]
    
    usv_id = header_info.get('usv_id', 'unknown') if header_info else 'unknown'
    fig.suptitle(f'AMPC v8 Online Identification - {usv_id}', fontsize=14, fontweight='bold')
    
    # 1. τ 估计值 + 置信度
    ax = axes[0]
    tau_est = [d.get('ampc_tau_estimated', 0) for d in data]
    tau_conf = [d.get('ampc_tau_confidence', 0) for d in data]
    tau_current = [d.get('current_tau_omega', 0) for d in data]
    converged = [d.get('ampc_converged', 0) for d in data]
    
    ax2 = ax.twinx()
    ln1 = ax.plot(t, tau_est, 'b-', label='τ estimated (RLS)', linewidth=1.5)
    ln2 = ax.plot(t, tau_current, 'r--', label='τ active (MPC)', linewidth=1.0, alpha=0.7)
    ln3 = ax2.plot(t, tau_conf, 'g-', label='confidence', alpha=0.6, linewidth=1.0)
    
    # 标记收敛点
    for i in range(1, len(converged)):
        if converged[i] == 1 and converged[i-1] == 0:
            ax.axvline(x=t[i], color='green', linestyle=':', alpha=0.8, linewidth=1.5)
            ax.annotate('converged', xy=(t[i], tau_est[i]),
                       fontsize=8, color='green', ha='left')
    
    ax.set_ylabel('τ_omega (s)', color='blue')
    ax2.set_ylabel('Confidence (0-1)', color='green')
    ax2.set_ylim(-0.05, 1.1)
    
    lns = ln1 + ln2 + ln3
    labs = [l.get_label() for l in lns]
    ax.legend(lns, labs, loc='upper right', fontsize=8)
    ax.grid(True, alpha=0.3)
    
    # 2. 角速度: 实测 (AMPC) vs 命令
    ax = axes[1]
    omega_measured = [d.get('ampc_omega_measured', 0) for d in data]
    omega_cmd = [d.get('omega_cmd', 0) for d in data]
    omega_actual = [d.get('omega_actual', 0) for d in data]
    
    ax.plot(t, omega_cmd, 'r-', label='ω_cmd', alpha=0.5, linewidth=1.0)
    ax.plot(t, omega_actual, 'b--', label='ω_actual (MPC state)', alpha=0.5, linewidth=1.0)
    ax.plot(t, omega_measured, 'k-', label='ω_measured (observer)', linewidth=1.5)
    ax.axhline(y=0, color='grey', linewidth=0.5)
    ax.set_ylabel('Angular Velocity (rad/s)')
    ax.legend(loc='upper right', fontsize=8)
    ax.grid(True, alpha=0.3)
    
    # 3. 饱和率 + 重建事件
    ax = axes[2]
    sat_ratio = [d.get('ampc_saturation_ratio', 0) for d in data]
    rebuild_count = [d.get('ampc_rebuild_count', 0) for d in data]
    
    ax.fill_between(t, sat_ratio, alpha=0.3, color='orange')
    ax.plot(t, sat_ratio, 'orange', label='saturation ratio', linewidth=1.0)
    ax.axhline(y=0.35, color='red', linestyle='--', alpha=0.5, label='chronic threshold (35%)')
    ax.set_ylabel('Saturation Ratio')
    ax.set_ylim(-0.05, 1.05)
    
    # 标记重建事件
    ax2 = ax.twinx()
    ax2.plot(t, rebuild_count, 'purple', label='rebuild count', linewidth=1.0, alpha=0.7)
    ax2.set_ylabel('Rebuild Count', color='purple')
    
    lns_a = ax.get_lines()
    lns_b = ax2.get_lines()
    labs_all = [l.get_label() for l in lns_a] + [l.get_label() for l in lns_b]
    ax.legend(list(lns_a) + list(lns_b), labs_all, loc='upper right', fontsize=8)
    ax.grid(True, alpha=0.3)
    
    # 4. 航向噪声 + CTE
    ax = axes[3]
    noise = [d.get('ampc_heading_noise', 0) for d in data]
    cte = [d.get('cross_track_error', 0) for d in data]
    
    ax2 = ax.twinx()
    ln1 = ax.plot(t, noise, 'darkorange', label='heading noise (std)', linewidth=1.0)
    ax.axhline(y=0.05, color='darkorange', linestyle=':', alpha=0.5, label='noise baseline (0.05)')
    ln2 = ax2.plot(t, cte, 'purple', label='CTE', alpha=0.7, linewidth=1.0)
    ax2.axhline(y=0, color='grey', linewidth=0.5)
    
    ax.set_ylabel('Heading Noise (rad/s)', color='darkorange')
    ax2.set_ylabel('CTE (m)', color='purple')
    ax.set_xlabel('Time (s)')
    
    lns = ln1 + ln2
    labs = [l.get_label() for l in lns]
    ax.legend(lns, labs, loc='upper right', fontsize=8)
    ax.grid(True, alpha=0.3)
    
    _add_reading_guide(fig,
        '【阅读指南】第1行: 蓝=RLS在线估计的τ，红虚=MPC实际使用的τ，绿=置信度(0~1)，"converged"标记=参数收敛。\n'
        '第2行: 红=角速度指令，蓝虚=MPC状态，黑=观测器测量值。 第3行: 橙填充=饱和率，超红线(35%)则执行器长期饱和，紫=重建次数。\n'
        '第4行: 橙=航向噪声，虚线=基线水平(0.05)，紫=横向偏差rCTE。 整体趋势平稳且τ收敛为最佳。',
        bottom=0.07)
    plt.savefig(output_path / 'ampc_analysis.png', dpi=150)
    plt.close()
    print(f"   📈 AMPC 分析图: {output_path / 'ampc_analysis.png'}")


def plot_dashboard(data: list, output_path: Path, header_info: dict = None):
    """绘制综合仪表盘 - 一页总览所有关键指标"""
    if not HAS_MATPLOTLIB:
        return
    
    usv_id = header_info.get('usv_id', 'unknown') if header_info else 'unknown'
    version = header_info.get('version_display', header_info.get('version', '?')) if header_info else '?'
    
    fig = plt.figure(figsize=(18, 14))
    fig.suptitle(f'USV Navigation Dashboard - {usv_id} ({version})', fontsize=16, fontweight='bold')
    gs = gridspec.GridSpec(3, 3, hspace=0.35, wspace=0.3)
    
    t = [d['timestamp'] - data[0]['timestamp'] for d in data]
    guided = [d for d in data if _is_active_mode(d.get('flight_mode'))]
    duration = t[-1] if t else 0
    prof_db = _get_airframe(
        (header_info or {}).get('vehicle_type', 'usv_diff'),
        (header_info or {}).get('platform_mode', '2d'),
    )
    reach_th = float((header_info or {}).get('reach_xy') or prof_db['reach_xy'] or 1.5)
    bscale = max(1.0, float(prof_db.get('body_scale', 1.0)))
    
    # ─── 1. 轨迹 (左上) ───
    ax = fig.add_subplot(gs[0, 0])
    x = [d['pose_x'] for d in data]
    y = [d['pose_y'] for d in data]
    # 按模式着色
    i = 0
    while i < len(data):
        mode = data[i].get('flight_mode', '')
        color = '#2196F3' if _is_active_mode(mode) else '#BDBDBD'
        j = i
        while j < len(data) and data[j].get('flight_mode', '') == mode:
            j += 1
        end = min(j + 1, len(data))
        ax.plot([d['pose_x'] for d in data[i:end]], [d['pose_y'] for d in data[i:end]],
                color=color, linewidth=1)
        i = j
    # 目标点
    targets = []
    for d in data:
        if isinstance(d.get('goal_id'), (int, float)) and d['goal_id'] > 0:
            tgt = (d['target_x'], d['target_y'], int(d['goal_id']))
            if tgt not in targets:
                targets.append(tgt)
    for tx, ty, gid in targets:
        ax.plot(tx, ty, '*', color='orange', markersize=8)
    ax.plot(x[0], y[0], 'go', markersize=8)
    ax.plot(x[-1], y[-1], 'rs', markersize=8)
    ax.set_title('Trajectory', fontsize=10)
    ax.set_aspect('equal')
    ax.grid(True, alpha=0.3)
    
    # ─── 2. 速度 (中上) ───
    ax = fig.add_subplot(gs[0, 1])
    speed = [d['velocity_speed'] for d in data]
    ax.plot(t, speed, 'b-', linewidth=0.8, label='Speed')
    if 'cmd_vx' in data[0]:
        ax.plot(t, [d.get('cmd_vx', 0) for d in data], 'r--', linewidth=0.8, alpha=0.7, label='Cmd Vx')
    ax.set_title('Speed', fontsize=10)
    ax.set_ylabel('m/s')
    ax.legend(fontsize=7, loc='upper right')
    ax.grid(True, alpha=0.3)
    
    # ─── 3. CTE (右上) ───
    ax = fig.add_subplot(gs[0, 2])
    if 'cross_track_error' in data[0]:
        cte = [d.get('cross_track_error', 0) for d in data]
        ax.plot(t, cte, 'purple', linewidth=0.8)
        ax.fill_between(t, cte, alpha=0.2, color='purple')
        ax.axhline(y=0, color='k', linewidth=0.5)
    ax.set_title('Cross Track Error', fontsize=10)
    ax.set_ylabel('m')
    ax.grid(True, alpha=0.3)
    
    # ─── 4. 距离到目标 (左中) ───
    ax = fig.add_subplot(gs[1, 0])
    dist = [d.get('distance_to_goal', 0) for d in data]
    ax.plot(t, dist, 'purple', linewidth=0.8)
    ax.axhline(y=reach_th, color='r', linestyle='--', linewidth=0.8, label=f'Threshold ({reach_th:.1f}m)')
    ax.set_title('Distance to Goal', fontsize=10)
    ax.set_ylabel('m')
    ax.legend(fontsize=7)
    ax.grid(True, alpha=0.3)
    
    # ─── 5. 航向误差 (中中) ───
    ax = fig.add_subplot(gs[1, 1])
    if 'heading_error_deg' in data[0]:
        he = [d.get('heading_error_deg', 0) for d in data]
        ax.plot(t, he, 'b-', linewidth=0.8)
        # 标注转弯段
        idx = 0
        labeled = False
        while idx < len(he):
            if abs(he[idx]) >= 45.0:
                j = idx
                while j < len(he) and abs(he[j]) >= 45.0:
                    j += 1
                lbl = '≥45°' if not labeled else ''
                ax.axvspan(t[idx], t[min(j-1, len(t)-1)], alpha=0.15, color='red', label=lbl)
                labeled = True
                idx = j
            else:
                idx += 1
        ax.axhline(y=0, color='k', linewidth=0.5)
        if labeled:
            ax.legend(fontsize=6)
    ax.set_title('Heading Error (red=turning)', fontsize=10)
    ax.set_ylabel('deg')
    ax.grid(True, alpha=0.3)
    
    # ─── 6. MPC求解时间 (右中) ───
    ax = fig.add_subplot(gs[1, 2])
    if 'mpc_solve_time_ms' in data[0]:
        st = [d.get('mpc_solve_time_ms', 0) for d in data]
        ax.plot(t, st, 'b-', linewidth=0.8)
        ax.axhline(y=50, color='r', linestyle='--', linewidth=0.8)
    ax.set_title('MPC Solve Time', fontsize=10)
    ax.set_ylabel('ms')
    ax.grid(True, alpha=0.3)
    
    # ─── 7. omega 跟踪 (左下) ───
    ax = fig.add_subplot(gs[2, 0])
    if 'omega_cmd' in data[0] and 'omega_actual' in data[0]:
        ax.plot(t, [d.get('omega_cmd', 0) for d in data], 'r-', linewidth=0.8, alpha=0.7, label='ω_cmd')
        ax.plot(t, [d.get('omega_actual', 0) for d in data], 'b-', linewidth=0.8, label='ω_actual')
        ax.axhline(y=0, color='k', linewidth=0.5)
        ax.legend(fontsize=7)
    ax.set_title('Angular Velocity', fontsize=10)
    ax.set_ylabel('rad/s')
    ax.set_xlabel('Time (s)')
    ax.grid(True, alpha=0.3)

    # ─── 8. Tau 或 3D 高度 Z (中下) ───
    ax = fig.add_subplot(gs[2, 1])
    if 'current_tau_omega' in data[0]:
        tau = [d.get('current_tau_omega', 0) for d in data]
        ax.plot(t, tau, 'b-', linewidth=1.2, label='τ_omega')
        if 'ampc_tau_estimated' in data[0]:
            ax.plot(t, [d.get('ampc_tau_estimated', 0) for d in data], 'r--', 
                    linewidth=0.8, alpha=0.7, label='τ_est (AMPC)')
        ax.legend(fontsize=7)
        ax.set_title('Tau Omega', fontsize=10)
        ax.set_ylabel('s')
    elif 'pose_z' in data[0] and prof_db.get('is_3d'):
        ax.plot(t, [d.get('pose_z', 0) for d in data], color='#00BCD4', linewidth=1.2, label='Pose Z')
        if 'target_z' in data[0]:
            ax.plot(t, [d.get('target_z', 0) for d in data], color='#FF9800', linestyle='--', linewidth=0.9, label='Target Z')
        ax.legend(fontsize=7)
        ax.set_title('Altitude Z (3D)', fontsize=10)
        ax.set_ylabel('m')
    else:
        ax.set_title('Tau Omega', fontsize=10)
        ax.set_ylabel('s')
    ax.set_xlabel('Time (s)')
    ax.grid(True, alpha=0.3)
    
    # ─── 9. 统计摘要 (右下) ───
    ax = fig.add_subplot(gs[2, 2])
    ax.axis('off')
    
    # 计算统计数据
    g_speeds = [d['velocity_speed'] for d in guided] if guided else [0]
    g_ctes = [abs(d.get('cross_track_error', 0)) for d in guided] if guided else [0]
    g_hes_all = [abs(d.get('heading_error_deg', 0)) for d in guided] if guided else [0]
    g_hes = [h for h in g_hes_all if h < 45.0] if guided else [0]  # 仅直线段
    g_mpc = [d.get('mpc_solve_time_ms', 0) for d in data if isinstance(d.get('mpc_solve_time_ms'), (int,float)) and d.get('mpc_solve_time_ms', 0) > 0]
    
    avg_cte = sum(g_ctes) / len(g_ctes)
    avg_he = sum(g_hes) / len(g_hes) if g_hes else sum(g_hes_all) / len(g_hes_all)
    avg_spd = sum(g_speeds) / len(g_speeds)
    avg_mpc = sum(g_mpc) / len(g_mpc) if g_mpc else 0
    
    # 质量评分 (机体尺度自适应)
    s_cte = max(0, 100 - (avg_cte / bscale) * 65.0)
    s_he = max(0, 100 - avg_he * 2.2)
    s_mpc = 100.0 if not g_mpc else max(0, 100 - avg_mpc * 1.5)
    s_spd = min(100, avg_spd / max(0.3, prof_db.get('cruise_v', 0.5) * 0.85) * 100)
    total = s_cte * 0.4 + s_he * 0.4 + s_mpc * 0.1 + s_spd * 0.1
    grade = "A+" if total >= 80 else "A" if total >= 70 else "B" if total >= 60 else "C" if total >= 40 else "D"
    rl_metrics = _compute_rl_metrics(data)

    # WiFi 信号摘要
    wifi_line = "WiFi:      N/A"
    if 'wifi_rssi_dbm' in data[0]:
        wifi_vals = [d.get('wifi_rssi_dbm', -100) for d in data
                     if isinstance(d.get('wifi_rssi_dbm'), (int, float)) and d['wifi_rssi_dbm'] > -100]
        if wifi_vals:
            wifi_avg = sum(wifi_vals) / len(wifi_vals)
            wifi_min = min(wifi_vals)
            wifi_grade = "Excellent" if wifi_avg >= -50 else "Good" if wifi_avg >= -60 else "Fair" if wifi_avg >= -70 else "Weak"
            wifi_line = f"WiFi:      {wifi_avg:.0f}dBm [{wifi_grade}]"

    rl_line = "RL:        N/A"
    rl_detail_line = "RL Detail: N/A"
    if rl_metrics.get('available'):
        rl_line = (
            f"RL:        {rl_metrics['active_pct']:.0f}% "
            f"(|Δv|={rl_metrics['active_mean_abs_delta_vx']:.2f}, |Δω|={rl_metrics['active_mean_abs_delta_omega']:.2f})"
        )
        rl_detail_line = (
            f"RL Detail: 邻船={rl_metrics['active_neighbor_mean']:.1f} age95={rl_metrics['rl_age_p95']:.2f}s"
            if rl_metrics.get('rl_age_p95') is not None
            else f"RL Detail: 邻船={rl_metrics['active_neighbor_mean']:.1f}"
        )

    # v20: encounter type 摘要
    enc_line = ""
    if 'rl_encounter_type_index' in data[0]:
        enc_vals = [int(d['rl_encounter_type_index']) for d in data
                    if isinstance(d.get('rl_encounter_type_index'), (int, float))]
        if enc_vals:
            enc_counter = Counter(enc_vals)
            enc_total = len(enc_vals)
            parts = []
            for etype in sorted(enc_counter.keys()):
                if etype < 0:
                    continue
                name = ENCOUNTER_TYPE_NAMES.get(etype, '?')[:4]
                pct = enc_counter[etype] / enc_total * 100
                parts.append(f"{name}={pct:.0f}%")
            if parts:
                enc_line = f"Encounter: {' '.join(parts)}\n"
    
    stats_text = (
        f"━━━ Summary ━━━\n"
        f"Duration:  {duration:.1f}s ({duration/60:.1f}min)\n"
        f"Records:   {len(data)}\n"
        f"Goals:     {len(targets)}\n"
        f"GUIDED:    {len(guided)/len(data)*100:.0f}%\n"
        f"\n━━━ GUIDED Stats ━━━\n"
        f"Avg Speed: {avg_spd:.3f} m/s\n"
        f"Avg CTE:   {avg_cte:.4f} m\n"
        f"HdgErr(st):{avg_he:.1f}°\n"
        f"MPC Time:  {avg_mpc:.1f} ms\n"
        f"{rl_line}\n"
        f"{rl_detail_line}\n"
        f"{enc_line}"
        f"{wifi_line}\n"
        f"\n━━━ Score ━━━\n"
        f"Total: {total:.0f}/100 [{grade}]"
    )
    ax.text(0.1, 0.95, stats_text, transform=ax.transAxes, fontsize=10,
            verticalalignment='top',
            bbox=dict(boxstyle='round', facecolor='lightyellow', alpha=0.8))
    
    fig.text(
        0.5, 0.005,
        '【阅读指南】仪表盘一页总览: 左上=轨迹 | 中上=速度 | 右上=横向偏差 | 左中=到目标距离 | 中中=航向误差 | 右中=MPC耗时 | '
        '左下=角速度 | 中下=Tau | 右下=综合评分(A+≥80分,A≥70,B≥60,C≥40,D<40)。',
        ha='center', va='bottom', fontsize=7, color='#555555',
        bbox=dict(boxstyle='round,pad=0.4', facecolor='#FFFDE7', alpha=0.9, edgecolor='#E0E0E0'))
    plt.savefig(output_path / 'dashboard.png', dpi=150)
    plt.close()
    print(f"   📈 综合仪表盘: {output_path / 'dashboard.png'}")


def plot_per_goal_stats(data: list, output_path: Path, header_info: dict = None):
    """绘制每航点统计柱状图"""
    if not HAS_MATPLOTLIB:
        return
    
    usv_id = header_info.get('usv_id', 'unknown') if header_info else 'unknown'
    
    # 按 goal_id 分组
    goals = {}
    for d in data:
        gid = d.get('goal_id')
        if not isinstance(gid, (int, float)):
            continue
        gid = int(gid)
        if gid not in goals:
            goals[gid] = []
        goals[gid].append(d)
    
    if len(goals) < 2:
        return
    
    gids = sorted(goals.keys())
    durations = []
    min_dists = []
    avg_ctes = []
    avg_hes = []
    avg_speeds = []
    
    for gid in gids:
        gdata = goals[gid]
        dur = gdata[-1]['timestamp'] - gdata[0]['timestamp']
        durations.append(dur)
        
        dists = [d.get('distance_to_goal', 999) for d in gdata if isinstance(d.get('distance_to_goal'), (int, float))]
        min_dists.append(min(dists) if dists else float('nan'))
        
        g_guided = [d for d in gdata if _is_active_mode(d.get('flight_mode'))]
        ctes = [abs(d.get('cross_track_error', 0)) for d in g_guided if isinstance(d.get('cross_track_error'), (int, float))]
        avg_ctes.append(sum(ctes)/len(ctes) if ctes else 0)
        
        hes = [abs(d.get('heading_error_deg', 0)) for d in g_guided if isinstance(d.get('heading_error_deg'), (int, float))]
        # 仅统计直线段航向误差 (|heading_error| < 45°)
        hes_straight = [h for h in hes if h < 45.0]
        avg_hes.append(sum(hes_straight)/len(hes_straight) if hes_straight else (sum(hes)/len(hes) if hes else 0))
        
        spds = [d.get('velocity_speed', 0) for d in g_guided if isinstance(d.get('velocity_speed'), (int, float))]
        avg_speeds.append(sum(spds)/len(spds) if spds else 0)
    
    prof_pg = _get_airframe(
        (header_info or {}).get('vehicle_type', 'usv_diff'),
        (header_info or {}).get('platform_mode', '2d'),
    )
    reach_th = float((header_info or {}).get('reach_xy') or prof_pg['reach_xy'] or 1.5)
    bscale = max(1.0, float(prof_pg.get('body_scale', 1.0)))

    x = range(len(gids))
    labels = [f'G{g}' for g in gids]
    
    fig, axes = plt.subplots(2, 2, figsize=(14, 10))
    fig.suptitle(f'Per-Goal Statistics - {usv_id} ({prof_pg["label"]})', fontsize=14, fontweight='bold')
    
    # 1. CTE
    ax = axes[0, 0]
    bars = ax.bar(x, avg_ctes, color='#7E57C2', alpha=0.8)
    cte_good = 0.3 * bscale
    cte_bad = 0.6 * bscale
    ax.axhline(y=cte_good, color='orange', linestyle='--', linewidth=1, label=f'Good ({cte_good:.2f}m)')
    ax.set_ylabel('Avg |CTE| (m)')
    ax.set_title('Cross Track Error')
    ax.set_xticks(x)
    ax.set_xticklabels(labels, rotation=45, fontsize=8)
    ax.legend(fontsize=7)
    ax.grid(True, alpha=0.3, axis='y')
    # 超标着红
    for bar, v in zip(bars, avg_ctes):
        if v > cte_bad:
            bar.set_color('#E53935')
    
    # 2. 航向误差
    ax = axes[0, 1]
    bars = ax.bar(x, avg_hes, color='#42A5F5', alpha=0.8)
    ax.axhline(y=10, color='orange', linestyle='--', linewidth=1, label='Good threshold')
    ax.set_ylabel('Avg |Heading Error| (°)')
    ax.set_title('Heading Error (straight segments)')
    ax.set_xticks(x)
    ax.set_xticklabels(labels, rotation=45, fontsize=8)
    ax.legend(fontsize=7)
    ax.grid(True, alpha=0.3, axis='y')
    for bar, v in zip(bars, avg_hes):
        if v > 30:
            bar.set_color('#E53935')
    
    # 3. 最近到达距离
    ax = axes[1, 0]
    bars = ax.bar(x, min_dists, color='#66BB6A', alpha=0.8)
    ax.axhline(y=reach_th, color='red', linestyle='--', linewidth=1, label=f'Arrival ({reach_th:.1f}m)')
    ax.set_ylabel('Min Distance (m)')
    ax.set_title('Closest Approach')
    ax.set_xticks(x)
    ax.set_xticklabels(labels, rotation=45, fontsize=8)
    ax.set_xlabel('Goal ID')
    ax.legend(fontsize=7)
    ax.grid(True, alpha=0.3, axis='y')
    
    # 4. 速度 或 WiFi 信号
    has_wifi = 'wifi_rssi_dbm' in data[0]
    if has_wifi:
        ax = axes[1, 1]
        avg_rssis = []
        for gid in gids:
            gdata = goals[gid]
            wifi_vals = [d.get('wifi_rssi_dbm', -100) for d in gdata
                         if isinstance(d.get('wifi_rssi_dbm'), (int, float)) and d['wifi_rssi_dbm'] > -100]
            avg_rssis.append(sum(wifi_vals) / len(wifi_vals) if wifi_vals else -100)
        
        bars = ax.bar(x, avg_rssis, color='#42A5F5', alpha=0.8)
        for bar, v in zip(bars, avg_rssis):
            if v >= -50:
                bar.set_facecolor('#4CAF50')
            elif v >= -60:
                bar.set_facecolor('#8BC34A')
            elif v >= -70:
                bar.set_facecolor('#FFC107')
            else:
                bar.set_facecolor('#F44336')
        ax.axhline(y=-50, color='green', linestyle='--', linewidth=0.8, alpha=0.5)
        ax.axhline(y=-70, color='orange', linestyle='--', linewidth=0.8, alpha=0.5)
        ax.set_ylabel('Avg WiFi RSSI (dBm)')
        ax.set_title('WiFi Signal per Goal')
        ax.set_xticks(x)
        ax.set_xticklabels(labels, rotation=45, fontsize=8)
        ax.set_xlabel('Goal ID')
        ax.grid(True, alpha=0.3, axis='y')
    else:
        ax = axes[1, 1]
        ax.bar(x, avg_speeds, color='#FFA726', alpha=0.8)
        ax.set_ylabel('Avg Speed (m/s)')
        ax.set_title('Average Speed (GUIDED)')
        ax.set_xticks(x)
        ax.set_xticklabels(labels, rotation=45, fontsize=8)
        ax.set_xlabel('Goal ID')
        ax.grid(True, alpha=0.3, axis='y')
    
    _add_reading_guide(fig,
        '【阅读指南】左上: 各航点平均横向偏差|CTE|，橙虚线=良好阈值0.3m，红色柱=超标(>0.5m)。\n'
        '右上: 各航点平均航向误差，橙虚线=良好阈值10°，红色柱=超标(>30°)。\n'
        '左下: 最近到达距离，红虚线=到达阈值1.5m，柱体低于红线表示成功到达。\n'
        '右下: 各航点WiFi信号或平均速度，用于发现特定航点的异常。')
    plt.savefig(output_path / 'per_goal_stats.png', dpi=150)
    plt.close()
    print(f"   📈 每航点统计: {output_path / 'per_goal_stats.png'}")


def plot_altitude_3d(data: list, output_path: Path, header_info: dict = None):
    """绘制 3D 高度层跟踪、垂向速度与椭球包络比图 (仅 3D 载具生成)"""
    if not HAS_MATPLOTLIB or not data or 'pose_z' not in data[0]:
        return
    prof = _get_airframe(
        (header_info or {}).get('vehicle_type', 'usv_diff'),
        (header_info or {}).get('platform_mode', '2d'),
    )
    zs = [float(d.get('pose_z', 0.0)) for d in data if isinstance(d.get('pose_z'), (int, float))]
    if not prof.get('is_3d') and (not zs or max(abs(z) for z in zs) < 0.35):
        return

    usv_id = header_info.get('usv_id', 'unknown') if header_info else 'unknown'
    t = [d['timestamp'] - data[0]['timestamp'] for d in data]
    fig, axes = plt.subplots(3, 1, figsize=(13, 9), sharex=True)
    fig.suptitle(f'3D Altitude & Safety Envelope - {usv_id} ({prof["label"]})', fontsize=14, fontweight='bold')

    ax = axes[0]
    ax.plot(t, [d.get('pose_z', 0.0) for d in data], color='#00BCD4', lw=1.5, label='Pose Z (m)')
    if 'target_z' in data[0]:
        ax.plot(t, [d.get('target_z', 0.0) for d in data], color='#FF9800', ls='--', lw=1.2, label='Target Z (m)')
    ax.set_ylabel('Altitude Z (m)')
    ax.legend(loc='upper right', fontsize=8)
    ax.grid(True, alpha=0.3)

    ax = axes[1]
    ax.plot(t, [d.get('velocity_z', 0.0) for d in data], color='#2196F3', lw=1.2, label='Actual Vz (m/s)')
    if 'cmd_vz' in data[0]:
        ax.plot(t, [d.get('cmd_vz', 0.0) for d in data], color='#E91E63', ls='--', lw=1.0, alpha=0.85, label='Cmd Vz (m/s)')
    ax.axhline(y=0.0, color='grey', lw=0.6)
    ax.set_ylabel('Vertical Vel (m/s)')
    ax.legend(loc='upper right', fontsize=8)
    ax.grid(True, alpha=0.3)

    ax = axes[2]
    ellip = [float(d['min_ellipsoid_sep_ratio']) if isinstance(d.get('min_ellipsoid_sep_ratio'), (int, float))
             and 0 < d['min_ellipsoid_sep_ratio'] < 20 else float('nan') for d in data]
    ax.plot(t, ellip, color='#4CAF50', lw=1.3, label='Min Ellipsoid Ratio E')
    ax.axhline(y=1.0, color='#FF9800', ls='--', lw=1.1, label='Safe Envelope E=1.0x')
    ax.axhline(y=0.7, color='#F44336', ls=':', lw=1.0, label='Intrusion Alert E=0.7x')
    ax.set_ylabel('Ellipsoid Ratio E')
    ax.set_xlabel('Time (s)')
    ax.legend(loc='upper right', fontsize=8)
    ax.grid(True, alpha=0.3)

    plt.savefig(output_path / 'altitude_3d.png', dpi=150)
    plt.close()
    print(f"   📈 3D 高度与包络图: {output_path / 'altitude_3d.png'}")


def _quick_scan_usv_id(log_file: Path) -> str:
    """快速扫描 CSV 或 JSONL 文件头，提取 USV ID（不加载全部数据）"""
    usv_id = 'unknown'
    name = log_file.name
    if name.endswith('.jsonl') or name.endswith('.jsonl.gz'):
        try:
            opener = (lambda fp: io.TextIOWrapper(gzip.open(fp, 'rb'), encoding='utf-8', errors='replace')) \
                if name.endswith('.gz') else (lambda fp: open(fp, 'r', encoding='utf-8', errors='replace'))
            with opener(log_file) as f:
                first = f.readline().strip()
                if first:
                    obj = json.loads(first)
                    ns = str(obj.get('namespace', '')).strip('/')
                    if ns:
                        return ns
        except Exception:
            pass
    try:
        with _open_log(str(log_file)) as f:
            for _ in range(30):  # 只读前 30 行
                line = f.readline()
                if not line:
                    break
                low = line.lower().lstrip()
                if low.startswith('#') and 'usv' in low and 'id' in low:
                    _, _, val = line.partition(':')
                    val = val.strip()
                    if val:
                        usv_id = val
                        break
    except Exception:
        pass
    # 如果头部没找到，尝试从路径提取
    if usv_id == 'unknown':
        import re as _re
        m = _re.search(r'(usv_\d+)', str(log_file))
        if m:
            usv_id = m.group(1)
    return usv_id


def analyze_merged_logs(log_files: list, batch_mode: bool = True):
    """
    合并同一 USV 的多个日志文件并统一分析。

    将多个 CSV 的数据按时间戳排序拼接，生成一份合并的分析报告和图表。
    """
    if not log_files:
        return False, None

    # 加载并合并所有数据，标记每条记录所属的任务索引
    all_data = []
    all_headers = []
    task_names = []
    for task_idx, lf in enumerate(log_files):
        data, header_info = load_csv(str(lf))
        if data:
            for d in data:
                d['_task_idx'] = task_idx
            all_data.extend(data)
            all_headers.append(header_info)
            t_name = header_info.get('task_name', '')
            if t_name and t_name not in task_names:
                task_names.append(t_name)

    if len(all_data) < 10:
        print("⚠️  合并后数据量太少，无法分析")
        return False, None

    # 按时间戳排序（多文件时间可能交替）
    all_data.sort(key=lambda d: d['timestamp'])

    # 构建合并后的 header_info（取第一个文件的基本信息）
    merged_header = dict(all_headers[0])
    if task_names:
        merged_header['task_name'] = ' → '.join(task_names)

    usv_id = merged_header.get('usv_id', 'unknown')

    # 输出目录：使用 USV ID + 首尾文件名组合
    first_stem = log_files[0].stem
    parent_dir = log_files[0].parent
    output_name = f"{first_stem}_merged_{len(log_files)}tasks"
    output_path = parent_dir / output_name
    output_path.mkdir(parents=True, exist_ok=True)

    _rl_metrics_cache.clear()
    print(f"\n🔗 合并 {usv_id} 的 {len(log_files)} 个任务日志 ({len(all_data)} 条记录)")
    for lf in log_files:
        print(f"   📄 {lf.name}")

    report_path = output_path / 'analysis_report.txt'
    report_buffer = io.StringIO()
    report_buffer.write("USV nav log analysis report (MERGED)\n")
    report_buffer.write(f"USV: {usv_id}\n")
    report_buffer.write(f"Merged files: {len(log_files)}\n")
    for lf in log_files:
        report_buffer.write(f"  - {lf}\n")
    report_buffer.write(f"Generated: {datetime.now().strftime('%Y-%m-%d %H:%M:%S')}\n")
    report_buffer.write(f"Output dir: {output_path}\n")
    report_buffer.write(f"Total records: {len(all_data)}\n\n")

    with contextlib.redirect_stdout(TeeStdout(sys.stdout, report_buffer)):
        analyze_statistics(all_data, merged_header)
        find_yaw_offset(all_data)

        if HAS_MATPLOTLIB:
            print("\n📊 生成图表...")
            plot_trajectory(all_data, output_path, merged_header)
            plot_velocity(all_data, output_path, merged_header)
            plot_heading_comparison(all_data, output_path)
            plot_control_commands(all_data, output_path, merged_header)
            plot_rl_analysis(all_data, output_path, merged_header)
            plot_mpc_debug(all_data, output_path)
            plot_errors(all_data, output_path)
            plot_v6_adaptive_tau(all_data, output_path, merged_header)
            plot_v8_ampc(all_data, output_path, merged_header)
            plot_neighbor_distances(all_data, output_path, merged_header)
            plot_altitude_3d(all_data, output_path, merged_header)
            plot_wifi_signal(all_data, output_path, merged_header)
            plot_dashboard(all_data, output_path, merged_header)
            plot_per_goal_stats(all_data, output_path, merged_header)
            print(f"\n✅ 图表已保存到: {output_path}")

    report_path.write_text(report_buffer.getvalue(), encoding='utf-8')
    print(f"   📝 说明文件: {report_path}")

    # 提取 HTML 报告数据
    report_data = None
    if HAS_HTML_REPORT:
        try:
            report_data = extract_report_data(all_data, merged_header)
            report_data['csv_name'] = f"{usv_id} ({len(log_files)} tasks)"
            if not batch_mode:
                _cli_lang = 'en' if ('--lang' in sys.argv and sys.argv[sys.argv.index('--lang') + 1].lower().startswith('en')) else 'zh'
                html_path = generate_html_report(report_data, output_path,
                                                  csv_name=report_data['csv_name'], lang=_cli_lang)
                print(f"   🌐 HTML报告: {html_path}")
                print(f"   💡 浏览器打开: file://{html_path.resolve()}")
        except Exception as e:
            print(f"   ⚠️  HTML报告数据提取失败: {e}")
            report_data = None

    return True, report_data


def _find_log_files(directory: Path) -> list:
    """在目录中查找 nav_log_*.csv(.gz) 日志文件；若无则回退查找 policy_trace_*.jsonl(.gz)"""
    csv_files = list(directory.rglob('nav_log_*.csv'))
    gz_files = list(directory.rglob('nav_log_*.csv.gz'))
    csv_stems = {f.name.replace('.csv.gz', '.csv') for f in gz_files}
    csv_files = [f for f in csv_files if f.name not in csv_stems]
    found = sorted(csv_files + gz_files, key=lambda f: f.stat().st_mtime)
    if found:
        return found
    jsonl_files = list(directory.rglob('policy_trace_*.jsonl'))
    jsonl_gz = list(directory.rglob('policy_trace_*.jsonl.gz'))
    j_stems = {f.name.replace('.jsonl.gz', '.jsonl') for f in jsonl_gz}
    jsonl_files = [f for f in jsonl_files if f.name not in j_stems]
    return sorted(jsonl_files + jsonl_gz, key=lambda f: f.stat().st_mtime)


def _find_latest_session_files(directory: Path, window_sec: float = 180.0) -> list:
    """自动识别最新一次集群航行会话的全部载具日志（优先同批最新 nav_log，其次同批最新 policy_trace）"""
    csv_files = list(directory.glob('nav_log_*.csv')) + list(directory.glob('nav_log_*.csv.gz'))
    csv_stems = {f.name.replace('.csv.gz', '.csv') for f in csv_files if f.name.endswith('.csv.gz')}
    csv_files = [f for f in csv_files if not (f.name.endswith('.csv') and f.name in csv_stems)]

    trace_files = list(directory.glob('policy_trace_*.jsonl')) + list(directory.glob('policy_trace_*.jsonl.gz'))
    tr_stems = {f.name.replace('.jsonl.gz', '.jsonl') for f in trace_files if f.name.endswith('.jsonl.gz')}
    trace_files = [f for f in trace_files if not (f.name.endswith('.jsonl') and f.name in tr_stems)]
    # 过滤掉无实质动作记录的极小 trace 文件 (< 1KB)
    trace_files = [f for f in trace_files if f.stat().st_size >= 1024]

    latest_csv_t = max((f.stat().st_mtime for f in csv_files), default=0.0)
    latest_tr_t = max((f.stat().st_mtime for f in trace_files), default=0.0)
    pool = csv_files if latest_csv_t >= latest_tr_t and csv_files else trace_files
    if not pool:
        return []
    anchor_t = max(f.stat().st_mtime for f in pool)
    cohort = [f for f in pool if (anchor_t - f.stat().st_mtime) <= window_sec]
    # 每个 usv_XX 取该窗口内最新的一份
    by_uid: dict[str, Path] = {}
    for f in sorted(cohort, key=lambda x: x.stat().st_mtime):
        by_uid[_quick_scan_usv_id(f)] = f
    return [by_uid[k] for k in sorted(by_uid.keys())]


def main():
    # 确定日志路径 — 支持多个参数及 --latest-session / --output-dir / --lang
    log_files = []
    latest_session = False
    custom_out_dir: Path | None = None
    report_lang = 'zh'
    raw_args = sys.argv[1:]
    idx_arg = 0
    pos_args = []
    while idx_arg < len(raw_args):
        a = raw_args[idx_arg]
        if a == '--latest-session':
            latest_session = True
            idx_arg += 1
        elif a in ('--output-dir', '-o') and idx_arg + 1 < len(raw_args):
            custom_out_dir = Path(raw_args[idx_arg + 1])
            idx_arg += 2
        elif a == '--lang' and idx_arg + 1 < len(raw_args):
            cand_lang = str(raw_args[idx_arg + 1]).strip().lower()
            report_lang = 'en' if cand_lang.startswith('en') else 'zh'
            idx_arg += 2
        else:
            pos_args.append(a)
            idx_arg += 1

    if latest_session:
        base_dir = Path(pos_args[0]) if pos_args else (Path.home() / 'usv_logs')
        if not base_dir.exists():
            print(f"❌ 未找到日志目录: {base_dir}")
            sys.exit(1)
        log_files = _find_latest_session_files(base_dir)
        if not log_files:
            print(f"❌ 在 {base_dir} 中未找到可用会话日志")
            sys.exit(1)
        print(f"📂 自动锁定最新集群会话 ({len(log_files)} 架/艘载具): {[f.name for f in log_files]}")
    elif pos_args:
        for arg in pos_args:
            p = Path(arg)
            if not p.exists():
                print(f"⚠️  路径不存在，已跳过: {p}")
                continue
            if p.is_dir():
                found = _find_log_files(p)
                if found:
                    log_files.extend(found)
                else:
                    print(f"⚠️  目录下未找到日志: {p}")
            else:
                log_files.append(p)
    else:
        log_dir = Path.home() / 'usv_logs'
        if not log_dir.exists():
            print("❌ 未找到日志目录: ~/usv_logs")
            sys.exit(1)
        log_files = _find_latest_session_files(log_dir) or _find_log_files(log_dir)
        if not log_files:
            print("❌ 未找到日志文件")
            sys.exit(1)
        print(f"📂 自动发现 {len(log_files)} 个日志文件")

    if not log_files:
        print("❌ 未找到任何可用日志文件")
        sys.exit(1)

    # === 按 USV ID 分组，同一 USV 的多个任务日志合并分析 ===
    from collections import OrderedDict
    usv_groups = OrderedDict()
    for lf in log_files:
        uid = _quick_scan_usv_id(lf)
        usv_groups.setdefault(uid, []).append(lf)

    # 统计合并信息
    merged_count = sum(1 for files in usv_groups.values() if len(files) > 1)
    if merged_count > 0:
        print(f"\n🔗 检测到 {merged_count} 个 USV 有多任务日志，将合并分析:")
        for uid, files in usv_groups.items():
            if len(files) > 1:
                print(f"   {uid}: {len(files)} 个文件")

    total_analyses = len(usv_groups)
    batch_mode = total_analyses > 1
    all_report_data = []

    for idx, (uid, group_files) in enumerate(usv_groups.items(), start=1):
        if batch_mode:
            print("\n" + "="*60)
            print(f"[{idx}/{total_analyses}] USV: {uid} ({len(group_files)} 个文件)")
            print("="*60)

        if len(group_files) == 1:
            # 单文件：沿用原有逻辑
            result = analyze_log_file(group_files[0], batch_mode=batch_mode)
        else:
            # 多文件：合并后统一分析
            result = analyze_merged_logs(group_files, batch_mode=batch_mode)

        if isinstance(result, tuple):
            success, report_data = result
        else:
            success, report_data = result, None
        if report_data:
            all_report_data.append(report_data)

    # 多载具模式: 生成合并 HTML 报告
    if batch_mode and HAS_HTML_REPORT and len(all_report_data) >= 1:
        try:
            if custom_out_dir is not None:
                multi_output = custom_out_dir
            else:
                multi_output = log_files[0].parent.parent if log_files[0].parent.name.startswith(('nav_log_', 'policy_trace_')) else log_files[0].parent
                multi_output = multi_output / 'multi_report'
            multi_output.mkdir(parents=True, exist_ok=True)
            v_labels = sorted({
                str(rd.get('info', {}).get('vehicle_label') or rd.get('vehicle_label') or '载具')
                for rd in all_report_data
            })
            fleet_desc = '/'.join(v_labels) if v_labels else ('Swarm' if report_lang == 'en' else '集群')
            title = (
                f'Heterogeneous Swarm Navigation Report ({len(all_report_data)} Vehicles · {fleet_desc})'
                if report_lang == 'en'
                else f'异构集群多航次分析报告 ({len(all_report_data)} 载具 · {fleet_desc})'
            )
            html_path = generate_multi_html_report(all_report_data, multi_output, title=title, lang=report_lang)
            print(f"\n🌐 多载具合并HTML报告: {html_path}")
            print(f"💡 浏览器打开: file://{html_path.resolve()}")
        except Exception as e:
            print(f"⚠️  多载具 HTML报告生成失败: {e}")
            import traceback; traceback.print_exc()

    print("\n" + "="*60)
    print(f"分析完成! ({len(all_report_data)}/{total_analyses} 个USV分析成功)")
    print("="*60)


if __name__ == '__main__':
    main()
