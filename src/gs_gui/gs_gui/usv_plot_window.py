#!/usr/bin/env python3
# -*- coding: utf-8 -*-
#
# Copyright (c) 2026 chenhangwei
# 
# This file is part of the USV Workspace project.
# 
# Implementation of usv plot window.
#
# Author: chenhangwei
# Date: 2026-01-26
from PyQt5.QtWidgets import (
    QDialog, QVBoxLayout, QCheckBox, QHBoxLayout,
    QPushButton, QLabel, QSlider, QGroupBox, QMessageBox, QWidget, QMenu, QAction,
    QStackedWidget, QDoubleSpinBox, QComboBox, QFormLayout, QDialogButtonBox,
    QListWidget, QListWidgetItem, QFrame, QSizePolicy
)
from PyQt5.QtCore import QTimer, Qt, QPointF, QRectF
from PyQt5.QtCore import Qt as QtCore
from PyQt5.QtGui import (
    QPainter, QPen, QBrush, QColor, QPolygonF, QFont, QLinearGradient, QRadialGradient, QPainterPath
)
from matplotlib.backends.backend_qt5agg import FigureCanvasQTAgg as FigureCanvas, NavigationToolbar2QT
from matplotlib.figure import Figure
from matplotlib.markers import MarkerStyle
from matplotlib.path import Path as MplPath
from math import cos, sin, pi, atan2, sqrt, hypot, radians, degrees, tan
import matplotlib.pyplot as plt
import matplotlib.patches as patches
from matplotlib.patches import Polygon as MplPolygon
from matplotlib.transforms import offset_copy
import numpy as np
import time
import datetime
from gs_gui.i18n import is_english, t as _i18n_t

# Configure matplotlib CJK-first font list (auto-detect installed CJK fonts to prevent '□□□' boxes in 2D view)
def _configure_matplotlib_cjk_fonts():
    import matplotlib.font_manager as fm
    preferred_cjk = [
        'WenQuanYi Micro Hei',
        'WenQuanYi Zen Hei',
        'Noto Sans CJK SC',
        'Noto Sans SC',
        'Source Han Sans SC',
        'Microsoft YaHei',
        'SimHei',
        'PingFang SC',
        'Droid Sans Fallback',
        'Arial Unicode MS',
    ]
    installed = {f.name for f in fm.fontManager.ttflist}
    ordered = [name for name in preferred_cjk if name in installed]
    # DejaVu Sans 放在 CJK 字体之后作为数学与箭头等特殊符号兜底
    ordered.extend(['DejaVu Sans', 'sans-serif'])
    plt.rcParams['font.sans-serif'] = ordered
    plt.rcParams['axes.unicode_minus'] = False


_configure_matplotlib_cjk_fonts()


# =====================================================================
# 跨平台纯几何矢量符号引擎 (Qt QPainter + Matplotlib MplPath)
# 彻底摆脱 WSLg / Linux 无彩色 Emoji 字体导致的方框乱码问题
# =====================================================================
AIRFRAME_REACH_FALLBACK = {
    'bionic_airship': 15.0,
    'airship': 15.0,
    'bionic_dolphin': 2.8,
    'dolphin': 2.8,
    'flying_sphere': 1.5,
    'vector_sphere': 1.5,
    'sphere': 1.5,
    'uav': 1.5,
    'usv_diff': 0.8,
    'usv_boat': 0.8,
    'usv': 0.8,
}


def wind_speed_color_hex(speed_mps: float) -> str:
    """按蒲福风级返回风矢量配色：微风浅青 / 3级绿 / 4级琥珀黄 / 5级+橙红。"""
    s = float(speed_mps)
    if s >= 8.0:
        return '#FF7043'
    if s >= 5.5:
        return '#FFCA28'
    if s >= 3.4:
        return '#66BB6A'
    return '#26C6DA'


def extract_battery_status(usv: dict):
    """提取载具电量百分比 (0~100 或 None)、显示文案与分级配色。"""
    if not isinstance(usv, dict):
        return None, '--%', '#90A4AE'
    raw = usv.get('battery_percentage', None)
    try:
        pct = float(raw) if raw is not None else -1.0
    except (TypeError, ValueError):
        pct = -1.0
    if not (0.0 <= pct <= 100.0) or (pct <= 0.0 and float(usv.get('battery_voltage', 0.0) or 0.0) <= 0.1):
        return None, '--%', '#90A4AE'
    if pct >= 50.0:
        col = '#00E676'
    elif pct >= 20.0:
        col = '#FFB300'
    else:
        col = '#FF5252'
    return pct, f'{pct:.0f}%', col


def draw_qt_battery_icon(painter: QPainter, x: float, cy: float, pct, color_hex: str):
    """在 3D 设备标识内绘制纯矢量电池图标（外框 + 正极帽 + 动态电格，总宽 17px，高 9px）。"""
    bw, bh = 14.0, 9.0
    by = cy - bh * 0.5
    col = QColor(color_hex)
    painter.save()
    painter.setPen(QPen(col, 1.1))
    painter.setBrush(Qt.NoBrush)
    painter.drawRoundedRect(QRectF(x, by, bw, bh), 1.6, 1.6)
    # 右侧正极小凸点
    painter.setPen(Qt.NoPen)
    painter.setBrush(QBrush(col))
    painter.drawRoundedRect(QRectF(x + bw + 0.6, cy - 2.3, 2.0, 4.6), 0.7, 0.7)
    # 内部电量填充条
    if pct is not None:
        ratio = max(0.0, min(1.0, float(pct) / 100.0))
        fill_w = max(1.5, (bw - 3.6) * ratio) if ratio > 0.0 else 0.0
        if fill_w > 0.0:
            painter.drawRoundedRect(QRectF(x + 1.8, by + 1.8, fill_w, bh - 3.6), 0.8, 0.8)
    painter.restore()


def extract_fresh_wind_estimate(usv: dict, max_age_s: float = 3.5):
    """提取载具实时在线风场估计字典；静风 (<0.25 m/s) 或超时则返回 None。"""
    if not isinstance(usv, dict):
        return None
    we = usv.get('wind_estimate')
    if not isinstance(we, dict):
        return None
    stamp = we.get('stamp')
    if stamp is not None:
        try:
            if (time.monotonic() - float(stamp)) > max_age_s:
                return None
        except Exception:
            return None
    try:
        wx = float(we.get('wx', 0.0))
        wy = float(we.get('wy', 0.0))
        wz = float(we.get('wz', 0.0))
    except Exception:
        return None
    speed = hypot(wx, wy)
    if speed < 0.25:
        return None
    dir_deg = degrees(atan2(wy, wx)) % 360.0
    return {'wx': wx, 'wy': wy, 'wz': wz, 'speed': speed, 'dir_deg': dir_deg}


def resolve_usv_reach_xy_m(usv: dict, nav_target: dict = None) -> float:
    """读取载具当前生效的水平目标到达判定半径 (m)，用于绘制态势图到达阈值圈。"""
    if isinstance(nav_target, dict):
        try:
            nt_r = float(nav_target.get('reach_xy_threshold') or 0.0)
            if nt_r > 0.05:
                return nt_r
        except Exception:
            pass
    for key in ('reach_xy_threshold', 'nav_arrival_threshold'):
        try:
            v = float(usv.get(key) or 0.0)
            if v > 0.05:
                return v
        except Exception:
            pass
    vt = str(usv.get('vehicle_type', '') or '').strip().lower()
    if vt in AIRFRAME_REACH_FALLBACK:
        return float(AIRFRAME_REACH_FALLBACK[vt])
    pm = str(usv.get('platform_mode', '') or '').strip().lower()
    return 0.8 if pm == '2d' else 1.5


def extract_usv_function_badges(usv: dict, is_leader: bool = False, is_follower: bool = False, blink_on: bool = True) -> list:
    """从 USV 实时状态字典提取全部需要显示在图形上的功能矢量徽章列表。

    返回列表元素格式: `{'kind': str, 'color': '#RRGGBB', 'bg': '#RRGGBB', 'tip': str, 'pulse': bool}`
    第 0 个徽章恒为解锁/加锁/保护锁止小锁符号！
    """
    badges = []

    # 1. 核心武装锁状态 (小锁符号: 开锁/闭锁/保护盾锁/同步中)
    prot_locked = bool(usv.get('protection_locked', False))
    armed = bool(usv.get('armed', False))
    arm_pend = usv.get('arm_cmd_pending')

    if prot_locked:
        badges.append({
            'kind': 'lock_shield',
            'color': '#FF6D00',
            'bg': '#2C1408',
            'tip': '降落电机保护锁止 (需手动解锁)',
            'pulse': not blink_on,
        })
    elif arm_pend == 'arm' and not armed:
        badges.append({
            'kind': 'lock_open',
            'color': '#00E5FF' if blink_on else '#80DEEA',
            'bg': '#0A2836',
            'tip': '正在解锁 (Arming...)',
            'pulse': True,
        })
    elif arm_pend == 'disarm' and armed:
        badges.append({
            'kind': 'lock_closed',
            'color': '#FFB300' if blink_on else '#FFE082',
            'bg': '#2E2106',
            'tip': '正在加锁 (Disarming...)',
            'pulse': True,
        })
    elif armed:
        badges.append({
            'kind': 'lock_open',
            'color': '#00E676',
            'bg': '#0B2E1B',
            'tip': '已解锁 (Armed)',
            'pulse': False,
        })
    else:
        badges.append({
            'kind': 'lock_closed',
            'color': '#FF5252',
            'bg': '#2E1014',
            'tip': '已加锁 (Disarmed)',
            'pulse': False,
        })

    # 2. 飞控模式符号 (OFFBOARD / HOLD / STABILIZED / POSCTL / RTL)
    mode_raw = str(usv.get('mode', '') or '').strip().upper()
    nav_state = int(usv.get('nav_state', -1) if usv.get('nav_state') is not None else -1)
    if nav_state == 14 or 'OFFBOARD' in mode_raw or 'GUIDED' in mode_raw:
        badges.append({'kind': 'mode_offboard', 'color': '#00E5FF', 'bg': '#092834', 'tip': 'OFFBOARD 自主制导', 'pulse': False})
    elif 'HOLD' in mode_raw or 'LOITER' in mode_raw or nav_state == 4:
        badges.append({'kind': 'mode_hold', 'color': '#FFB300', 'bg': '#2E2208', 'tip': 'HOLD 定点驻留', 'pulse': False})
    elif 'RTL' in mode_raw or 'RETURN' in mode_raw or nav_state == 5:
        badges.append({'kind': 'mode_rtl', 'color': '#FF9100', 'bg': '#2E1A08', 'tip': 'RTL 自动返航', 'pulse': False})
    elif 'POSCTL' in mode_raw or 'POSITION' in mode_raw or nav_state == 2:
        badges.append({'kind': 'mode_posctl', 'color': '#64B5F6', 'bg': '#0F2338', 'tip': 'POSCTL 位置控制', 'pulse': False})
    elif 'STAB' in mode_raw or 'MANUAL' in mode_raw or nav_state in (0, 1, 15):
        badges.append({'kind': 'mode_stabilized', 'color': '#B388FF', 'bg': '#1F1433', 'tip': 'STABILIZED 增稳模式', 'pulse': False})

    # 3. 3D 垂直起飞 / 降落 / 起飞就绪 / 海豚实时翻滚符号
    vt = str(usv.get('vehicle_type', '') or '').strip().lower()
    pm = str(usv.get('platform_mode', '') or '').strip().lower()
    is_3d = (pm == '3d') or vt in ('bionic_airship', 'airship', 'bionic_dolphin', 'dolphin', 'flying_sphere', 'vector_sphere', 'sphere', 'uav')
    fa = str(usv.get('flight_action') or 'idle').strip().lower()
    is_barrel_rolling = bool(usv.get('barrel_rolling', False))
    barrel_roll_dir = int(usv.get('barrel_roll_dir', 0) or 0)
    if fa == 'takeoff':
        badges.append({'kind': 'flight_takeoff', 'color': '#00E676', 'bg': '#0A2E1A', 'tip': '正在垂直起飞', 'pulse': not blink_on})
    elif fa == 'land':
        badges.append({'kind': 'flight_land', 'color': '#FF9100', 'bg': '#2E1B08', 'tip': '正在垂直降落', 'pulse': not blink_on})
    elif is_3d and armed and bool(usv.get('takeoff_ready', False)):
        badges.append({'kind': 'flight_ready', 'color': '#1DE9B6', 'bg': '#092B24', 'tip': '3D 起飞高度已到位', 'pulse': False})

    if is_barrel_rolling:
        roll_col = '#00E5FF' if barrel_roll_dir >= 0 else '#FF4081'
        roll_bg = '#062B38' if barrel_roll_dir >= 0 else '#320B1D'
        roll_dir_txt = '+360° 右滚' if barrel_roll_dir >= 0 else '-360° 左滚'
        badges.append({
            'kind': 'flight_barrel_roll',
            'color': roll_col,
            'bg': roll_bg,
            'tip': f'海豚正在执行横滚一周 ({roll_dir_txt})',
            'pulse': not blink_on,
            'roll_dir': barrel_roll_dir,
        })

    # 4. 编队领队 / 跟随者 / 离群独立符号
    if is_leader:
        badges.append({'kind': 'role_leader', 'color': '#FFD700', 'bg': '#2E2606', 'tip': '编队领队 (Leader)', 'pulse': False})
    elif is_follower:
        badges.append({'kind': 'role_follower', 'color': '#40C4FF', 'bg': '#0B2434', 'tip': '编队跟随 (Follower)', 'pulse': False})
    elif bool(usv.get('excluded_from_cluster', False)):
        badges.append({'kind': 'role_departed', 'color': '#FF8A65', 'bg': '#2E1812', 'tip': '离群独立控制', 'pulse': False})

    # 5. 任务机动 / 临时让位 / 暂停 / 随机巡航符号
    nav_target = usv.get('nav_target_cache')
    cc_state = str(usv.get('cluster_task_state') or 'idle').lower()
    if bool(usv.get('yielding_active', False)) or (isinstance(nav_target, dict) and bool(nav_target.get('is_yield_task', False))):
        badges.append({'kind': 'task_yield', 'color': '#FFCA28', 'bg': '#2E2206', 'tip': '目标点占用临时让位中', 'pulse': not blink_on})
    elif cc_state == 'paused' or (isinstance(nav_target, dict) and bool(nav_target.get('paused', False))):
        badges.append({'kind': 'task_paused', 'color': '#FFD54F', 'bg': '#2E250A', 'tip': '任务已暂停', 'pulse': False})
    elif isinstance(nav_target, dict):
        m_type_cur = int(nav_target.get('maneuver_type', 0) or 0)
        if m_type_cur == 1:
            badges.append({'kind': 'task_orbit', 'color': '#FFAB40', 'bg': '#2E1D08', 'tip': '盘旋绕圈机动', 'pulse': False})
        elif m_type_cur == 2 and not is_barrel_rolling:
            badges.append({'kind': 'task_orbit', 'color': '#40C4FF', 'bg': '#0A2536', 'tip': '航段预设横滚机动 (待触发/已完成)', 'pulse': False})
        if int(nav_target.get('nav_mode', 0) or 0) == 1:
            badges.append({'kind': 'task_sync', 'color': '#FFD740', 'bg': '#2B2408', 'tip': '同步等待航点', 'pulse': False})
    if bool(usv.get('random_run_active', False)):
        badges.append({'kind': 'task_random', 'color': '#EA80FC', 'bg': '#281130', 'tip': '围栏随机巡航中', 'pulse': False})

    # 6. 外设激活符号: LED 灯光 / 传染模式 / 声音扬声器 / 颈部摆动
    led_st = usv.get('led_status')
    if isinstance(led_st, dict):
        led_mode = str(led_st.get('mode') or '').lower()
        rgb = led_st.get('color') or [0, 0, 0]
        if led_mode not in ('led_off', 'off', 'none', 'disabled') and len(rgb) >= 3 and sum(rgb[:3]) > 20:
            led_hex = '#{:02x}{:02x}{:02x}'.format(
                max(60, min(255, int(rgb[0]))),
                max(60, min(255, int(rgb[1]))),
                max(60, min(255, int(rgb[2]))),
            )
            is_inf = bool(usv.get('led_infected', False) or usv.get('led_infection_enabled', False))
            badges.append({
                'kind': 'periph_led_infect' if is_inf else 'periph_led',
                'color': led_hex,
                'bg': '#1A1F28',
                'tip': f"LED 灯光 ({led_mode})" + (" + 传染模式" if is_inf else ""),
                'pulse': False,
            })

    if bool(usv.get('sound_active', False)):
        badges.append({'kind': 'periph_sound', 'color': '#69F0AE', 'bg': '#0C2B1D', 'tip': '声音播报开启', 'pulse': False})
    if bool(usv.get('neck_active', False)):
        badges.append({'kind': 'periph_neck', 'color': '#FF80AB', 'bg': '#2E1220', 'tip': '颈部摆动开启', 'pulse': False})

    # 7. 异常告警符号 (Failsafe / 低电量 / 飞控断连)
    failsafe = bool(usv.get('failsafe', False))
    fc_conn = bool(usv.get('fc_connected', True))
    batt_pct = float(usv.get('battery_percentage', 100.0) or 0.0)
    if failsafe or not fc_conn:
        badges.append({'kind': 'alert_warn', 'color': '#FF1744', 'bg': '#330812', 'tip': '飞控告警 / 失控保护', 'pulse': not blink_on})
    elif 0.0 < batt_pct < 20.0:
        badges.append({'kind': 'alert_battery', 'color': '#FF5252', 'bg': '#2E1010', 'tip': f'低电量告警 ({batt_pct:.0f}%)', 'pulse': not blink_on})

    return badges


def draw_qt_vector_badge(painter: QPainter, cx: float, cy: float, r: float, kind: str, fg_hex: str, bg_hex: str, pulse: bool = False):
    """使用纯 QPainter 几何图元绘制高对比度矢量功能符号徽章（零字体依赖）。"""
    painter.save()
    fg = QColor(fg_hex)
    bg = QColor(bg_hex)
    bg.setAlpha(225 if not pulse else 165)
    if pulse:
        fg = fg.lighter(120)

    # 外圆底托
    painter.setPen(QPen(fg, 1.3))
    painter.setBrush(QBrush(bg))
    painter.drawEllipse(QPointF(cx, cy), r, r)

    pen_main = QPen(fg, max(1.3, r * 0.19), Qt.SolidLine, Qt.RoundCap, Qt.RoundJoin)
    painter.setPen(pen_main)
    painter.setBrush(Qt.NoBrush)

    if kind in ('lock_open', 'lock_closed', 'lock_shield'):
        # 锁体矩形
        bw, bh = r * 0.92, r * 0.72
        bx, by = cx - bw * 0.5, cy - bh * 0.12
        body_fill = QColor(fg)
        body_fill.setAlpha(65)
        painter.setBrush(QBrush(body_fill))
        painter.drawRoundedRect(QRectF(bx, by, bw, bh), 1.6, 1.6)
        # 锁孔圆点
        painter.setPen(Qt.NoPen)
        painter.setBrush(QBrush(fg))
        painter.drawEllipse(QPointF(cx, by + bh * 0.52), max(1.1, r * 0.13), max(1.1, r * 0.13))
        # 锁梁 U 型弧
        painter.setPen(pen_main)
        painter.setBrush(Qt.NoBrush)
        sh_w, sh_h = bw * 0.62, r * 0.68
        if kind == 'lock_open':
            # 开锁：锁梁向上抬起且右侧断开旋转
            sh_rect = QRectF(cx - sh_w * 0.68, by - sh_h * 0.98, sh_w, sh_h)
            painter.drawArc(sh_rect, 25 * 16, 155 * 16)
            painter.drawLine(QPointF(sh_rect.left(), by - sh_h * 0.48), QPointF(sh_rect.left(), by))
        else:
            # 闭锁 / 保护盾锁：完整闭合锁梁
            sh_rect = QRectF(cx - sh_w * 0.5, by - sh_h * 0.78, sh_w, sh_h)
            painter.drawArc(sh_rect, 0, 180 * 16)
            painter.drawLine(QPointF(sh_rect.left(), by - sh_h * 0.38), QPointF(sh_rect.left(), by))
            painter.drawLine(QPointF(sh_rect.right(), by - sh_h * 0.38), QPointF(sh_rect.right(), by))
            if kind == 'lock_shield':
                # 外层橙红保护外环
                sh_pen = QPen(fg, 1.1, Qt.DashLine)
                painter.setPen(sh_pen)
                painter.drawEllipse(QPointF(cx, cy), r + 2.2, r + 2.2)

    elif kind == 'mode_offboard':
        # 自主制导飞镖箭头 (右上指向)
        poly = QPolygonF([
            QPointF(cx + r * 0.52, cy - r * 0.52),
            QPointF(cx - r * 0.52, cy - r * 0.08),
            QPointF(cx - r * 0.12, cy + r * 0.12),
            QPointF(cx + r * 0.08, cy + r * 0.52),
        ])
        fill_c = QColor(fg)
        fill_c.setAlpha(185)
        painter.setBrush(QBrush(fill_c))
        painter.drawPolygon(poly)

    elif kind == 'mode_hold':
        # 驻留双竖杠 ||
        dx, hh = r * 0.24, r * 0.44
        painter.drawLine(QPointF(cx - dx, cy - hh), QPointF(cx - dx, cy + hh))
        painter.drawLine(QPointF(cx + dx, cy - hh), QPointF(cx + dx, cy + hh))

    elif kind == 'mode_stabilized':
        # 增稳水平机翼 + 中心圆
        painter.drawLine(QPointF(cx - r * 0.58, cy), QPointF(cx + r * 0.58, cy))
        painter.drawEllipse(QPointF(cx, cy), r * 0.22, r * 0.22)

    elif kind == 'mode_posctl':
        # 十字准星
        painter.drawEllipse(QPointF(cx, cy), r * 0.38, r * 0.38)
        painter.drawLine(QPointF(cx - r * 0.60, cy), QPointF(cx + r * 0.60, cy))
        painter.drawLine(QPointF(cx, cy - r * 0.60), QPointF(cx, cy + r * 0.60))

    elif kind == 'mode_rtl':
        # 返航小房子屋顶 + 底座
        roof = QPolygonF([
            QPointF(cx - r * 0.52, cy + r * 0.02),
            QPointF(cx, cy - r * 0.52),
            QPointF(cx + r * 0.52, cy + r * 0.02),
        ])
        painter.drawPolyline(roof)
        painter.drawRect(QRectF(cx - r * 0.34, cy + r * 0.02, r * 0.68, r * 0.46))

    elif kind == 'flight_takeoff':
        # 垂直起飞：上箭头 + 起飞横线
        painter.drawLine(QPointF(cx, cy + r * 0.36), QPointF(cx, cy - r * 0.46))
        painter.drawLine(QPointF(cx, cy - r * 0.46), QPointF(cx - r * 0.32, cy - r * 0.12))
        painter.drawLine(QPointF(cx, cy - r * 0.46), QPointF(cx + r * 0.32, cy - r * 0.12))
        painter.drawLine(QPointF(cx - r * 0.42, cy + r * 0.52), QPointF(cx + r * 0.42, cy + r * 0.52))

    elif kind == 'flight_land':
        # 垂直降落：下箭头 + 着陆甲板线
        painter.drawLine(QPointF(cx, cy - r * 0.46), QPointF(cx, cy + r * 0.32))
        painter.drawLine(QPointF(cx, cy + r * 0.32), QPointF(cx - r * 0.32, cy - r * 0.02))
        painter.drawLine(QPointF(cx, cy + r * 0.32), QPointF(cx + r * 0.32, cy - r * 0.02))
        painter.drawLine(QPointF(cx - r * 0.46, cy + r * 0.50), QPointF(cx + r * 0.46, cy + r * 0.50))

    elif kind == 'flight_ready':
        # 3D 高度到位对勾 ✔
        painter.drawLine(QPointF(cx - r * 0.42, cy + r * 0.04), QPointF(cx - r * 0.10, cy + r * 0.38))
        painter.drawLine(QPointF(cx - r * 0.10, cy + r * 0.38), QPointF(cx + r * 0.46, cy - r * 0.34))

    elif kind == 'flight_barrel_roll':
        # 海豚正在 360° 翻滚：双旋回圆弧箭头 + 轴心点 + 外发光脉冲环
        arc_r = r * 0.50
        rect = QRectF(cx - arc_r, cy - arc_r, arc_r * 2.0, arc_r * 2.0)
        painter.drawArc(rect, 20 * 16, 135 * 16)
        painter.drawArc(rect, 200 * 16, 135 * 16)
        # 上左与下右双箭头尖端
        painter.drawLine(QPointF(cx - arc_r * 0.88, cy - arc_r * 0.38), QPointF(cx - arc_r * 0.42, cy - arc_r * 0.62))
        painter.drawLine(QPointF(cx - arc_r * 0.88, cy - arc_r * 0.38), QPointF(cx - arc_r * 0.86, cy + arc_r * 0.08))
        painter.drawLine(QPointF(cx + arc_r * 0.88, cy + arc_r * 0.38), QPointF(cx + arc_r * 0.42, cy + arc_r * 0.62))
        painter.drawLine(QPointF(cx + arc_r * 0.88, cy + arc_r * 0.38), QPointF(cx + arc_r * 0.86, cy - arc_r * 0.08))
        painter.setBrush(QBrush(fg))
        painter.drawEllipse(QPointF(cx, cy), r * 0.16, r * 0.16)
        if pulse:
            painter.setBrush(Qt.NoBrush)
            painter.setPen(QPen(fg.lighter(135), 1.2, Qt.DotLine))
            painter.drawEllipse(QPointF(cx, cy), r + 2.2, r + 2.2)

    elif kind == 'task_yield':
        # 目标点占用临时让位：双向侧移折线箭头 <->
        painter.drawLine(QPointF(cx - r * 0.52, cy), QPointF(cx + r * 0.52, cy))
        painter.drawLine(QPointF(cx - r * 0.52, cy), QPointF(cx - r * 0.22, cy - r * 0.28))
        painter.drawLine(QPointF(cx - r * 0.52, cy), QPointF(cx - r * 0.22, cy + r * 0.28))
        painter.drawLine(QPointF(cx + r * 0.52, cy), QPointF(cx + r * 0.22, cy - r * 0.28))
        painter.drawLine(QPointF(cx + r * 0.52, cy), QPointF(cx + r * 0.22, cy + r * 0.28))

    elif kind == 'role_leader':
        # 编队领队皇冠
        crown = QPolygonF([
            QPointF(cx - r * 0.50, cy + r * 0.36),
            QPointF(cx - r * 0.50, cy - r * 0.24),
            QPointF(cx - r * 0.18, cy + r * 0.06),
            QPointF(cx, cy - r * 0.42),
            QPointF(cx + r * 0.18, cy + r * 0.06),
            QPointF(cx + r * 0.50, cy - r * 0.24),
            QPointF(cx + r * 0.50, cy + r * 0.36),
        ])
        fill_c = QColor(fg)
        fill_c.setAlpha(155)
        painter.setBrush(QBrush(fill_c))
        painter.drawPolygon(crown)

    elif kind == 'role_follower':
        # 编队跟随双折角 >>
        for ox in (-r * 0.22, r * 0.16):
            painter.drawLine(QPointF(cx + ox - r * 0.16, cy - r * 0.34), QPointF(cx + ox + r * 0.16, cy))
            painter.drawLine(QPointF(cx + ox + r * 0.16, cy), QPointF(cx + ox - r * 0.16, cy + r * 0.34))

    elif kind == 'role_departed':
        # 离群独立分支箭头
        painter.drawLine(QPointF(cx - r * 0.42, cy + r * 0.36), QPointF(cx + r * 0.38, cy - r * 0.36))
        painter.drawLine(QPointF(cx + r * 0.38, cy - r * 0.36), QPointF(cx + r * 0.02, cy - r * 0.36))
        painter.drawLine(QPointF(cx + r * 0.38, cy - r * 0.36), QPointF(cx + r * 0.38, cy))

    elif kind == 'task_paused':
        # 任务暂停双竖条 + 外虚圈
        dx, hh = r * 0.22, r * 0.40
        painter.drawLine(QPointF(cx - dx, cy - hh), QPointF(cx - dx, cy + hh))
        painter.drawLine(QPointF(cx + dx, cy - hh), QPointF(cx + dx, cy + hh))

    elif kind == 'task_orbit':
        # 绕圈盘旋圆弧箭头
        arc_r = r * 0.46
        painter.drawArc(QRectF(cx - arc_r, cy - arc_r, arc_r * 2, arc_r * 2), 35 * 16, 285 * 16)
        painter.drawLine(QPointF(cx + arc_r * 0.85, cy - arc_r * 0.50), QPointF(cx + arc_r * 0.30, cy - arc_r * 0.55))

    elif kind == 'task_sync':
        # 同步等号 =
        painter.drawLine(QPointF(cx - r * 0.40, cy - r * 0.20), QPointF(cx + r * 0.40, cy - r * 0.20))
        painter.drawLine(QPointF(cx - r * 0.40, cy + r * 0.20), QPointF(cx + r * 0.40, cy + r * 0.20))

    elif kind == 'task_random':
        # 随机巡航折线
        pts = QPolygonF([
            QPointF(cx - r * 0.48, cy + r * 0.28),
            QPointF(cx - r * 0.12, cy - r * 0.30),
            QPointF(cx + r * 0.14, cy + r * 0.22),
            QPointF(cx + r * 0.48, cy - r * 0.28),
        ])
        painter.drawPolyline(pts)

    elif kind in ('periph_led', 'periph_led_infect'):
        # 发光彩色灯珠 + 光芒
        painter.setPen(Qt.NoPen)
        painter.setBrush(QBrush(fg))
        painter.drawEllipse(QPointF(cx, cy), r * 0.38, r * 0.38)
        painter.setPen(QPen(fg, 1.1))
        for ang in (0, 60, 120, 180, 240, 300):
            ra = radians(ang)
            painter.drawLine(
                QPointF(cx + cos(ra) * r * 0.50, cy + sin(ra) * r * 0.50),
                QPointF(cx + cos(ra) * r * 0.72, cy + sin(ra) * r * 0.72),
            )
        if kind == 'periph_led_infect':
            painter.setBrush(Qt.NoBrush)
            painter.setPen(QPen(fg.lighter(130), 1.0, Qt.DotLine))
            painter.drawEllipse(QPointF(cx, cy), r + 2.0, r + 2.0)

    elif kind == 'periph_sound':
        # 扬声器喇叭 + 声波弧
        spk = QPolygonF([
            QPointF(cx - r * 0.52, cy - r * 0.18),
            QPointF(cx - r * 0.28, cy - r * 0.18),
            QPointF(cx + r * 0.04, cy - r * 0.44),
            QPointF(cx + r * 0.04, cy + r * 0.44),
            QPointF(cx - r * 0.28, cy + r * 0.18),
            QPointF(cx - r * 0.52, cy + r * 0.18),
        ])
        fill_c = QColor(fg)
        fill_c.setAlpha(170)
        painter.setBrush(QBrush(fill_c))
        painter.drawPolygon(spk)
        painter.setBrush(Qt.NoBrush)
        painter.drawArc(QRectF(cx - r * 0.12, cy - r * 0.36, r * 0.52, r * 0.72), -55 * 16, 110 * 16)

    elif kind == 'periph_neck':
        # 颈部左右摆动双向圆弧
        painter.drawArc(QRectF(cx - r * 0.52, cy - r * 0.42, r * 1.04, r * 0.84), 25 * 16, 130 * 16)
        painter.drawLine(QPointF(cx - r * 0.46, cy - r * 0.16), QPointF(cx - r * 0.22, cy - r * 0.24))
        painter.drawLine(QPointF(cx + r * 0.46, cy - r * 0.16), QPointF(cx + r * 0.22, cy - r * 0.24))
        painter.drawLine(QPointF(cx, cy + r * 0.44), QPointF(cx, cy - r * 0.12))

    elif kind in ('alert_warn', 'alert_battery'):
        # 告警三角感叹号
        tri = QPolygonF([
            QPointF(cx, cy - r * 0.52),
            QPointF(cx + r * 0.50, cy + r * 0.42),
            QPointF(cx - r * 0.50, cy + r * 0.42),
        ])
        painter.drawPolygon(tri)
        painter.drawLine(QPointF(cx, cy - r * 0.18), QPointF(cx, cy + r * 0.14))
        painter.drawPoint(QPointF(cx, cy + r * 0.30))

    painter.restore()


def _build_mpl_padlock_paths():
    """构建 2D Matplotlib 专用纯几何矢量开锁/闭锁路径 (MplPath)，不依赖任何字体。"""
    # 锁体矩形 + 锁梁圆弧采样点
    def _make_lock(is_open: bool):
        verts = []
        codes = []
        # 锁体 [-0.55, -0.75] -> [0.55, 0.10]
        body = [(-0.55, -0.75), (0.55, -0.75), (0.55, 0.10), (-0.55, 0.10), (-0.55, -0.75)]
        verts.extend(body)
        codes.extend([MplPath.MOVETO] + [MplPath.LINETO] * 3 + [MplPath.CLOSEPOLY])
        # 锁梁外弧 + 内弧形成空心粗梁
        angles = np.linspace(0.0 if not is_open else 0.42, pi, 10)
        cx_s = -0.18 if is_open else 0.0
        cy_s = 0.26 if is_open else 0.10
        r_out, r_in = 0.40, 0.23
        outer = [(cx_s + r_out * cos(a), cy_s + r_out * sin(a)) for a in angles]
        inner = [(cx_s + r_in * cos(a), cy_s + r_in * sin(a)) for a in reversed(angles)]
        # 左腿直连锁体顶部
        sh_poly = [(-0.40 + cx_s, 0.10)] + outer + inner + [(-0.23 + cx_s, 0.10), (-0.40 + cx_s, 0.10)]
        verts.extend(sh_poly)
        codes.extend([MplPath.MOVETO] + [MplPath.LINETO] * (len(sh_poly) - 2) + [MplPath.CLOSEPOLY])
        return MplPath(verts, codes)

    return _make_lock(True), _make_lock(False)


def _build_mpl_barrel_roll_path():
    """构建 2D Matplotlib 专用纯几何双旋回翻滚矢量路径 (MplPath)，零字体依赖。"""
    verts = []
    codes = []
    for base_ang in (0.25, pi + 0.25):
        angs = np.linspace(base_ang, base_ang + 2.25, 10)
        r_arc = 0.78
        pts = [(r_arc * cos(a), r_arc * sin(a)) for a in angs]
        verts.append(pts[0])
        codes.append(MplPath.MOVETO)
        for p in pts[1:]:
            verts.append(p)
            codes.append(MplPath.LINETO)
        end_a = angs[-1]
        ex, ey = pts[-1]
        tx, ty = -sin(end_a), cos(end_a)
        nx, ny = -cos(end_a), -sin(end_a)
        verts.extend([
            (ex - 0.30 * tx + 0.22 * nx, ey - 0.30 * ty + 0.22 * ny),
            (ex, ey),
            (ex - 0.30 * tx - 0.22 * nx, ey - 0.30 * ty - 0.22 * ny),
        ])
        codes.extend([MplPath.LINETO, MplPath.MOVETO, MplPath.LINETO])
    return MplPath(verts, codes)


MPL_PADLOCK_OPEN_PATH, MPL_PADLOCK_CLOSED_PATH = _build_mpl_padlock_paths()
MPL_BARREL_ROLL_PATH = _build_mpl_barrel_roll_path()


MPL_BADGE_MARKERS = {
    'mode_offboard': '>',
    'mode_hold': 's',
    'mode_stabilized': 'D',
    'mode_posctl': 'P',
    'mode_rtl': 'h',
    'flight_takeoff': '^',
    'flight_land': 'v',
    'flight_ready': 'p',
    'flight_barrel_roll': MPL_BARREL_ROLL_PATH,
    'role_leader': '*',
    'role_follower': 'd',
    'role_departed': '<',
    'task_yield': 'D',
    'task_paused': 's',
    'task_orbit': '8',
    'task_sync': 'H',
    'task_random': 'X',
    'periph_led': 'o',
    'periph_led_infect': 'o',
    'periph_sound': 'D',
    'periph_neck': '^',
    'alert_warn': 'v',
    'alert_battery': 'v',
}


class ThreeDTargetDialog(QDialog):
    """在 3D / 2D 态势界面快速发送三维目标点的非侵入式对话框"""

    def __init__(self, usv_list, default_xyz=(0.0, 0.0, 0.0), preselected_id=None, parent=None):
        super().__init__(parent)
        self.setWindowTitle(_i18n_t("🎯 发送三维目标点 (3D Goal)", "🎯 Send 3D Goal"))
        self.setMinimumWidth(360)

        layout = QVBoxLayout(self)
        form = QFormLayout()

        self.usv_list_widget = QListWidget()
        self.usv_list_widget.setSelectionMode(QListWidget.MultiSelection)
        self.usv_list_widget.setMaximumHeight(140)

        online_items = [u for u in (usv_list or []) if u.get('connected', False)]
        if not online_items:
            online_items = list(usv_list or [])

        default_z = float(default_xyz[2])
        for u in online_items:
            uid = str(u.get('namespace', '')).lstrip('/')
            if not uid:
                continue
            vt = str(u.get('vehicle_type', '') or 'usv_diff')
            pm = str(u.get('platform_mode', '') or ('2d' if vt in ('usv', 'usv_diff', 'usv_boat') else '3d'))
            pos = u.get('position', {}) or {}
            text = f"{uid}  [{vt} | {pm.upper()}]  ({pos.get('x', 0.0):.1f}, {pos.get('y', 0.0):.1f}, {pos.get('z', 0.0):.1f})"
            item = QListWidgetItem(text)
            item.setData(Qt.UserRole, u)
            self.usv_list_widget.addItem(item)
            if preselected_id and uid == preselected_id:
                item.setSelected(True)
                if abs(default_z) < 1e-3 and pm == '3d':
                    default_z = float(u.get('default_altitude') or max(float(pos.get('z', 0.0)), 2.5))

        if self.usv_list_widget.count() > 0 and not self.usv_list_widget.selectedItems():
            self.usv_list_widget.item(0).setSelected(True)

        form.addRow(_i18n_t("目标个体 (可多选):", "Target Vehicles (Multi):"), self.usv_list_widget)

        self.coord_combo = QComboBox()
        self.coord_combo.addItem(_i18n_t("局部 ENU 坐标 (地面站 3D 场景直指)", "Local ENU (Direct 3D Scene)"), "local")
        self.coord_combo.addItem(_i18n_t("任务区域坐标 (叠加 Area Center 偏移)", "Mission Area (With Area Center Offset)"), "area")
        form.addRow(_i18n_t("参考坐标系:", "Reference Frame:"), self.coord_combo)

        self.spin_x = QDoubleSpinBox()
        self.spin_x.setRange(-5000.0, 5000.0)
        self.spin_x.setDecimals(2)
        self.spin_x.setSingleStep(0.5)
        self.spin_x.setSuffix(" m")
        self.spin_x.setValue(float(default_xyz[0]))
        form.addRow(_i18n_t("目标 X (东):", "Target X (East):"), self.spin_x)

        self.spin_y = QDoubleSpinBox()
        self.spin_y.setRange(-5000.0, 5000.0)
        self.spin_y.setDecimals(2)
        self.spin_y.setSingleStep(0.5)
        self.spin_y.setSuffix(" m")
        self.spin_y.setValue(float(default_xyz[1]))
        form.addRow(_i18n_t("目标 Y (北):", "Target Y (North):"), self.spin_y)

        self.spin_z = QDoubleSpinBox()
        self.spin_z.setRange(-500.0, 2000.0)
        self.spin_z.setDecimals(2)
        self.spin_z.setSingleStep(0.5)
        self.spin_z.setSuffix(" m")
        self.spin_z.setValue(default_z)
        form.addRow(_i18n_t("目标 Z (高/深):", "Target Z (Alt):"), self.spin_z)

        yaw_row = QHBoxLayout()
        self.chk_use_yaw = QCheckBox(_i18n_t("指定到达航向", "Specify Arrival Yaw"))
        self.spin_yaw_deg = QDoubleSpinBox()
        self.spin_yaw_deg.setRange(-180.0, 180.0)
        self.spin_yaw_deg.setDecimals(1)
        self.spin_yaw_deg.setSuffix(" °")
        self.spin_yaw_deg.setEnabled(False)
        self.chk_use_yaw.toggled.connect(self.spin_yaw_deg.setEnabled)
        yaw_row.addWidget(self.chk_use_yaw)
        yaw_row.addWidget(self.spin_yaw_deg)
        form.addRow(_i18n_t("航向约束:", "Yaw Constraint:"), yaw_row)

        layout.addLayout(form)

        tip = QLabel(_i18n_t(
            "提示: 水面差速无人船 (2D) 将自动贴合 Z=0m 水面；飞艇/无人机/海豚支持任意三维高度/深度。",
            "Tip: 2D surface vessels stay at Z=0m; 3D airships/spheres/dolphins support arbitrary 3D altitude.",
        ))
        tip.setWordWrap(True)
        tip.setStyleSheet("color: #7f8c8d; font-size: 10pt;")
        layout.addWidget(tip)

        buttons = QDialogButtonBox(QDialogButtonBox.Ok | QDialogButtonBox.Cancel)
        buttons.button(QDialogButtonBox.Ok).setText(_i18n_t("🚀 立即发送", "🚀 Send Now"))
        buttons.button(QDialogButtonBox.Cancel).setText(_i18n_t("取消", "Cancel"))
        buttons.accepted.connect(self.accept)
        buttons.rejected.connect(self.reject)
        layout.addWidget(buttons)

    def get_payload(self) -> dict:
        usv_ids = []
        for item in self.usv_list_widget.selectedItems():
            u = item.data(Qt.UserRole) or {}
            uid = str(u.get('namespace', '')).lstrip('/')
            if uid:
                usv_ids.append(uid)
        return {
            'usv_ids': usv_ids,
            'x': float(self.spin_x.value()),
            'y': float(self.spin_y.value()),
            'z': float(self.spin_z.value()),
            'yaw': radians(float(self.spin_yaw_deg.value())),
            'use_yaw': bool(self.chk_use_yaw.isChecked()),
            'coord_frame': str(self.coord_combo.currentData() or 'local'),
        }


class Usv3DCanvas(QWidget):
    """
    轻量硬件抗锯齿 3D 态势反馈画布 (ENU: X=East, Y=North, Z=Up)。
    支持：
    - 左键拖拽旋转视角、右键/中键/Shift+左键平移焦点、滚轮缩放、双击自适应全景
    - 水面网格平面 (Z=0)、高度标尺立柱、空中/水下载具高度投影垂线与水面阴影
    - 异构三维机体绘制：差速无人船 (0.60x0.30m 双推进)、仿生飞艇、仿生海豚、飞行球
    - 三维预览航线、三维实时尾迹、三维目标连线与坐标标签
    - 左键点选载具联动详情/导航面板，右键直发任意三维目标点
    """

    def __init__(self, host_plot_window, parent=None):
        super().__init__(parent)
        self.host = host_plot_window
        self.setMinimumSize(360, 260)
        self.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Expanding)
        self.setMouseTracking(True)

        # 3D 相机状态
        self.azimuth_deg = -48.0      # 水平方位角 (°)
        self.elevation_deg = 32.0     # 俯仰角 (°)
        self.distance = 32.0          # 相机距焦点距离 (m)
        self.center = np.array([0.0, 0.0, 0.8], dtype=float)
        self.fov_deg = 46.0
        self.ortho_mode = False       # 正交俯视/三视图开关
        self.follow_selected = False  # 跟随选中载具

        # 交互状态
        self._drag_mode = None        # 'orbit' | 'pan'
        self._press_pos = None
        self._last_pos = None
        self._moved_px = 0.0
        self.selected_usv_id = None
        self.hover_world_xy = (0.0, 0.0)
        self._projected_usvs = []     # [{'id', 'sx', 'sy', 'depth', 'usv'}]
        self._is_dark = True
        self._auto_fitted_once = False
        self._show_airship_terrain_overlay = False
        self._airship_terrain_manager = None
        self._airship_qgc_waypoints = []

    def set_airship_terrain_overlay(self, enabled: bool, terrain_manager=None):
        """飞艇专属：开关 3D 离线地形高程网格与高塔/铁塔渲染（非飞艇场景默认关闭）。"""
        self._show_airship_terrain_overlay = bool(enabled)
        if terrain_manager is not None:
            self._airship_terrain_manager = terrain_manager
        self.update()

    def set_airship_qgc_waypoints(self, pts: list):
        """飞艇专属：设置 QGC 经纬高航点转换后的局部 ENU 预览点列，并自动缩放全景以完整显示。"""
        self._airship_qgc_waypoints = list(pts or [])
        if self._airship_qgc_waypoints:
            self.fit_scene()
        else:
            self.update()

    def _draw_airship_terrain_and_towers(self, painter: QPainter, online_usvs: list, cam_basis):
        """飞艇专属：在 3D 画布绘制离线山体地形线框与高塔/铁塔警示立柱。"""
        if not self._show_airship_terrain_overlay or self._airship_terrain_manager is None:
            return
        # 查找带有有效 EKF 原点的飞艇作为地理坐标锚点
        ref_airship = None
        for u in online_usvs:
            vt = str(u.get('vehicle_type', '') or '').strip().lower()
            if vt in ('bionic_airship', 'airship') and u.get('ref_origin_valid'):
                ref_airship = u
                break
        if ref_airship is None:
            return

        from common_utils.geo_utils import GeoUtils
        rlat = float(ref_airship['ref_lat'])
        rlon = float(ref_airship['ref_lon'])
        ralt = float(ref_airship['ref_alt'])
        tm = self._airship_terrain_manager

        # 1) 绘制以视图焦点为中心的轻量山体地形起伏网格 (7x7 网格线，兼顾帧率)
        span = max(120.0, min(1200.0, self.distance * 1.4))
        n_grid = 7
        xs = np.linspace(self.center[0] - span, self.center[0] + span, n_grid)
        ys = np.linspace(self.center[1] - span, self.center[1] + span, n_grid)
        grid_pts = [[None] * n_grid for _ in range(n_grid)]
        any_dem = False
        for i, xv in enumerate(xs):
            for j, yv in enumerate(ys):
                g_pt = GeoUtils.xyz_to_gps(float(xv), float(yv), 0.0, rlat, rlon, ralt)
                elev = tm.get_ground_elevation_amsl(g_pt['lat'], g_pt['lon'])
                if elev is not None:
                    any_dem = True
                    grid_pts[i][j] = (float(xv), float(yv), float(elev) - ralt)
        if any_dem:
            painter.setPen(QPen(QColor(76, 175, 80, 145), 1.1))
            for i in range(n_grid):
                for j in range(n_grid):
                    p0 = grid_pts[i][j]
                    if p0 is None:
                        continue
                    if i + 1 < n_grid and grid_pts[i + 1][j] is not None:
                        self._draw_segment_3d(painter, p0, grid_pts[i + 1][j], cam_basis)
                    if j + 1 < n_grid and grid_pts[i][j + 1] is not None:
                        self._draw_segment_3d(painter, p0, grid_pts[i][j + 1], cam_basis)

        # 2) 绘制高塔 / 铁塔立体红色警示柱（直接读取内存缓存，避免 3D 刷新高频读写 SQLite）
        for ob in getattr(tm, '_point_obstacles', ()):
            b_xyz = GeoUtils.gps_to_xyz(ob.lat, ob.lon, ob.base_alt_amsl, rlat, rlon, ralt)
            t_xyz = GeoUtils.gps_to_xyz(ob.lat, ob.lon, ob.top_alt_amsl, rlat, rlon, ralt)
            if hypot(b_xyz['x'] - self.center[0], b_xyz['y'] - self.center[1]) > 5000.0:
                continue
            p_base = self.project_point((b_xyz['x'], b_xyz['y'], b_xyz['z']), cam_basis)
            p_top = self.project_point((t_xyz['x'], t_xyz['y'], t_xyz['z']), cam_basis)
            if p_base and p_top:
                painter.setPen(QPen(QColor("#FF5252"), 2.4))
                painter.drawLine(QPointF(p_base[0], p_base[1]), QPointF(p_top[0], p_top[1]))
                painter.setBrush(QBrush(QColor("#FF5252")))
                painter.drawEllipse(QPointF(p_top[0], p_top[1]), 4.0, 4.0)
                painter.setFont(QFont("DejaVu Sans", 8, QFont.Bold))
                painter.setPen(QPen(QColor("#FF8A80"), 1.0))
                painter.drawText(QPointF(p_top[0] + 6, p_top[1] - 4), f"🗼{ob.name} ({ob.top_alt_amsl:.0f}m)")

    def _draw_airship_qgc_waypoints(self, painter: QPainter, cam_basis):
        """飞艇专属：在 3D 画布叠加绘制 QGC 连续经纬高航点折线与序号标记。"""
        pts = self._airship_qgc_waypoints
        if not pts:
            return
        painter.save()
        painter.setPen(QPen(QColor("#00E5FF"), 2.0, Qt.DashLine))
        for i in range(len(pts) - 1):
            a, b = pts[i], pts[i + 1]
            self._draw_segment_3d(painter, (a['x'], a['y'], a['z']), (b['x'], b['y'], b['z']), cam_basis)
        for pt in pts:
            pr = self.project_point((pt['x'], pt['y'], pt['z']), cam_basis)
            if pr:
                painter.setPen(QPen(QColor("#00E5FF"), 1.6))
                painter.setBrush(QBrush(QColor(0, 229, 255, 190)))
                painter.drawEllipse(QPointF(pr[0], pr[1]), 4.5, 4.5)
                painter.setFont(QFont("DejaVu Sans", 8, QFont.Bold))
                painter.drawText(QPointF(pr[0] + 6, pr[1] - 4), str(pt.get('name', 'WP')))
        painter.restore()

    def set_dark_mode(self, is_dark: bool):
        self._is_dark = bool(is_dark)
        self.update()

    # -------------------- 相机矩阵与投影 --------------------
    def _camera_basis(self):
        az = radians(self.azimuth_deg)
        el = radians(self.elevation_deg)
        # 相机位置相对 center 的方向（球坐标，Z 轴向上）
        cam_dir = np.array([
            cos(el) * cos(az),
            cos(el) * sin(az),
            sin(el),
        ], dtype=float)
        cam_pos = self.center + self.distance * cam_dir
        forward = -cam_dir  # 从相机指向 center
        world_up = np.array([0.0, 0.0, 1.0], dtype=float)
        right = np.cross(forward, world_up)
        rn = np.linalg.norm(right)
        if rn < 1e-6:
            # 俯视接近 ±90° 时使用 ENU +X/+Y 作为屏幕参考（东向右，北向上）
            right = np.array([1.0, 0.0, 0.0], dtype=float)
        else:
            right = right / rn
        up = np.cross(right, forward)
        un = np.linalg.norm(up)
        if un > 1e-6:
            up = up / un
        return cam_pos, forward, right, up

    def project_point(self, pt3, cam_basis=None):
        """将三维世界点 (x, y, z) 投影到屏幕像素 (sx, sy, depth)"""
        w = max(1, self.width())
        h = max(1, self.height())
        if cam_basis is None:
            cam_basis = self._camera_basis()
        cam_pos, forward, right, up = cam_basis

        p = np.asarray(pt3, dtype=float)
        rel = p - cam_pos
        depth = float(np.dot(rel, forward))
        rx = float(np.dot(rel, right))
        ry = float(np.dot(rel, up))

        scale_base = min(w, h) * 0.5
        if self.ortho_mode:
            ortho_half = max(2.0, self.distance * 0.45)
            sx = w * 0.5 + (rx / ortho_half) * scale_base
            sy = h * 0.5 - (ry / ortho_half) * scale_base
            return sx, sy, max(0.1, depth)

        if depth <= 0.15:
            return None
        focal = scale_base / tan(radians(self.fov_deg * 0.5))
        sx = w * 0.5 + (rx / depth) * focal
        sy = h * 0.5 - (ry / depth) * focal
        return sx, sy, depth

    def screen_to_water_plane(self, sx: float, sy: float, plane_z: float = 0.0):
        """将屏幕像素反投射到水平高度平面 Z = plane_z，返回 (x, y, plane_z)"""
        w = max(1, self.width())
        h = max(1, self.height())
        cam_pos, forward, right, up = self._camera_basis()
        scale_base = min(w, h) * 0.5

        if self.ortho_mode:
            ortho_half = max(2.0, self.distance * 0.45)
            dx = ((sx - w * 0.5) / scale_base) * ortho_half
            dy = ((h * 0.5 - sy) / scale_base) * ortho_half
            origin = cam_pos + right * dx + up * dy
            ray_dir = forward
        else:
            focal = scale_base / tan(radians(self.fov_deg * 0.5))
            nx = (sx - w * 0.5) / focal
            ny = (h * 0.5 - sy) / focal
            ray_dir = forward + right * nx + up * ny
            norm = np.linalg.norm(ray_dir)
            if norm < 1e-8:
                return float(self.center[0]), float(self.center[1]), float(plane_z)
            ray_dir = ray_dir / norm
            origin = cam_pos

        if abs(ray_dir[2]) < 1e-4:
            return float(self.center[0]), float(self.center[1]), float(plane_z)
        t = (plane_z - origin[2]) / ray_dir[2]
        if t < 0 and not self.ortho_mode:
            return float(self.center[0]), float(self.center[1]), float(plane_z)
        hit = origin + t * ray_dir
        return float(hit[0]), float(hit[1]), float(plane_z)

    # -------------------- 预设视角与自适应 --------------------
    def set_view_preset(self, preset: str):
        if preset == '3d':
            self.ortho_mode = False
            self.azimuth_deg = -48.0
            self.elevation_deg = 32.0
        elif preset == 'top':
            self.ortho_mode = True
            self.azimuth_deg = -90.0
            self.elevation_deg = 89.9
        elif preset == 'front_xz':
            self.ortho_mode = False
            self.azimuth_deg = -90.0
            self.elevation_deg = 8.0
        elif preset == 'side_yz':
            self.ortho_mode = False
            self.azimuth_deg = 0.0
            self.elevation_deg = 8.0
        self.update()

    def fit_scene(self):
        pts = self._collect_scene_points()
        if not pts:
            self.center = np.array([0.0, 0.0, 0.8], dtype=float)
            self.distance = 30.0
            self.update()
            return
        arr = np.asarray(pts, dtype=float)
        mins = arr.min(axis=0)
        maxs = arr.max(axis=0)
        self.center = 0.5 * (mins + maxs)
        span = float(np.linalg.norm(maxs - mins))
        # 放宽相机最大视距至 50 km，确保远距飞艇经纬高规划航线可在主界面完整显示
        self.distance = max(14.0, min(50000.0, span * 1.45 + 12.0))
        self.update()

    def _collect_scene_points(self):
        pts = []
        if getattr(self.host, 'home_pos', None):
            hp = self.host.home_pos
            pts.append((hp[0], hp[1], 0.0))
        if getattr(self.host, 'area_center_pos', None):
            ac = self.host.area_center_pos
            pts.append((ac[0], ac[1], 0.0))
        for items in (getattr(self.host, 'preview_trails', {}) or {}).values():
            for it in items:
                p = it.get('pos', (0.0, 0.0, 0.0))
                pts.append((p[0], p[1], p[2] if len(p) > 2 else 0.0))
        for pt in (getattr(self, '_airship_qgc_waypoints', None) or []):
            pts.append((float(pt.get('x', 0.0)), float(pt.get('y', 0.0)), float(pt.get('z', 0.0))))
        for u in (self.host.get_usv_list_func() or []):
            if not u.get('connected', False):
                continue
            pos = u.get('position', {}) or {}
            pts.append((float(pos.get('x', 0.0)), float(pos.get('y', 0.0)), float(pos.get('z', 0.0))))
            nt = u.get('nav_target_cache')
            if isinstance(nt, dict) and nt.get('x') is not None and nt.get('y') is not None:
                pts.append((float(nt.get('x', 0.0)), float(nt.get('y', 0.0)), float(nt.get('z', 0.0))))
        return pts

    # -------------------- 异构三维机体线框/面片绘制 --------------------
    def _draw_poly3d(self, painter: QPainter, verts_world, fill_color: QColor, edge_color: QColor, edge_w: float = 1.3, cam_basis=None):
        proj = []
        for v in verts_world:
            p = self.project_point(v, cam_basis)
            if p is None:
                return
            proj.append(QPointF(p[0], p[1]))
        poly = QPolygonF(proj)
        painter.setPen(QPen(edge_color, edge_w))
        painter.setBrush(QBrush(fill_color))
        painter.drawPolygon(poly)

    def _transform_body(self, local_pts, pos_xyz, yaw_rad: float, pitch_rad: float = 0.0, roll_rad: float = 0.0):
        cy, sy = cos(yaw_rad), sin(yaw_rad)
        cp, sp = cos(pitch_rad), sin(pitch_rad)
        cr, sr = cos(roll_rad), sin(roll_rad)
        # Rz(yaw) @ Ry(-pitch) @ Rx(roll) in ENU/FLU
        rot_zy = np.array([
            [cy * cp, -sy, cy * sp],
            [sy * cp,  cy, sy * sp],
            [-sp,     0.0, cp],
        ], dtype=float)
        if abs(roll_rad) > 1e-4:
            rot_x = np.array([
                [1.0, 0.0,  0.0],
                [0.0,  cr,  -sr],
                [0.0,  sr,   cr],
            ], dtype=float)
            rot = rot_zy @ rot_x
        else:
            rot = rot_zy
        arr = np.asarray(local_pts, dtype=float) @ rot.T + np.asarray(pos_xyz, dtype=float)
        return arr

    def _draw_vehicle_3d(self, painter: QPainter, usv: dict, base_hex: str, is_selected: bool, is_leader: bool, cam_basis):
        pos = usv.get('position', {}) or {}
        x = float(pos.get('x', 0.0))
        y = float(pos.get('y', 0.0))
        z = float(pos.get('z', 0.0))
        yaw = float(usv.get('yaw', 0.0))
        pitch = float(usv.get('pitch', 0.0) or 0.0)
        roll = float(usv.get('roll', 0.0) or 0.0)
        vt = str(usv.get('vehicle_type', '') or '').strip().lower()
        if not vt:
            pm = str(usv.get('platform_mode', '') or '').strip().lower()
            vt = 'bionic_airship' if (pm == '3d' or abs(z) > 0.35) else 'usv_diff'

        # 严格 1:1 真实米制尺寸渲染（28m 飞艇 / 5m 海豚 / Ø1.8m 飞行球 / 0.6m 无人船）
        c_main = QColor(base_hex)
        c_top = QColor(c_main).lighter(122)
        c_side = QColor(c_main).darker(125)
        edge_c = QColor("#FFD700") if is_leader else (QColor("#00E5FF") if is_selected else QColor("#ECF0F1"))
        edge_w = 2.4 if (is_selected or is_leader) else 1.2

        # 高度/深度投影线与水面投影圆（当 |z| > 0.08m 时显示立体高度感）
        if abs(z) > 0.08:
            p_veh = self.project_point((x, y, z), cam_basis)
            p_wat = self.project_point((x, y, 0.0), cam_basis)
            if p_veh and p_wat:
                stalk_c = QColor("#00E5FF" if z > 0 else "#3498DB")
                stalk_c.setAlpha(155)
                painter.setPen(QPen(stalk_c, 1.2, Qt.DashLine))
                painter.drawLine(QPointF(p_veh[0], p_veh[1]), QPointF(p_wat[0], p_wat[1]))
                shadow_c = QColor(0, 0, 0, 105) if self._is_dark else QColor(44, 62, 80, 85)
                painter.setPen(QPen(stalk_c, 1.0))
                painter.setBrush(QBrush(shadow_c))
                painter.drawEllipse(QPointF(p_wat[0], p_wat[1]), 4.5, 2.8)

        center_xyz = np.array([x, y, z], dtype=float)
        nose_len_m = 0.60

        if vt in ('bionic_airship', 'airship'):
            # 仿生飞艇：真实 1:1 尺寸 L=28.0m, 直径 D=7.0m (R=3.5m) + X型尾翼
            L, R = 28.0, 3.5
            nose_len_m = 0.55 * L
            ring_x = [-0.5 * L, -0.22 * L, 0.15 * L, 0.5 * L]
            ring_r = [0.0, 0.85 * R, 1.0 * R, 0.0]
            angles = [0.0, pi * 0.5, pi, pi * 1.5]
            for i in range(len(ring_x) - 1):
                for k in range(4):
                    a0, a1 = angles[k], angles[(k + 1) % 4]
                    quad = [
                        [ring_x[i],     ring_r[i] * cos(a0),     ring_r[i] * sin(a0)],
                        [ring_x[i + 1], ring_r[i + 1] * cos(a0), ring_r[i + 1] * sin(a0)],
                        [ring_x[i + 1], ring_r[i + 1] * cos(a1), ring_r[i + 1] * sin(a1)],
                        [ring_x[i],     ring_r[i] * cos(a1),     ring_r[i] * sin(a1)],
                    ]
                    w_quad = self._transform_body(quad, center_xyz, yaw, pitch, roll)
                    fc = c_top if k in (0, 3) else c_side
                    fc.setAlpha(215)
                    self._draw_poly3d(painter, w_quad, fc, edge_c, edge_w * 0.75, cam_basis)
            # 尾翼
            fin_v = self._transform_body([
                [-0.28 * L, 0.0, 0.0], [-0.52 * L, 0.0, 1.15 * R], [-0.50 * L, 0.0, 0.0]
            ], center_xyz, yaw, pitch, roll)
            self._draw_poly3d(painter, fin_v, c_side, edge_c, edge_w * 0.8, cam_basis)

        elif vt in ('bionic_dolphin', 'dolphin'):
            # 仿生海豚：真实 1:1 尺寸 L=5.0m, W=1.0m, H=0.9m（支持实时 6DoF 横滚与翻滚一周轴向动态提示环）
            L, W, H = 5.0, 1.0, 0.9
            nose_len_m = 0.65 * L
            is_rolling_now = bool(usv.get('barrel_rolling', False))
            roll_dir_now = int(usv.get('barrel_roll_dir', 0) or 0)
            eff_edge_c = QColor("#00E5FF" if roll_dir_now >= 0 else "#FF4081") if is_rolling_now else edge_c
            eff_edge_w = max(edge_w, 2.2) if is_rolling_now else edge_w
            deck = self._transform_body([
                [0.55 * L, 0.0, 0.0],
                [0.10 * L,  0.5 * W, 0.2 * H],
                [-0.48 * L, 0.12 * W, 0.0],
                [-0.62 * L, 0.58 * W, 0.0],
                [-0.52 * L, 0.0, 0.0],
                [-0.62 * L, -0.58 * W, 0.0],
                [-0.48 * L, -0.12 * W, 0.0],
                [0.10 * L, -0.5 * W, 0.2 * H],
            ], center_xyz, yaw, pitch, roll)
            self._draw_poly3d(painter, deck, c_top, eff_edge_c, eff_edge_w, cam_basis)
            dorsal = self._transform_body([
                [0.08 * L, 0.0, 0.18 * H], [-0.14 * L, 0.0, 0.95 * H], [-0.22 * L, 0.0, 0.12 * H]
            ], center_xyz, yaw, pitch, roll)
            self._draw_poly3d(painter, dorsal, c_side, eff_edge_c, eff_edge_w * 0.85, cam_basis)

            if is_rolling_now:
                # 在海豚躯干外围绘制绕 X 纵轴旋转的立体动态翻滚光环 + 方向箭头
                ring_rad = 1.4
                phase = (time.time() * 4.5) * (1.0 if roll_dir_now >= 0 else -1.0)
                ring_col = QColor("#00E5FF" if roll_dir_now >= 0 else "#FF4081")
                ring_col.setAlpha(230)
                painter.save()
                painter.setPen(QPen(ring_col, 2.1, Qt.SolidLine))
                painter.setBrush(Qt.NoBrush)
                for base_arc in (0.0, pi):
                    arc_angs = [phase + base_arc + k * (1.95 / 10.0) for k in range(11)]
                    arc_local = [[0.04 * L, ring_rad * cos(a), ring_rad * sin(a)] for a in arc_angs]
                    arc_world = self._transform_body(arc_local, center_xyz, yaw, pitch, 0.0)
                    proj_pts = []
                    for pw in arc_world:
                        sp_pt = self.project_point(pw, cam_basis)
                        if sp_pt is not None:
                            proj_pts.append(QPointF(sp_pt[0], sp_pt[1]))
                    if len(proj_pts) >= 3:
                        painter.drawPolyline(QPolygonF(proj_pts))
                        tip_idx = -1 if roll_dir_now >= 0 else 0
                        prev_idx = -2 if roll_dir_now >= 0 else 1
                        p_tip, p_prev = proj_pts[tip_idx], proj_pts[prev_idx]
                        dx_p, dy_p = p_tip.x() - p_prev.x(), p_tip.y() - p_prev.y()
                        plen = max(1e-3, (dx_p * dx_p + dy_p * dy_p) ** 0.5)
                        ux_p, uy_p = dx_p / plen, dy_p / plen
                        nx_p, ny_p = -uy_p, ux_p
                        ah = 5.5
                        painter.drawLine(p_tip, QPointF(p_tip.x() - ah * ux_p + 0.65 * ah * nx_p, p_tip.y() - ah * uy_p + 0.65 * ah * ny_p))
                        painter.drawLine(p_tip, QPointF(p_tip.x() - ah * ux_p - 0.65 * ah * nx_p, p_tip.y() - ah * uy_p - 0.65 * ah * ny_p))
                painter.restore()

        elif vt in ('flying_sphere', 'vector_sphere', 'sphere', 'uav'):
            # 飞行球 / 双矢量球：真实 1:1 尺寸 Ø1.80m (R=0.90m) + 赤道护环
            R = 0.90
            nose_len_m = 1.45
            p_c = self.project_point(center_xyz, cam_basis)
            if p_c:
                right_vec = cam_basis[1]
                p_r = self.project_point(center_xyz + R * right_vec, cam_basis)
                rad_px = max(3.5, hypot(p_r[0] - p_c[0], p_r[1] - p_c[1]) if p_r else 4.0)
                grad_c = QColor(c_top)
                grad_c.setAlpha(210)
                painter.setPen(QPen(edge_c, edge_w))
                painter.setBrush(QBrush(grad_c))
                painter.drawEllipse(QPointF(p_c[0], p_c[1]), rad_px, rad_px)
                # 赤道环 (R=0.95m)
                ring_pts = [
                    self._transform_body([[0.95 * cos(a), 0.95 * sin(a), 0.0]], center_xyz, yaw)[0]
                    for a in np.linspace(0, 2 * pi, 17)
                ]
                ring_2d = [self.project_point(pt, cam_basis) for pt in ring_pts]
                if all(ring_2d):
                    painter.setPen(QPen(edge_c, 1.2))
                    for i in range(len(ring_2d) - 1):
                        painter.drawLine(QPointF(ring_2d[i][0], ring_2d[i][1]), QPointF(ring_2d[i + 1][0], ring_2d[i + 1][1]))

        else:
            # 差速无人船 (usv_diff / usv): 严格 1:1 真实尺寸 0.60m × 0.30m 尖头单体船体 + 左右双推进器
            L, W, H = 0.60, 0.30, 0.14
            nose_len_m = 0.55
            deck_local = [
                [ 0.50 * L,  0.00 * W, H],   # 船艏尖端
                [ 0.16 * L,  0.50 * W, H],   # 左舷前肩
                [-0.46 * L,  0.48 * W, H],   # 左艉角
                [-0.36 * L,  0.00 * W, H],   # 艉部推进凹槽
                [-0.46 * L, -0.48 * W, H],   # 右艉角
                [ 0.16 * L, -0.50 * W, H],   # 右舷前肩
            ]
            keel_local = [
                [ 0.44 * L,  0.00 * W, 0.0],
                [ 0.14 * L,  0.42 * W, 0.0],
                [-0.44 * L,  0.42 * W, 0.0],
                [-0.44 * L, -0.42 * W, 0.0],
                [ 0.14 * L, -0.42 * W, 0.0],
            ]
            deck_w = self._transform_body(deck_local, center_xyz, yaw)
            keel_w = self._transform_body(keel_local, center_xyz, yaw)
            self._draw_poly3d(painter, [deck_w[0], deck_w[1], keel_w[1], keel_w[0]], c_side, edge_c, 0.9, cam_basis)
            self._draw_poly3d(painter, [deck_w[1], deck_w[2], keel_w[2], keel_w[1]], c_side, edge_c, 0.9, cam_basis)
            self._draw_poly3d(painter, [deck_w[0], deck_w[5], keel_w[4], keel_w[0]], c_side, edge_c, 0.9, cam_basis)
            self._draw_poly3d(painter, [deck_w[5], deck_w[4], keel_w[3], keel_w[4]], c_side, edge_c, 0.9, cam_basis)
            self._draw_poly3d(painter, deck_w, c_top, edge_c, edge_w, cam_basis)
            for py_sign in (-0.35, 0.35):
                thr_w = self._transform_body([[-0.48 * L, py_sign * W, 0.45 * H]], center_xyz, yaw)[0]
                pt_thr = self.project_point(thr_w, cam_basis)
                if pt_thr:
                    painter.setPen(Qt.NoPen)
                    painter.setBrush(QBrush(QColor("#F39C12")))
                    painter.drawEllipse(QPointF(pt_thr[0], pt_thr[1]), 2.0, 2.0)

        # 航向箭头（按真实机体长度比例从鼻锥前伸）
        nose_a = self._transform_body([[0.45 * nose_len_m, 0.0, 0.0]], center_xyz, yaw, pitch * 0.5)[0]
        nose_b = self._transform_body([[1.35 * nose_len_m, 0.0, 0.0]], center_xyz, yaw, pitch * 0.5)[0]
        pa = self.project_point(nose_a, cam_basis)
        pb = self.project_point(nose_b, cam_basis)
        if pa and pb:
            painter.setPen(QPen(edge_c, 1.8))
            painter.drawLine(QPointF(pa[0], pa[1]), QPointF(pb[0], pb[1]))

    # -------------------- 主渲染循环 --------------------
    def paintEvent(self, event):
        painter = QPainter(self)
        painter.setRenderHint(QPainter.Antialiasing, True)
        painter.setRenderHint(QPainter.TextAntialiasing, True)

        w, h = self.width(), self.height()
        # 1. 立体深海/天空渐变背景
        grad = QLinearGradient(0, 0, 0, h)
        if self._is_dark:
            grad.setColorAt(0.0, QColor("#0d1b2a"))
            grad.setColorAt(0.55, QColor("#142638"))
            grad.setColorAt(1.0, QColor("#0b1520"))
            grid_major_c = QColor(90, 140, 180, 95)
            grid_minor_c = QColor(65, 105, 140, 50)
            water_fill = QColor(20, 75, 115, 38)
            text_fg = QColor("#ECF0F1")
        else:
            grad.setColorAt(0.0, QColor("#dceefb"))
            grad.setColorAt(0.55, QColor("#edf6fc"))
            grad.setColorAt(1.0, QColor("#d4e9f7"))
            grid_major_c = QColor(70, 110, 145, 110)
            grid_minor_c = QColor(100, 140, 175, 60)
            water_fill = QColor(52, 152, 219, 32)
            text_fg = QColor("#1F2D3D")
        painter.fillRect(0, 0, w, h, grad)

        usv_list = self.host.get_usv_list_func() or []
        online_usvs = [u for u in usv_list if u.get('connected', False)]

        if not self._auto_fitted_once and (online_usvs or getattr(self.host, 'preview_trails', None)):
            self._auto_fitted_once = True
            self.fit_scene()

        # 跟随选中载具
        if self.follow_selected and self.selected_usv_id:
            for u in online_usvs:
                if str(u.get('namespace', '')).lstrip('/') == self.selected_usv_id:
                    pos = u.get('position', {}) or {}
                    self.center = np.array([
                        float(pos.get('x', 0.0)),
                        float(pos.get('y', 0.0)),
                        float(pos.get('z', 0.0)),
                    ], dtype=float)
                    break

        cam_basis = self._camera_basis()

        # 2. 绘制水面网格 (Z = 0)
        if getattr(self.host, 'show_grid', True):
            raw_step = max(1.0, self.distance / 8.0)
            if raw_step <= 2.0:
                step = 2.0
            elif raw_step <= 5.0:
                step = 5.0
            elif raw_step <= 10.0:
                step = 10.0
            else:
                step = 20.0
            half_extent = step * 8.0
            gx0 = round(self.center[0] / step) * step - half_extent
            gx1 = gx0 + 2.0 * half_extent
            gy0 = round(self.center[1] / step) * step - half_extent
            gy1 = gy0 + 2.0 * half_extent

            # 水面半透明四边形
            corners = [(gx0, gy0, 0.0), (gx1, gy0, 0.0), (gx1, gy1, 0.0), (gx0, gy1, 0.0)]
            c_proj = [self.project_point(c, cam_basis) for c in corners]
            if all(c_proj):
                painter.setPen(Qt.NoPen)
                painter.setBrush(QBrush(water_fill))
                painter.drawPolygon(QPolygonF([QPointF(p[0], p[1]) for p in c_proj]))

            n_lines = int(round((gx1 - gx0) / step)) + 1
            for i in range(n_lines):
                xv = gx0 + i * step
                is_major = (abs(xv) < 1e-4) or (i % 2 == 0)
                painter.setPen(QPen(grid_major_c if is_major else grid_minor_c, 1.1 if is_major else 0.7))
                self._draw_segment_3d(painter, (xv, gy0, 0.0), (xv, gy1, 0.0), cam_basis)

                yv = gy0 + i * step
                is_major_y = (abs(yv) < 1e-4) or (i % 2 == 0)
                painter.setPen(QPen(grid_major_c if is_major_y else grid_minor_c, 1.1 if is_major_y else 0.7))
                self._draw_segment_3d(painter, (gx0, yv, 0.0), (gx1, yv, 0.0), cam_basis)

        # 3. 绘制三维 ENU 坐标轴与高度标尺 (原点 0,0,0)
        axis_len = max(3.0, min(12.0, self.distance * 0.16))
        self._draw_axis_line(painter, (0, 0, 0), (axis_len, 0, 0), QColor("#E74C3C"), "X (东)", cam_basis)
        self._draw_axis_line(painter, (0, 0, 0), (0, axis_len, 0), QColor("#2ECC71"), "Y (北)", cam_basis)
        self._draw_axis_line(painter, (0, 0, 0), (0, 0, axis_len * 0.85), QColor("#00E5FF"), "Z (高)", cam_basis)

        # Home 点与 Area Center 标记
        if getattr(self.host, 'home_pos', None):
            hx, hy = self.host.home_pos[0], self.host.home_pos[1]
            ph = self.project_point((hx, hy, 0.0), cam_basis)
            if ph:
                painter.setPen(QPen(QColor("#F1C40F"), 2.0))
                painter.setBrush(QBrush(QColor(241, 196, 15, 170)))
                painter.drawEllipse(QPointF(ph[0], ph[1]), 5.0, 5.0)
                painter.setFont(QFont("DejaVu Sans", 8, QFont.Bold))
                painter.drawText(QPointF(ph[0] + 7, ph[1] - 5), "🏠 Home")

        if getattr(self.host, 'area_center_pos', None):
            ax_x, ax_y = self.host.area_center_pos[0], self.host.area_center_pos[1]
            pa = self.project_point((ax_x, ax_y, 0.0), cam_basis)
            if pa:
                painter.setPen(QPen(QColor("#FF5252"), 2.0))
                painter.drawLine(QPointF(pa[0] - 7, pa[1]), QPointF(pa[0] + 7, pa[1]))
                painter.drawLine(QPointF(pa[0], pa[1] - 7), QPointF(pa[0], pa[1] + 7))
                painter.setFont(QFont("DejaVu Sans", 8))
                painter.drawText(QPointF(pa[0] + 8, pa[1] + 12), "AreaCenter")

        # 4. 绘制飞艇专属离线三维地形/高塔与 QGC 经纬高预览航线
        self._draw_airship_terrain_and_towers(painter, online_usvs, cam_basis)
        self._draw_airship_qgc_waypoints(painter, cam_basis)

        # 5. 绘制三维预览航线 (Preview Trails)
        if getattr(self.host, 'show_preview', True) and getattr(self.host, 'preview_trails', None):
            for uid, points in self.host.preview_trails.items():
                if not points:
                    continue
                preview_led = points[0].get('led') if isinstance(points[0], dict) else None
                p_col_str = self.host._resolve_led_color(preview_led) or "#5DADE2"
                p_col = QColor(p_col_str)
                line_pen = QPen(p_col, 1.6, Qt.DashLine)
                painter.setPen(line_pen)

                coords3 = []
                for p in points:
                    pos_t = p.get('pos', (0.0, 0.0, 0.0))
                    pz = float(pos_t[2]) if len(pos_t) > 2 else 0.0
                    coords3.append((float(pos_t[0]), float(pos_t[1]), pz))

                for i in range(len(coords3) - 1):
                    self._draw_segment_3d(painter, coords3[i], coords3[i + 1], cam_basis)

                # 航点立柱（当 z != 0 时）及起终点标记
                for idx_pt, pt3 in enumerate(coords3):
                    if abs(pt3[2]) > 0.08:
                        stalk_c = QColor(p_col)
                        stalk_c.setAlpha(90)
                        painter.setPen(QPen(stalk_c, 0.9, Qt.DotLine))
                        self._draw_segment_3d(painter, pt3, (pt3[0], pt3[1], 0.0), cam_basis)
                    sp = self.project_point(pt3, cam_basis)
                    if not sp:
                        continue
                    r = 4.2 if idx_pt in (0, len(coords3) - 1) else 2.4
                    painter.setPen(QPen(QColor("#FFFFFF"), 0.8))
                    painter.setBrush(QBrush(p_col))
                    painter.drawEllipse(QPointF(sp[0], sp[1]), r, r)
                    if idx_pt == 0:
                        painter.setPen(p_col)
                        painter.setFont(QFont("DejaVu Sans", 8, QFont.Bold))
                        painter.drawText(QPointF(sp[0] + 6, sp[1] - 4), f"{uid}")

                    # 3D 视图同步标出机动触发圆环（ROTATE 在航点，ROLL 在航段实际触发点）
                    pt_item = points[idx_pt] if idx_pt < len(points) else {}
                    m_t3 = int(pt_item.get('maneuver_type', 0) or 0) if isinstance(pt_item, dict) else 0
                    if m_t3 in (1, 2):
                        if m_t3 == 2 and idx_pt > 0:
                            p0 = coords3[idx_pt - 1]
                            p1 = pt3
                            seg_l3 = hypot(p1[0] - p0[0], p1[1] - p0[1])
                            aft_m3 = float(pt_item.get('maneuver_trigger_after_m', 0.0) or 0.0)
                            raw_pr3 = float(pt_item.get('maneuver_trigger_progress', -1.0))
                            ratio3 = min(1.0, max(0.0, aft_m3 / seg_l3)) if (aft_m3 > 1e-3 and seg_l3 > 1e-3) else (
                                min(1.0, max(0.0, raw_pr3)) if raw_pr3 >= 0.0 else 0.5
                            )
                            ring_pt3 = (
                                p0[0] + ratio3 * (p1[0] - p0[0]),
                                p0[1] + ratio3 * (p1[1] - p0[1]),
                                p0[2] + ratio3 * (p1[2] - p0[2]),
                            )
                        else:
                            ring_pt3 = pt3
                        sp_ring = self.project_point(ring_pt3, cam_basis)
                        if sp_ring:
                            ring_col = QColor("#40C4FF") if m_t3 == 2 else QColor("#FFAB40")
                            painter.setPen(QPen(ring_col, 2.0))
                            painter.setBrush(Qt.NoBrush)
                            painter.drawEllipse(QPointF(sp_ring[0], sp_ring[1]), 8.5, 8.5)

        # 5. 绘制实时尾迹、三维目标向量与按深度排序的异构载具
        default_colors = ['#3498db', '#e74c3c', '#2ecc71', '#f39c12', '#9b59b6', '#1abc9c', '#e67e22']
        # 3D 编队领队 ↔ 跟随者虚拟骨架连线（展示立体队形拓扑结构）
        if getattr(self.host, '_formation_leader_ids', None) and getattr(self.host, '_formation_follower_ids', None):
            leader_pts_3d = []
            follower_pts_3d = []
            for usv in online_usvs:
                uid = str(usv.get('namespace', 'unknown')).lstrip('/')
                pos = usv.get('position', {}) or {}
                pt3 = (float(pos.get('x', 0.0)), float(pos.get('y', 0.0)), float(pos.get('z', 0.0)))
                if uid in self.host._formation_leader_ids or usv.get('namespace') in self.host._formation_leader_ids:
                    leader_pts_3d.append(pt3)
                elif uid in self.host._formation_follower_ids or usv.get('namespace') in self.host._formation_follower_ids:
                    follower_pts_3d.append(pt3)
            if leader_pts_3d and follower_pts_3d:
                skel_pen = QPen(QColor(255, 215, 80, 130), 1.4, Qt.DashLine)
                painter.setPen(skel_pen)
                for fpt in follower_pts_3d:
                    # 连到最近的领队
                    nearest_l = min(
                        leader_pts_3d,
                        key=lambda lp: (lp[0] - fpt[0]) ** 2 + (lp[1] - fpt[1]) ** 2 + (lp[2] - fpt[2]) ** 2,
                    )
                    self._draw_segment_3d(painter, nearest_l, fpt, cam_basis)

        render_queue = []
        for idx, usv in enumerate(online_usvs):
            uid = str(usv.get('namespace', 'unknown')).lstrip('/')
            pos = usv.get('position', {}) or {}
            ux, uy, uz = float(pos.get('x', 0.0)), float(pos.get('y', 0.0)), float(pos.get('z', 0.0))
            color_hex = self.host._get_led_color_hex(usv.get('led_status')) or default_colors[idx % len(default_colors)]

            # 3D 历史尾迹
            if getattr(self.host, 'show_trails', True):
                trail = self.host.usv_trails.get(uid) or self.host.usv_trails.get(usv.get('namespace', '')) or []
                if len(trail) > 1:
                    tc = QColor(color_hex)
                    tc.setAlpha(155)
                    painter.setPen(QPen(tc, 1.6))
                    step_stride = max(1, len(trail) // 160)
                    sampled = trail[::step_stride]
                    if sampled[-1] != trail[-1]:
                        sampled = list(sampled) + [trail[-1]]
                    for i in range(len(sampled) - 1):
                        p0 = sampled[i]
                        p1 = sampled[i + 1]
                        c0 = (p0[0], p0[1], p0[2] if len(p0) > 2 else 0.0)
                        c1 = (p1[0], p1[1], p1[2] if len(p1) > 2 else 0.0)
                        self._draw_segment_3d(painter, c0, c1, cam_basis)

            # 3D 导航目标、自适应机架到达阈值圈与连线
            nav_target = usv.get('nav_target_cache')
            if getattr(self.host, 'show_nav_task', True) and isinstance(nav_target, dict):
                tx, ty = nav_target.get('x'), nav_target.get('y')
                tz = float(nav_target.get('z', 0.0) or 0.0)
                if tx is not None and ty is not None:
                    tx, ty = float(tx), float(ty)
                    reached = bool(nav_target.get('reached', False))
                    reach_r = resolve_usv_reach_xy_m(usv, nav_target)
                    t_col = QColor("#2ECC71" if reached else "#FF5252")
                    line_c = QColor(color_hex)
                    line_c.setAlpha(200)
                    painter.setPen(QPen(line_c, 1.5, Qt.DashDotLine))
                    self._draw_segment_3d(painter, (ux, uy, uz), (tx, ty, tz), cam_basis)
                    # 绘制真实米制到达判定阈值虚线圈 (0.8m / 1.5m / 2.8m / 8.0m)
                    if getattr(self.host, 'show_reach_rings', True) and reach_r > 0.05:
                        ring_c = QColor("#00E676" if reached else color_hex)
                        ring_c.setAlpha(150 if reached else 115)
                        painter.setPen(QPen(ring_c, 1.25, Qt.DashLine))
                        self._draw_circle_3d(painter, (tx, ty, tz), reach_r, cam_basis, segments=28)
                    if abs(tz) > 0.08:
                        stalk_t = QColor(t_col)
                        stalk_t.setAlpha(115)
                        painter.setPen(QPen(stalk_t, 1.0, Qt.DotLine))
                        self._draw_segment_3d(painter, (tx, ty, tz), (tx, ty, 0.0), cam_basis)
                    pt_t = self.project_point((tx, ty, tz), cam_basis)
                    if pt_t:
                        # 菱形三维目标靶标
                        d_r = 6.0
                        diamond = QPolygonF([
                            QPointF(pt_t[0], pt_t[1] - d_r),
                            QPointF(pt_t[0] + d_r, pt_t[1]),
                            QPointF(pt_t[0], pt_t[1] + d_r),
                            QPointF(pt_t[0] - d_r, pt_t[1]),
                        ])
                        painter.setPen(QPen(QColor("#FFFFFF"), 1.2))
                        painter.setBrush(QBrush(t_col))
                        painter.drawPolygon(diamond)
                        painter.setFont(QFont("DejaVu Sans", 8))
                        painter.setPen(t_col.lighter(120))
                        z_str = f", {tz:.1f}m" if abs(tz) > 0.05 else ""
                        painter.drawText(QPointF(pt_t[0] + 8, pt_t[1] + 4), f"({tx:.1f}, {ty:.1f}{z_str}) [R≤{reach_r:.1f}m]")

            p_u = self.project_point((ux, uy, uz), cam_basis)
            depth = p_u[2] if p_u else 1e6
            render_queue.append((depth, uid, usv, color_hex, p_u))

        blink_on = (int(time.time() * 2.5) % 2) == 0

        # 画家算法：由远及近绘制载具本体、武装水面光环、标签与矢量状态符号条
        render_queue.sort(key=lambda item: item[0], reverse=True)
        self._projected_usvs = []
        for depth, uid, usv, color_hex, p_u in render_queue:
            is_sel = (uid == self.selected_usv_id)
            is_leader = (uid in self.host._formation_leader_ids) or (usv.get('namespace') in self.host._formation_leader_ids)
            is_follower = (uid in self.host._formation_follower_ids) or (usv.get('namespace') in self.host._formation_follower_ids)

            # 武装状态地面/机体脚下直观光环 (按 1:1 真实机架尺寸匹配半径)
            if getattr(self.host, 'show_status_symbols', True):
                pos_u = usv.get('position', {}) or {}
                ux_r, uy_r, uz_r = float(pos_u.get('x', 0.0)), float(pos_u.get('y', 0.0)), float(pos_u.get('z', 0.0))
                vt_h = str(usv.get('vehicle_type', '') or '').strip().lower()
                halo_r = {
                    'bionic_airship': 15.0,
                    'airship': 15.0,
                    'bionic_dolphin': 3.0,
                    'dolphin': 3.0,
                    'flying_sphere': 1.2,
                    'vector_sphere': 1.2,
                    'sphere': 1.2,
                }.get(vt_h, 0.48)
                if bool(usv.get('protection_locked', False)):
                    hc = QColor("#FF6D00")
                    hc.setAlpha(185)
                    painter.setPen(QPen(hc, 1.8, Qt.DashDotLine))
                elif bool(usv.get('armed', False)):
                    hc = QColor("#00E676")
                    hc.setAlpha(175)
                    painter.setPen(QPen(hc, 1.7, Qt.SolidLine))
                else:
                    hc = QColor("#FF5252")
                    hc.setAlpha(130)
                    painter.setPen(QPen(hc, 1.2, Qt.DotLine))
                self._draw_circle_3d(painter, (ux_r, uy_r, uz_r), halo_r, cam_basis, segments=20)

            # 3D LED 径向发光光晕（夜间光场演绎可视化）
            if p_u and usv.get('led_status'):
                led_st = usv.get('led_status') or {}
                led_mode = str(led_st.get('mode', '')).lower()
                if led_mode not in ('', 'led_off', 'off'):
                    glow_c = QColor(color_hex)
                    glow_r = 34.0 if is_leader else 26.0
                    grad = QRadialGradient(p_u[0], p_u[1], glow_r)
                    c_inner = QColor(glow_c.red(), glow_c.green(), glow_c.blue(), 135)
                    c_mid = QColor(glow_c.red(), glow_c.green(), glow_c.blue(), 55)
                    c_outer = QColor(glow_c.red(), glow_c.green(), glow_c.blue(), 0)
                    grad.setColorAt(0.0, c_inner)
                    grad.setColorAt(0.55, c_mid)
                    grad.setColorAt(1.0, c_outer)
                    painter.setPen(Qt.NoPen)
                    painter.setBrush(QBrush(grad))
                    painter.drawEllipse(QRectF(p_u[0] - glow_r, p_u[1] - glow_r, glow_r * 2.0, glow_r * 2.0))

            self._draw_vehicle_3d(painter, usv, color_hex, is_sel, is_leader, cam_basis)
            if getattr(self.host, 'show_wind_arrows', True):
                self._draw_wind_arrows_3d(painter, usv, cam_basis)
            if p_u:
                self._projected_usvs.append({
                    'id': uid,
                    'sx': p_u[0],
                    'sy': p_u[1],
                    'depth': depth,
                    'usv': usv,
                })
                wind_3d_lbl = (
                    extract_fresh_wind_estimate(usv)
                    if getattr(self.host, 'show_wind_arrows', True)
                    else None
                )
                wind_box_h = 17
                wind_gap = 3
                tag_top_y = p_u[1] - 28
                if getattr(self.host, 'show_labels', True):
                    pos = usv.get('position', {}) or {}
                    uz = float(pos.get('z', 0.0))
                    vt = str(usv.get('vehicle_type', '') or '').strip().lower()
                    if is_english():
                        vt_prefix = {
                            'bionic_airship': '[Airship]',
                            'airship': '[Airship]',
                            'bionic_dolphin': '[Dolphin]',
                            'dolphin': '[Dolphin]',
                            'flying_sphere': '[Sphere]',
                            'vector_sphere': '[VecSphere]',
                            'sphere': '[Sphere]',
                            'uav': '[UAV]',
                            'usv': '[USV]',
                            'usv_diff': '[USV]',
                        }.get(vt, '[USV]')
                    else:
                        vt_prefix = {
                            'bionic_airship': '[艇]',
                            'airship': '[艇]',
                            'bionic_dolphin': '[豚]',
                            'dolphin': '[豚]',
                            'flying_sphere': '[球]',
                            'vector_sphere': '[矢球]',
                            'sphere': '[球]',
                            'uav': '[翼]',
                            'usv': '[船]',
                            'usv_diff': '[船]',
                        }.get(vt, '[船]')
                    alt_tag = f" Z:{uz:+.1f}m" if abs(uz) > 0.08 or vt in ('bionic_airship', 'bionic_dolphin', 'flying_sphere', 'vector_sphere') else ""
                    vel_u = (usv.get('velocity', {}) or {}).get('linear', {}) or {}
                    vx_u = float(vel_u.get('x', 0.0) or 0.0)
                    vy_u = float(vel_u.get('y', 0.0) or 0.0)
                    vz_u = float(vel_u.get('z', 0.0) or 0.0)
                    spd_u = (vx_u * vx_u + vy_u * vy_u + (vz_u * vz_u if (abs(uz) > 0.08 or vt in ('bionic_airship', 'bionic_dolphin', 'flying_sphere', 'vector_sphere')) else 0.0)) ** 0.5
                    spd_tag = f" V:{spd_u:.1f}m/s"
                    is_rolling_lbl = bool(usv.get('barrel_rolling', False))
                    roll_dir_lbl = int(usv.get('barrel_roll_dir', 0) or 0)
                    roll_tag_3d = (
                        _i18n_t(" · [翻滚+]", " · [Roll+]") if roll_dir_lbl >= 0 else _i18n_t(" · [翻滚-]", " · [Roll-]")
                    ) if is_rolling_lbl else (
                        _i18n_t(" · [让位]", " · [Yield]") if bool(usv.get('yielding_active', False)) else ""
                    )
                    tag_text = f"{vt_prefix} {uid}{alt_tag}{spd_tag}{roll_tag_3d}"
                    batt_pct_3d, batt_str_3d, batt_col_3d = extract_battery_status(usv)
                    painter.setFont(QFont("DejaVu Sans", 9, QFont.Bold))
                    fm = painter.fontMetrics()
                    text_w = fm.horizontalAdvance(tag_text)
                    batt_txt_w = fm.horizontalAdvance(batt_str_3d)
                    batt_icon_w = 17.0
                    batt_gap = 6.0
                    pad_x = 7.0
                    tw = pad_x + text_w + batt_gap + batt_icon_w + 3.0 + batt_txt_w + pad_x
                    th = 20
                    bx = p_u[0] - tw * 0.5
                    by = (p_u[1] - 30 - wind_box_h - wind_gap) if wind_3d_lbl is not None else (p_u[1] - 30)
                    tag_top_y = by
                    bg_c = (
                        QColor(8, 44, 62, 232) if (is_rolling_lbl and roll_dir_lbl >= 0) else (
                            QColor(54, 14, 34, 232) if is_rolling_lbl else (
                                QColor(12, 34, 56, 215) if is_sel else QColor(20, 32, 44, 185)
                            )
                        )
                    )
                    bd_c = (
                        QColor("#00E5FF" if roll_dir_lbl >= 0 else "#FF4081") if is_rolling_lbl else (
                            QColor("#00E5FF") if is_sel else (
                                QColor("#00E676") if usv.get('armed', False) else QColor("#FF5252")
                            )
                        )
                    )
                    painter.setPen(QPen(bd_c, 2.0 if is_rolling_lbl else (1.5 if is_sel else 1.1)))
                    painter.setBrush(QBrush(bg_c))
                    painter.drawRoundedRect(QRectF(bx, by, tw, th), 4, 4)
                    txt_c = QColor("#00E5FF" if roll_dir_lbl >= 0 else "#FF80AB") if is_rolling_lbl else (
                        QColor("#FFD700") if is_leader else QColor("#ECF0F1")
                    )
                    painter.setPen(txt_c)
                    painter.drawText(QRectF(bx + pad_x, by, text_w, th), Qt.AlignVCenter | Qt.AlignLeft, tag_text)
                    batt_x = bx + pad_x + text_w + batt_gap
                    draw_qt_battery_icon(painter, batt_x, by + th * 0.5, batt_pct_3d, batt_col_3d)
                    painter.setPen(QColor(batt_col_3d))
                    painter.drawText(
                        QRectF(batt_x + batt_icon_w + 3.0, by, batt_txt_w + 2.0, th),
                        Qt.AlignVCenter | Qt.AlignLeft,
                        batt_str_3d,
                    )

                    if wind_3d_lbl is not None:
                        w_spd_3d = wind_3d_lbl['speed']
                        w_col_3d = QColor(wind_speed_color_hex(w_spd_3d))
                        w_lbl_3d = _i18n_t(
                            f"风 {w_spd_3d:.1f}m/s {wind_3d_lbl['dir_deg']:.0f}°",
                            f"W {w_spd_3d:.1f}m/s {wind_3d_lbl['dir_deg']:.0f}°",
                        )
                        painter.setFont(QFont("DejaVu Sans", 8, QFont.Bold))
                        fm_w = painter.fontMetrics()
                        w_tw = fm_w.horizontalAdvance(w_lbl_3d) + 10
                        w_bx = p_u[0] - w_tw * 0.5
                        w_by = by + th + wind_gap
                        w_bg = QColor(12, 24, 34, 205) if self._is_dark else QColor(255, 255, 255, 220)
                        painter.setBrush(QBrush(w_bg))
                        painter.setPen(QPen(w_col_3d, 1.1))
                        painter.drawRoundedRect(QRectF(w_bx, w_by, w_tw, wind_box_h), 4, 4)
                        painter.setPen(QPen(w_col_3d if self._is_dark else QColor(25, 35, 45)))
                        painter.drawText(QRectF(w_bx, w_by, w_tw, wind_box_h), Qt.AlignCenter, w_lbl_3d)
                elif wind_3d_lbl is not None:
                    w_spd_3d = wind_3d_lbl['speed']
                    w_col_3d = QColor(wind_speed_color_hex(w_spd_3d))
                    w_lbl_3d = _i18n_t(
                        f"风 {w_spd_3d:.1f}m/s {wind_3d_lbl['dir_deg']:.0f}°",
                        f"W {w_spd_3d:.1f}m/s {wind_3d_lbl['dir_deg']:.0f}°",
                    )
                    painter.setFont(QFont("DejaVu Sans", 8, QFont.Bold))
                    fm_w = painter.fontMetrics()
                    w_tw = fm_w.horizontalAdvance(w_lbl_3d) + 10
                    w_bx = p_u[0] - w_tw * 0.5
                    w_by = p_u[1] - 28
                    tag_top_y = w_by
                    w_bg = QColor(12, 24, 34, 205) if self._is_dark else QColor(255, 255, 255, 220)
                    painter.setBrush(QBrush(w_bg))
                    painter.setPen(QPen(w_col_3d, 1.1))
                    painter.drawRoundedRect(QRectF(w_bx, w_by, w_tw, wind_box_h), 4, 4)
                    painter.setPen(QPen(w_col_3d if self._is_dark else QColor(25, 35, 45)))
                    painter.drawText(QRectF(w_bx, w_by, w_tw, wind_box_h), Qt.AlignCenter, w_lbl_3d)

                # 在载具名称上方紧邻绘制一排高辨识度纯几何矢量功能符号 (小锁 + 模式 + 起降 + 编队 + 任务 + 外设 + 告警)
                if getattr(self.host, 'show_status_symbols', True):
                    badges = extract_usv_function_badges(usv, is_leader=is_leader, is_follower=is_follower, blink_on=blink_on)
                    if badges:
                        b_r = 7.6
                        b_step = b_r * 2.0 + 3.0
                        total_w = len(badges) * b_step - 3.0
                        start_cx = p_u[0] - total_w * 0.5 + b_r
                        b_cy = tag_top_y - b_r - 3.5
                        # 半透明底座胶囊
                        pill_bg = QColor(10, 18, 28, 175) if self._is_dark else QColor(245, 248, 252, 205)
                        painter.setPen(Qt.NoPen)
                        painter.setBrush(QBrush(pill_bg))
                        painter.drawRoundedRect(
                            QRectF(start_cx - b_r - 3.0, b_cy - b_r - 2.0, total_w + 6.0, b_r * 2.0 + 4.0),
                            b_r + 2.0,
                            b_r + 2.0,
                        )
                        for b_idx, b in enumerate(badges):
                            # 第 0 个小锁符号略微放大突出显示
                            cur_r = b_r + 1.0 if b_idx == 0 else b_r
                            draw_qt_vector_badge(
                                painter,
                                start_cx + b_idx * b_step,
                                b_cy,
                                cur_r,
                                b['kind'],
                                b['color'],
                                b['bg'],
                                pulse=bool(b.get('pulse', False)),
                            )

        # 6a. 顶部集群全局态势胶囊栏 (武装统计小锁 + 集群任务状态 + 编队 + 随机巡航 + 灯光传染)
        if getattr(self.host, 'show_status_symbols', True):
            self._draw_cluster_status_banner(painter, w, online_usvs, blink_on, text_fg)

        # 6b. 右上角可开关矢量符号图例卡片
        if getattr(self.host, 'show_symbol_legend', False):
            self._draw_symbol_legend_card(painter, w, h, text_fg)

        # 6c. 左下角紧凑视角与光标 HUD 叠加提示
        hud_bg = QColor(15, 25, 36, 175) if self._is_dark else QColor(255, 255, 255, 195)
        painter.setPen(QPen(QColor(80, 130, 170, 110), 1.0))
        painter.setBrush(QBrush(hud_bg))
        hud_rect = QRectF(10, h - 34, min(w - 20, 560), 26)
        painter.drawRoundedRect(hud_rect, 5, 5)
        painter.setPen(text_fg)
        painter.setFont(QFont("DejaVu Sans", 8))
        hx, hy = self.hover_world_xy
        proj_tag = (
            _i18n_t("正交俯视", "Ortho Top")
            if self.ortho_mode
            else (
                f"{_i18n_t('3D透视', '3D Persp')} Az:{self.azimuth_deg:.0f}° El:{self.elevation_deg:.0f}° D:{self.distance:.1f}m"
            )
        )
        hud_str = _i18n_t(
            f" {proj_tag}  |  水面光标 X:{hx:.1f}m Y:{hy:.1f}m  |  左键旋转/点选 · 中键平移 · 滚轮缩放 · 右键下发三维目标",
            f" {proj_tag}  |  Cursor X:{hx:.1f}m Y:{hy:.1f}m  |  LMB Orbit/Select · MMB Pan · Wheel Zoom · RMB 3D Goal",
        )
        painter.drawText(hud_rect, Qt.AlignVCenter | Qt.AlignLeft, hud_str)
        painter.end()

    def _draw_circle_3d(self, painter: QPainter, center_xyz, radius_m: float, cam_basis, segments: int = 24):
        """在三维水平面 Z = center_z 绘制真实米制圆环（用于武装光环与目标到达阈值圈）。"""
        cx, cy, cz = float(center_xyz[0]), float(center_xyz[1]), float(center_xyz[2])
        pts_2d = []
        for i in range(segments + 1):
            a = (2.0 * pi * i) / segments
            sp = self.project_point((cx + radius_m * cos(a), cy + radius_m * sin(a), cz), cam_basis)
            if sp is None:
                pts_2d = []
                break
            pts_2d.append(QPointF(sp[0], sp[1]))
        for i in range(len(pts_2d) - 1):
            painter.drawLine(pts_2d[i], pts_2d[i + 1])

    def _draw_cluster_status_banner(self, painter: QPainter, canvas_w: int, online_usvs: list, blink_on: bool, text_fg: QColor):
        """在态势画布左上角绘制集群全局功能状态胶囊条（带开锁/闭锁矢量图标）。"""
        n_online = len(online_usvs)
        n_armed = sum(1 for u in online_usvs if bool(u.get('armed', False)))
        n_prot = sum(1 for u in online_usvs if bool(u.get('protection_locked', False)))
        any_arm_pend = any(u.get('arm_cmd_pending') == 'arm' for u in online_usvs)
        any_disarm_pend = any(u.get('arm_cmd_pending') == 'disarm' for u in online_usvs)
        cc_states = {str(u.get('cluster_task_state') or 'idle').lower() for u in online_usvs}
        any_random = any(bool(u.get('random_run_active', False)) for u in online_usvs)
        any_infect = any(bool(u.get('led_infection_enabled', False)) for u in online_usvs)
        any_sound = any(bool(u.get('sound_active', False)) for u in online_usvs)
        any_neck = any(bool(u.get('neck_active', False)) for u in online_usvs)
        has_form = bool(self.host._formation_leader_ids)

        if n_online == 0:
            lock_kind, lock_col, lock_bg = 'lock_closed', '#90A4AE', '#1C2630'
            arm_str = _i18n_t("集群离线 (0/0)", "Fleet Offline (0/0)")
        elif any_arm_pend:
            lock_kind, lock_col, lock_bg = 'lock_open', '#00E5FF', '#0A2836'
            arm_str = _i18n_t(f"集群解锁下发中 ({n_armed}/{n_online})", f"Arming ({n_armed}/{n_online})")
        elif any_disarm_pend:
            lock_kind, lock_col, lock_bg = 'lock_closed', '#FFB300', '#2E2106'
            arm_str = _i18n_t(f"集群加锁下发中 ({n_armed}/{n_online})", f"Disarming ({n_armed}/{n_online})")
        elif n_armed == n_online:
            lock_kind, lock_col, lock_bg = 'lock_open', '#00E676', '#0B2E1B'
            arm_str = _i18n_t(f"集群全部已解锁 ({n_armed}/{n_online})", f"All Armed ({n_armed}/{n_online})")
        elif n_armed > 0:
            lock_kind, lock_col, lock_bg = 'lock_open', '#FFD740', '#2B2408'
            arm_str = _i18n_t(f"部分解锁 ({n_armed}/{n_online})", f"Partial Armed ({n_armed}/{n_online})")
        else:
            lock_kind, lock_col, lock_bg = 'lock_closed', '#FF5252', '#2E1014'
            arm_str = _i18n_t(f"集群全部已加锁 (0/{n_online})", f"All Disarmed (0/{n_online})")

        if n_prot > 0:
            arm_str += _i18n_t(f" · 保护锁{n_prot}", f" · PropLock:{n_prot}")

        if 'running' in cc_states:
            task_str = _i18n_t("任务:运行中", "Mission:Running")
        elif 'paused' in cc_states:
            task_str = _i18n_t("任务:已暂停", "Mission:Paused")
        else:
            task_str = _i18n_t("任务:待命", "Mission:Idle")

        extras = [task_str]
        if has_form:
            extras.append(_i18n_t(
                f"编队:{len(self.host._formation_leader_ids)}领/{len(self.host._formation_follower_ids)}从",
                f"Form:{len(self.host._formation_leader_ids)}L/{len(self.host._formation_follower_ids)}F",
            ))
        if any_random:
            extras.append(_i18n_t("随机巡航", "Random"))
        if any_infect:
            extras.append(_i18n_t("灯光传染", "LED Infect"))
        if any_sound:
            extras.append(_i18n_t("声音开启", "Sound On"))
        if any_neck:
            extras.append(_i18n_t("摆颈开启", "Neck On"))

        summary_txt = f"{arm_str}   |   " + " · ".join(extras)
        painter.setFont(QFont("DejaVu Sans", 8, QFont.Bold))
        fm = painter.fontMetrics()
        # 左侧图标区占 29px (x=10..39)，右侧预留圆角与 CJK 字体回退余量 27px，共 +56px
        tw = min(canvas_w - 24, fm.horizontalAdvance(summary_txt) + 56)
        rect = QRectF(10, 10, tw, 28)

        bg = QColor(12, 22, 34, 205) if self._is_dark else QColor(255, 255, 255, 220)
        bd = QColor(lock_col)
        bd.setAlpha(185)
        painter.setPen(QPen(bd, 1.3))
        painter.setBrush(QBrush(bg))
        painter.drawRoundedRect(rect, 14, 14)

        draw_qt_vector_badge(painter, 24, 24, 9.0, lock_kind, lock_col, lock_bg, pulse=(any_arm_pend or any_disarm_pend) and not blink_on)
        painter.setPen(text_fg)
        painter.drawText(QRectF(39, 10, max(10, tw - 48), 28), Qt.AlignVCenter | Qt.AlignLeft, summary_txt)

    def _draw_symbol_legend_card(self, painter: QPainter, canvas_w: int, canvas_h: int, text_fg: QColor):
        """在画布右上角绘制纯几何矢量符号速查图例卡片。"""
        items = [
            ('lock_open', '#00E676', '#0B2E1B', _i18n_t('已解锁 (Armed / 绿锁打开)', 'Armed (Green Open Lock)')),
            ('lock_closed', '#FF5252', '#2E1014', _i18n_t('已加锁 (Disarmed / 红锁闭合)', 'Disarmed (Red Closed Lock)')),
            ('lock_shield', '#FF6D00', '#2C1408', _i18n_t('降落锁桨保护 (需手动解锁)', 'Landing Prop-Lock Protection')),
            ('mode_offboard', '#00E5FF', '#092834', _i18n_t('OFFBOARD 自主制导模式', 'OFFBOARD Autonomous Mode')),
            ('mode_hold', '#FFB300', '#2E2208', _i18n_t('HOLD 定点驻留 / 暂停', 'HOLD Loiter / Paused')),
            ('mode_stabilized', '#B388FF', '#1F1433', _i18n_t('STABILIZED / POSCTL 飞控模式', 'STABILIZED / POSCTL Mode')),
            ('flight_takeoff', '#00E676', '#0A2E1A', _i18n_t('3D 正在起飞 / 高度到位(✔)', '3D Takeoff / Altitude Ready (✔)')),
            ('flight_land', '#FF9100', '#2E1B08', _i18n_t('3D 正在垂直降落', '3D Vertical Landing')),
            ('flight_barrel_roll', '#00E5FF', '#062B38', _i18n_t('海豚正在执行 360° 翻滚机动', 'Dolphin 360° Barrel Roll')),
            ('role_leader', '#FFD700', '#2E2606', _i18n_t('编队领队(皇冠) / 跟随(>>)', 'Formation Leader / Follower (>>)')),
            ('role_departed', '#FF8A65', '#2E1812', _i18n_t('离群独立控制 / 临时让位(<->)', 'Departed / Yielding (<->)')),
            ('task_orbit', '#FFAB40', '#2E1D08', _i18n_t('盘旋机动 / 同步点(=) / 随机巡航', 'Orbit / Sync (=) / Random')),
            ('periph_led_infect', '#00E5FF', '#1A1F28', _i18n_t('LED 灯光 / 传染外环', 'LED Light / Infection Ring')),
            ('periph_sound', '#69F0AE', '#0C2B1D', _i18n_t('声音播报开启 (扬声器)', 'Sound Active (Speaker)')),
            ('periph_neck', '#FF80AB', '#2E1220', _i18n_t('颈部摆动开启 (双向摆弧)', 'Neck Swing Active')),
            ('alert_warn', '#FF1744', '#330812', _i18n_t('飞控失控保护 / 低电量告警', 'Failsafe / Low Battery Alert')),
        ]
        card_w = 246
        row_h = 19
        card_h = 30 + len(items) * row_h + 24
        x0 = max(10, canvas_w - card_w - 14)
        # 若右上角存在悬浮任务进度 HUD，自动在其下方展开避免重叠
        y0 = max(10, int(getattr(self.host, 'top_right_hud_bottom', 10)))
        if y0 + card_h > canvas_h - 32:
            card_h = max(120, canvas_h - y0 - 24)

        bg = QColor(12, 22, 34, 228) if self._is_dark else QColor(250, 252, 255, 238)
        painter.setPen(QPen(QColor(80, 140, 190, 150), 1.2))
        painter.setBrush(QBrush(bg))
        painter.drawRoundedRect(QRectF(x0, y0, card_w, card_h), 8, 8)

        painter.setFont(QFont("DejaVu Sans", 8, QFont.Bold))
        painter.setPen(QColor("#00E5FF") if self._is_dark else QColor("#1F618D"))
        painter.drawText(
            QRectF(x0 + 10, y0 + 5, card_w - 20, 18),
            Qt.AlignVCenter | Qt.AlignLeft,
            _i18n_t("态势图形符号图例 (点击[图例]收起)", "Symbol Legend (Click [Legend] to hide)"),
        )

        painter.setFont(QFont("DejaVu Sans", 8))
        for idx, (kind, fg, bbg, desc) in enumerate(items):
            ry = y0 + 27 + idx * row_h
            if ry + row_h > y0 + card_h - 18:
                break
            draw_qt_vector_badge(painter, x0 + 18, ry + row_h * 0.5, 7.2, kind, fg, bbg)
            painter.setPen(text_fg)
            painter.drawText(QRectF(x0 + 32, ry, card_w - 38, row_h), Qt.AlignVCenter | Qt.AlignLeft, desc)

        # 底部到达阈值说明行
        painter.setPen(QColor("#80CBC4") if self._is_dark else QColor("#117864"))
        painter.setFont(QFont("DejaVu Sans", 7))
        painter.drawText(
            QRectF(x0 + 10, y0 + card_h - 20, card_w - 16, 16),
            Qt.AlignVCenter | Qt.AlignLeft,
            _i18n_t("虚线圆 R≤: 船0.8m | 球1.5m | 豚2.8m | 艇8.0m", "Reach R≤: USV 0.8m | Sph 1.5m | Dol 2.8m | Air 8m"),
        )

    def _draw_segment_3d(self, painter: QPainter, p0, p1, cam_basis):
        s0 = self.project_point(p0, cam_basis)
        s1 = self.project_point(p1, cam_basis)
        if s0 and s1:
            painter.drawLine(QPointF(s0[0], s0[1]), QPointF(s1[0], s1[1]))

    def _draw_axis_line(self, painter: QPainter, p0, p1, color: QColor, label: str, cam_basis):
        painter.setPen(QPen(color, 2.2))
        s0 = self.project_point(p0, cam_basis)
        s1 = self.project_point(p1, cam_basis)
        if s0 and s1:
            painter.drawLine(QPointF(s0[0], s0[1]), QPointF(s1[0], s1[1]))
            painter.setFont(QFont("DejaVu Sans", 8, QFont.Bold))
            painter.drawText(QPointF(s1[0] + 4, s1[1] - 3), label)

    def _draw_wind_arrows_3d(self, painter: QPainter, usv: dict, cam_basis):
        """在飞艇/3D载具周围绘制 3 条平行实时风矢量流线箭头与风速/风向文字标注。"""
        wind = extract_fresh_wind_estimate(usv)
        if wind is None:
            return
        pos = usv.get('position', {}) or {}
        ux = float(pos.get('x', 0.0))
        uy = float(pos.get('y', 0.0))
        uz = float(pos.get('z', 0.0))
        vt = str(usv.get('vehicle_type', '') or '').strip().lower()
        r_ring = 20.0 if vt in ('bionic_airship', 'airship') else (
            5.0 if vt in ('bionic_dolphin', 'dolphin') else 2.6
        )

        speed = wind['speed']
        wx, wy, wz = wind['wx'], wind['wy'], wind['wz']
        w_norm = max(hypot(wx, wy), 1e-3)
        dir_x = wx / w_norm
        dir_y = wy / w_norm
        dir_z = max(-0.35, min(0.35, wz / max(speed, 2.0)))
        perp_x, perp_y = -dir_y, dir_x

        # 箭头长度随风速 (0~12 m/s) 平滑缩放
        spd_ratio = min(1.0, max(0.0, speed / 12.0))
        arrow_len = r_ring * (0.75 + 1.15 * spd_ratio)
        color = QColor(wind_speed_color_hex(speed))

        # 3 条平行风流线：居中主箭头（偏艇侧上方）+ 两侧伴随短风纹
        streams = [
            (0.0, 0.42 * r_ring, 1.0, 2.6, 235),
            (0.62 * r_ring, 0.20 * r_ring, 0.72, 1.6, 175),
            (-0.62 * r_ring, 0.20 * r_ring, 0.72, 1.6, 175),
        ]
        tip_screen = None
        for lat_off, z_off, len_scale, pen_w, alpha in streams:
            L = arrow_len * len_scale
            cx = ux + perp_x * lat_off
            cy = uy + perp_y * lat_off
            cz = uz + z_off
            p0 = (cx - 0.5 * L * dir_x, cy - 0.5 * L * dir_y, cz - 0.5 * L * dir_z)
            p1 = (cx + 0.5 * L * dir_x, cy + 0.5 * L * dir_y, cz + 0.5 * L * dir_z)
            s0 = self.project_point(p0, cam_basis)
            s1 = self.project_point(p1, cam_basis)
            if not (s0 and s1):
                continue
            dx_s = s1[0] - s0[0]
            dy_s = s1[1] - s0[1]
            seg_px = hypot(dx_s, dy_s)
            if seg_px < 6.0:
                continue
            c_draw = QColor(color)
            c_draw.setAlpha(alpha)
            painter.setPen(QPen(c_draw, pen_w, Qt.SolidLine, Qt.RoundCap))
            painter.drawLine(QPointF(s0[0], s0[1]), QPointF(s1[0], s1[1]))

            # 屏幕空间实心三角形箭头尖端
            ux_s, uy_s = dx_s / seg_px, dy_s / seg_px
            head_l = min(11.0, max(6.0, seg_px * 0.28)) if len_scale >= 0.9 else min(8.0, max(5.0, seg_px * 0.24))
            head_w = head_l * 0.48
            tip = QPointF(s1[0], s1[1])
            left_pt = QPointF(s1[0] - head_l * ux_s - head_w * uy_s, s1[1] - head_l * uy_s + head_w * ux_s)
            right_pt = QPointF(s1[0] - head_l * ux_s + head_w * uy_s, s1[1] - head_l * uy_s - head_w * ux_s)
            painter.setBrush(QBrush(c_draw))
            painter.setPen(Qt.NoPen)
            painter.drawPolygon(QPolygonF([tip, left_pt, right_pt]))

    # -------------------- 鼠标交互：旋转 / 平移 / 缩放 / 点选 / 右键三维目标 --------------------
    def mousePressEvent(self, event):
        self._press_pos = event.pos()
        self._last_pos = event.pos()
        self._moved_px = 0.0
        if event.button() == Qt.LeftButton:
            if event.modifiers() & Qt.ShiftModifier:
                self._drag_mode = 'pan'
            else:
                self._drag_mode = 'orbit'
        elif event.button() == Qt.MiddleButton:
            self._drag_mode = 'pan'
        elif event.button() == Qt.RightButton:
            self._drag_mode = 'pan_or_menu'

    def mouseMoveEvent(self, event):
        pos = event.pos()
        wx, wy, _ = self.screen_to_water_plane(pos.x(), pos.y(), 0.0)
        self.hover_world_xy = (wx, wy)

        if self._drag_mode and self._last_pos is not None:
            dx = pos.x() - self._last_pos.x()
            dy = pos.y() - self._last_pos.y()
            self._moved_px += sqrt(dx * dx + dy * dy)
            self._last_pos = pos

            if self._drag_mode == 'orbit':
                self.ortho_mode = False
                self.azimuth_deg = (self.azimuth_deg - dx * 0.42) % 360.0
                if self.azimuth_deg > 180.0:
                    self.azimuth_deg -= 360.0
                self.elevation_deg = max(-75.0, min(89.5, self.elevation_deg + dy * 0.35))
                self.update()
                return

            if self._drag_mode in ('pan', 'pan_or_menu') and self._moved_px > 4.0:
                self.follow_selected = False
                _, _, right, up = self._camera_basis()
                pan_speed = self.distance * 0.0016
                self.center = self.center - right * (dx * pan_speed) + up * (dy * pan_speed)
                self.update()
                return

        self.update()

    def mouseReleaseEvent(self, event):
        pos = event.pos()
        was_click = self._moved_px <= 5.0
        mode = self._drag_mode
        self._drag_mode = None
        self._last_pos = None

        if was_click and event.button() == Qt.LeftButton:
            hit = self._pick_usv(pos.x(), pos.y())
            if hit:
                self.selected_usv_id = hit['id']
                if callable(getattr(self.host, 'usv_selected_callback', None)):
                    self.host.usv_selected_callback(hit['id'], hit['usv'])
            self.update()
        elif was_click and (event.button() == Qt.RightButton or mode == 'pan_or_menu'):
            self._open_3d_context_menu(event)

    def mouseDoubleClickEvent(self, event):
        if event.button() == Qt.LeftButton:
            hit = self._pick_usv(event.pos().x(), event.pos().y())
            if hit:
                self.host.show_usv_details(hit['usv'])
            else:
                self.follow_selected = False
                self.fit_scene()

    def wheelEvent(self, event):
        delta = event.angleDelta().y()
        if delta == 0:
            return
        factor = 0.86 if delta > 0 else 1.16
        self.distance = max(3.5, min(50000.0, self.distance * factor))
        self.update()

    def _pick_usv(self, sx: float, sy: float):
        best = None
        best_d = 28.0
        for item in self._projected_usvs:
            d = sqrt((sx - item['sx']) ** 2 + (sy - item['sy']) ** 2)
            if d < best_d:
                best_d = d
                best = item
        return best

    def _open_3d_context_menu(self, event):
        wx, wy, _ = self.screen_to_water_plane(event.pos().x(), event.pos().y(), 0.0)
        hit = self._pick_usv(event.pos().x(), event.pos().y())
        if hit:
            self.selected_usv_id = hit['id']
            if callable(getattr(self.host, 'usv_selected_callback', None)):
                self.host.usv_selected_callback(hit['id'], hit['usv'])

        menu = QMenu(self)
        act_send_3d = QAction(f"🎯 发送三维目标点到此位置 ({wx:.1f}, {wy:.1f}, Z...)", self)
        act_send_3d.triggered.connect(lambda: self.host.open_send_3d_target_dialog((wx, wy, 0.0), self.selected_usv_id))
        menu.addAction(act_send_3d)

        act_fill_dep = QAction(f"📍 填入离群三维坐标框 ({wx:.1f}, {wy:.1f})", self)
        act_fill_dep.triggered.connect(lambda: self.host.fill_departed_spinboxes(wx, wy, 0.0))
        menu.addAction(act_fill_dep)

        if hit:
            menu.addSeparator()
            act_detail = QAction(f"📋 查看 {hit['id']} 三维状态详情", self)
            act_detail.triggered.connect(lambda: self.host.show_usv_details(hit['usv']))
            menu.addAction(act_detail)

            act_follow = QAction(f"{'✅ ' if self.follow_selected else ''}🎥 视角跟随 {hit['id']}", self)
            def _toggle_follow():
                self.follow_selected = not self.follow_selected
                self.update()
            act_follow.triggered.connect(_toggle_follow)
            menu.addAction(act_follow)

        menu.addSeparator()
        act_home = QAction(f"🏠 设置此处为 Home 点 ({wx:.1f}, {wy:.1f})", self)
        act_home.triggered.connect(lambda: self.host.set_home_position(wx, wy))
        menu.addAction(act_home)

        act_fit = QAction("🔍 自适应全局视野", self)
        act_fit.triggered.connect(self.fit_scene)
        menu.addAction(act_fit)

        menu.exec_(event.globalPos())


class UsvPlotWindow(QWidget):
    def __init__(self, get_usv_list_func, parent=None):
        super().__init__(parent)
        # self.setWindowTitle("USV 2D Position & Navigation Display")
        # self.resize(1000, 750)
        
        # Explicitly set to NonModal to prevent blocking the main window
        # self.setWindowModality(Qt.NonModal)
        
        # Enable Min/Max buttons and resize
        # self.setWindowFlags(self.windowFlags() | Qt.WindowMinMaxButtonsHint)
        
        # Styles
        # Initial call to set default theme (Dark)
        self.set_theme('modern_dark')
        
        main_layout = QVBoxLayout(self)
        main_layout.setSpacing(0)
        main_layout.setContentsMargins(0, 0, 0, 0)

        # ========== Visibility Flags (Controls removed from UI) ==========
        self.show_labels = True
        self.show_trails = True
        self.show_nav_task = True
        self.show_preview = True
        self.show_grid = True
        self.show_status_symbols = True
        self.show_wind_arrows = True
        self.show_reach_rings = True
        self.show_symbol_legend = False
        self.auto_scale = True
        
        # Position Trackers
        self.home_pos = (0.0, 0.0)
        self.area_center_pos = None
        self.get_usv_list_func = get_usv_list_func
        self.usv_trails = {}      # {usv_id: [(x, y, z), ...]}
        self.preview_trails = {}  # {usv_id: [{'pos': (x, y, z), ...}, ...]}
        self.max_trail_length = 500

        # Callbacks for MainWindow integration
        self.request_set_home_callback = None
        self.request_send_3d_target_callback = None
        self.request_fill_departed_callback = None
        self.usv_selected_callback = None

        # ========== Top 3D / 2D Situational Control Bar ==========
        self.ctrl_frame = QFrame(self)
        self.ctrl_frame.setObjectName("plotCtrlBar")
        ctrl_layout = QHBoxLayout(self.ctrl_frame)
        ctrl_layout.setContentsMargins(8, 4, 8, 4)
        ctrl_layout.setSpacing(8)

        def _make_vsep():
            sep = QFrame(self.ctrl_frame)
            sep.setObjectName("plotCtrlSep")
            sep.setFrameShape(QFrame.VLine)
            sep.setFixedWidth(1)
            sep.setFixedHeight(20)
            return sep

        # ── 分组 1：视图模式分段切换（3D / 2D）──
        self._mode_seg_frame = QFrame(self.ctrl_frame)
        self._mode_seg_frame.setObjectName("plotModeSegment")
        mode_seg_layout = QHBoxLayout(self._mode_seg_frame)
        mode_seg_layout.setContentsMargins(2, 2, 2, 2)
        mode_seg_layout.setSpacing(2)

        self.btn_mode_3d = QPushButton("🌐 3D 立体态势")
        self.btn_mode_3d.setObjectName("plotModeBtn")
        self.btn_mode_3d.setCheckable(True)
        self.btn_mode_3d.setChecked(True)
        self.btn_mode_3d.setFixedHeight(26)
        self.btn_mode_3d.clicked.connect(lambda: self.set_view_mode('3d'))
        mode_seg_layout.addWidget(self.btn_mode_3d)

        self.btn_mode_2d = QPushButton("🗺️ 2D 平面视图")
        self.btn_mode_2d.setObjectName("plotModeBtn")
        self.btn_mode_2d.setCheckable(True)
        self.btn_mode_2d.setFixedHeight(26)
        self.btn_mode_2d.clicked.connect(lambda: self.set_view_mode('2d'))
        mode_seg_layout.addWidget(self.btn_mode_2d)
        ctrl_layout.addWidget(self._mode_seg_frame)

        # ── 分组 2：3D 预设相机视角组（2D 模式下自动隐藏）──
        self._cam_btn_container = QFrame(self.ctrl_frame)
        self._cam_btn_container.setObjectName("plotSubGroup")
        cam_layout = QHBoxLayout(self._cam_btn_container)
        cam_layout.setContentsMargins(4, 2, 4, 2)
        cam_layout.setSpacing(4)

        self.btn_preset_iso = QPushButton("斜视")
        self.btn_preset_iso.setObjectName("plotCamBtn")
        self.btn_preset_iso.setFixedHeight(26)
        self.btn_preset_iso.setToolTip("恢复标准 3D 斜视透视角")
        self.btn_preset_iso.clicked.connect(lambda: self.canvas_3d.set_view_preset('3d'))
        cam_layout.addWidget(self.btn_preset_iso)

        self.btn_preset_top = QPushButton("俯视XY")
        self.btn_preset_top.setObjectName("plotCamBtn")
        self.btn_preset_top.setFixedHeight(26)
        self.btn_preset_top.setToolTip("正交俯视水面 (XY)")
        self.btn_preset_top.clicked.connect(lambda: self.canvas_3d.set_view_preset('top'))
        cam_layout.addWidget(self.btn_preset_top)

        self.btn_preset_xz = QPushButton("正视XZ")
        self.btn_preset_xz.setObjectName("plotCamBtn")
        self.btn_preset_xz.setFixedHeight(26)
        self.btn_preset_xz.setToolTip("观察东西-高度分层剖面 (XZ)")
        self.btn_preset_xz.clicked.connect(lambda: self.canvas_3d.set_view_preset('front_xz'))
        cam_layout.addWidget(self.btn_preset_xz)

        self.btn_preset_fit = QPushButton("🔍 全景")
        self.btn_preset_fit.setObjectName("plotCamBtn")
        self.btn_preset_fit.setFixedHeight(26)
        self.btn_preset_fit.setToolTip("自适应包含所有在线载具与三维航线")
        self.btn_preset_fit.clicked.connect(lambda: self.canvas_3d.fit_scene())
        cam_layout.addWidget(self.btn_preset_fit)

        ctrl_layout.addWidget(self._cam_btn_container)

        ctrl_layout.addWidget(_make_vsep())

        # ── 分组 3：交互下发 ──
        self.btn_quick_3d_goal = QPushButton("🎯 下发三维目标")
        self.btn_quick_3d_goal.setObjectName("plotGoalBtn")
        self.btn_quick_3d_goal.setFixedHeight(28)
        self.btn_quick_3d_goal.setToolTip("直接向选中或指定个体发送 (X, Y, Z, Yaw) 三维导航目标")
        self.btn_quick_3d_goal.clicked.connect(lambda: self.open_send_3d_target_dialog())
        ctrl_layout.addWidget(self.btn_quick_3d_goal)

        ctrl_layout.addWidget(_make_vsep())

        # ── 分组 4：图层与图例开关 ──
        self._layer_group_frame = QFrame(self.ctrl_frame)
        self._layer_group_frame.setObjectName("plotSubGroup")
        layer_layout = QHBoxLayout(self._layer_group_frame)
        layer_layout.setContentsMargins(4, 2, 4, 2)
        layer_layout.setSpacing(4)

        self.btn_toggle_symbols = QPushButton("❖ 状态符号")
        self.btn_toggle_symbols.setObjectName("plotToggleBtn")
        self.btn_toggle_symbols.setCheckable(True)
        self.btn_toggle_symbols.setChecked(True)
        self.btn_toggle_symbols.setFixedHeight(26)
        self.btn_toggle_symbols.setToolTip("显示/隐藏载具小锁(解锁/加锁/保护锁)、飞控模式、起降、编队、外设及机架到达阈值圈")
        self.btn_toggle_symbols.clicked.connect(self._on_toggle_status_symbols)
        layer_layout.addWidget(self.btn_toggle_symbols)

        self.btn_toggle_wind = QPushButton("~ 风场箭头")
        self.btn_toggle_wind.setObjectName("plotToggleBtn")
        self.btn_toggle_wind.setCheckable(True)
        self.btn_toggle_wind.setChecked(True)
        self.btn_toggle_wind.setFixedHeight(26)
        self.btn_toggle_wind.setToolTip("显示/隐藏飞艇周围的实时风向风速矢量箭头")
        self.btn_toggle_wind.clicked.connect(self._on_toggle_wind_arrows)
        layer_layout.addWidget(self.btn_toggle_wind)

        self.btn_toggle_legend = QPushButton("❔ 符号图例")
        self.btn_toggle_legend.setObjectName("plotToggleBtn")
        self.btn_toggle_legend.setCheckable(True)
        self.btn_toggle_legend.setChecked(False)
        self.btn_toggle_legend.setFixedHeight(26)
        self.btn_toggle_legend.setToolTip("展开/收起右上角图形状态符号与机架到达阈值速查图例")
        self.btn_toggle_legend.clicked.connect(self._on_toggle_symbol_legend)
        layer_layout.addWidget(self.btn_toggle_legend)

        ctrl_layout.addWidget(self._layer_group_frame)

        ctrl_layout.addStretch(1)

        self.info_label = QLabel("Waiting for data...")
        self.info_label.setObjectName("plotStatusBadge")
        ctrl_layout.addWidget(self.info_label)
        main_layout.addWidget(self.ctrl_frame)

        # ========== Stacked View: [0] 3D Situational Canvas, [1] 2D Matplotlib ==========
        self.view_stack = QStackedWidget(self)
        self.canvas_3d = Usv3DCanvas(self, self)
        self.view_stack.addWidget(self.canvas_3d)

        page_2d = QWidget(self)
        layout_2d = QVBoxLayout(page_2d)
        layout_2d.setContentsMargins(0, 0, 0, 0)
        layout_2d.setSpacing(0)

        self.figure = Figure()
        self.canvas = FigureCanvas(self.figure)
        self.canvas.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Expanding)
        self.toolbar = NavigationToolbar2QT(self.canvas, page_2d)
        self.toolbar.setMaximumHeight(35)
        layout_2d.addWidget(self.toolbar)
        layout_2d.addWidget(self.canvas, stretch=1)
        self.view_stack.addWidget(page_2d)

        main_layout.addWidget(self.view_stack, stretch=1)
        self.view_mode = '3d'

        # ========== Graphics Objects Cache (Optimization) ==========
        self.ax = self.figure.add_subplot(111)
        self._updating_limits = False  # Flag to distinguish programmatic updates
        self.ax.callbacks.connect('xlim_changed', self.on_limits_changed)
        self.ax.callbacks.connect('ylim_changed', self.on_limits_changed)
        
        self.artists = {
            'usv_polys': {},    # {usv_id: Polygon (数据坐标1:1, grid≤2m时使用)}
            'usv_scatters': {}, # {usv_id: PathCollection (scatter, grid>2m时使用)}
            'usv_arm_halos': {}, # {usv_id: Line2D/PathCollection 武装状态光环}
            'usv_roll_rings': {}, # {usv_id: PathCollection 海豚实时翻滚高亮双旋光环}
            'usv_lock_badges': {}, # {usv_id: PathCollection 纯矢量小锁符号}
            'usv_func_badges': {}, # {usv_id: [PathCollection, ...] 其他功能矢量符号}
            'usv_wind_arrows': {}, # {usv_id: patches.FancyArrowPatch 2D 实时风矢量箭头}
            'usv_wind_labels': {}, # {usv_id: Text 2D 风速/风向标注}
            'usv_labels': {},   # {usv_id: Text}
            'usv_trails': {},   # {usv_id: Line2D}
            'nav_lines': {},    # {usv_id: Line2D}
            'nav_markers': {},  # {usv_id: Line2D (marker)}
            'nav_reach_circles': {}, # {usv_id: patches.Circle 真实米制机架到达阈值圈}
            'nav_labels': {},   # {usv_id: Text (target coordinates)}
            'nav_sync_markers': {}, # {usv_id: Text ('=' for sync/wait)}
            'preview_lines': {}, # {usv_id: Line2D}
            'preview_markers_start': {}, # {usv_id: PathCollection}
            'preview_markers_end': {},   # {usv_id: PathCollection}
            'preview_markers_mid': {},   # {usv_id: PathCollection}
            'preview_markers_maneuver': {}, # {usv_id: PathCollection} (Rings for maneuvers)
            'preview_labels_start': {},  # {usv_id: Text (USV ID at start)}
            'preview_sync_texts': {},    # {usv_id: [Text, ...] for '=' at sync points}
            'cluster_banner_2d': None,   # 2D 顶部集群全局状态文本胶囊
            'legend_box_2d': None,       # 2D 右上角图例文本框
            'home_marker': None, # Home marker aritst
            'area_center_marker': None # Area Center marker (Red Cross)
        }

        # Ensure 1:1 plot scaling is active from startup
        self._init_axes()

        # Keep enough room for XY ticks/labels while maximizing plot area
        self.figure.subplots_adjust(left=0.09, right=0.995, bottom=0.10, top=0.95)
        
        # 创建自定义USV船形顶点 (数据坐标, 1:1 真实尺寸)
        # USV 实际尺寸: 长度 0.6m, 宽度 0.3m (与 Gazebo 0.60m x 0.30m 单体船严格一致)
        # 船形比例: 船头尖端 + 后部凹陷, 指向 x 正方向 (yaw=0)
        self._usv_length = 0.6   # 米
        self._usv_width = 0.3    # 米
        # 基础顶点 (以重心为原点, 单位: 米)
        # 船头在 +x 方向, 左舷在 +y 方向
        L, W = self._usv_length, self._usv_width
        self._usv_base_verts = np.array([
            [ L * 0.5,      0.0],         # 船头
            [-L * 0.35,  W * 0.5],        # 左后角
            [-L * 0.15,     0.0],         # 尾部凹陷
            [-L * 0.35, -W * 0.5],        # 右后角
        ])  # shape: (4, 2)
        # 旧箭头路径 (用于 scatter 固定像素模式, grid>2m时使用)
        arrow_verts = [
            (1.0, 0.0), (-0.8, 0.6), (-0.4, 0.0), (-0.8, -0.6), (1.0, 0.0),
        ]
        arrow_codes = [MplPath.MOVETO, MplPath.LINETO, MplPath.LINETO, MplPath.LINETO, MplPath.CLOSEPOLY]
        self._usv_arrow_path = MplPath(arrow_verts, arrow_codes)
        # 渲染模式: 'polygon' (1:1真实尺寸) 或 'scatter' (固定像素)
        self._usv_render_mode = None  # 初始未定, 首帧时决定
        
        # Apply theme to axes
        self.set_theme('modern_dark')

        # ========== 编队信息 ==========
        self._formation_leader_ids = set()    # 编队领队 ID 集合
        self._formation_follower_ids = set()  # 编队跟随者 ID 集合
        self._formation_rings = {}  # {usv_id: artist} 领队外圈artist缓存

        # ========== Timer ==========
        # Update at 5Hz to prevent blocking main thread
        self.timer = QTimer(self)
        self.timer.timeout.connect(self.update_plot)
        self.timer.start(200) # 200ms

        # Interaction State
        self.is_panning = False
        self.last_mouse_pos = None

        # Signals
        self.canvas.mpl_connect('scroll_event', self.on_scroll)
        self.canvas.mpl_connect('button_press_event', self.on_click)
        self.canvas.mpl_connect('button_release_event', self.on_release)
        self.canvas.mpl_connect('motion_notify_event', self.on_move)

        self._center_on_screen()
        # Track last data update to avoid excessive plotting
        self.last_update_time = time.time()

    def set_theme(self, theme_name):
        """Set the theme for the plot window (Dark/Light)"""
        is_dark = (theme_name == 'modern_dark')
        
        if is_dark:
            # Colors for Dark Mode
            bg_color = "#2b2b2b" # Window BG
            fg_color = "#ecf0f1" # Text Color
            group_bg = "#3a3a3a"
            button_bg = "#3498db"
            button_fg = "#ffffff"
            
            # Matplotlib Colors
            mpl_fig_bg = '#2b2b2b'
            mpl_ax_bg = '#1e1e1e'
            mpl_text = '#ecf0f1'
            mpl_grid = '#7f8c8d'
            mpl_toolbar_bg = "#34495e"
            home_color = '#ffffff'  # White home in dark mode
            home_edge = '#000000'
        else:
            # Colors for Light Mode
            bg_color = "#f5f5f5" # Window BG
            fg_color = "#2c3e50" # Text Color
            group_bg = "#ffffff"
            button_bg = "#3498db"
            button_fg = "#ffffff"
            
            # Matplotlib Colors
            mpl_fig_bg = '#f5f5f5'
            mpl_ax_bg = '#ffffff'
            mpl_text = '#2c3e50'
            mpl_grid = '#bdc3c7'
            mpl_toolbar_bg = "#e0e0e0"
            home_color = '#333333' # Dark grey home in light mode
            home_edge = '#ffffff'

        self.home_marker_style = {'facecolor': home_color, 'edgecolor': home_edge, 'linewidth': 1}
        
        # 1. Qt Widget Stylesheet
        style_sheet = f"""
            QWidget {{
                background-color: {bg_color};
                color: {fg_color};
            }}
            QGroupBox {{
                background-color: {group_bg};
                border: 2px solid {mpl_grid};
                border-radius: 6px;
                margin-top: 15px;
                padding: 15px;
                font-weight: bold;
                color: {fg_color};
            }}
            QGroupBox::title {{
                subcontrol-origin: margin;
                subcontrol-position: top left;
                left: 10px;
                padding: 0px 8px 0px 8px;
                background-color: {bg_color};
                color: {fg_color};
            }}
            QCheckBox {{
                background-color: transparent;
                color: {fg_color};
                font-size: 10pt;
                spacing: 5px;
            }}
            QPushButton {{
                background-color: {button_bg};
                color: {button_fg};
                border: none;
                padding: 8px 15px;
                border-radius: 5px;
                font-size: 10pt;
                font-weight: bold;
            }}
            QPushButton:hover {{
                background-color: #2980b9;
            }}
            QLabel {{
                background-color: transparent;
                color: {fg_color};
                font-size: 10pt;
            }}
        """
        self.setStyleSheet(style_sheet)
        
        # Update Toolbar (深色模式下用浅钢蓝底保证内置深色图标清晰可读)
        if hasattr(self, 'toolbar'):
            if is_dark:
                self.toolbar.setStyleSheet(
                    "QToolBar { background-color: #7c90a6; border: none; border-bottom: 1px solid #1e3a5f; spacing: 3px; }"
                    "QToolBar QToolButton { background: transparent; border-radius: 3px; padding: 2px; }"
                    "QToolBar QToolButton:hover { background-color: rgba(255, 255, 255, 65); }"
                    "QToolBar QToolButton:checked { background-color: rgba(0, 242, 255, 85); }"
                    "QToolBar QLabel { color: #0c1724; font-family: 'Consolas', 'DejaVu Sans Mono', monospace; font-size: 9pt; font-weight: 600; background: transparent; }"
                )
            else:
                self.toolbar.setStyleSheet(
                    "QToolBar { background-color: #e6eef7; border: none; border-bottom: 1px solid #bfd6ee; spacing: 3px; }"
                    "QToolBar QLabel { color: #1f364d; font-family: 'Consolas', 'DejaVu Sans Mono', monospace; font-size: 9pt; background: transparent; }"
                )

        if hasattr(self, 'canvas_3d'):
             self.canvas_3d.set_dark_mode(is_dark)
             self._refresh_mode_btn_styles(is_dark)
        
        # 2. Matplotlib Figure & Axes
        if hasattr(self, 'figure'):
            self.figure.patch.set_facecolor(mpl_fig_bg)
        
        if hasattr(self, 'ax'):
            self.ax.set_facecolor(mpl_ax_bg)
            self.ax.set_title("USV Fleet Overview (Live)", color=mpl_text)
            self.ax.set_xlabel('X (m)', color=mpl_text)
            self.ax.set_ylabel('Y (m)', color=mpl_text)
            
            # Grid
            self.ax.grid(True, linestyle='--', alpha=0.3, color=mpl_grid)
            
            # Spines
            for spine in self.ax.spines.values():
                spine.set_color(mpl_text)
            
            # Ticks
            self.ax.tick_params(axis='x', colors=mpl_text)
            self.ax.tick_params(axis='y', colors=mpl_text)
            
            # Redraw only when 2D canvas is active and has non-zero geometry
            if hasattr(self, 'canvas'):
                self._draw_home_marker()
                if getattr(self, 'view_mode', '3d') == '2d' and self.canvas.width() > 10 and self.canvas.height() > 10:
                    self.canvas.draw_idle()

    def _refresh_mode_btn_styles(self, is_dark: bool = True):
        """统一渲染视图控制栏的分段按钮、相机预设、目标下发与状态徽章（与主 HUD 视觉统一）"""
        if not hasattr(self, 'ctrl_frame'):
            return
        if is_dark:
            self.ctrl_frame.setStyleSheet("""
                QFrame#plotCtrlBar {
                    background-color: #0d1624;
                    border: 1px solid #1b324e;
                    border-radius: 6px;
                }
                QFrame#plotModeSegment, QFrame#plotSubGroup {
                    background-color: rgba(18, 33, 52, 180);
                    border: 1px solid #223f63;
                    border-radius: 5px;
                }
                QFrame#plotCtrlSep {
                    background-color: #2b4c6f;
                    border: none;
                }
                QPushButton#plotModeBtn {
                    background-color: transparent;
                    color: #9fbcd6;
                    border: 1px solid transparent;
                    border-radius: 4px;
                    padding: 2px 10px;
                    font-size: 9.5pt;
                    font-weight: 600;
                }
                QPushButton#plotModeBtn:hover {
                    background-color: rgba(79, 195, 247, 35);
                    color: #ffffff;
                }
                QPushButton#plotModeBtn:checked {
                    background-color: #005f73;
                    color: #00f2ff;
                    border: 1px solid #00d4ff;
                    font-weight: 700;
                }
                QPushButton#plotCamBtn {
                    background-color: #16263a;
                    color: #cfe4f5;
                    border: 1px solid #284666;
                    border-radius: 4px;
                    padding: 2px 8px;
                    font-size: 9pt;
                    font-weight: 600;
                }
                QPushButton#plotCamBtn:hover {
                    background-color: #1f3652;
                    border-color: #4fc3f7;
                    color: #ffffff;
                }
                QPushButton#plotGoalBtn {
                    background-color: rgba(168, 86, 16, 130);
                    color: #ffe0b2;
                    border: 1px solid #e68a2e;
                    border-radius: 5px;
                    padding: 2px 11px;
                    font-size: 9.5pt;
                    font-weight: 700;
                }
                QPushButton#plotGoalBtn:hover {
                    background-color: rgba(212, 114, 24, 195);
                    border-color: #ffb74d;
                    color: #ffffff;
                }
                QPushButton#plotToggleBtn {
                    background-color: #16263a;
                    color: #a9c4dc;
                    border: 1px solid #284666;
                    border-radius: 4px;
                    padding: 2px 9px;
                    font-size: 9pt;
                    font-weight: 600;
                }
                QPushButton#plotToggleBtn:hover {
                    border-color: #4fc3f7;
                    color: #ffffff;
                }
                QPushButton#plotToggleBtn:checked {
                    background-color: rgba(0, 119, 168, 145);
                    color: #aef7ff;
                    border: 1px solid #00d4ff;
                }
                QLabel#plotStatusBadge {
                    background-color: rgba(16, 32, 50, 190);
                    color: #8fd8f8;
                    border: 1px solid #224163;
                    border-radius: 4px;
                    padding: 3px 10px;
                    font-family: "Consolas", "DejaVu Sans Mono", monospace;
                    font-size: 9pt;
                    font-weight: 600;
                }
            """)
        else:
            self.ctrl_frame.setStyleSheet("""
                QFrame#plotCtrlBar {
                    background-color: #eef4fb;
                    border: 1px solid #c3d6ea;
                    border-radius: 6px;
                }
                QFrame#plotModeSegment, QFrame#plotSubGroup {
                    background-color: #f9fcff;
                    border: 1px solid #cddff2;
                    border-radius: 5px;
                }
                QFrame#plotCtrlSep {
                    background-color: #c5d6e8;
                    border: none;
                }
                QPushButton#plotModeBtn {
                    background-color: transparent;
                    color: #425b76;
                    border: 1px solid transparent;
                    border-radius: 4px;
                    padding: 2px 10px;
                    font-size: 9.5pt;
                    font-weight: 600;
                }
                QPushButton#plotModeBtn:hover {
                    background-color: #e3f0ff;
                    color: #005a9e;
                }
                QPushButton#plotModeBtn:checked {
                    background-color: #0078d7;
                    color: #ffffff;
                    border: 1px solid #005a9e;
                    font-weight: 700;
                }
                QPushButton#plotCamBtn {
                    background-color: #ffffff;
                    color: #243b53;
                    border: 1px solid #b8cfe5;
                    border-radius: 4px;
                    padding: 2px 8px;
                    font-size: 9pt;
                    font-weight: 600;
                }
                QPushButton#plotCamBtn:hover {
                    background-color: #edf5ff;
                    border-color: #0078d7;
                    color: #005a9e;
                }
                QPushButton#plotGoalBtn {
                    background-color: #fff3e0;
                    color: #a84b00;
                    border: 1px solid #f59e42;
                    border-radius: 5px;
                    padding: 2px 11px;
                    font-size: 9.5pt;
                    font-weight: 700;
                }
                QPushButton#plotGoalBtn:hover {
                    background-color: #ffe0b2;
                    border-color: #e67e22;
                }
                QPushButton#plotToggleBtn {
                    background-color: #ffffff;
                    color: #334e68;
                    border: 1px solid #b8cfe5;
                    border-radius: 4px;
                    padding: 2px 9px;
                    font-size: 9pt;
                    font-weight: 600;
                }
                QPushButton#plotToggleBtn:hover {
                    border-color: #0078d7;
                    color: #005a9e;
                }
                QPushButton#plotToggleBtn:checked {
                    background-color: #d9ecff;
                    color: #005a9e;
                    border: 1px solid #0078d7;
                }
                QLabel#plotStatusBadge {
                    background-color: #ffffff;
                    color: #1f364d;
                    border: 1px solid #c3d6ea;
                    border-radius: 4px;
                    padding: 3px 10px;
                    font-family: "Consolas", "DejaVu Sans Mono", monospace;
                    font-size: 9pt;
                    font-weight: 600;
                }
            """)

        is_3d = getattr(self, 'view_mode', '3d') == '3d'
        if hasattr(self, 'btn_mode_3d'):
            self.btn_mode_3d.setChecked(is_3d)
        if hasattr(self, 'btn_mode_2d'):
            self.btn_mode_2d.setChecked(not is_3d)
        if hasattr(self, 'btn_toggle_symbols'):
            self.btn_toggle_symbols.setChecked(bool(getattr(self, 'show_status_symbols', True)))
        if hasattr(self, 'btn_toggle_wind'):
            self.btn_toggle_wind.setChecked(bool(getattr(self, 'show_wind_arrows', True)))
        if hasattr(self, 'btn_toggle_legend'):
            self.btn_toggle_legend.setChecked(bool(getattr(self, 'show_symbol_legend', False)))

    def _on_toggle_status_symbols(self, checked: bool):
        self.show_status_symbols = bool(checked)
        self.show_reach_rings = bool(checked)
        self._refresh_mode_btn_styles(getattr(self.canvas_3d, '_is_dark', True))
        self.update_plot()

    def _on_toggle_wind_arrows(self, checked: bool):
        self.show_wind_arrows = bool(checked)
        self._refresh_mode_btn_styles(getattr(self.canvas_3d, '_is_dark', True))
        self.update_plot()

    def _on_toggle_symbol_legend(self, checked: bool):
        self.show_symbol_legend = bool(checked)
        self._refresh_mode_btn_styles(getattr(self.canvas_3d, '_is_dark', True))
        self.update_plot()

    def set_toolbar_visible(self, visible: bool):
        """显示或隐藏 3D/2D 态势图顶部控制条（沉浸模式默认隐藏以最大化运动画布）"""
        if hasattr(self, 'ctrl_frame') and self.ctrl_frame is not None:
            self.ctrl_frame.setVisible(bool(visible))

    def apply_language(self, lang: str):
        """热切换态势图工具栏语言 (zh / en)"""
        from gs_gui.i18n import tr
        if hasattr(self, 'btn_mode_3d'):
            self.btn_mode_3d.setText(tr('plot_3d', lang))
        if hasattr(self, 'btn_mode_2d'):
            self.btn_mode_2d.setText(tr('plot_2d', lang))
        if hasattr(self, 'btn_preset_iso'):
            self.btn_preset_iso.setText(tr('plot_iso', lang))
        if hasattr(self, 'btn_preset_top'):
            self.btn_preset_top.setText(tr('plot_top', lang))
        if hasattr(self, 'btn_preset_xz'):
            self.btn_preset_xz.setText(tr('plot_xz', lang))
        if hasattr(self, 'btn_preset_fit'):
            self.btn_preset_fit.setText(tr('plot_fit', lang))
        if hasattr(self, 'btn_quick_3d_goal'):
            self.btn_quick_3d_goal.setText(tr('plot_goal', lang))
        if hasattr(self, 'btn_toggle_symbols'):
            self.btn_toggle_symbols.setText(tr('plot_symbols', lang))
        if hasattr(self, 'btn_toggle_wind'):
            self.btn_toggle_wind.setText("~ 风场箭头" if lang == 'zh' else "~ Wind")
        if hasattr(self, 'btn_toggle_legend'):
            self.btn_toggle_legend.setText(tr('plot_legend', lang))
        if hasattr(self, 'canvas_3d'):
            self.canvas_3d.update()
        try:
            self.update_plot()
        except Exception:
            pass

    def set_view_mode(self, mode: str):
        self.view_mode = '2d' if str(mode).lower() == '2d' else '3d'
        is_3d = (self.view_mode == '3d')
        if hasattr(self, 'btn_mode_3d'):
            self.btn_mode_3d.setChecked(is_3d)
        if hasattr(self, 'btn_mode_2d'):
            self.btn_mode_2d.setChecked(not is_3d)
        if hasattr(self, '_cam_btn_container'):
            self._cam_btn_container.setVisible(is_3d)
        if hasattr(self, 'view_stack'):
            self.view_stack.setCurrentIndex(0 if is_3d else 1)
        self._refresh_mode_btn_styles(getattr(self.canvas_3d, '_is_dark', True))
        self.update_plot()

    def open_send_3d_target_dialog(self, default_xyz=(0.0, 0.0, 0.0), preselected_id=None):
        usv_list = self.get_usv_list_func() or []
        sel_id = preselected_id or getattr(self.canvas_3d, 'selected_usv_id', None)
        dlg = ThreeDTargetDialog(usv_list, default_xyz=default_xyz, preselected_id=sel_id, parent=self)
        if dlg.exec_() == QDialog.Accepted:
            payload = dlg.get_payload()
            if payload.get('usv_ids') and callable(self.request_send_3d_target_callback):
                self.request_send_3d_target_callback(payload)

    def fill_departed_spinboxes(self, x: float, y: float, z: float = 0.0):
        if callable(self.request_fill_departed_callback):
            self.request_fill_departed_callback(float(x), float(y), float(z))

    def _init_axes(self):
        """Initialize fixed axes properties."""
        # Keep 1:1 metric scale (no shape distortion)
        self.ax.set_aspect('equal', adjustable='datalim')
        # Detailed styling is now handled in set_theme()
        
        # Draw initial home marker
        self._draw_home_marker()

    def _enforce_equal_aspect_fill(self):
        """Keep x/y metric scale at 1:1 while filling the available axes box."""
        xlim = self.ax.get_xlim()
        ylim = self.ax.get_ylim()

        data_w = float(xlim[1] - xlim[0])
        data_h = float(ylim[1] - ylim[0])
        if data_w <= 0.0 or data_h <= 0.0:
            return

        bbox = self.ax.get_window_extent()
        view_w = float(bbox.width)
        view_h = float(bbox.height)
        if view_w <= 0.0 or view_h <= 0.0:
            return

        target_ratio = view_w / view_h
        current_ratio = data_w / data_h

        cx = 0.5 * (xlim[0] + xlim[1])
        cy = 0.5 * (ylim[0] + ylim[1])

        self._updating_limits = True
        if current_ratio < target_ratio:
            new_w = data_h * target_ratio
            half_w = 0.5 * new_w
            self.ax.set_xlim(cx - half_w, cx + half_w)
        elif current_ratio > target_ratio:
            new_h = data_w / target_ratio
            half_h = 0.5 * new_h
            self.ax.set_ylim(cy - half_h, cy + half_h)
        self._updating_limits = False
        
    def _draw_home_marker(self):
        """Draw or update the Home marker at current home position"""
        # Define House Icon Path (Triangle on Top, Square on bottom)
        # Vertices for a simple house shape centered at (0,0)
        # Scale can be adjusted with 's' parameter in scatter, but path vertices are relative
        vertices = [
            (-1, -1), (1, -1), (1, 0.5), (0, 1.5), (-1, 0.5), (0,0) # Close polygon technically not needed if filled, but good practice
        ]
        codes = [
            patches.Path.MOVETO,
            patches.Path.LINETO,
            patches.Path.LINETO,
            patches.Path.LINETO,
            patches.Path.LINETO,
            patches.Path.CLOSEPOLY
        ]
        house_path = patches.Path(vertices, codes)
        
        # Remove old marker if exists
        if self.artists['home_marker']:
            self.artists['home_marker'].remove()
            self.artists['home_marker'] = None
            
        style = getattr(self, 'home_marker_style', {'facecolor': 'white', 'edgecolor': 'black', 'linewidth': 1})
        
        # Draw new marker using Scatter with custom path
        # s=150 is the size area in points^2
        self.artists['home_marker'] = self.ax.scatter(
            [self.home_pos[0]], [self.home_pos[1]], 
            marker=house_path, 
            s=200, 
            facecolor=style['facecolor'],
            edgecolor=style['edgecolor'],
            linewidth=style['linewidth'],
            zorder=3, # Below USVs but above grid
            label='Home'
        )

    def set_formation_info(self, leader_ids: list, follower_ids: list):
        """
        设置编队信息，用于在绘图中区分领队和跟随者
        
        领队标记会比普通USV大一圈，并带有金色外环。
        
        Args:
            leader_ids: 领队 USV ID 列表（空列表表示清除编队信息）
            follower_ids: 跟随者 USV ID 列表
        """
        self._formation_leader_ids = set(leader_ids) if leader_ids else set()
        self._formation_follower_ids = set(follower_ids) if follower_ids else set()
        # 清除旧的外圈标记
        for uid, ring in self._formation_rings.items():
            try:
                ring.remove()
            except Exception:
                pass
        self._formation_rings.clear()

    def draw_area_center_marker(self, x, y):
        """Draw or update the Area Center marker (Red Cross)"""
        # Update stored position for auto-scale logic
        self.area_center_pos = (x, y)

        # Remove old marker if exists
        if self.artists['area_center_marker']:
            self.artists['area_center_marker'].remove()
            self.artists['area_center_marker'] = None
            
        # Draw new marker (Red Cross)
        # Using zorder=4 to be above grid/home but below USVs
        self.artists['area_center_marker'] = self.ax.scatter(
            [x], [y], 
            marker='+', 
            s=150, 
            c='red', 
            linewidth=2.0, 
            zorder=4, 
            label='Area Center'
        )
        self.canvas.draw_idle()

    def set_airship_qgc_waypoints(self, pts: list):
        """飞艇专属：同步更新 3D 与 2D 主界面的 QGC 远距规划路径并自动缩放全景。"""
        self._airship_qgc_waypoints_2d = list(pts or [])
        if hasattr(self, 'canvas_3d') and self.canvas_3d is not None:
            self.canvas_3d.set_airship_qgc_waypoints(self._airship_qgc_waypoints_2d)
        if hasattr(self, 'canvas') and self.canvas is not None:
            self.canvas.draw_idle()

    def set_preview_path(self, task_data_list, offset=(0.0, 0.0), angle=0.0):
        """Set task data for preview
        Args:
            task_data_list: List of task steps
            offset: (x, y) offset to add to task coordinates (e.g. area_center)
            angle: Rotation angle in degrees (0-359), rotating around the Area Center origin (before offset translation if using local coords assumption, or after?)
                   Usually: Global = R * Local + Offset
        """
        # print(f"DEBUG: set_preview_path called with {len(task_data_list)} items, offset={offset}, angle={angle}")
        self.preview_trails = {}
        # Clear previous preview artists
        for key in ['preview_lines', 'preview_markers_start', 'preview_markers_end', 'preview_markers_mid', 'preview_markers_maneuver', 'preview_labels_start', 'preview_sync_texts']:
            # preview_sync_texts may store lists
            val = self.artists.get(key, {})
            if isinstance(val, dict):
                for artist in val.values():
                    # some values may be lists of artists
                    if isinstance(artist, list):
                        for a in artist:
                            try:
                                a.remove()
                            except Exception:
                                pass
                    else:
                        try:
                            artist.remove()
                        except Exception:
                            pass
                val.clear()
            
        if not task_data_list:
            self.update_plot()
            return

        # Prepare rotation
        theta = radians(angle)
        cos_t = cos(theta)
        sin_t = sin(theta)

        # Ensure autoscaling is active on new task load
        # self.auto_scale = True 
        # (Already done in main block below, but ensuring reset is good)

        # Group by USV
        temp = {}
        for item in task_data_list:
            uid = item.get('usv_id')
            step = item.get('step', 0)
            
            # Extract position (handle nested dictionary structure from ClusterTaskManager)
            x_local = 0.0
            y_local = 0.0
            z_local = 0.0
            
            if 'position' in item and isinstance(item['position'], dict):
                x_local = float(item['position'].get('x', 0.0))
                y_local = float(item['position'].get('y', 0.0))
                z_local = float(item['position'].get('z', 0.0))
            else:
                x_local = float(item.get('x', 0.0))
                y_local = float(item.get('y', 0.0))
                z_local = float(item.get('z', 0.0))
            
            # Apply Rotation (around local 0,0)
            x_rot = x_local * cos_t - y_local * sin_t
            y_rot = x_local * sin_t + y_local * cos_t
            
            # Apply Offset (Translate to Area Center global position, preserving Z)
            ox = float(offset[0]) if len(offset) > 0 else 0.0
            oy = float(offset[1]) if len(offset) > 1 else 0.0
            oz = float(offset[2]) if len(offset) > 2 else 0.0
            x_final = x_rot + ox
            y_final = y_rot + oy
            z_final = z_local + oz
            
            # Extract Maneuver info
            m_type = item.get('maneuver_type', 0)
            
            if uid not in temp:
                temp[uid] = []
            # Preserve relevant metadata such as led color and nav_mode for preview rendering
            temp[uid].append({
                'step': step,
                'pos': (x_final, y_final, z_final),
                'maneuver_type': m_type,
                'maneuver_trigger_progress': float(item.get('maneuver_trigger_progress', -1.0)) if isinstance(item, dict) else -1.0,
                'maneuver_trigger_after_m': float(item.get('maneuver_trigger_after_m', 0.0) or 0.0) if isinstance(item, dict) else 0.0,
                'led': item.get('led') if isinstance(item, dict) else None,
                'nav_mode': (item.get('nav_mode') or 0) if isinstance(item, dict) else 0,
                'usv_id': uid
            })
            
        # Sort and store
        for uid, items in temp.items():
            items.sort(key=lambda x: x['step'])
            # Store full item dict to preserve maneuver info
            self.preview_trails[uid] = items 
        
        if hasattr(self, 'canvas_3d'):
            self.canvas_3d.fit_scene()
        self.update_plot()

    def request_redraw(self):
        # Update grid visibility
        self.ax.grid(self.show_grid)
        self.update_plot()

    def _get_led_color_hex(self, led_info):
        """Convert LED info {'color': [r,g,b]} to hex string."""
        if not led_info or 'color' not in led_info:
            return None
        try:
            rgb = led_info['color']
            
            # 视觉优化：避免纯黑色在深色背景下隐身
            # 如果亮度过低（接近黑色），强制提亮为深灰色
            if len(rgb) == 3:
                if sum(rgb) < 30: # 阈值判定
                    rgb = [80, 80, 80] # 提亮为灰色
                    
                return '#{:02x}{:02x}{:02x}'.format(int(rgb[0]), int(rgb[1]), int(rgb[2]))
        except:
            pass
        return None

    def _resolve_led_color(self, led_val):
        """Resolve various LED value formats to a matplotlib-friendly color string.
        Handles dict {'color':[r,g,b]}, '#rrggbb', 'r,g,b', 'color_select|r,g,b',
        and treats 'off'/'black' as contrast color against axes background.
        """
        if not led_val:
            return None

        def _contrast_color_against_axes():
            try:
                rgba = self.ax.get_facecolor()
                r, g, b = rgba[0], rgba[1], rgba[2]
                lum = 0.299 * r + 0.587 * g + 0.114 * b
                return '#ffffff' if lum < 0.5 else '#000000'
            except Exception:
                return '#ffffff'

        # dict format
        if isinstance(led_val, dict) and 'color' in led_val:
            parsed = self._get_led_color_hex(led_val)
            if not parsed:
                return _contrast_color_against_axes()
            try:
                rr = int(parsed[1:3], 16) / 255.0
                gg = int(parsed[3:5], 16) / 255.0
                bb = int(parsed[5:7], 16) / 255.0
                lum = 0.299 * rr + 0.587 * gg + 0.114 * bb
                if lum < 0.05:
                    return _contrast_color_against_axes()
            except Exception:
                pass
            return parsed

        try:
            s = str(led_val).strip()
            if '|' in s:
                s = s.split('|')[-1].strip()
            if s.lower() in ('off', 'none', '0', 'false', 'disable', 'disabled'):
                return _contrast_color_against_axes()
            if s.startswith('#'):
                if s.lower() in ('#000000', '#000'):
                    return _contrast_color_against_axes()
                return s
            if ',' in s:
                parts = [p.strip() for p in s.split(',') if p.strip()]
                if len(parts) >= 3:
                    try:
                        r, g, b = int(parts[0]), int(parts[1]), int(parts[2])
                        if r == 0 and g == 0 and b == 0:
                            return _contrast_color_against_axes()
                        return '#{:02x}{:02x}{:02x}'.format(max(0,min(255,r)), max(0,min(255,g)), max(0,min(255,b)))
                    except Exception:
                        pass
            if s.lower() == 'black':
                return _contrast_color_against_axes()
            # 兼容 XML 数字型 LED 模式编号 (如 led="1" / "2" / "3")，映射为高对比度预设颜色
            if s.isdigit():
                led_palette = {
                    '1': '#00E5FF',
                    '2': '#FFD740',
                    '3': '#FF6E40',
                    '4': '#69F0AE',
                    '5': '#CE93D8',
                }
                return led_palette.get(s, _contrast_color_against_axes())
            # 兜底校验是否为合法 matplotlib 颜色，杜绝非法值导致 scatter 报错
            from matplotlib.colors import is_color_like
            return s if is_color_like(s) else None
        except Exception:
            return None

    def on_limits_changed(self, event=None):
        """Callback for axis limit changes (zoom/pan)"""
        if not self._updating_limits and self.auto_scale:
            self.auto_scale = False
            
    def update_plot(self):
        # 如果控件被隐藏或其父窗口被隐藏，则不刷新（节省资源）
        if not self.isVisible() and not self.parentWidget():
           return
        # 嵌入式模式下，如果所在 Tab 没有显示，也可以跳过（可选优化）
        
        usv_list = self.get_usv_list_func()
        
        # Blink state (0 or 1)
        blink_on = (int(time.time() * 2) % 2) == 0  # 2Hz blink

        # === NO CLEARING FIGURE ===
        # We reuse 'self.ax' and update artists

        all_x = []
        all_y = []
        
        # Include Fixed Points in Auto Scale (Home & Area Center)
        if hasattr(self, 'home_pos') and self.home_pos:
            all_x.append(self.home_pos[0])
            all_y.append(self.home_pos[1])
            
        if hasattr(self, 'area_center_pos') and self.area_center_pos:
            all_x.append(self.area_center_pos[0])
            all_y.append(self.area_center_pos[1])
        
        # Default colors
        default_colors = ['#3498db', '#e74c3c', '#2ecc71', '#f39c12', '#9b59b6']

        self.active_usv_points = [] # For click detection

        # --- Draw Preview Trails (Plan) First ---
        # 0.5 飞艇专属 QGC 远距规划路径 (2D 视图叠加绘制并纳入自动缩放视野)
        qgc_pts = getattr(self, '_airship_qgc_waypoints_2d', None) or []
        if not hasattr(self, '_qgc_2d_artists'):
            self._qgc_2d_artists = []
        for art in self._qgc_2d_artists:
            try:
                art.remove()
            except Exception:
                pass
        self._qgc_2d_artists = []
        if qgc_pts:
            qx = [float(p.get('x', 0.0)) for p in qgc_pts]
            qy = [float(p.get('y', 0.0)) for p in qgc_pts]
            all_x.extend(qx)
            all_y.extend(qy)
            ln, = self.ax.plot(qx, qy, color='#00E5FF', linestyle='--', linewidth=1.8, marker='o', markersize=5, zorder=6)
            self._qgc_2d_artists.append(ln)
            for p in qgc_pts:
                tx = self.ax.text(
                    float(p.get('x', 0.0)), float(p.get('y', 0.0)),
                    f" {p.get('name', 'WP')}", color='#00E5FF', fontsize=8, fontweight='bold', zorder=7
                )
                self._qgc_2d_artists.append(tx)

        if self.show_preview and hasattr(self, 'preview_trails'):
            for uid, points in self.preview_trails.items():
                if len(points) > 0:
                    # points is list of dicts: {'pos': (x,y), ...}
                    px = [p['pos'][0] for p in points]
                    py = [p['pos'][1] for p in points]
                    
                    plain_x = list(px)
                    plain_y = list(py)
                    all_x.extend(plain_x)
                    all_y.extend(plain_y)

                    # 1. Dashed Line
                    if uid not in self.artists['preview_lines']:
                        # Zorder 5 (above grid/home/area_center)
                        line, = self.ax.plot(px, py, color='#aaaaaa', alpha=0.6, linestyle='--', linewidth=1.0, zorder=5)
                        self.artists['preview_lines'][uid] = line
                    else:
                        self.artists['preview_lines'][uid].set_data(px, py)
                        # Ensure visibility and style
                        self.artists['preview_lines'][uid].set_color('#aaaaaa')
                        self.artists['preview_lines'][uid].set_linestyle('--')
                        self.artists['preview_lines'][uid].set_linewidth(1.0)
                        self.artists['preview_lines'][uid].set_zorder(5)
                        self.artists['preview_lines'][uid].set_visible(True)
                    
                    # 2. Start/End Points
                    # If a led color is provided in the preview data, use it for the markers
                    preview_led = points[0].get('led') if isinstance(points[0], dict) else None
                    preview_color = self._resolve_led_color(preview_led) or '#2ecc71'
                    end_color = preview_color or '#e74c3c'

                    if uid not in self.artists['preview_markers_start']:
                        # Zorder increased to 6
                        start = self.ax.scatter([px[0]], [py[0]], c=preview_color, s=30, marker='o', zorder=6, edgecolors='white', linewidth=0.5, label='Start')
                        end = self.ax.scatter([px[-1]], [py[-1]], c=preview_color, s=30, marker='o', zorder=6, edgecolors='white', linewidth=0.5, label='End')
                        self.artists['preview_markers_start'][uid] = start
                        self.artists['preview_markers_end'][uid] = end
                        
                        # Add USV ID Label at Start
                        text_artist = self.ax.text(px[0], py[0], f" {uid}", fontsize=9, color=preview_color, verticalalignment='bottom', horizontalalignment='left', zorder=7, fontweight='bold')
                        self.artists['preview_labels_start'][uid] = text_artist
                        
                        if len(points) > 2:
                            mid = self.ax.scatter(px[1:-1], py[1:-1], c=preview_color, s=10, marker='.', zorder=6, edgecolors='none')
                            self.artists['preview_markers_mid'][uid] = mid
                        # Create '=' markers for any sync nav_mode points in preview
                        sync_points = [p for p in points if int(p.get('nav_mode') or 0) == 1]
                        sync_texts = []
                        # create transform with 3 pixel offset to the right-top
                        base_transform = offset_copy(self.ax.transData, fig=self.figure, x=5, y=5, units='dots')
                        for sp in sync_points:
                            sx, sy = sp['pos'][0], sp['pos'][1]
                            txt = self.ax.text(sx, sy, '=', fontsize=12, color=preview_color if preview_color else '#f1c40f', ha='center', va='center', zorder=8, fontweight='bold', transform=base_transform)
                            sync_texts.append(txt)
                        if sync_texts:
                            self.artists['preview_sync_texts'][uid] = sync_texts
                    else:
                        self.artists['preview_markers_start'][uid].set_visible(True)
                        self.artists['preview_markers_end'][uid].set_visible(True)
                        self.artists['preview_markers_start'][uid].set_zorder(6)
                        self.artists['preview_markers_end'][uid].set_zorder(6)
                        
                        # Update Start Label
                        if uid in self.artists['preview_labels_start']:
                            self.artists['preview_labels_start'][uid].set_position((px[0], py[0]))
                            self.artists['preview_labels_start'][uid].set_visible(True)
                            self.artists['preview_labels_start'][uid].set_color(preview_color)
                        else:
                            # Create if missing (defensive)
                            text_artist = self.ax.text(px[0], py[0], f" {uid}", fontsize=9, color=preview_color, verticalalignment='bottom', horizontalalignment='left', zorder=7, fontweight='bold')
                            self.artists['preview_labels_start'][uid] = text_artist
                        
                        if uid in self.artists['preview_markers_mid']:
                            self.artists['preview_markers_mid'][uid].set_visible(True)
                            self.artists['preview_markers_mid'][uid].set_zorder(6)
                            # Update mid points offsets
                            if len(points) > 2:
                                self.artists['preview_markers_mid'][uid].set_offsets(np.c_[px[1:-1], py[1:-1]])
                                try:
                                    self.artists['preview_markers_mid'][uid].set_facecolor(preview_color)
                                except Exception:
                                    pass
                            else:
                                self.artists['preview_markers_mid'][uid].set_visible(False)
                        # Update or create sync texts for preview
                        sync_points = [p for p in points if int(p.get('nav_mode') or 0) == 1]
                        if sync_points:
                            existing = self.artists.get('preview_sync_texts', {}).get(uid)
                            if existing and isinstance(existing, list) and len(existing) == len(sync_points):
                                # update positions
                                for idx_sp, sp in enumerate(sync_points):
                                    sx, sy = sp['pos'][0], sp['pos'][1]
                                    existing[idx_sp].set_position((sx, sy))
                                    existing[idx_sp].set_visible(True)
                            else:
                                # remove old if any
                                if uid in self.artists['preview_sync_texts']:
                                    old = self.artists['preview_sync_texts'].pop(uid)
                                    for o in old:
                                        try:
                                            o.remove()
                                        except Exception:
                                            pass
                                sync_texts = []
                                base_transform = offset_copy(self.ax.transData, fig=self.figure, x=5, y=5, units='dots')
                                for sp in sync_points:
                                    sx, sy = sp['pos'][0], sp['pos'][1]
                                    txt = self.ax.text(sx, sy, '=', fontsize=12, color=preview_color if preview_color else '#f1c40f', ha='center', va='center', zorder=8, fontweight='bold', transform=base_transform)
                                    sync_texts.append(txt)
                                if sync_texts:
                                    self.artists['preview_sync_texts'][uid] = sync_texts
                        else:
                            # hide any existing
                            if uid in self.artists.get('preview_sync_texts', {}):
                                for t in self.artists['preview_sync_texts'][uid]:
                                    t.set_visible(False)
                                
                        # Update start/end positions and colors
                        self.artists['preview_markers_start'][uid].set_offsets([[px[0], py[0]]])
                        self.artists['preview_markers_end'][uid].set_offsets([[px[-1], py[-1]]])
                        try:
                            self.artists['preview_markers_start'][uid].set_facecolor(preview_color)
                            self.artists['preview_markers_end'][uid].set_facecolor(preview_color)
                        except Exception:
                            pass

                    # 3. Maneuver Rings (ROTATE=1 画在目标航点；ROLL=2 按 trigger_progress / trigger_after_m 画在航段实际翻滚位置！)
                    maneuver_points = []
                    for idx_p, p in enumerate(points):
                        m_t = p.get('maneuver_type', 0)
                        if m_t == 1:
                            maneuver_points.append((p['pos'][0], p['pos'][1]))
                        elif m_t == 2:
                            if idx_p > 0:
                                x0, y0 = points[idx_p - 1]['pos'][0], points[idx_p - 1]['pos'][1]
                                x1, y1 = p['pos'][0], p['pos'][1]
                                seg_l = hypot(x1 - x0, y1 - y0)
                                aft_m = float(p.get('maneuver_trigger_after_m', 0.0) or 0.0)
                                raw_pr = float(p.get('maneuver_trigger_progress', -1.0))
                                ratio = min(1.0, max(0.0, aft_m / seg_l)) if (aft_m > 1e-3 and seg_l > 1e-3) else (
                                    min(1.0, max(0.0, raw_pr)) if raw_pr >= 0.0 else 0.5
                                )
                                maneuver_points.append((x0 + ratio * (x1 - x0), y0 + ratio * (y1 - y0)))
                            else:
                                maneuver_points.append((p['pos'][0], p['pos'][1]))
                    if maneuver_points:
                        mx, my = zip(*maneuver_points)
                        if uid not in self.artists['preview_markers_maneuver']:
                            # s=300 for larger ring, facecolor='none'
                            rings = self.ax.scatter(mx, my, s=300, marker='o', 
                                                  facecolor='none', edgecolor='#f39c12', 
                                                  linewidth=2.5, zorder=2, label='Maneuver')
                            self.artists['preview_markers_maneuver'][uid] = rings
                        else:
                            self.artists['preview_markers_maneuver'][uid].set_offsets(np.c_[mx, my])
                            self.artists['preview_markers_maneuver'][uid].set_visible(True)
                    elif uid in self.artists['preview_markers_maneuver']:
                         self.artists['preview_markers_maneuver'][uid].set_visible(False)

        else:
            # Hide preview artists
            for cat in ['preview_lines', 'preview_markers_start', 'preview_markers_end', 'preview_markers_mid', 'preview_markers_maneuver']:
                 for artist in self.artists[cat].values():
                     artist.set_visible(False)

        # --- 判断渲染模式: 根据Y轴网格间距 ---
        yticks = self.ax.get_yticks()
        if len(yticks) >= 2:
            grid_spacing = abs(yticks[1] - yticks[0])
        else:
            ylim = self.ax.get_ylim()
            grid_spacing = abs(ylim[1] - ylim[0]) / 5.0  # 估算
        # 始终使用 1:1 真实米制多边形渲染，确保 28m 飞艇 / 5m 海豚 / 1.8m 飞行球 / 0.6m 无人船比例真实可辨
        new_mode = 'polygon'
        
        # 切换模式时, 移除所有旧的 USV 标记
        if self._usv_render_mode is not None and new_mode != self._usv_render_mode:
            old_key = 'usv_polys' if self._usv_render_mode == 'polygon' else 'usv_scatters'
            for uid, artist in list(self.artists[old_key].items()):
                artist.remove()
            self.artists[old_key].clear()
        self._usv_render_mode = new_mode

        # --- Track current USVs to handle removals ---
        active_usv_ids = set()

        # --- Draw Live USVs ---
        for idx, usv in enumerate(usv_list):
            usv_id = usv.get('namespace', 'unknown')
            
            # Skip disconnected USVs
            if not usv.get('connected', False):
                continue

            active_usv_ids.add(usv_id)
            
            pos = usv.get('position', {})
            x = pos.get('x', 0.0)
            y = pos.get('y', 0.0)
            yaw = usv.get('yaw', 0.0) # radians
            
            all_x.append(x)
            all_y.append(y)

            # --- 1. Determine Color ---
            led_info = usv.get('led_status')
            color_hex = self._get_led_color_hex(led_info)
            if not color_hex:
                color_hex = default_colors[idx % len(default_colors)]
            
            # --- 2. Determine Blinking ---
            vel = usv.get('velocity', {}).get('linear', {})
            speed = sqrt(vel.get('x', 0)**2 + vel.get('y', 0)**2)
            is_moving = speed > 0.1
            display_alpha = 1.0 if (not is_moving or blink_on) else 0.4
            
            # --- 3. Update/Create USV Marker ---
            is_leader = usv_id in self._formation_leader_ids
            edge_color = '#FFD700' if is_leader else '#ecf0f1'  # 金色边框表示领队
            edge_width = 2.5 if is_leader else 1.2
            
            if self._usv_render_mode == 'polygon':
                # ===== 模式A: Polygon (各机架严格 1:1 真实米制尺寸) =====
                vt_poly = str(usv.get('vehicle_type', '') or '').strip().lower()
                if vt_poly in ('bionic_airship', 'airship'):
                    # 28.0m x 7.0m 飞艇梭形轮廓
                    base_v = np.array([[14.0, 0.0], [5.0, 3.5], [-10.0, 2.8], [-14.0, 0.0], [-10.0, -2.8], [5.0, -3.5]])
                elif vt_poly in ('bionic_dolphin', 'dolphin'):
                    # 5.0m x 1.0m 海豚轮廓
                    base_v = np.array([[2.5, 0.0], [0.5, 0.5], [-2.5, 0.6], [-2.0, 0.0], [-2.5, -0.6], [0.5, -0.5]])
                elif vt_poly in ('flying_sphere', 'vector_sphere', 'sphere', 'uav'):
                    # Ø1.80m (R=0.90m) 圆形球体
                    angs = np.linspace(0.0, 2.0 * pi, 16, endpoint=False)
                    base_v = np.column_stack([0.90 * np.cos(angs), 0.90 * np.sin(angs)])
                else:
                    # 0.60m x 0.30m 无人船
                    base_v = self._usv_base_verts
                cos_y, sin_y = cos(yaw), sin(yaw)
                rot_matrix = np.array([[cos_y, -sin_y], [sin_y, cos_y]])
                rotated_verts = base_v @ rot_matrix.T + np.array([x, y])
                
                if usv_id not in self.artists['usv_polys']:
                    poly = MplPolygon(rotated_verts, closed=True,
                                      facecolor=color_hex, edgecolor=edge_color,
                                      linewidth=edge_width, alpha=display_alpha, zorder=10)
                    self.ax.add_patch(poly)
                    self.artists['usv_polys'][usv_id] = poly
                else:
                    poly = self.artists['usv_polys'][usv_id]
                    poly.set_xy(rotated_verts)
                    poly.set_facecolor(color_hex)
                    poly.set_alpha(display_alpha)
                    poly.set_edgecolor(edge_color)
                    poly.set_linewidth(edge_width)
                    poly.set_visible(True)
            else:
                # ===== 模式B: Scatter (固定像素大小, grid>2m) =====
                rotated_marker = MarkerStyle(self._usv_arrow_path).rotated(rad=yaw)
                marker_size = 700 if is_leader else 400
                
                if usv_id not in self.artists['usv_scatters']:
                    scatter = self.ax.scatter([x], [y], s=marker_size, c=[color_hex],
                                             marker=rotated_marker,
                                             edgecolors=edge_color, linewidths=edge_width,
                                             alpha=display_alpha, zorder=10)
                    self.artists['usv_scatters'][usv_id] = scatter
                else:
                    scatter = self.artists['usv_scatters'][usv_id]
                    scatter.set_offsets([[x, y]])
                    scatter.set_facecolors([color_hex])
                    scatter.set_alpha(display_alpha)
                    scatter.set_sizes([marker_size])
                    scatter.set_edgecolors([edge_color])
                    scatter.set_linewidths([edge_width])
                    scatter.set_paths([rotated_marker.get_path().transformed(rotated_marker.get_transform())])
                    scatter.set_visible(True)

            # --- 3a. 飞艇/3D载具周围实时风向风速矢量箭头 (2D) ---
            wind_2d = extract_fresh_wind_estimate(usv) if getattr(self, 'show_wind_arrows', True) else None
            if wind_2d is not None:
                xlim_now = self.ax.get_xlim()
                view_span = max(20.0, abs(xlim_now[1] - xlim_now[0]))
                w_spd = wind_2d['speed']
                w_ang = atan2(wind_2d['wy'], wind_2d['wx'])
                w_len = view_span * (0.045 + 0.065 * min(1.0, w_spd / 12.0))
                w_off = view_span * 0.032
                # 将箭头偏移至飞艇侧方，避免遮挡艇身轮廓与航向箭头
                cx_w = x - sin(w_ang) * w_off
                cy_w = y + cos(w_ang) * w_off
                x0_w = cx_w - 0.5 * w_len * cos(w_ang)
                y0_w = cy_w - 0.5 * w_len * sin(w_ang)
                x1_w = cx_w + 0.5 * w_len * cos(w_ang)
                y1_w = cy_w + 0.5 * w_len * sin(w_ang)
                w_color = wind_speed_color_hex(w_spd)

                if usv_id not in self.artists['usv_wind_arrows']:
                    arr = patches.FancyArrowPatch(
                        (x0_w, y0_w), (x1_w, y1_w),
                        arrowstyle='-|>,head_length=7,head_width=4.5',
                        color=w_color, linewidth=2.2, alpha=0.92, zorder=12,
                    )
                    self.ax.add_patch(arr)
                    self.artists['usv_wind_arrows'][usv_id] = arr
                else:
                    arr = self.artists['usv_wind_arrows'][usv_id]
                    arr.set_positions((x0_w, y0_w), (x1_w, y1_w))
                    arr.set_color(w_color)
                    arr.set_visible(True)

                w_lbl_text = _i18n_t(
                    f"风 {w_spd:.1f}m/s {wind_2d['dir_deg']:.0f}°",
                    f"W {w_spd:.1f}m/s {wind_2d['dir_deg']:.0f}°",
                )
                # 风数据标识紧贴基本标识正下方（居中对齐，避免与基本标识及风箭头重合）
                w_lbl_trans = offset_copy(self.ax.transData, fig=self.figure, x=0.0, y=11.0, units='points')
                if usv_id not in self.artists['usv_wind_labels']:
                    w_txt = self.ax.text(
                        x, y, w_lbl_text,
                        fontsize=7.8, fontweight='bold', color=w_color,
                        ha='center', va='bottom', zorder=14,
                        transform=w_lbl_trans,
                        bbox=dict(boxstyle='round,pad=0.16', facecolor='#0E1C28', edgecolor=w_color, alpha=0.86, linewidth=0.9),
                    )
                    self.artists['usv_wind_labels'][usv_id] = w_txt
                else:
                    w_txt = self.artists['usv_wind_labels'][usv_id]
                    w_txt.set_transform(w_lbl_trans)
                    w_txt.set_position((x, y))
                    w_txt.set_text(w_lbl_text)
                    w_txt.set_color(w_color)
                    w_txt.set_ha('center')
                    w_txt.set_va('bottom')
                    w_txt.get_bbox_patch().set_edgecolor(w_color)
                    w_txt.set_visible(True)
            else:
                if usv_id in self.artists['usv_wind_arrows']:
                    self.artists['usv_wind_arrows'][usv_id].set_visible(False)
                if usv_id in self.artists['usv_wind_labels']:
                    self.artists['usv_wind_labels'][usv_id].set_visible(False)
            
            # --- 3b. 领队外圈光环与武装状态光环 ---
            is_leader = (usv_id in self._formation_leader_ids) or (str(usv_id).lstrip('/') in self._formation_leader_ids)
            is_follower = (usv_id in self._formation_follower_ids) or (str(usv_id).lstrip('/') in self._formation_follower_ids)
            if is_leader:
                if usv_id not in self._formation_rings:
                    ring = self.ax.scatter([x], [y], s=1200, c='none',
                                          marker='o', edgecolors='#FFD700',
                                          linewidths=1.5, alpha=0.6, zorder=9)
                    self._formation_rings[usv_id] = ring
                else:
                    ring = self._formation_rings[usv_id]
                    ring.set_offsets([[x, y]])
                    ring.set_visible(True)
            elif usv_id in self._formation_rings:
                self._formation_rings[usv_id].set_visible(False)

            # 2D 海豚实时 360° 翻滚外圈旋回提示环
            is_rolling_2d = bool(usv.get('barrel_rolling', False))
            roll_dir_2d = int(usv.get('barrel_roll_dir', 0) or 0)
            if is_rolling_2d:
                r_col_2d = '#00E5FF' if roll_dir_2d >= 0 else '#FF4081'
                r_alpha_2d = 0.95 if blink_on else 0.55
                if usv_id not in self.artists['usv_roll_rings']:
                    self.artists['usv_roll_rings'][usv_id] = self.ax.scatter(
                        [x], [y], s=1420, c='none', marker='o',
                        edgecolors=r_col_2d, linewidths=2.2, linestyles='--', alpha=r_alpha_2d, zorder=11
                    )
                else:
                    rr_sc = self.artists['usv_roll_rings'][usv_id]
                    rr_sc.set_offsets([[x, y]])
                    rr_sc.set_edgecolors([r_col_2d])
                    rr_sc.set_alpha(r_alpha_2d)
                    rr_sc.set_visible(True)
            elif usv_id in self.artists['usv_roll_rings']:
                self.artists['usv_roll_rings'][usv_id].set_visible(False)

            # 2D 武装状态光环 + 纯几何矢量小锁与多功能状态符号条
            if getattr(self, 'show_status_symbols', True):
                armed_flag = bool(usv.get('armed', False))
                prot_flag = bool(usv.get('protection_locked', False))
                halo_col = '#FF6D00' if prot_flag else ('#00E676' if armed_flag else '#FF5252')
                halo_ls = '-.' if prot_flag else ('-' if armed_flag else ':')
                if usv_id not in self.artists['usv_arm_halos']:
                    halo_sc = self.ax.scatter(
                        [x], [y], s=860, c='none', marker='o',
                        edgecolors=halo_col, linewidths=1.5, linestyles=halo_ls, alpha=0.75, zorder=9
                    )
                    self.artists['usv_arm_halos'][usv_id] = halo_sc
                else:
                    halo_sc = self.artists['usv_arm_halos'][usv_id]
                    halo_sc.set_offsets([[x, y]])
                    halo_sc.set_edgecolors([halo_col])
                    halo_sc.set_linestyle(halo_ls)
                    halo_sc.set_visible(True)

                badges = extract_usv_function_badges(usv, is_leader=is_leader, is_follower=is_follower, blink_on=blink_on)
                # 第 0 个徽章：纯几何矢量小锁 (MPL_PADLOCK_OPEN_PATH / MPL_PADLOCK_CLOSED_PATH)
                lock_b = badges[0]
                lock_path = MPL_PADLOCK_OPEN_PATH if lock_b['kind'] == 'lock_open' else MPL_PADLOCK_CLOSED_PATH
                n_badges = len(badges)
                step_pts = 13.0
                start_dx_pts = -0.5 * (n_badges - 1) * step_pts
                badge_y_pts = 44.0 if (wind_2d is not None and self.show_labels) else 28.0
                lock_trans = offset_copy(self.ax.transData, fig=self.figure, x=start_dx_pts, y=badge_y_pts, units='points')
                if usv_id in self.artists['usv_lock_badges']:
                    try:
                        self.artists['usv_lock_badges'][usv_id].remove()
                    except Exception:
                        pass
                self.artists['usv_lock_badges'][usv_id] = self.ax.scatter(
                    [x], [y], s=145, c=[lock_b['color']], marker=lock_path,
                    edgecolors='#101820', linewidths=0.7, zorder=15, transform=lock_trans
                )

                # 其余功能符号 (飞控模式 / 起降 / 编队 / 机动 / 灯光 / 声音 / 摆颈 / 告警)
                old_f_list = self.artists['usv_func_badges'].pop(usv_id, [])
                for oa in old_f_list:
                    try:
                        oa.remove()
                    except Exception:
                        pass
                new_f_list = []
                for b_i, fb in enumerate(badges[1:], start=1):
                    f_trans = offset_copy(
                        self.ax.transData, fig=self.figure,
                        x=start_dx_pts + b_i * step_pts, y=badge_y_pts, units='points'
                    )
                    mk = MPL_BADGE_MARKERS.get(fb['kind'], 'o')
                    fa_sc = self.ax.scatter(
                        [x], [y], s=72, c=[fb['color']], marker=mk,
                        edgecolors='#101820', linewidths=0.7, zorder=15, transform=f_trans
                    )
                    new_f_list.append(fa_sc)
                self.artists['usv_func_badges'][usv_id] = new_f_list
            else:
                if usv_id in self.artists['usv_arm_halos']:
                    self.artists['usv_arm_halos'][usv_id].set_visible(False)
                if usv_id in self.artists['usv_lock_badges']:
                    self.artists['usv_lock_badges'][usv_id].set_visible(False)
                for oa in self.artists['usv_func_badges'].get(usv_id, []):
                    oa.set_visible(False)

            # --- 4. Update/Create 3D Trail ---
            z = float(pos.get('z', 0.0))
            clean_id = str(usv_id).lstrip('/')
            if clean_id not in self.usv_trails:
                self.usv_trails[clean_id] = []
            self.usv_trails[clean_id].append((x, y, z))
            if len(self.usv_trails[clean_id]) > self.max_trail_length:
                self.usv_trails[clean_id].pop(0)

            if self.show_trails and len(self.usv_trails[clean_id]) > 1:
                tx = [pt[0] for pt in self.usv_trails[clean_id]]
                ty = [pt[1] for pt in self.usv_trails[clean_id]]
                if usv_id not in self.artists['usv_trails']:
                    line, = self.ax.plot(tx, ty, color=color_hex, alpha=0.3, linestyle='-', linewidth=1)
                    self.artists['usv_trails'][usv_id] = line
                else:
                    line = self.artists['usv_trails'][usv_id]
                    line.set_data(tx, ty)
                    line.set_color(color_hex)
                    line.set_visible(True)
            elif usv_id in self.artists['usv_trails']:
                 self.artists['usv_trails'][usv_id].set_visible(False)

            # --- 5. Navigation Task + 自适应机架到达阈值圈 ---
            nav_target = usv.get('nav_target_cache')
            if self.show_nav_task and nav_target:
                tx, ty = nav_target.get('x'), nav_target.get('y')
                tz = float(nav_target.get('z', 0.0) or 0.0)
                target_reached = nav_target.get('reached', False)
                # 根据是否到达选择颜色：未到达用红色，已到达用绿色
                marker_color = '#2ecc71' if target_reached else '#e74c3c'  # 绿色 / 红色
                if tx is not None and ty is not None:
                    reach_r = resolve_usv_reach_xy_m(usv, nav_target)
                    # Line
                    if usv_id not in self.artists['nav_lines']:
                        line, = self.ax.plot([x, tx], [y, ty], color=color_hex, linestyle=':', alpha=0.8, linewidth=1.5)
                        self.artists['nav_lines'][usv_id] = line
                    else:
                        line = self.artists['nav_lines'][usv_id]
                        line.set_data([x, tx], [y, ty])
                        line.set_color(color_hex)
                        line.set_visible(True)

                    # 真实米制机架到达阈值虚线圆 (0.8m / 1.5m / 2.8m / 8.0m)
                    if getattr(self, 'show_reach_rings', True) and reach_r > 0.05:
                        rc_col = '#2ecc71' if target_reached else color_hex
                        if usv_id not in self.artists['nav_reach_circles']:
                            circ = patches.Circle(
                                (tx, ty), radius=reach_r, fill=False,
                                edgecolor=rc_col, linestyle='--', linewidth=1.2, alpha=0.55, zorder=6
                            )
                            self.ax.add_patch(circ)
                            self.artists['nav_reach_circles'][usv_id] = circ
                        else:
                            circ = self.artists['nav_reach_circles'][usv_id]
                            circ.center = (tx, ty)
                            circ.set_radius(reach_r)
                            circ.set_edgecolor(rc_col)
                            circ.set_visible(True)
                    elif usv_id in self.artists['nav_reach_circles']:
                        self.artists['nav_reach_circles'][usv_id].set_visible(False)

                    # Marker - prefer using led color for target if provided
                    nav_led_val = None
                    if isinstance(nav_target, dict):
                        nav_led_val = nav_target.get('led')
                    # fall back to usv-level led fields
                    if not nav_led_val:
                        nav_led_val = usv.get('led') or usv.get('led_status')
                    resolved_led = self._resolve_led_color(nav_led_val)
                    marker_c = resolved_led or marker_color
                    if usv_id not in self.artists['nav_markers']:
                        mark, = self.ax.plot(tx, ty, marker='x', markersize=8, color=marker_c, markeredgewidth=2, linestyle='None')
                        self.artists['nav_markers'][usv_id] = mark
                    else:
                        mark = self.artists['nav_markers'][usv_id]
                        mark.set_data([tx], [ty])
                        mark.set_color(marker_c)
                        mark.set_visible(True)

                    # 如果该目标为同步模式 (nav_mode == 1)，在目标点附近绘制“=”符号
                    is_sync = bool(nav_target.get('nav_mode') == 1) if isinstance(nav_target, dict) else False
                    if is_sync:
                        sync_color = resolved_led or '#f1c40f'
                        if usv_id not in self.artists['nav_sync_markers']:
                            eq_transform = offset_copy(self.ax.transData, fig=self.figure, x=5, y=5, units='dots')
                            eq = self.ax.text(tx, ty, '=', fontsize=18, color=sync_color, ha='center', va='center', zorder=12, fontweight='bold', transform=eq_transform)
                            self.artists['nav_sync_markers'][usv_id] = eq
                        else:
                            eq = self.artists['nav_sync_markers'][usv_id]
                            eq.set_position((tx, ty))
                            eq.set_color(sync_color)
                            eq.set_visible(True)
                    else:
                        # 隐藏可能存在的同步标记
                        if usv_id in self.artists['nav_sync_markers']:
                            self.artists['nav_sync_markers'][usv_id].set_visible(False)

                    # Nav Target Label (XYZ Coordinates + 机架到达阈值半径)
                    z_lbl = f", {tz:.1f}" if abs(tz) > 0.05 else ""
                    label_text = f"({tx:.1f}, {ty:.1f}{z_lbl}) R≤{reach_r:.1f}m"
                    if usv_id not in self.artists['nav_labels']:
                        text = self.ax.text(tx, ty + 1.0, label_text,
                                           color=color_hex, fontsize=8, ha='center',
                                           bbox=dict(facecolor='#2c3e50', alpha=0.3, edgecolor='none', pad=1))
                        self.artists['nav_labels'][usv_id] = text
                    else:
                        text = self.artists['nav_labels'][usv_id]
                        text.set_position((tx, ty + 1.0))
                        text.set_text(label_text)
                        text.set_color(color_hex)
                        text.set_visible(True)

                    all_x.append(tx)
                    all_y.append(ty)
            else:
                if usv_id in self.artists['nav_lines']: self.artists['nav_lines'][usv_id].set_visible(False)
                if usv_id in self.artists['nav_markers']: self.artists['nav_markers'][usv_id].set_visible(False)
                if usv_id in self.artists['nav_reach_circles']: self.artists['nav_reach_circles'][usv_id].set_visible(False)
                if usv_id in self.artists['nav_labels']: self.artists['nav_labels'][usv_id].set_visible(False)
                if usv_id in self.artists['nav_sync_markers']: self.artists['nav_sync_markers'][usv_id].set_visible(False)

            # --- 6. Label (固定像素上移 12pt，确保不随地图缩放漂移，且避免无字库 Emoji) ---
            if self.show_labels:
                role_prefix = ""
                label_color = '#ecf0f1'
                if is_leader:
                    role_prefix = "[领] "
                    label_color = '#FFD700'
                elif is_follower:
                    role_prefix = "[从] "
                elif bool(usv.get('excluded_from_cluster', False)):
                    role_prefix = "[离] "
                mode_short = str(usv.get('mode', '') or '').strip().upper()
                mode_tag_2d = f" · {mode_short[:4]}" if mode_short and mode_short not in ('UNKNOWN', 'N/A') else ""
                vt_2d = str(usv.get('vehicle_type', '') or '').strip().lower()
                pm_2d = str(usv.get('platform_mode', '') or '').strip().lower()
                alt_tag_2d = (
                    f" Z:{z:+.1f}m"
                    if (abs(z) > 0.08 or pm_2d == '3d' or vt_2d in ('bionic_airship', 'airship', 'bionic_dolphin', 'dolphin', 'flying_sphere', 'vector_sphere', 'sphere', 'uav'))
                    else ""
                )
                vel_2d = (usv.get('velocity', {}) or {}).get('linear', {}) or {}
                vx_2d = float(vel_2d.get('x', 0.0) or 0.0)
                vy_2d = float(vel_2d.get('y', 0.0) or 0.0)
                vz_2d = float(vel_2d.get('z', 0.0) or 0.0)
                spd_2d = (vx_2d * vx_2d + vy_2d * vy_2d + (vz_2d * vz_2d if alt_tag_2d else 0.0)) ** 0.5
                spd_tag_2d = f" V:{spd_2d:.1f}m/s"
                roll_tag_2d = ""
                if is_rolling_2d:
                    roll_tag_2d = " · [翻滚+]" if roll_dir_2d >= 0 else " · [翻滚-]"
                    label_color = '#00E5FF' if roll_dir_2d >= 0 else '#FF80AB'
                elif bool(usv.get('yielding_active', False)):
                    roll_tag_2d = " · [让位]"
                _, batt_str_2d, _ = extract_battery_status(usv)
                batt_tag_2d = _i18n_t(f" 电:{batt_str_2d}", f" B:{batt_str_2d}")
                label_str = f"{role_prefix}{clean_id}{alt_tag_2d}{spd_tag_2d}{batt_tag_2d}{mode_tag_2d}{roll_tag_2d}"
                lbl_y_pts = 26.0 if wind_2d is not None else 13.0
                lbl_trans = offset_copy(self.ax.transData, fig=self.figure, x=0.0, y=lbl_y_pts, units='points')
                bd_2d = ('#00E5FF' if roll_dir_2d >= 0 else '#FF4081') if is_rolling_2d else (
                    '#00E676' if bool(usv.get('armed', False)) else '#FF5252'
                )
                if usv_id not in self.artists['usv_labels']:
                    text = self.ax.text(
                        x, y, label_str,
                        color=label_color, fontsize=8.5, ha='center', va='center', zorder=14,
                        transform=lbl_trans,
                        bbox=dict(facecolor='#142230', alpha=0.78, edgecolor=bd_2d, linewidth=1.0, boxstyle='round,pad=0.22')
                    )
                    self.artists['usv_labels'][usv_id] = text
                else:
                    text = self.artists['usv_labels'][usv_id]
                    text.set_transform(lbl_trans)
                    text.set_position((x, y))
                    text.set_text(label_str)
                    text.set_color(label_color)
                    try:
                        bp = text.get_bbox_patch()
                        if bp is not None:
                            bp.set_edgecolor(bd_2d)
                    except Exception:
                        pass
                    text.set_visible(True)
            elif usv_id in self.artists['usv_labels']:
                self.artists['usv_labels'][usv_id].set_visible(False)
            
            self.active_usv_points.append({
                'x': x, 'y': y, 'radius': 2.0, 'usv': usv, 'id': usv_id
            })

        # --- Cleanup stale artists ---
        active_key = 'usv_polys' if self._usv_render_mode == 'polygon' else 'usv_scatters'
        for uid in list(self.artists[active_key].keys()) + list(self.artists['usv_lock_badges'].keys()):
            if uid not in active_usv_ids:
                if uid in self.artists[active_key]: self.artists[active_key][uid].set_visible(False)
                if uid in self.artists['usv_labels']: self.artists['usv_labels'][uid].set_visible(False)
                if uid in self.artists['usv_arm_halos']: self.artists['usv_arm_halos'][uid].set_visible(False)
                if uid in self.artists['usv_roll_rings']: self.artists['usv_roll_rings'][uid].set_visible(False)
                if uid in self.artists['usv_lock_badges']: self.artists['usv_lock_badges'][uid].set_visible(False)
                if uid in self.artists['usv_wind_arrows']: self.artists['usv_wind_arrows'][uid].set_visible(False)
                if uid in self.artists['usv_wind_labels']: self.artists['usv_wind_labels'][uid].set_visible(False)
                for oa in self.artists['usv_func_badges'].get(uid, []):
                    oa.set_visible(False)
                if uid in self.artists['nav_reach_circles']: self.artists['nav_reach_circles'][uid].set_visible(False)
                if uid in self.artists['nav_labels']: self.artists['nav_labels'][uid].set_visible(False)
                if uid in self.artists['nav_sync_markers']: self.artists['nav_sync_markers'][uid].set_visible(False)
                if uid in self._formation_rings: self._formation_rings[uid].set_visible(False)

        # --- 2D 顶部集群全局状态胶囊 & 右上角图例框 ---
        online_now = [u for u in usv_list if u.get('connected', False)]
        if getattr(self, 'show_status_symbols', True):
            n_on = len(online_now)
            n_arm = sum(1 for u in online_now if bool(u.get('armed', False)))
            arm_hdr = (
                _i18n_t(f"[已解锁 {n_arm}/{n_on}]", f"[Armed {n_arm}/{n_on}]")
                if n_arm > 0
                else _i18n_t(f"[已加锁 0/{n_on}]", f"[Disarmed 0/{n_on}]")
            )
            cc_st = {str(u.get('cluster_task_state') or 'idle').lower() for u in online_now}
            t_hdr = (
                _i18n_t("任务:运行中", "Mission:Running")
                if 'running' in cc_st
                else (_i18n_t("任务:已暂停", "Mission:Paused") if 'paused' in cc_st else _i18n_t("任务:待命", "Mission:Idle"))
            )
            banner_2d_txt = f"{arm_hdr}  |  {t_hdr}"
            if self._formation_leader_ids:
                banner_2d_txt += _i18n_t(
                    f"  |  编队:{len(self._formation_leader_ids)}领/{len(self._formation_follower_ids)}从",
                    f"  |  Form:{len(self._formation_leader_ids)}L/{len(self._formation_follower_ids)}F",
                )
            b_edge = '#00E676' if (n_on > 0 and n_arm == n_on) else ('#FFD740' if n_arm > 0 else '#FF5252')
            if self.artists['cluster_banner_2d'] is None:
                self.artists['cluster_banner_2d'] = self.ax.text(
                    0.015, 0.975, banner_2d_txt, transform=self.ax.transAxes,
                    fontsize=8.5, fontweight='bold', color='#ECF0F1', va='top', ha='left', zorder=20,
                    bbox=dict(facecolor='#101C28', alpha=0.85, edgecolor=b_edge, linewidth=1.2, boxstyle='round,pad=0.35')
                )
            else:
                cb = self.artists['cluster_banner_2d']
                cb.set_text(banner_2d_txt)
                try:
                    if cb.get_bbox_patch() is not None:
                        cb.get_bbox_patch().set_edgecolor(b_edge)
                except Exception:
                    pass
                cb.set_visible(True)
        elif self.artists['cluster_banner_2d'] is not None:
            self.artists['cluster_banner_2d'].set_visible(False)

        if getattr(self, 'show_symbol_legend', False):
            leg_txt = _i18n_t(
                (
                    "【图形状态符号图例】\n"
                    "● 绿开锁 / 绿实圈 : 已解锁 (Armed)\n"
                    "● 红闭锁 / 红虚圈 : 已加锁 (Disarmed)\n"
                    "● 橙闭锁 / 点划圈 : 降落锁桨保护\n"
                    "● > 蓝青 : OFFBOARD   ■ 琥珀 : HOLD\n"
                    "● ▲ 绿 / ▼ 橙 : 3D起飞 / 降落\n"
                    "● ↻ 青 / 粉外圈 : 海豚实时翻滚中\n"
                    "● ★ 金色 : 编队领队   ◆ 天蓝 : 跟随\n"
                    "● 虚线圆 R≤ : 船0.8m 球1.5m 豚2.8m 艇8.0m"
                ),
                (
                    "[Status Symbol Legend]\n"
                    "● Green Lock / Ring : Armed\n"
                    "● Red Lock / Dashed : Disarmed\n"
                    "● Orange Lock : Landing Prop-Lock\n"
                    "● > Cyan : OFFBOARD   ■ Amber : HOLD\n"
                    "● ▲ Green / ▼ Orange : 3D Takeoff / Land\n"
                    "● ↻ Cyan / Pink : Dolphin Barrel Roll\n"
                    "● ★ Gold : Leader   ◆ Blue : Follower\n"
                    "● Dashed R≤ : USV 0.8m Sph 1.5m Dol 2.8m Air 8m"
                ),
            )
            # 2D 模式下自动避让右上角悬浮任务进度 HUD
            top_px = int(getattr(self, 'top_right_hud_bottom', 10))
            canvas_h_px = max(200, self.canvas.height())
            y_axes = max(0.55, min(0.975, 1.0 - max(0, top_px - 34) / float(canvas_h_px) - 0.02))
            if self.artists['legend_box_2d'] is None:
                self.artists['legend_box_2d'] = self.ax.text(
                    0.985, y_axes, leg_txt, transform=self.ax.transAxes,
                    fontsize=8, color='#ECF0F1', va='top', ha='right', zorder=20,
                    bbox=dict(facecolor='#101C28', alpha=0.90, edgecolor='#3498DB', linewidth=1.1, boxstyle='round,pad=0.45')
                )
            else:
                self.artists['legend_box_2d'].set_position((0.985, y_axes))
                self.artists['legend_box_2d'].set_visible(True)
        elif self.artists['legend_box_2d'] is not None:
            self.artists['legend_box_2d'].set_visible(False)

        # --- 7. Auto Scale ---
        if self.auto_scale:
            if all_x:
                margin = 5.0
                min_x, max_x = min(all_x), max(all_x)
                min_y, max_y = min(all_y), max(all_y)
                
                width = max_x - min_x
                height = max_y - min_y
                
                # Ensure not zero range
                if width < 10: width = 10; mid_x = (min_x+max_x)/2; min_x = mid_x - 5; max_x = mid_x + 5
                if height < 10: height = 10; mid_y = (min_y+max_y)/2; min_y = mid_y - 5; max_y = mid_y + 5
                
                self._updating_limits = True
                self.ax.set_xlim(min_x - margin, max_x + margin)
                self.ax.set_ylim(min_y - margin, max_y + margin)
                self._updating_limits = False
            else:
                 self._updating_limits = True
                 self.ax.set_xlim(-10, 10)
                 self.ax.set_ylim(-10, 10)
                 self._updating_limits = False

        preview_count = sum(len(pts) for pts in self.preview_trails.values()) if hasattr(self, 'preview_trails') else 0
        mode_tag = "3D" if getattr(self, 'view_mode', '3d') == '3d' else f"2D ({'Auto' if self.auto_scale else 'Manual'})"
        now_str = datetime.datetime.now().strftime('%H:%M:%S')
        self.info_label.setText(_i18n_t(
            f"[{mode_tag}] 在线: {len(active_usv_ids)} | 预览点: {preview_count} | {now_str}",
            f"[{mode_tag}] Online: {len(active_usv_ids)} | Preview: {preview_count} | {now_str}",
        ))

        if getattr(self, 'view_mode', '3d') == '3d' and hasattr(self, 'canvas_3d'):
            self.canvas_3d.update()
        else:
            if self.canvas.width() > 10 and self.canvas.height() > 10:
                self._enforce_equal_aspect_fill()
                self.canvas.draw_idle()

    def on_scroll(self, event):
        """Zoom with mouse wheel at cursor position"""
        if not event.inaxes: return
        
        # Disable auto-scale on manual interaction
        self.auto_scale = False

        zoom_factor = 1.2
        if event.button == 'up':
            scale = 1 / zoom_factor
        elif event.button == 'down':
            scale = zoom_factor
        else:
            scale = 1

        xdata = event.xdata
        ydata = event.ydata

        xlim = self.ax.get_xlim()
        ylim = self.ax.get_ylim()

        new_width = (xlim[1] - xlim[0]) * scale
        new_height = (ylim[1] - ylim[0]) * scale

        relx = (xlim[1] - xdata) / (xlim[1] - xlim[0])
        rely = (ylim[1] - ydata) / (ylim[1] - ylim[0])

        self.ax.set_xlim([xdata - new_width * (1 - relx), xdata + new_width * relx])
        self.ax.set_ylim([ydata - new_height * (1 - rely), ydata + new_height * rely])
        
        self.canvas.draw_idle()

    def on_click(self, event):
        if not event.inaxes:
            return

        click_x, click_y = event.xdata, event.ydata

        # Middle Click (2): Start Dragging (Pan)
        if event.button == 2:
            self.is_panning = True
            self.last_mouse_pos = (event.x, event.y)
            self.auto_scale = False # Disable auto scale on interaction
            return

        # Left Click (1): Select USV or Double Click for Fit
        if event.button == 1:
            if event.dblclick:
                # Double Click: Fit All and Re-enable Auto Scale
                self.auto_scale = True
                self.update_plot() # Force update to re-calc limits
                return
            
            # specific simple hit detection
            closest = None
            min_dist = 999.0
            
            for item in self.active_usv_points:
                dist = sqrt((click_x - item['x'])**2 + (click_y - item['y'])**2)
                if dist < item['radius'] and dist < min_dist:
                    min_dist = dist
                    closest = item
            
            if closest:
                self.show_usv_details(closest['usv'])
        
        # Right Click (3): Context Menu
        elif event.button == 3:
            self._show_context_menu(event)

    def on_release(self, event):
        """Handle mouse button release"""
        if event.button == 2: # Middle Click
            self.is_panning = False
            self.last_mouse_pos = None

    def on_move(self, event):
        """Handle mouse movement for panning"""
        if self.is_panning:
            if self.last_mouse_pos is None:
                self.last_mouse_pos = (event.x, event.y)
                return
            
            if event.x is None or event.y is None:
                return
            
            # Calculate shift in pixels
            dx_pix = event.x - self.last_mouse_pos[0]
            dy_pix = event.y - self.last_mouse_pos[1]
            
            # Convert to data coordinates
            xlim = self.ax.get_xlim()
            ylim = self.ax.get_ylim()
            
            # Get pixel width/height of axes
            bbox = self.ax.get_window_extent().transformed(self.figure.dpi_scale_trans.inverted())
            width_pix = bbox.width * self.figure.dpi
            height_pix = bbox.height * self.figure.dpi
            
            # Calculate data shift
            dx_data = (xlim[1] - xlim[0]) * dx_pix / width_pix
            dy_data = (ylim[1] - ylim[0]) * dy_pix / height_pix
            
            # Apply shift (inverted because dragging map means moving view opposite)
            self.ax.set_xlim(xlim[0] - dx_data, xlim[1] - dx_data)
            self.ax.set_ylim(ylim[0] - dy_data, ylim[1] - dy_data)
            
            self.last_mouse_pos = (event.x, event.y)
            self.canvas.draw_idle()

    def _show_context_menu(self, event):
        """Show context menu for plot interactions"""
        menu = QMenu(self)

        act_3d = QAction(f"🎯 发送三维目标点到此位置 ({event.xdata:.1f}, {event.ydata:.1f}, Z...)", self)
        act_3d.triggered.connect(lambda: self.open_send_3d_target_dialog((event.xdata, event.ydata, 0.0)))
        menu.addAction(act_3d)

        act_dep = QAction(f"📍 填入离群三维坐标框 ({event.xdata:.1f}, {event.ydata:.1f})", self)
        act_dep.triggered.connect(lambda: self.fill_departed_spinboxes(event.xdata, event.ydata, 0.0))
        menu.addAction(act_dep)
        menu.addSeparator()

        # Action: Set Home Here
        set_home_action = QAction("🏠 设置此处为 Home 点", self)
        set_home_action.triggered.connect(lambda: self.set_home_position(event.xdata, event.ydata))
        menu.addAction(set_home_action)
        
        # Convert matplotlib event position to global screen position for QMenu
        # event.guiEvent is a QMouseEvent
        cursor_pos = event.guiEvent.globalPos()
        menu.exec_(cursor_pos)

    def set_home_position(self, x, y):
        """Update Home position and redraw marker"""
        self.home_pos = (x, y)
        self._draw_home_marker()
        self._enforce_equal_aspect_fill()
        self.canvas.draw_idle()
        if hasattr(self, 'canvas_3d'):
            self.canvas_3d.update()
        # Emit signal to notify parent (MainGuiApp) to send ROS command
        if hasattr(self, 'request_set_home_callback') and self.request_set_home_callback:
            self.request_set_home_callback(x, y)
        print(f"Home position set to: ({x:.2f}, {y:.2f})")

    def show_usv_details(self, usv_data):
        usv_id = usv_data.get('namespace', 'Unknown')
        vt = usv_data.get('vehicle_type', 'usv_diff')
        pm = usv_data.get('platform_mode', '2d')
        pos = usv_data.get('position', {}) or {}
        vel = (usv_data.get('velocity', {}) or {}).get('linear', {}) or {}
        led = usv_data.get('led_status', {})
        nav = usv_data.get('nav_target_cache', {})
        
        reach_r = resolve_usv_reach_xy_m(usv_data, nav if isinstance(nav, dict) else None)
        reach_z = float(usv_data.get('reach_z_threshold', 0.0) or 0.0)
        badges = extract_usv_function_badges(usv_data)
        badge_tips = " / ".join(b['tip'] for b in badges) if badges else "N/A"
        
        info = f"<h3>USV/UAV: {usv_id} <small>[{vt} | {str(pm).upper()}]</small></h3>"
        info += f"<b>State:</b> {usv_data.get('mode', 'N/A')} | Armed={usv_data.get('armed', False)} | ProtLocked={usv_data.get('protection_locked', False)}<br>"
        info += f"<b>Active Symbols:</b> {badge_tips}<br>"
        info += f"<b>Arrival Threshold:</b> XY ≤ {reach_r:.2f}m" + (f", Z ≤ {reach_z:.2f}m<br>" if reach_z > 0.01 else " (2D Surface)<br>")
        info += f"<b>3D Position:</b> X={pos.get('x',0):.2f}m, Y={pos.get('y',0):.2f}m, Z={pos.get('z',0):.2f}m<br>"
        info += f"<b>Heading:</b> {usv_data.get('heading', degrees(float(usv_data.get('yaw', 0.0)))):.1f}°<br>"
        info += f"<b>3D Speed:</b> {sqrt(vel.get('x',0)**2 + vel.get('y',0)**2 + vel.get('z',0)**2):.2f} m/s (Vz={vel.get('z',0):.2f} m/s)<br>"
        info += f"<b>Battery:</b> {usv_data.get('battery_percentage', 0):.1f}% ({usv_data.get('battery_voltage',0):.2f}V)<br>"
        
        if led:
            color = led.get('color', [])
            mode = led.get('mode', 'unknown')
            info += f"<b>LED:</b> Mode={mode}, Color={color}<br>"
            
        if nav:
            info += f"<br><b>3D Nav Target:</b> X={nav.get('x',0):.2f}m, Y={nav.get('y',0):.2f}m, Z={nav.get('z',0):.2f}m"
            
        msg = QMessageBox(self)
        msg.setWindowTitle(f"Details: {usv_id}")
        msg.setTextFormat(Qt.RichText)
        msg.setText(info)
        msg.setIcon(QMessageBox.Information)
        msg.exec_()

    def _center_on_screen(self):
        from PyQt5.QtWidgets import QApplication
        screen = QApplication.desktop().screenGeometry()
        size = self.geometry()
        self.move(
            (screen.width() - size.width()) // 2,
            (screen.height() - size.height()) // 2
        )

    def resizeEvent(self, event):
        super().resizeEvent(event)
        self._enforce_equal_aspect_fill()
        self.canvas.draw_idle()
