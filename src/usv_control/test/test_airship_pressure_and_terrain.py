#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""飞艇专属气囊气压稳压、离线三维地形/铁塔与机载卫星避障单元测试。"""

import numpy as np
import pytest

from common_utils.geo_utils import GeoUtils
from common_utils.terrain_map import OfflineTerrainManager
from usv_control.airship_pressure_controller import (
    EnvelopePressureConfig,
    EnvelopePressureGovernor,
    PRESSURE_STATE_CRIT_HIGH,
    PRESSURE_STATE_CRIT_LOW,
    PRESSURE_STATE_NORMAL,
    PRESSURE_STATE_SENSOR_FAULT,
    PRESSURE_STATE_WARN_HIGH,
    PRESSURE_STATE_WARN_LOW,
)
from usv_control.airship_terrain_guard import AirshipTerrainGuard, TerrainGuardConfig


def test_envelope_pressure_governor_readonly_rate_of_change_and_protection():
    gov = EnvelopePressureGovernor(EnvelopePressureConfig())

    # 确认不输出阀门/风机控制接口，只输出速度与速度变化率(加速度)上限（基准 800 Pa）
    dec_ok = gov.evaluate(800.0, 0.0, sensor_valid=True)
    assert not hasattr(dec_ok, 'blower_duty')
    assert not hasattr(dec_ok, 'valve_opening')
    assert dec_ok.pressure_state == PRESSURE_STATE_NORMAL
    assert dec_ok.max_safe_climb_speed == pytest.approx(0.80)
    assert dec_ok.max_safe_descent_speed == pytest.approx(0.60)
    assert dec_ok.max_climb_accel == pytest.approx(0.16)
    assert dec_ok.max_descent_accel == pytest.approx(0.12)
    assert dec_ok.thruster_authority_scale == pytest.approx(1.0)

    # 1) 压变率偏大 (+6 Pa/s)：即使 ΔP 仍在标称区，爬升加速变化率应自动收紧以配合独立压控系统
    dec_fast_rise = gov.evaluate(820.0, +6.0, sensor_valid=True)
    assert 0.0 < dec_fast_rise.max_climb_accel < dec_ok.max_climb_accel
    # 压变率超饱和上限 (+10 Pa/s)：停止继续加速爬升 (max_climb_accel == 0)
    dec_sat_rise = gov.evaluate(820.0, +10.0, sensor_valid=True)
    assert dec_sat_rise.max_climb_accel == 0.0

    # 2) 阶跃爬升指令时，regulate_vertical_velocity_enu 必须严格约束 dvz/dt <= max_climb_accel
    vz_step1 = gov.regulate_vertical_velocity_enu(1.5, prev_vz_enu=0.0, dt=0.5, decision=dec_ok)
    assert vz_step1 == pytest.approx(0.16 * 0.5)

    # 3) 危急高压 (>=1100 Pa) -> 禁止继续爬升；极限超压 (>=1200 Pa) -> 缓慢微降泄压
    dec_ch = gov.evaluate(1120.0, 0.0, sensor_valid=True)
    assert dec_ch.pressure_state == PRESSURE_STATE_CRIT_HIGH
    assert dec_ch.max_safe_climb_speed == 0.0
    assert dec_ch.max_climb_accel == 0.0
    # 正在爬升时突然触发危急高压 -> 用较快 brake_decel 快速回撤减速
    vz_brake = gov.regulate_vertical_velocity_enu(0.8, prev_vz_enu=0.6, dt=0.5, decision=dec_ch)
    assert vz_brake == pytest.approx(0.6 - 0.40 * 0.5)

    dec_em = gov.evaluate(1220.0, 0.0, sensor_valid=True)
    assert dec_em.emergency_descent_speed > 0.0
    assert gov.clamp_vertical_velocity_enu(0.5, dec_em) < 0.0

    # 4) 低压预警 (<650 Pa) -> 收紧下降速度与下降加速变化率；危急低压 (<=450 Pa) -> 禁降+限制推进器防支臂耷拉打坏气囊
    dec_wl = gov.evaluate(560.0, -3.5, sensor_valid=True)
    assert dec_wl.pressure_state == PRESSURE_STATE_WARN_LOW
    assert 0.0 < dec_wl.max_safe_descent_speed < 0.60
    assert 0.0 < dec_wl.max_descent_accel < 0.12
    assert dec_wl.thruster_authority_scale < 1.0

    dec_cl = gov.evaluate(430.0, 0.0, sensor_valid=True)
    assert dec_cl.pressure_state == PRESSURE_STATE_CRIT_LOW
    assert dec_cl.max_safe_descent_speed == 0.0
    assert dec_cl.max_descent_accel == 0.0
    assert dec_cl.thruster_authority_scale == pytest.approx(0.35)

    # 5) 压力系统通信故障/超时 -> 保守限速与限加速度
    dec_fault = gov.evaluate(float('nan'), 0.0, sensor_valid=False)
    assert dec_fault.pressure_state == PRESSURE_STATE_SENSOR_FAULT
    assert dec_fault.max_safe_climb_speed == pytest.approx(0.20)
    assert dec_fault.max_climb_accel == pytest.approx(0.06)


def test_airship_responds_smoothly_to_external_constant_pressure_readings():
    """
    模拟外部恒压系统（基准 800 Pa）持续上报实时压强值序列，
    验证本系统仅以该外部压强作为只读数据输入，能够平滑调节升降速度及其变化率 (dvz/dt)，
    并验证 Gazebo 压强桥接行解析正确。
    """
    from usv_sim.gz_airship_pressure_bridge import parse_gz_double_line

    assert parse_gz_double_line("data: 804.25") == pytest.approx(804.25)
    assert parse_gz_double_line("  data: 792.5\n") == pytest.approx(792.5)
    assert parse_gz_double_line("header {}") is None

    gov = EnvelopePressureGovernor(EnvelopePressureConfig())

    # 1) 外部恒压系统上报平稳压强 800Pa：飞艇按标称变化率平滑加速至标称爬升速度 0.80m/s
    vz = 0.0
    dt = 0.2
    for _ in range(30):
        dec = gov.evaluate(800.0, 0.0, sensor_valid=True)
        vz_next = gov.regulate_vertical_velocity_enu(1.5, vz, dt, dec)
        assert (vz_next - vz) / dt <= 0.16 + 1e-6
        vz = vz_next
    assert vz == pytest.approx(0.80, abs=0.02)

    # 2) 外部恒压系统上报压强快速上升至 1120Pa (+6 Pa/s)：飞艇平滑减速至 0，禁止继续爬升
    for _ in range(20):
        dec = gov.evaluate(1120.0, +6.0, sensor_valid=True)
        vz = gov.regulate_vertical_velocity_enu(1.5, vz, dt, dec)
    assert vz == pytest.approx(0.0, abs=1e-6)

    # 3) 外部恒压系统上报压强跌入危急低压 430Pa (-5 Pa/s)：禁止继续下降且限制推进器推力防支臂耷拉
    dec_low = gov.evaluate(430.0, -5.0, sensor_valid=True)
    vz_desc = gov.regulate_vertical_velocity_enu(-1.0, 0.0, dt, dec_low)
    assert vz_desc == 0.0
    assert dec_low.thruster_authority_scale == pytest.approx(0.35)


def test_offline_terrain_and_tower_auto_altitude_and_onboard_guard(tmp_path):
    """验证离线三维 DEM 山体 + 高压铁塔的规划自动抬高、越障点插入及机载卫星高度错开避障。"""
    tm = OfflineTerrainManager(map_dir=str(tmp_path))

    # 构造 2km x 2km 离线 DEM：平原海拔 50m，中间 (31.235, 121.480) 处有一座海拔 160m 的山峰
    lat_min, lat_max = 31.225, 31.245
    lon_min, lon_max = 121.470, 121.490
    rows, cols = 41, 41
    elev = np.full((rows, cols), 50.0, dtype=np.float32)
    for r in range(rows):
        lat_r = lat_max - (lat_max - lat_min) * (r / (rows - 1))
        for c in range(cols):
            lon_c = lon_min + (lon_max - lon_min) * (c / (cols - 1))
            d = GeoUtils.gps_to_xyz(lat_r, lon_c, 0.0, 31.235, 121.480, 0.0)
            dist = np.hypot(d['x'], d['y'])
            if dist < 250.0:
                elev[r, c] = max(50.0, 160.0 - 0.44 * dist)
    tm.save_dem_tile('test_mountain', lat_min, lat_max, lon_min, lon_max, elev)

    # 在山顶再加一座 70m 高压铁塔 -> 顶高 230m AMSL
    tm.add_point_obstacle(
        name='500kV高压铁塔',
        category='power_tower',
        lat=31.235,
        lon=121.480,
        height_m=70.0,
        radius_m=30.0,
        source='manual',
    )

    # 1) 目标点设在铁塔旁且高度过低 (100m AMSL) -> 自动抬高至 >= 230 + 4.4 + 25 = 259.4m
    chk = tm.compute_safe_waypoint_altitude(31.235, 121.480, requested_alt_amsl=100.0, clearance_m=25.0)
    assert chk.terrain_available is True
    assert chk.safe_alt_amsl >= 259.0
    assert chk.lifted_by_m >= 159.0

    # 2) 两航点分别在山体两侧 (海拔 110m)，连线横穿山顶铁塔 (顶 230m AMSL)
    #    默认全航段统一巡航高度模式 (clearance_m=100m)：所有航点统一抬升至 >= 230 + 4.4 + 100 = 334.4m，全程平飞保持
    raw_wps = [
        {'name': 'WP1', 'lat': 31.235, 'lon': 121.473, 'alt_amsl': 110.0, 'hold_sec': 0.0},
        {'name': 'WP2', 'lat': 31.235, 'lon': 121.487, 'alt_amsl': 110.0, 'hold_sec': 0.0},
    ]
    safe_wps, notes = tm.plan_terrain_safe_waypoints(raw_wps, clearance_m=100.0)
    assert len(safe_wps) == 2
    assert safe_wps[0]['alt_amsl'] == safe_wps[1]['alt_amsl']
    assert safe_wps[0]['alt_amsl'] >= 334.0
    assert len(notes) >= 1

    # 3) 机载卫星定位飞行过程前瞻避障：
    # 3a) 距离铁塔 300m (> 180m 近障防撞线) -> 优先进入【顺地形经济前飞气动爬升 (eco_forward_climb)】，
    #     不呆板原地停飞，一边降低到最省能前飞速度靠近目标、一边按囊压允许速率气动抬头爬升
    guard = AirshipTerrainGuard(terrain_manager=tm, config=TerrainGuardConfig(clearance_m=25.0))
    start_gps_far = GeoUtils.xyz_to_gps(-300.0, 0.0, 0.0, 31.235, 121.480, 0.0)
    dec_far = guard.evaluate(
        cur_lat=start_gps_far['lat'],
        cur_lon=start_gps_far['lon'],
        cur_alt_amsl=120.0,
        vx_east=12.0,
        vy_north=0.0,
        target_lat=31.235,
        target_lon=121.487,
        max_safe_climb_speed=0.60,
        dt=0.2,
    )
    assert dec_far.active is True
    assert dec_far.min_safe_alt_amsl >= 259.0
    assert dec_far.recommended_climb_vz_enu > 0.0
    assert dec_far.require_orbit_climb is False
    assert dec_far.climb_mode == 'eco_forward_climb'
    assert 3.5 <= dec_far.recommended_max_ground_speed <= 7.0

    # 3b) 已逼近到铁塔前 120m (<= 180m) 且高度仍严重不足 (120m vs 259m) -> 触发山前盘旋爬高兜底防撞！
    start_gps_near = GeoUtils.xyz_to_gps(-120.0, 0.0, 0.0, 31.235, 121.480, 0.0)
    dec_near = guard.evaluate(
        cur_lat=start_gps_near['lat'],
        cur_lon=start_gps_near['lon'],
        cur_alt_amsl=120.0,
        vx_east=10.0,
        vy_north=0.0,
        target_lat=31.235,
        target_lon=121.487,
        max_safe_climb_speed=0.60,
        dt=0.2,
    )
    assert dec_near.active is True
    assert dec_near.require_orbit_climb is True
    assert dec_near.climb_mode == 'orbit_climb'
