#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""地面站飞艇专属 QGC 经纬高航点面板与囊压仪表隔离测试。"""

import os
import pytest

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

from PyQt5.QtWidgets import QApplication

from common_utils.terrain_map import OfflineTerrainManager
from gs_gui.airship_waypoint_widget import AirshipWaypointWidget
from gs_gui.usv_info_panel import UsvInfoPanel


@pytest.fixture(scope="module")
def qapp():
    app = QApplication.instance()
    if app is None:
        app = QApplication([])
    return app


def test_airship_waypoint_widget_only_lists_airships_and_runs_sequence(qapp, tmp_path):
    fleet = [
        {
            'namespace': 'usv_01',
            'vehicle_type': 'bionic_airship',
            'connected': True,
            'global_position_valid': True,
            'latitude': 31.2304,
            'longitude': 121.4737,
            'altitude_amsl': 120.0,
            'ref_origin_valid': True,
            'ref_lat': 31.2304,
            'ref_lon': 121.4737,
            'ref_alt': 50.0,
        },
        {'namespace': 'usv_02', 'vehicle_type': 'bionic_dolphin', 'connected': True},
        {'namespace': 'usv_03', 'vehicle_type': 'flying_sphere', 'connected': True},
        {'namespace': 'usv_04', 'vehicle_type': 'usv_diff', 'connected': True},
    ]
    sent_goals = []

    def _fake_send(**kwargs):
        sent_goals.append(kwargs)
        return True

    tm = OfflineTerrainManager(map_dir=str(tmp_path))
    tm.add_point_obstacle("通信高塔", "comm_tower", 31.2320, 121.4750, height_m=80.0, base_alt_amsl=50.0)

    w = AirshipWaypointWidget(
        get_usv_list_func=lambda: fleet,
        send_global_goal_func=_fake_send,
        terrain_manager=tm,
    )

    # 1) 严格仅列出飞艇机架，不含海豚/飞行球/无人船
    assert w.cb_airship.count() == 1
    assert w.cb_airship.itemData(0) == 'usv_01'

    # 2) 添加两个连续经纬高航点，第二个点位于高塔旁 (顶 130m AMSL)
    #    默认全航段统一巡航净空 100m -> 所有航点均自动抬升至 >= 130 + 4.4 + 100 = 234.4m 且全航段等高
    w.add_waypoint(31.2304, 121.4737, 120.0, alt_mode='AMSL')
    w.add_waypoint(31.2320, 121.4750, 80.0, alt_mode='AMSL')
    assert len(w.waypoints) == 2
    assert w.waypoints[0]['alt_amsl'] == w.waypoints[1]['alt_amsl']
    assert w.waypoints[-1]['alt_amsl'] >= 234.0

    # 3) 启动连续定点飞行（若飞艇在地面且未解锁，自动先解锁+起飞，起飞后立即发第 1 个航点）
    armed_calls = []
    takeoff_calls = []
    w.arm_vehicle_func = lambda uid: armed_calls.append(uid)
    w.takeoff_vehicle_func = lambda uid, alt: takeoff_calls.append((uid, alt))
    fleet[0]['armed'] = False
    fleet[0]['takeoff_ready'] = False
    fleet[0]['position'] = {'x': 0.0, 'y': 0.0, 'z': 0.5}

    w.start_mission()
    assert armed_calls == ['usv_01']
    assert len(sent_goals) == 0

    # 模拟解锁成功 -> 立即自动起飞
    fleet[0]['armed'] = True
    w._tick_launch_prep()
    assert len(takeoff_calls) == 1 and takeoff_calls[0][0] == 'usv_01'

    # 模拟起飞离地就绪 -> 立即无缝下发第 1 个经纬高航点
    fleet[0]['takeoff_ready'] = True
    fleet[0]['position']['z'] = 15.0
    w._tick_launch_prep()
    assert len(sent_goals) == 1
    assert sent_goals[0]['use_global_position'] is True
    assert sent_goals[0]['enable_terrain_avoidance'] is True

    w.on_navigation_result({'usv_id': 'usv_01', 'success': True, 'message': '到达目标'})
    assert len(sent_goals) == 2

    # 4) 支持删除选中航点
    w.stop_mission()
    before_n = len(w.waypoints)
    w.table.selectRow(0)
    w._on_delete_selected()
    assert len(w.waypoints) == before_n - 1


def test_airship_map_pick_and_xyz_offset_bidirectional_sync(qapp, tmp_path):
    """验证地图左键拾取/加点，以及相对原点 ΔX/ΔY/ΔZ 与经纬高双向实时联动。"""
    fleet = [
        {
            'namespace': 'usv_01',
            'vehicle_type': 'bionic_airship',
            'connected': True,
            'global_position_valid': True,
            'latitude': 30.0,
            'longitude': 120.0,
            'altitude_amsl': 60.0,
            'ref_origin_valid': True,
            'ref_lat': 30.0,
            'ref_lon': 120.0,
            'ref_alt': 10.0,
        },
    ]
    tm = OfflineTerrainManager(map_dir=str(tmp_path))
    w = AirshipWaypointWidget(
        get_usv_list_func=lambda: fleet,
        send_global_goal_func=lambda **_kw: True,
        terrain_manager=tm,
    )

    # 1) 相对原点偏移输入 ΔX=+500m(东), ΔY=+300m(北), ΔZ=+100m(天) -> 自动同步经纬高 (海拔 110m)
    w.spin_off_x.setValue(500.0)
    w.spin_off_y.setValue(300.0)
    w.spin_off_z.setValue(100.0)
    assert w.spin_lat.value() > 30.002
    assert w.spin_lon.value() > 120.004
    assert w.spin_alt.value() == pytest.approx(110.0, abs=0.2)

    # 2) 通过偏移坐标直接添加航点
    w.add_waypoint_from_offset(500.0, 300.0, 100.0)
    assert len(w.waypoints) == 1
    assert w.waypoints[0]['alt_amsl'] == pytest.approx(110.0, abs=0.5)

    # 3) 地图拾取模式：关闭“单击直接添加” -> 仅填充坐标框不加点
    w.chk_click_add.setChecked(False)
    w.on_map_pick(-400.0, 600.0)
    assert len(w.waypoints) == 1
    assert w.spin_off_x.value() == pytest.approx(-400.0, abs=0.5)
    assert w.spin_off_y.value() == pytest.approx(600.0, abs=0.5)

    # 4) 开启“单击直接添加” -> 单击地图直接添加第 2 个航点
    w.chk_click_add.setChecked(True)
    w.on_map_pick(-400.0, 600.0)
    assert len(w.waypoints) == 2

    # 5) 回归测试：高频调用 refresh_airship_list() (模拟 5Hz 状态推流) 不得触发地图重绘
    redraw_count = {'n': 0}
    orig_redraw = w._redraw_interactive_map
    def _counted_redraw():
        redraw_count['n'] += 1
        return orig_redraw()
    w._redraw_interactive_map = _counted_redraw
    for _ in range(20):
        w.refresh_airship_list()
    assert redraw_count['n'] == 0


def test_info_panel_airship_pressure_group_isolated_to_airship(qapp):
    panel = UsvInfoPanel()

    # 选中无人船 -> 飞艇囊压与地形避障卡片彻底隐藏
    panel.update_state({
        'namespace': 'usv_04',
        'vehicle_type': 'usv_diff',
        'connected': True,
        'mode': 'OFFBOARD',
        'armed': True,
        'position': {'x': 0.0, 'y': 0.0, 'z': 0.0},
    })
    assert panel.airship_group.isHidden() is True

    # 选中 28m 仿生飞艇 -> 显式展示囊压与三维地形避障状态
    panel.update_state({
        'namespace': 'usv_01',
        'vehicle_type': 'bionic_airship',
        'connected': True,
        'mode': 'OFFBOARD',
        'armed': True,
        'position': {'x': 10.0, 'y': 20.0, 'z': 50.0},
        'envelope_pressure_valid': True,
        'envelope_diff_pressure_pa': 805.0,
        'envelope_pressure_state': 1,
        'max_safe_climb_speed': 0.80,
        'max_safe_descent_speed': 0.60,
        'terrain_avoidance_active': True,
        'terrain_obstacle_label': '高压铁塔#1',
        'terrain_min_safe_alt_amsl': 260.0,
    })
    assert panel.airship_group.isHidden() is False
    assert "805" in panel.envelope_pressure_bar.format()
    assert "高压铁塔#1" in panel.airship_terrain_label.text()


def test_multi_airship_independent_missions_and_switching(qapp, tmp_path):
    """验证多架飞艇（usv_01 / usv_02）在原界面通过下拉框切换时，航点、起飞与任务执行完全独立互不干扰。"""
    fleet = [
        {
            'namespace': 'usv_01',
            'vehicle_type': 'bionic_airship',
            'connected': True,
            'armed': True,
            'takeoff_ready': True,
            'position': {'x': 0.0, 'y': 0.0, 'z': 20.0},
            'global_position_valid': True,
            'latitude': 30.0,
            'longitude': 120.0,
            'altitude_amsl': 67.0,
            'ref_origin_valid': True,
            'ref_lat': 30.0,
            'ref_lon': 120.0,
            'ref_alt': 47.0,
        },
        {
            'namespace': 'usv_02',
            'vehicle_type': 'bionic_airship',
            'connected': True,
            'armed': True,
            'takeoff_ready': True,
            'position': {'x': 100.0, 'y': 0.0, 'z': 30.0},
            'global_position_valid': True,
            'latitude': 30.001,
            'longitude': 120.001,
            'altitude_amsl': 77.0,
            'ref_origin_valid': True,
            'ref_lat': 30.0,
            'ref_lon': 120.0,
            'ref_alt': 47.0,
        },
    ]
    sent_by_uid = {'usv_01': [], 'usv_02': []}
    stopped = []

    def _fake_send(**kw):
        sent_by_uid[kw['usv_id']].append(kw)
        return True

    tm = OfflineTerrainManager(map_dir=str(tmp_path))
    w = AirshipWaypointWidget(
        get_usv_list_func=lambda: fleet,
        send_global_goal_func=_fake_send,
        stop_vehicle_func=lambda uid: stopped.append(uid),
        terrain_manager=tm,
    )

    # 1) 为 usv_01 添加 2 个航点并启动
    assert w.cb_airship.count() == 2
    w.cb_airship.setCurrentIndex(w.cb_airship.findData('usv_01'))
    w.add_waypoint(30.002, 120.002, 180.0)
    w.add_waypoint(30.004, 120.004, 180.0)
    w.start_mission()
    assert len(sent_by_uid['usv_01']) == 1
    assert w.btn_start.isEnabled() is False

    # 2) 切换到 usv_02：界面自动显示 usv_02 空航点表与可启动状态（usv_01 继续后台运行）
    w.cb_airship.setCurrentIndex(w.cb_airship.findData('usv_02'))
    assert len(w.waypoints) == 0
    assert w.table.rowCount() == 0
    assert w.btn_start.isEnabled() is True

    # 为 usv_02 添加 3 个完全独立的航点并启动
    w.add_waypoint(30.010, 120.010, 220.0)
    w.add_waypoint(30.012, 120.012, 220.0)
    w.add_waypoint(30.014, 120.014, 220.0)
    w.start_mission()
    assert len(sent_by_uid['usv_02']) == 1

    # 3) 当前界面停在 usv_02，此时后台 usv_01 到达第 1 点 -> 自动给 usv_01 推进第 2 点，不影响 usv_02
    w.on_navigation_result({'usv_id': 'usv_01', 'success': True, 'message': '到达目标'})
    assert len(sent_by_uid['usv_01']) == 2
    assert len(sent_by_uid['usv_02']) == 1

    # 4) 停止 usv_02 -> 仅停止 usv_02，切回 usv_01 时 usv_01 仍在运行中且保留其 2 个航点
    w.stop_mission()
    assert stopped == ['usv_02']
    w.cb_airship.setCurrentIndex(w.cb_airship.findData('usv_01'))
    assert len(w.waypoints) == 2
    assert w._mission_active is True
    assert w.btn_start.isEnabled() is False
