#!/usr/bin/env python3
# -*- coding: utf-8 -*-
#
# Copyright (c) 2026 chenhangwei
#
# This file is part of the USV Workspace project.
#
# Unit tests for main tactical plot graphical status symbols and per-airframe adaptive arrival thresholds.

"""Tests for tactical plot vector symbols (padlocks + multi-function icons) and per-airframe arrival thresholds."""

import json
import os
import types
import pytest

os.environ.setdefault('QT_QPA_PLATFORM', 'offscreen')

import rclpy
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import Float32
from px4_msgs.msg import VehicleLocalPosition, VehicleStatus
from PyQt5.QtWidgets import QApplication

from usv_control.rl_policy.hetero_3d import get_airframe_arrival_thresholds
from usv_control.usv_control_node import UsvControlPx4Node
from gs_gui.navigation_handler import NavigationHandler
from gs_gui.ground_station_node import GroundStationNode
from gs_gui.usv_plot_window import (
    UsvPlotWindow,
    extract_fresh_wind_estimate,
    extract_usv_function_badges,
    resolve_usv_reach_xy_m,
    wind_speed_color_hex,
)


@pytest.fixture(scope='module')
def qapp():
    app = QApplication.instance()
    if app is None:
        app = QApplication([])
    return app


def _make_local_pos(enu_x=0.0, enu_y=0.0, enu_z=0.0):
    msg = VehicleLocalPosition()
    msg.xy_valid = True
    msg.z_valid = True
    # ENU (x=East, y=North, z=Up) -> PX4 NED (x=North, y=East, z=-Up)
    msg.x = float(enu_y)
    msg.y = float(enu_x)
    msg.z = -float(enu_z)
    msg.heading = 0.0
    return msg


@pytest.mark.parametrize(
    ('vehicle_type', 'platform_mode', 'exp_xy', 'exp_z'),
    [
        ('usv_diff', '2d', 0.8, 0.0),
        ('flying_sphere', '3d', 1.5, 0.8),
        ('bionic_dolphin', '3d', 2.8, 1.2),
        ('bionic_airship', '3d', 15.0, 8.0),
    ],
)
def test_per_airframe_arrival_thresholds_and_online_override(
    vehicle_type, platform_mode, exp_xy, exp_z
):
    """Verify onboard UsvControlPx4Node auto-selects airframe thresholds and supports online override/reset."""
    spec_xy, spec_z = get_airframe_arrival_thresholds(vehicle_type, platform_mode)
    assert pytest.approx(spec_xy, abs=1e-3) == exp_xy
    assert pytest.approx(spec_z, abs=1e-3) == exp_z

    fake_gs = types.SimpleNamespace(
        usv_states={'usv_01': {'vehicle_type': vehicle_type, 'platform_mode': platform_mode}},
        _usv_vehicle_type={},
        _usv_platform_mode={},
        _nav_arrival_threshold_cache={},
        _usv_reach_xy={},
        _usv_reach_z={},
        AIRFRAME_ARRIVAL_DEFAULTS=GroundStationNode.AIRFRAME_ARRIVAL_DEFAULTS,
    )
    fake_gs.get_airframe_default_arrival_thresholds = types.MethodType(
        GroundStationNode.get_airframe_default_arrival_thresholds, fake_gs
    )
    fake_gs.get_effective_arrival_thresholds = types.MethodType(
        GroundStationNode.get_effective_arrival_thresholds, fake_gs
    )
    gs_xy, gs_z = fake_gs.get_effective_arrival_thresholds('usv_01')
    assert pytest.approx(gs_xy, abs=1e-3) == exp_xy
    assert pytest.approx(gs_z, abs=1e-3) == (0.0 if platform_mode == '2d' else exp_z)

    if rclpy.ok():
        rclpy.shutdown()
    rclpy.init(
        args=[
            '--ros-args',
            '-p',
            f'platform_mode:={platform_mode}',
            '-p',
            f'vehicle_type:={vehicle_type}',
        ]
    )
    node = UsvControlPx4Node()
    try:
        onboard_exp_z = 1.0 if platform_mode == '2d' else exp_z
        eff_xy, eff_z = node._effective_reach_thresholds()
        assert pytest.approx(eff_xy, abs=1e-3) == exp_xy
        assert pytest.approx(eff_z, abs=1e-3) == onboard_exp_z

        # Target at ENU (10, 0, 15 if 3D else 0) -> NED (N=0, E=10, D=-tz) when coordinate_system=='NED'
        tz = 15.0 if platform_mode == '3d' else 0.0
        tp = PoseStamped()
        if node.coordinate_system == 'NED':
            tp.pose.position.x = 0.0
            tp.pose.position.y = 10.0
            tp.pose.position.z = -tz
        else:
            tp.pose.position.x = 10.0
            tp.pose.position.y = 0.0
            tp.pose.position.z = tz
        tp.pose.orientation.w = 1.0
        node.target_position = tp
        node.target_active = True
        node.current_goal_id = 42

        # Inside 85% of airframe threshold -> reached!
        node.current_position = _make_local_pos(enu_x=10.0 - exp_xy * 0.85, enu_y=0.0, enu_z=tz)
        assert node._is_target_reached() is True
        assert node.is_target_reached() is True

        # Outside 115% of airframe threshold -> NOT reached!
        node.current_position = _make_local_pos(enu_x=10.0 - exp_xy * 1.15, enu_y=0.0, enu_z=tz)
        assert node._is_target_reached() is False

        # In 3D mode, XY inside threshold but Z error exceeds exp_z -> NOT reached!
        if platform_mode == '3d':
            node.current_position = _make_local_pos(enu_x=10.0, enu_y=0.0, enu_z=tz + exp_z * 1.35)
            assert node._is_target_reached() is False

        # Online manual override via set_nav_arrival_threshold topic (> 0)
        node._set_arrival_threshold_callback(Float32(data=4.5))
        ov_xy, _ = node._effective_reach_thresholds()
        assert pytest.approx(ov_xy, abs=1e-3) == 4.5

        # Online reset to per-airframe default via <= 0
        node._set_arrival_threshold_callback(Float32(data=-1.0))
        rst_xy, _ = node._effective_reach_thresholds()
        assert pytest.approx(rst_xy, abs=1e-3) == exp_xy

        # flight_state JSON includes effective thresholds
        published_fs = []
        node.flight_state_pub.publish = lambda m: published_fs.append(json.loads(m.data))
        st = VehicleStatus()
        st.arming_state = VehicleStatus.ARMING_STATE_ARMED
        st.nav_state = 14
        node.vehicle_status = st
        node._publish_flight_state()
        assert published_fs[-1]['reach_xy_threshold'] == pytest.approx(exp_xy, abs=1e-3)
        assert published_fs[-1]['reach_z_threshold'] == pytest.approx(exp_z, abs=1e-3)
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


def test_navigation_handler_allows_high_altitude_airship_waypoints():
    """Ensure 15m+ bionic_airship 3D waypoints pass NavigationHandler validation."""
    dummy_log = types.SimpleNamespace(
        info=lambda *_: None, warn=lambda *_: None, error=lambda *_: None, debug=lambda *_: None
    )
    dummy_node = types.SimpleNamespace(get_logger=lambda: dummy_log)
    dummy_mgr = types.SimpleNamespace(nav_goal_pubs={})
    nh = NavigationHandler(dummy_node, dummy_mgr, types.SimpleNamespace())
    nh.validate_target_position(25.0, -30.0, 15.0)
    nh.validate_target_position(100.0, 100.0, 120.0)
    with pytest.raises(ValueError):
        nh.validate_target_position(10.0, 10.0, 250.0)


def test_extract_usv_function_badges_and_offscreen_3d_2d_rendering(qapp):
    """Verify padlock & multi-function badges extraction and headless 3D/2D rendering."""
    fleet = [
        {
            'namespace': 'usv_01',
            'connected': True,
            'fc_connected': True,
            'vehicle_type': 'usv_diff',
            'platform_mode': '2d',
            'armed': True,
            'protection_locked': False,
            'mode': 'OFFBOARD',
            'nav_state': 14,
            'position': {'x': 0.0, 'y': 0.0, 'z': 0.0},
            'velocity': {'linear': {'x': 0.6, 'y': 0.1, 'z': 0.0}},
            'yaw': 0.2,
            'battery_percentage': 88.0,
            'battery_voltage': 12.4,
            'reach_xy_threshold': 0.8,
            'reach_z_threshold': 0.0,
            'sound_active': True,
            'neck_active': True,
            'led_status': {'mode': 'color_switching', 'color': [0, 230, 255]},
            'led_infection_enabled': True,
            'led_infected': True,
            'random_run_active': True,
            'cluster_task_state': 'running',
            'nav_target_cache': {
                'x': 8.0,
                'y': 4.0,
                'z': 0.0,
                'reached': False,
                'nav_mode': 1,
                'maneuver_type': 1,
                'reach_xy_threshold': 0.8,
            },
        },
        {
            'namespace': 'usv_02',
            'connected': True,
            'fc_connected': True,
            'vehicle_type': 'bionic_airship',
            'platform_mode': '3d',
            'armed': False,
            'arm_cmd_pending': 'arm',
            'protection_locked': False,
            'mode': 'HOLD',
            'nav_state': 4,
            'flight_action': 'takeoff',
            'position': {'x': -12.0, 'y': 10.0, 'z': 15.0},
            'velocity': {'linear': {'x': 0.0, 'y': 0.0, 'z': 0.8}},
            'yaw': -0.7,
            'battery_percentage': 15.0,
            'battery_voltage': 22.1,
            'reach_xy_threshold': 15.0,
            'reach_z_threshold': 8.0,
            'excluded_from_cluster': True,
            'nav_target_cache': {
                'x': -30.0,
                'y': 25.0,
                'z': 15.0,
                'reached': False,
                'reach_xy_threshold': 15.0,
            },
        },
        {
            'namespace': 'usv_03',
            'connected': True,
            'fc_connected': False,
            'vehicle_type': 'bionic_dolphin',
            'platform_mode': '3d',
            'armed': False,
            'protection_locked': True,
            'failsafe': True,
            'mode': 'STABILIZED',
            'flight_action': 'land',
            'position': {'x': 6.0, 'y': -7.0, 'z': 3.5},
            'velocity': {'linear': {'x': 0.0, 'y': 0.0, 'z': -0.4}},
            'yaw': 1.1,
            'battery_percentage': 76.0,
            'reach_xy_threshold': 2.8,
            'reach_z_threshold': 1.2,
        },
    ]

    # 1) Verify badge extraction for armed + multi-function USV_01
    b1 = extract_usv_function_badges(fleet[0], is_leader=True, blink_on=True)
    kinds_1 = [b['kind'] for b in b1]
    assert kinds_1[0] == 'lock_open'
    assert 'mode_offboard' in kinds_1
    assert 'role_leader' in kinds_1
    assert 'task_orbit' in kinds_1
    assert 'task_sync' in kinds_1
    assert 'task_random' in kinds_1
    assert 'periph_led_infect' in kinds_1
    assert 'periph_sound' in kinds_1
    assert 'periph_neck' in kinds_1
    assert resolve_usv_reach_xy_m(fleet[0], fleet[0]['nav_target_cache']) == pytest.approx(0.8)

    # 2) Verify badge extraction for arm-pending + takeoff + low-battery airship USV_02
    b2 = extract_usv_function_badges(fleet[1], is_follower=False, blink_on=True)
    kinds_2 = [b['kind'] for b in b2]
    assert kinds_2[0] == 'lock_open' and b2[0]['pulse'] is True
    assert 'mode_hold' in kinds_2
    assert 'flight_takeoff' in kinds_2
    assert 'role_departed' in kinds_2
    assert 'alert_battery' in kinds_2
    assert resolve_usv_reach_xy_m(fleet[1], fleet[1]['nav_target_cache']) == pytest.approx(15.0)

    # 3) Verify badge extraction for protection-locked + failsafe dolphin USV_03
    b3 = extract_usv_function_badges(fleet[2], blink_on=True)
    kinds_3 = [b['kind'] for b in b3]
    assert kinds_3[0] == 'lock_shield'
    assert 'flight_land' in kinds_3
    assert 'alert_warn' in kinds_3

    # 4) Offscreen full rendering of UsvPlotWindow in both 3D and 2D modes + Legend toggle
    win = UsvPlotWindow(lambda: fleet)
    win.resize(1100, 760)
    win.set_formation_info(['usv_01'], ['usv_03'])
    win.show()
    qapp.processEvents()

    # 3D canvas render with symbols + legend
    win._on_toggle_symbol_legend(True)
    win.update_plot()
    pix_3d = win.canvas_3d.grab()
    assert not pix_3d.isNull()
    assert pix_3d.width() == win.canvas_3d.width()

    # Switch to 2D Matplotlib view and render both scatter & polygon zoom levels
    win.set_view_mode('2d')
    qapp.processEvents()
    win.update_plot()
    win.canvas.draw()
    assert 'usv_01' in win.artists['usv_lock_badges']
    assert 'usv_01' in win.artists['nav_reach_circles']
    assert win.artists['nav_reach_circles']['usv_01'].get_radius() == pytest.approx(0.8)
    assert win.artists['nav_reach_circles']['usv_02'].get_radius() == pytest.approx(15.0)

    # Toggle symbols off and verify clean hide
    win._on_toggle_status_symbols(False)
    win.update_plot()
    assert win.artists['usv_lock_badges']['usv_01'].get_visible() is False
    assert win.artists['nav_reach_circles']['usv_01'].get_visible() is False
    win.close()


def test_airship_sitl_profile_reach_thresholds_r15m():
    """Verify SITL launch profile for bionic_airship uses R15m / Z8m (not legacy R8m)."""
    import importlib.util
    from pathlib import Path

    launch_path = Path(__file__).resolve().parents[2] / 'usv_bringup' / 'launch' / 'usv_sitl_agent_launch.py'
    spec = importlib.util.spec_from_file_location('usv_sitl_agent_launch_test', str(launch_path))
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)

    prof = mod.VEHICLE_PROFILES['bionic_airship']
    assert float(prof['reach_xy']) == pytest.approx(15.0)
    assert float(prof['reach_z']) == pytest.approx(8.0)


def test_airship_pause_and_stop_keep_offboard_hover():
    """Verify bionic_airship stays in OFFBOARD smart wind hover on pause/stop while non-airships enter HOLD."""
    import queue
    from std_msgs.msg import Bool
    from px4_msgs.msg import VehicleStatus
    from gs_gui.cluster_controller import ClusterController, ClusterTaskState
    from usv_control.usv_control_node import UsvControlPx4Node

    # 1) Ground station ClusterController: pause & stop should NOT switch bionic_airship to PX4 HOLD
    mode_calls = []
    emitted_status = []
    cancel_pub = object()
    stop_pub_airship = object()
    stop_pub_boat = object()

    fake_node = types.SimpleNamespace(
        usv_states={
            'usv_01': {'vehicle_type': 'bionic_airship'},
            'usv_02': {'vehicle_type': 'usv_diff'},
        },
        _usv_vehicle_type={'usv_01': 'bionic_airship', 'usv_02': 'usv_diff'},
        _usv_nav_target_cache={'usv_01': {'x': 100.0}, 'usv_02': {'x': 10.0}},
        usv_manager=types.SimpleNamespace(
            cancel_navigation_pubs={'usv_01': cancel_pub},
            stop_navigation_pubs={'usv_01': stop_pub_airship, 'usv_02': stop_pub_boat},
        ),
        publish_queue=queue.Queue(),
        command_processor=types.SimpleNamespace(
            _set_mode_for_usvs=lambda ids, mode: mode_calls.append((list(ids), mode))
        ),
        ros_signal=types.SimpleNamespace(
            nav_status_update=types.SimpleNamespace(emit=lambda uid, st: emitted_status.append((uid, st))),
            cluster_progress_update=types.SimpleNamespace(emit=lambda *a, **k: None),
        ),
        current_targets=[],
        run_step=0,
        usv_target_number=0,
        max_step=0,
        get_logger=lambda: types.SimpleNamespace(info=lambda *a: None, warn=lambda *a: None, error=lambda *a: None),
    )

    ctrl = ClusterController.__new__(ClusterController)
    ctrl.node = fake_node
    ctrl._state = ClusterTaskState.RUNNING
    ctrl._ack_states = {}
    ctrl._cluster_start_time = None
    ctrl._set_state = lambda st, reason='': setattr(ctrl, '_state', st)
    ctrl._emit_current_progress = lambda *a, **k: None

    ctrl.pause_cluster_task()
    assert mode_calls == [(['usv_02'], 'HOLD')]
    queued_pause = []
    while not fake_node.publish_queue.empty():
        queued_pause.append(fake_node.publish_queue.get_nowait())
    assert len(queued_pause) == 1 and queued_pause[0][0] is cancel_pub and queued_pause[0][1].data is True

    # Stop / reset should also keep bionic_airship out of PX4 HOLD
    mode_calls.clear()
    ctrl._reset_cluster_task(ClusterTaskState.IDLE, '手动停止', cancel_active=True)
    assert mode_calls == [(['usv_02'], 'HOLD')]

    # 2) Onboard UsvControlPx4Node.clear_target_callback keeps/locks loiter center for airborne airship
    ctrl_node = UsvControlPx4Node.__new__(UsvControlPx4Node)
    ctrl_node.vehicle_type = 'bionic_airship'
    ctrl_node._protection_locked = False
    ctrl_node._flight_action = None
    ctrl_node.target_position = object()
    ctrl_node.avoidance_position = object()
    ctrl_node.target_active = True
    ctrl_node.current_goal_id = 7
    ctrl_node._idle_hold_ned = [1.0, 2.0, -15.0, 0.0]
    ctrl_node._airship_loiter_center = None
    ctrl_node._airship_loiter_heading = 0.0
    ctrl_node.spawn_offset_z = 0.0
    ctrl_node.vehicle_status = types.SimpleNamespace(arming_state=int(VehicleStatus.ARMING_STATE_ARMED))
    ctrl_node.current_position = types.SimpleNamespace(
        xy_valid=True, z_valid=True, x=20.0, y=-15.0, z=-15.0, heading=0.5
    )
    ctrl_node._current_enu_z = lambda: 15.0
    ctrl_node._set_barrel_rolling_state = lambda *a, **k: None
    ctrl_node.get_logger = lambda: types.SimpleNamespace(info=lambda *a: None)

    ctrl_node.clear_target_callback(Bool(data=True))
    assert ctrl_node.target_active is False
    assert ctrl_node.current_goal_id is None
    assert ctrl_node._airship_loiter_center == pytest.approx([20.0, -15.0, -15.0])

    # Existing arrival loiter center should be preserved when stop_navigation arrives right after goal completion
    ctrl_node._airship_loiter_center = [50.0, 60.0, -20.0]
    ctrl_node.clear_target_callback(Bool(data=True))
    assert ctrl_node._airship_loiter_center == pytest.approx([50.0, 60.0, -20.0])


def test_dolphin_roll_xml_trigger_progress_and_preview_ring(qapp):
    """Verify XML <maneuver type='roll' trigger_progress='0.5'/> parses and places the preview ring at segment midpoint."""
    from pathlib import Path
    from gs_gui.cluster_task_manager import ClusterTaskManager

    mgr = ClusterTaskManager(ros_signal=None, info_callback=lambda *_: None, warning_callback=lambda *_: None)
    demo_xml = Path(__file__).resolve().parents[2] / 'Path File' / '仿生海豚_01豚_翻滚与双模态转弯演示_60m_首步同步.xml'
    parsed = mgr.parse_file(str(demo_xml))
    assert len(parsed) == 5

    step2 = next(item for item in parsed if item['step'] == 2)
    step5 = next(item for item in parsed if item['step'] == 5)
    assert step2['maneuver_type'] == 2
    assert step2['maneuver_param'] == pytest.approx(1.0)
    assert step2['maneuver_trigger_progress'] == pytest.approx(0.5)
    assert step5['maneuver_type'] == 2
    assert step5['maneuver_param'] == pytest.approx(-1.0)
    assert step5['maneuver_trigger_progress'] == pytest.approx(0.5)

    # Preview ring should sit at 50% midpoint (-12.5, 0.0) of Step 1 (-25, 0) -> Step 2 (0, 0)
    win = UsvPlotWindow(lambda: [])
    win.show()
    qapp.processEvents()
    win.set_preview_path(parsed)
    win.set_view_mode('2d')
    win.update_plot()
    offsets = win.artists['preview_markers_maneuver']['usv_02'].get_offsets()
    assert len(offsets) == 2
    assert offsets[0][0] == pytest.approx(-12.5)
    assert offsets[0][1] == pytest.approx(0.0)
    win.close()


def test_dolphin_active_barrel_roll_ui_badge_and_3d_2d_ring(qapp):
    """Verify dolphin symbol shows active barrel-roll badge/ring/tag while rolling and clears when done."""
    dolphin_state = {
        'namespace': 'usv_02',
        'connected': True,
        'fc_connected': True,
        'vehicle_type': 'bionic_dolphin',
        'platform_mode': '3d',
        'armed': True,
        'mode': 'OFFBOARD',
        'nav_state': 14,
        'barrel_rolling': True,
        'barrel_roll_dir': 1,
        'roll': 1.35,
        'pitch': 0.05,
        'yaw': 0.25,
        'position': {'x': -10.0, 'y': 0.0, 'z': 6.0},
        'velocity': {'linear': {'x': 1.0, 'y': 0.0, 'z': 0.0}},
        'nav_target_cache': {
            'x': 0.0,
            'y': 0.0,
            'z': 6.0,
            'maneuver_type': 2,
            'maneuver_param': 1.0,
            'reached': False,
        },
    }
    badges_rolling = extract_usv_function_badges(dolphin_state, blink_on=False)
    kinds_rolling = [b['kind'] for b in badges_rolling]
    assert 'flight_barrel_roll' in kinds_rolling

    win = UsvPlotWindow(lambda: [dolphin_state])
    win.resize(960, 680)
    win.show()
    qapp.processEvents()

    # 3D render while barrel rolling
    win.update_plot()
    pix_3d = win.canvas_3d.grab()
    assert not pix_3d.isNull()

    # 2D render while barrel rolling: roll ring + '[翻滚+]' label must be active
    win.set_view_mode('2d')
    qapp.processEvents()
    win.update_plot()
    assert 'usv_02' in win.artists['usv_roll_rings']
    assert win.artists['usv_roll_rings']['usv_02'].get_visible() is True
    assert '[翻滚+]' in win.artists['usv_labels']['usv_02'].get_text()

    # Once roll completes, active badge, ring, and '[翻滚+]' label clear automatically
    dolphin_state['barrel_rolling'] = False
    dolphin_state['barrel_roll_dir'] = 0
    badges_done = extract_usv_function_badges(dolphin_state, blink_on=False)
    assert 'flight_barrel_roll' not in [b['kind'] for b in badges_done]
    win.update_plot()
    assert win.artists['usv_roll_rings']['usv_02'].get_visible() is False
    assert '[翻滚+]' not in win.artists['usv_labels']['usv_02'].get_text()
    win.close()


def test_airship_wind_arrows_in_3d_and_2d_plot(qapp):
    """Verify wind estimate extraction, Beaufort color grading, and 3D/2D wind arrows rendering & toggle."""
    import time
    airship_state = {
        'namespace': 'usv_01',
        'connected': True,
        'fc_connected': True,
        'vehicle_type': 'bionic_airship',
        'platform_mode': '3d',
        'armed': True,
        'mode': 'OFFBOARD',
        'position': {'x': 10.0, 'y': 20.0, 'z': 25.0},
        'velocity': {'linear': {'x': 8.0, 'y': 2.0, 'z': 0.0}},
        'yaw': 0.3,
        'wind_estimate': {
            'wx': 6.0,
            'wy': 6.0,
            'wz': 0.2,
            'stamp': time.monotonic(),
        },
    }
    w = extract_fresh_wind_estimate(airship_state)
    assert w is not None and w['speed'] == pytest.approx(8.485, abs=0.02)
    assert w['dir_deg'] == pytest.approx(45.0, abs=0.5)
    assert wind_speed_color_hex(w['speed']) == '#FF7043'
    assert wind_speed_color_hex(2.0) == '#26C6DA'

    win = UsvPlotWindow(lambda: [airship_state])
    win.resize(960, 680)
    win.show()
    qapp.processEvents()

    # 3D render with wind arrows enabled
    win.update_plot()
    pix_3d = win.canvas_3d.grab()
    assert not pix_3d.isNull()

    # 2D render with wind arrows enabled
    win.set_view_mode('2d')
    qapp.processEvents()
    win.update_plot()
    assert 'usv_01' in win.artists['usv_wind_arrows']
    assert win.artists['usv_wind_arrows']['usv_01'].get_visible() is True
    assert '8.5m/s' in win.artists['usv_wind_labels']['usv_01'].get_text()

    # Toggle wind arrows off
    win._on_toggle_wind_arrows(False)
    win.update_plot()
    assert win.artists['usv_wind_arrows']['usv_01'].get_visible() is False
    assert win.artists['usv_wind_labels']['usv_01'].get_visible() is False
    win.close()



