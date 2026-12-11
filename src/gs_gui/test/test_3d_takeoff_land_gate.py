#!/usr/bin/env python3
# -*- coding: utf-8 -*-
#
# Copyright (c) 2026 chenhangwei
#
# This file is part of the USV Workspace project.
#
# Unit tests for 3D takeoff/land actions, motor protection lock, and cluster takeoff altitude gate.

"""Unit tests for 3D vehicle takeoff, land motor protection lock, and cluster altitude gate."""

import json
import types
import pytest

import rclpy
from std_msgs.msg import Bool, Float32, String
from px4_msgs.msg import VehicleCommand, VehicleLocalPosition, VehicleStatus

from usv_control.usv_control_node import UsvControlPx4Node
from gs_gui.cluster_controller import ClusterController, ClusterTaskState
from gs_gui.command_processor import CommandProcessor
from gs_gui.ground_station_node import GroundStationNode


@pytest.fixture(scope='module')
def rclpy_context():
    """Initialize rclpy once for this test module."""
    already = rclpy.ok()
    if not already:
        rclpy.init()
    yield
    if not already and rclpy.ok():
        rclpy.shutdown()


def _make_local_pos(ned_x=0.0, ned_y=0.0, enu_z=0.0, heading=0.0):
    msg = VehicleLocalPosition()
    msg.xy_valid = True
    msg.z_valid = True
    msg.x = float(ned_x)
    msg.y = float(ned_y)
    msg.z = -float(enu_z)  # NED Down = -ENU Z
    msg.heading = float(heading)
    return msg


def _make_vehicle_status(armed=True, nav_state=14):
    st = VehicleStatus()
    st.arming_state = (
        VehicleStatus.ARMING_STATE_ARMED if armed else VehicleStatus.ARMING_STATE_DISARMED
    )
    st.nav_state = int(nav_state)
    st.system_id = 1
    st.component_id = 1
    return st


@pytest.mark.parametrize(
    ('vehicle_type', 'expected_takeoff_z', 'expected_land_z'),
    [
        ('flying_sphere', 2.0, 0.25),
        ('bionic_dolphin', 6.0, 0.30),
        ('bionic_airship', 15.0, 0.50),
    ],
)
def test_3d_vehicles_takeoff_climb_and_land_protection_lock(
    vehicle_type, expected_takeoff_z, expected_land_z
):
    """Verify flying_sphere, bionic_dolphin, bionic_airship takeoff climb & land motor lock."""
    if rclpy.ok():
        rclpy.shutdown()
    rclpy.init(
        args=[
            '--ros-args',
            '-p',
            'platform_mode:=3d',
            '-p',
            f'vehicle_type:={vehicle_type}',
        ]
    )
    node = UsvControlPx4Node()
    try:
        # Regression check: 20Hz setpoint timer & 1Hz feedback timer must be active!
        assert hasattr(node, 'timer') and node.timer is not None
        assert hasattr(node, 'feedback_timer') and node.feedback_timer is not None
        assert pytest.approx(node.takeoff_altitude, abs=1e-3) == expected_takeoff_z
        assert pytest.approx(node.landing_altitude, abs=1e-3) == expected_land_z

        published_sp = []
        published_cmd = []
        published_fs = []
        node.setpoint_pub.publish = lambda m: published_sp.append(m)
        node.command_pub.publish = lambda m: published_cmd.append(m)
        node.flight_state_pub.publish = lambda m: published_fs.append(json.loads(m.data))

        # 1) Disarmed: takeoff must be rejected
        node.vehicle_status = _make_vehicle_status(armed=False)
        node.current_position = _make_local_pos(enu_z=0.0)
        node.takeoff_command_callback(Float32(data=-1.0))
        assert node._flight_action is None
        assert node._takeoff_ready is False

        # 2) Armed at ground Z=0: takeoff climbs along +Z to preset height
        node.vehicle_status = _make_vehicle_status(armed=True)
        node.takeoff_command_callback(Float32(data=-1.0))
        assert node._flight_action == 'takeoff'

        node.publish_setpoint()
        assert len(published_sp) >= 1
        # Smooth vertical climb ramp starts from ground toward -expected_takeoff_z in NED
        assert -expected_takeoff_z <= float(published_sp[-1].position[2]) < 0.0

        # Simulate reaching preset takeoff altitude
        node.current_position = _make_local_pos(enu_z=expected_takeoff_z)
        node.publish_setpoint()
        assert node._flight_action is None
        assert node._takeoff_ready is True
        assert published_fs[-1]['takeoff_ready'] is True

        # 3) Land command: descends along -Z toward landing_altitude, then locks motors
        node.land_command_callback(Float32(data=-1.0))
        assert node._flight_action == 'land'
        assert node._takeoff_ready is False

        # Mid-descent above landing_altitude -> should NOT disarm yet
        published_cmd.clear()
        node.current_position = _make_local_pos(enu_z=expected_land_z + 0.5)
        node.publish_setpoint()
        assert node._protection_locked is False
        assert not any(c.command == VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM for c in published_cmd)

        # At/below landing_altitude -> immediately force disarm & latch _protection_locked
        node.current_position = _make_local_pos(enu_z=expected_land_z)
        node.publish_setpoint()
        assert node._protection_locked is True
        assert node._flight_action is None
        disarm_cmds = [
            c for c in published_cmd
            if c.command == VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM and c.param1 == 0.0
        ]
        assert len(disarm_cmds) == 1
        assert pytest.approx(float(disarm_cmds[0].param2), abs=1e-1) == 21196.0

        # 4) While _protection_locked is True, takeoff & nav goals are strictly blocked
        #    even if PX4 status were momentarily still reporting armed
        node.takeoff_command_callback(Float32(data=-1.0))
        assert node._flight_action is None
        from common_interfaces.msg import NavigationGoal
        goal = NavigationGoal()
        goal.goal_id = 100001
        node.nav_goal_callback(goal)
        assert node.target_active is False

        # 5) Manual Arming unlocks _protection_locked and allows takeoff again
        node._manual_arming_str_callback(String(data='arm'))
        assert node._protection_locked is False
        node.vehicle_status = _make_vehicle_status(armed=True)
        node.current_position = _make_local_pos(enu_z=0.1)
        node.takeoff_command_callback(Float32(data=-1.0))
        assert node._flight_action == 'takeoff'
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


class _DummySignal:
    def __init__(self):
        self.emitted = []

    def emit(self, *args):
        self.emitted.append(args)


def test_cluster_start_gate_requires_3d_takeoff_preset_height():
    """Verify cluster path program blocks 3D vehicles below preset Z and passes once at preset Z."""
    fake_node = types.SimpleNamespace()
    fake_node._usv_vehicle_type = {
        'usv_01': 'flying_sphere',
        'usv_02': 'bionic_dolphin',
        'usv_03': 'bionic_airship',
        'usv_04': 'usv_diff',
    }
    fake_node._usv_platform_mode = {
        'usv_01': '3d',
        'usv_02': '3d',
        'usv_03': '3d',
        'usv_04': '2d',
    }
    fake_node._usv_default_altitude = {
        'usv_01': 2.0,
        'usv_02': 6.0,
        'usv_03': 15.0,
        'usv_04': 0.0,
    }
    fake_node._usv_landing_altitude = {}
    fake_node._usv_reach_z = {'usv_01': 0.5, 'usv_02': 0.8, 'usv_03': 1.5, 'usv_04': 0.5}
    fake_node.usv_states = {
        'usv_01': {'connected': True, 'armed': True, 'protection_locked': False, 'position': {'z': 0.2}},
        'usv_02': {'connected': True, 'armed': True, 'protection_locked': False, 'position': {'z': 6.0}},
        'usv_03': {'connected': True, 'armed': True, 'protection_locked': False, 'position': {'z': 15.0}},
        'usv_04': {'connected': True, 'armed': True, 'protection_locked': False, 'position': {'z': 0.0}},
    }
    fake_node._usv_nav_target_cache = {}
    fake_node.current_targets = []
    fake_node.run_step = 0
    fake_node.usv_target_number = 0
    fake_node.max_step = 0
    fake_node.MIN_ACK_RATE_FOR_PROCEED = 0.8
    fake_node.ros_signal = types.SimpleNamespace(
        node_warning=_DummySignal(),
        node_info=_DummySignal(),
        cluster_progress_update=_DummySignal(),
        nav_status_update=_DummySignal(),
    )
    fake_node.get_logger = lambda: types.SimpleNamespace(
        info=lambda *_: None, warn=lambda *_: None, error=lambda *_: None, debug=lambda *_: None
    )
    fake_node.get_clock = lambda: types.SimpleNamespace(
        now=lambda: types.SimpleNamespace(nanoseconds=1_000_000_000)
    )

    fake_node.command_processor = CommandProcessor(fake_node)
    fake_node.is_3d_vehicle = types.MethodType(GroundStationNode.is_3d_vehicle, fake_node)
    fake_node.get_vehicle_required_takeoff_z = types.MethodType(
        GroundStationNode.get_vehicle_required_takeoff_z, fake_node
    )
    fake_node.get_vehicle_takeoff_z_tolerance = types.MethodType(
        GroundStationNode.get_vehicle_takeoff_z_tolerance, fake_node
    )
    fake_node.validate_3d_cluster_takeoff_ready = types.MethodType(
        GroundStationNode.validate_3d_cluster_takeoff_ready, fake_node
    )

    cc = ClusterController(fake_node)
    targets = [
        {'usv_id': 'usv_01', 'step': 1, 'position': {'x': 2.0, 'y': 0.0, 'z': 2.0}},
        {'usv_id': 'usv_02', 'step': 1, 'position': {'x': 4.0, 'y': 0.0, 'z': 6.0}},
        {'usv_id': 'usv_03', 'step': 1, 'position': {'x': 6.0, 'y': 0.0, 'z': 15.0}},
        {'usv_id': 'usv_04', 'step': 1, 'position': {'x': 8.0, 'y': 0.0, 'z': 0.0}},
    ]

    # 1) usv_01 (flying_sphere) still at Z=0.2m < 2.0m -> cluster start MUST be blocked!
    cc.set_cluster_target_point_callback(targets)
    assert cc._state == ClusterTaskState.IDLE
    assert len(fake_node.ros_signal.node_warning.emitted) == 1
    assert 'usv_01' in fake_node.ros_signal.node_warning.emitted[-1][0]

    # 2) 2D boat alone (usv_04 at Z=0.0m) -> unaffected by 3D takeoff gate, starts immediately
    cc.set_cluster_target_point_callback([targets[3]])
    assert cc._state == ClusterTaskState.RUNNING
    cc.stop_cluster_task('reset')

    # 3) Airframe-adaptive takeoff tolerances:
    #    flying_sphere tol=0.50m (Z>=1.50m), bionic_dolphin tol=0.80m (Z>=5.20m), bionic_airship tol=1.80m (Z>=13.20m)
    fake_node.usv_states['usv_01']['position']['z'] = 1.55
    fake_node.usv_states['usv_02']['position']['z'] = 5.30
    fake_node.usv_states['usv_03']['position']['z'] = 13.40
    cc.set_cluster_target_point_callback(targets)
    assert cc._state == ClusterTaskState.RUNNING
    cc.stop_cluster_task('reset')

    # Airship at Z=12.80m < 13.20m MUST be blocked
    fake_node.usv_states['usv_03']['position']['z'] = 12.80
    cc.set_cluster_target_point_callback(targets)
    assert cc._state == ClusterTaskState.IDLE
    assert 'usv_03' in fake_node.ros_signal.node_warning.emitted[-1][0]
    fake_node.usv_states['usv_03']['position']['z'] = 15.0

    # 4) If usv_03 (airship) lands and enters protection_locked, cluster start is blocked again
    fake_node.usv_states['usv_03']['protection_locked'] = True
    fake_node.usv_states['usv_03']['armed'] = False
    fake_node.usv_states['usv_03']['position']['z'] = 0.4
    cc.set_cluster_target_point_callback(targets)
    assert cc._state == ClusterTaskState.IDLE
    assert '保护锁止' in fake_node.ros_signal.node_warning.emitted[-1][0]


def test_instant_step_handover_and_coasting_idle_decel():
    """Verify:
    1) GroundStation immediately dispatches Step N+1 inside mark_usv_goal_result without 5s timer stall;
    2) 3D UsvControlPx4Node smoothly decelerates with velocity=0 before latching idle position anchor,
       eliminating the 180-deg backward snapback when coasting past a waypoint!
    """
    # --- Part 1: Instant step handover in ClusterController ---
    assert GroundStationNode.CLUSTER_TARGET_PUBLISH_PERIOD <= 0.5
    fake_node = types.SimpleNamespace()
    fake_node._usv_vehicle_type = {'usv_01': 'bionic_dolphin'}
    fake_node._usv_platform_mode = {'usv_01': '3d'}
    fake_node._usv_default_altitude = {'usv_01': 6.0}
    fake_node._usv_landing_altitude = {}
    fake_node._usv_reach_z = {'usv_01': 1.2}
    fake_node.usv_states = {
        'usv_01': {'connected': True, 'armed': True, 'protection_locked': False, 'position': {'z': 6.0}},
    }
    fake_node._usv_nav_target_cache = {}
    fake_node.current_targets = []
    fake_node.run_step = 0
    fake_node.usv_target_number = 0
    fake_node.max_step = 0
    fake_node.MIN_ACK_RATE_FOR_PROCEED = 0.8
    fake_node._step_timeout = 25.0
    fake_node._max_retries = 3
    fake_node.ros_signal = types.SimpleNamespace(
        node_warning=_DummySignal(),
        node_info=_DummySignal(),
        cluster_progress_update=_DummySignal(),
        nav_status_update=_DummySignal(),
    )
    fake_node.get_logger = lambda: types.SimpleNamespace(
        info=lambda *_: None, warn=lambda *_: None, warning=lambda *_: None, error=lambda *_: None, debug=lambda *_: None
    )
    fake_node.get_clock = lambda: types.SimpleNamespace(
        now=lambda: types.SimpleNamespace(nanoseconds=2_000_000_000)
    )
    fake_node.has_parameter = lambda *_: False
    fake_node.get_parameter = lambda *_: types.SimpleNamespace(value=False)
    fake_node.command_processor = CommandProcessor(fake_node)
    fake_node.is_3d_vehicle = types.MethodType(GroundStationNode.is_3d_vehicle, fake_node)
    fake_node.get_vehicle_required_takeoff_z = types.MethodType(
        GroundStationNode.get_vehicle_required_takeoff_z, fake_node
    )
    fake_node.get_vehicle_takeoff_z_tolerance = types.MethodType(
        GroundStationNode.get_vehicle_takeoff_z_tolerance, fake_node
    )
    fake_node.validate_3d_cluster_takeoff_ready = types.MethodType(
        GroundStationNode.validate_3d_cluster_takeoff_ready, fake_node
    )

    sent_steps = []
    fake_node.send_nav_goal_via_topic = lambda uid, *args, **kwargs: sent_steps.append(
        (uid, int(kwargs.get('step', 0)), bool(kwargs.get('is_lookahead', False)))
    )
    fake_node.set_velocity_settings = lambda *args, **kwargs: None

    cc = ClusterController(fake_node)
    cc._lookahead_enabled = False

    targets = [
        {'usv_id': 'usv_01', 'step': 1, 'sync': False, 'position': {'x': 10.0, 'y': 0.0, 'z': 6.0}},
        {'usv_id': 'usv_01', 'step': 2, 'sync': False, 'position': {'x': 20.0, 'y': 15.0, 'z': 6.0}},
    ]
    cc.set_cluster_target_point_callback(targets)
    cc.publish_cluster_targets_callback()
    assert sent_steps == [('usv_01', 1, False)]

    # Simulate usv_01 reaching step 1: step 2 MUST be dispatched immediately!
    cc.mark_usv_goal_result('usv_01', success=True, goal_step=1)
    assert cc._usv_step_progress['usv_01'] == 2
    assert sent_steps == [('usv_01', 1, False), ('usv_01', 2, False)]
    cc.stop_cluster_task('done')

    # --- Part 2: Smooth coasting decel before latching 3D idle hold anchor ---
    if rclpy.ok():
        rclpy.shutdown()
    rclpy.init(args=['--ros-args', '-p', 'platform_mode:=3d', '-p', 'vehicle_type:=bionic_dolphin'])
    ctrl = UsvControlPx4Node()
    try:
        sp_out = []
        mode_out = []
        ctrl.setpoint_pub.publish = lambda m: sp_out.append(m)
        ctrl.offboard_mode_pub.publish = lambda m: mode_out.append(m)
        ctrl.vehicle_status = _make_vehicle_status(armed=True)

        # Coasting at 0.95 m/s right after target reached -> velocity decel mode, _idle_hold_ned stays None
        pos_fast = _make_local_pos(ned_x=-17.7, ned_y=-27.0, enu_z=6.0, heading=0.5)
        pos_fast.vx = 0.95
        pos_fast.vy = 0.0
        ctrl.current_position = pos_fast
        ctrl._idle_hold_ned = None
        ctrl._publish_idle_hold_setpoint()
        assert ctrl._idle_hold_ned is None
        assert mode_out[-1].velocity is True and mode_out[-1].position is False
        assert float(sp_out[-1].velocity[0]) == 0.0 and float(sp_out[-1].velocity[1]) == 0.0

        # Once coasted down to 0.10 m/s at (-19.8, -25.6), anchor latches at the settled position!
        pos_slow = _make_local_pos(ned_x=-19.8, ned_y=-25.6, enu_z=6.0, heading=0.5)
        pos_slow.vx = 0.10
        pos_slow.vy = 0.0
        ctrl.current_position = pos_slow
        ctrl._publish_idle_hold_setpoint()
        assert ctrl._idle_hold_ned is not None
        assert pytest.approx(ctrl._idle_hold_ned[0], abs=1e-3) == -19.8
        assert mode_out[-1].position is True and mode_out[-1].velocity is False
    finally:
        ctrl.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


def test_airship_stol_takeoff_land_and_orbit_figure8_loiter():
    """Verify 28m bionic_airship two-stage STOL takeoff/land and post-takeoff orbit/figure8 loiter."""
    import math
    if rclpy.ok():
        rclpy.shutdown()
    rclpy.init(args=['--ros-args', '-p', 'platform_mode:=3d', '-p', 'vehicle_type:=bionic_airship'])
    node = UsvControlPx4Node()
    try:
        sp_out, mode_out = [], []
        node.setpoint_pub.publish = lambda m: sp_out.append(m)
        node.offboard_mode_pub.publish = lambda m: mode_out.append(m)
        node.vehicle_status = _make_vehicle_status(armed=True)

        # Stage 1 takeoff (Z=1.0m < 4.8m): low-speed vertical liftoff in position mode
        node.current_position = _make_local_pos(enu_z=1.0)
        node.takeoff_command_callback(Float32(data=-1.0))
        node.publish_setpoint()
        assert mode_out[-1].position is True and mode_out[-1].velocity is False

        # Stage 2 takeoff (Z=5.5m >= 4.8m): switches to horizontal aero spiral climb (velocity mode)
        node.current_position = _make_local_pos(ned_x=14.0, ned_y=0.0, enu_z=5.5)
        node.publish_setpoint()
        assert mode_out[-1].velocity is True and mode_out[-1].position is False
        v_xy = math.hypot(float(sp_out[-1].velocity[0]), float(sp_out[-1].velocity[1]))
        assert v_xy >= 1.0
        assert float(sp_out[-1].velocity[2]) < 0.0  # NED negative = climbing

        # Reached 15.0m: takeoff_ready=True and immediately stays in O-shape loiter (velocity mode)
        node.current_position = _make_local_pos(ned_x=14.0, ned_y=0.0, enu_z=15.0)
        node.publish_setpoint()
        assert node._takeoff_ready is True
        assert node._airship_loiter_center is not None
        assert mode_out[-1].velocity is True

        # Switch to figure8 pattern and verify lobe flip near center
        node.airship_loiter_pattern = 'figure8'
        prev_lobe = node._airship_fig8_lobe
        node.current_position = _make_local_pos(ned_x=0.5, ned_y=0.5, enu_z=15.0)
        node._publish_idle_hold_setpoint()
        assert node._airship_fig8_lobe == -prev_lobe

        # Stage 1 land (Z=12.0m > 4.8m): aero spiral descent (velocity mode, vz_ned > 0)
        node.land_command_callback(Float32(data=-1.0))
        node.current_position = _make_local_pos(ned_x=14.0, ned_y=0.0, enu_z=12.0)
        node.publish_setpoint()
        assert mode_out[-1].velocity is True
        assert float(sp_out[-1].velocity[2]) > 0.0  # NED positive = descending

        # Stage 2 land (Z=4.0m <= 4.8m): transitions to gentle vertical landing (position mode)
        node.current_position = _make_local_pos(ned_x=14.0, ned_y=0.0, enu_z=4.0)
        node.publish_setpoint()
        assert node._airship_land_vertical_phase is True
        assert mode_out[-1].position is True
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


def test_airship_weathervane_station_keeping_and_downwind_airspeed_report(monkeypatch):
    """Verify strong-wind weathervane station-keeping hysteresis, upwind pointing, gentle recovery,
    free drift-back, and airspeed-based final_cmd publication."""
    import math
    import usv_control.usv_control_node as ctrl_mod

    now_t = [100.0]
    monkeypatch.setattr(ctrl_mod.time, 'monotonic', lambda: now_t[0])

    if rclpy.ok():
        rclpy.shutdown()
    rclpy.init(args=['--ros-args', '-p', 'platform_mode:=3d', '-p', 'vehicle_type:=bionic_airship'])
    node = UsvControlPx4Node()
    try:
        sp_out, final_out = [], []
        node.setpoint_pub.publish = lambda m: sp_out.append(m)
        node.final_cmd_pub.publish = lambda m: final_out.append(m)
        node.offboard_mode_pub.publish = lambda m: None
        node.vehicle_status = _make_vehicle_status(armed=True)
        node._takeoff_ready = True
        node._airship_loiter_center = [0.0, 0.0, -15.0]

        # 1) Light downwind (2.0 m/s North = ENU Y): stays in O-shape loiter and publishes airspeed, not ground speed
        node.airship_wind_est_x = 0.0
        node.airship_wind_est_y = 2.0
        pos_dw = _make_local_pos(ned_x=0.0, ned_y=-35.0, enu_z=15.0, heading=0.0)
        pos_dw.vx = 6.0
        pos_dw.vy = 0.0
        node.current_position = pos_dw
        node._publish_airship_loiter_setpoint(node._airship_loiter_center)
        assert node._airship_weathervane_active is False
        v_gnd_sp = math.hypot(float(sp_out[-1].velocity[0]), float(sp_out[-1].velocity[1]))
        assert v_gnd_sp >= 6.5  # above current downwind ground speed (6.0) to preserve X-tail rudder authority
        assert float(final_out[-1].twist.linear.x) == pytest.approx(v_gnd_sp, abs=0.5)

        # 2) Strong North wind (6.0 m/s ENU Y -> blowing toward NED +X) sustained >= 1.5s enters weathervane mode
        node.airship_wind_est_x = 0.0
        node.airship_wind_est_y = 6.0
        pos_blown = _make_local_pos(ned_x=20.0, ned_y=0.0, enu_z=15.0, heading=math.pi)  # facing South (into North wind)
        pos_blown.vx = 0.0
        pos_blown.vy = 0.0
        node.current_position = pos_blown
        node._publish_airship_loiter_setpoint(node._airship_loiter_center)
        assert node._airship_weathervane_active is False  # debounce not elapsed yet
        now_t[0] += 1.6
        node._publish_airship_loiter_setpoint(node._airship_loiter_center)
        assert node._airship_weathervane_active is True
        # Blown 20m downwind (+X): gentle upwind recovery (-X) around 0.10*(20-5) = 1.5 m/s (NOT 15.5 m/s sprint!)
        assert -2.5 <= float(sp_out[-1].velocity[0]) <= -1.0
        # Published final_cmd is pure commanded ground speed (no self-exciting w_along feedback)
        assert 1.0 <= float(final_out[-1].twist.linear.x) <= 2.5
        # Within +/-8 deg heading deadband, yawspeed_cmd MUST be 0 to prevent asymmetric differential thrust push
        assert float(sp_out[-1].yawspeed) == pytest.approx(0.0, abs=1e-6)

        # 3) Slightly upwind of anchor (-10m NED X): commands negative body-fwd speed so PX4 cuts thrust & drifts back free
        pos_up = _make_local_pos(ned_x=-10.0, ned_y=0.0, enu_z=15.0, heading=math.pi)
        pos_up.vx = 0.0
        pos_up.vy = 0.0
        node.current_position = pos_up
        node._publish_airship_loiter_setpoint(node._airship_loiter_center)
        assert float(sp_out[-1].velocity[0]) > 0.0  # NED +X is backward relative to heading=pi -> thrust_x=0

        # 4) Wind drops below exit threshold (1.0 m/s <= 2.0 m/s) sustained >= 8.0s -> exits back to O-shape loiter
        node.airship_wind_est_x = 0.0
        node.airship_wind_est_y = 1.0
        node._publish_airship_loiter_setpoint(node._airship_loiter_center)
        assert node._airship_weathervane_active is True  # exit hysteresis active
        now_t[0] += 8.2
        node._publish_airship_loiter_setpoint(node._airship_loiter_center)
        assert node._airship_weathervane_active is False

        # 5) Nose pitot airspeed sensor fusion: stationary airship facing East (yaw=0) with 5.4 m/s headwind,
        #    then turning North (yaw=pi/2, pure crosswind with low lateral ground drift) must NOT collapse wx!
        from usv_control.rl_policy.hetero_3d import OnlineWindEstimator3D, get_vehicle_spec
        est = OnlineWindEstimator3D(get_vehicle_spec('bionic_airship'))
        for _ in range(40):
            wx, wy, _ = est.update(
                dt=0.1, yaw=0.0, vel_world=(0.0, 0.0, 0.0), omega=0.0,
                cmd_v_fwd=0.0, cmd_vz=0.0, active=False, measured_airspeed=5.4,
            )
        assert wx == pytest.approx(-5.4, abs=0.15)
        assert wy == pytest.approx(0.0, abs=0.15)
        for _ in range(40):
            wx, wy, _ = est.update(
                dt=0.1, yaw=math.pi * 0.5, vel_world=(-0.5, 6.0, 0.0), omega=0.0,
                cmd_v_fwd=6.0, cmd_vz=0.0, active=True, measured_airspeed=6.0,
            )
        # Slow lateral decay (tau=10s) retains strong wind estimate through short crosswind turns
        assert wx <= -3.5
        # Sustained upwind station-keeping / mooring decays any stale cross-track wind bias cleanly
        est.wy = 5.0
        for _ in range(300):
            wx, wy, _ = est.update(
                dt=0.1, yaw=0.0, vel_world=(0.0, 0.0, 0.0), omega=0.0,
                cmd_v_fwd=0.0, cmd_vz=0.0, active=False, measured_airspeed=5.4,
            )
        assert wx == pytest.approx(-5.4, abs=0.15)
        assert abs(wy) < 0.4

        # 6) Smart RL hold policy takeover (ground_velocity semantics + zero-yaw deadband + Z deadband + 75m fence)
        from geometry_msgs.msg import TwistStamped
        hold_msg = TwistStamped()
        hold_msg.header.frame_id = 'base_link_3d_hold_gnd'
        hold_msg.twist.linear.x = 0.0   # directly commands 0 m/s ground speed (no w_along side-flight amplification)
        hold_msg.twist.linear.z = 0.2   # within +/-1.8m Z deadband -> MUST zero vz_ned to sleep thrusters & tail!
        hold_msg.twist.angular.z = 0.04  # below 0.06 rad/s deadband -> MUST zero yawspeed!
        node.airship_wind_est_x = 0.0
        node.airship_wind_est_y = 6.0
        node.current_position = pos_blown
        node.rl_hold_cmd_callback(hold_msg)
        node._publish_airship_loiter_setpoint(node._airship_loiter_center)
        assert float(sp_out[-1].velocity[0]) == pytest.approx(0.0, abs=0.1)
        assert float(sp_out[-1].velocity[2]) == pytest.approx(0.0, abs=1e-6)
        assert float(sp_out[-1].yawspeed) == pytest.approx(0.0, abs=1e-6)

        # Outside +/-1.8m Z deadband (Z=12.0m vs 15.0m target -> 3.0m below) -> gentle climb vz_ned < 0
        pos_low_z = _make_local_pos(ned_x=20.0, ned_y=0.0, enu_z=12.0, heading=math.pi)
        node.current_position = pos_low_z
        node._publish_airship_loiter_setpoint(node._airship_loiter_center)
        assert float(sp_out[-1].velocity[2]) < -0.25

        # Outside 75m fence on UPWIND side (NED x=-95m, heading=pi facing South into North wind):
        # MUST NOT 180-deg U-turn! Cuts thrust (v_gnd_sp <= -0.8) and keeps yawspeed=0 to drift back free on the wind!
        pos_upwind_far = _make_local_pos(ned_x=-95.0, ned_y=0.0, enu_z=15.0, heading=math.pi)
        node.current_position = pos_upwind_far
        hold_msg.twist.linear.x = 3.0
        hold_msg.twist.angular.z = 0.25
        node.rl_hold_cmd_callback(hold_msg)
        node._publish_airship_loiter_setpoint(node._airship_loiter_center)
        assert float(sp_out[-1].velocity[0]) >= 0.75  # NED +X is backward relative to heading=pi -> cuts thrust
        assert float(sp_out[-1].yawspeed) == pytest.approx(0.0, abs=1e-6)

        # Outside 75m fence on DOWNWIND side (NED x=+95m, heading=pi facing into wind): gentle symmetric recovery
        pos_downwind_far = _make_local_pos(ned_x=95.0, ned_y=0.0, enu_z=15.0, heading=math.pi)
        node.current_position = pos_downwind_far
        hold_msg.twist.linear.x = 0.0
        hold_msg.twist.angular.z = 0.0
        node.rl_hold_cmd_callback(hold_msg)
        node._publish_airship_loiter_setpoint(node._airship_loiter_center)
        assert -3.6 <= float(sp_out[-1].velocity[0]) <= -1.8  # gentle upwind pull (-X)
        assert abs(float(sp_out[-1].yawspeed)) <= 0.16

        # 7) Strong-wind STOL stage-2 climb (target_ned_z is not None): enters weathervane immediately
        #    without the 1.5s O-shape clockwise right-yaw kick!
        node._airship_weathervane_active = False
        node._airship_weathervane_enter_since = None
        node._rl_hold_cmd_msg = None
        node.airship_wind_est_x = 0.0
        node.airship_wind_est_y = 5.4
        pos_climb = _make_local_pos(ned_x=0.0, ned_y=0.0, enu_z=5.0, heading=math.pi)  # facing into wind
        node.current_position = pos_climb
        node._publish_airship_loiter_setpoint([0.0, 0.0, -15.0], target_ned_z=-15.0)
        assert node._airship_weathervane_active is True
        assert float(sp_out[-1].yawspeed) == pytest.approx(0.0, abs=1e-6)
        assert float(sp_out[-1].velocity[2]) < 0.0  # climbing smoothly
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


