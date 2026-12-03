#!/usr/bin/env python3
# -*- coding: utf-8 -*-
#
# Copyright (c) 2026 chenhangwei
#
# Unit tests for cross-airframe target occupancy temporary yielding and
# bionic dolphin interference-free non-interruptible barrel roll RL policy.

from __future__ import annotations

import math
from pathlib import Path
import types
import pytest

from gs_gui.ground_station_node import GroundStationNode
from gs_gui.target_yield_manager import (
    AIRFRAME_YIELD_PROFILES,
    TargetOccupancyYieldManager,
    YIELD_RETURN_STEP_CODE,
    YIELD_STEP_CODE,
)
from usv_control.rl_policy.hetero_3d import (
    NeighborState3D,
    ROLL_CUE_CANDIDATE_MAG,
    ROLL_CUE_COMMITTED_GATE,
    build_hetero_3d_observation,
    encode_roll_trigger_cue,
    get_vehicle_spec,
    is_roll_corridor_clear_3d,
    load_hetero_3d_policy,
)


def _make_fake_gs_for_yield(vehicle_type: str, platform_mode: str, start_a, goal_a, idle_b):
    """Construct a lightweight GroundStationNode harness for TargetOccupancyYieldManager tests."""
    sent_goals = []
    status_updates = []

    fake_log = types.SimpleNamespace(
        info=lambda *_: None,
        warn=lambda *_: None,
        warning=lambda *_: None,
        error=lambda *_: None,
        debug=lambda *_: None,
    )
    fake_signal = types.SimpleNamespace(
        nav_status_update=types.SimpleNamespace(emit=lambda uid, txt: status_updates.append((uid, txt)))
    )

    node = types.SimpleNamespace(
        usv_states={
            'usv_01': {
                'namespace': 'usv_01',
                'connected': True,
                'armed': True,
                'protection_locked': False,
                'flight_action': 'idle',
                'vehicle_type': vehicle_type,
                'platform_mode': platform_mode,
                'position': {'x': float(idle_b[0]), 'y': float(idle_b[1]), 'z': float(idle_b[2])},
                'yaw': 0.0,
            },
            'usv_02': {
                'namespace': 'usv_02',
                'connected': True,
                'armed': True,
                'protection_locked': False,
                'flight_action': 'idle',
                'vehicle_type': vehicle_type,
                'platform_mode': platform_mode,
                'position': {'x': float(start_a[0]), 'y': float(start_a[1]), 'z': float(start_a[2])},
                'yaw': 0.0,
            },
        },
        _usv_vehicle_type={'usv_01': vehicle_type, 'usv_02': vehicle_type},
        _usv_platform_mode={'usv_01': platform_mode, 'usv_02': platform_mode},
        _usv_nav_target_cache={
            'usv_02': {
                'goal_id': 200002,
                'x': float(goal_a[0]),
                'y': float(goal_a[1]),
                'z': float(goal_a[2]),
                'step': 2,
                'paused': False,
                'reached': False,
                'is_yield_task': False,
            }
        },
        _nav_arrival_threshold_cache={},
        _usv_reach_xy={},
        _usv_reach_z={},
        _goal_to_usv={200002: 'usv_02'},
        random_run_enabled=False,
        formation_manager=types.SimpleNamespace(get_all_follower_ids=lambda: []),
        cluster_controller=types.SimpleNamespace(is_cluster_task_paused=lambda: False),
        ros_signal=fake_signal,
        get_logger=lambda: fake_log,
        AIRFRAME_ARRIVAL_DEFAULTS=GroundStationNode.AIRFRAME_ARRIVAL_DEFAULTS,
        _compute_goal_id=GroundStationNode._compute_goal_id,
        _parse_goal_id=GroundStationNode._parse_goal_id,
    )
    node.get_airframe_default_arrival_thresholds = types.MethodType(
        GroundStationNode.get_airframe_default_arrival_thresholds, node
    )
    node.get_effective_arrival_thresholds = types.MethodType(
        GroundStationNode.get_effective_arrival_thresholds, node
    )

    def _validate(x, y, z):
        if abs(x) > 500.0 or abs(y) > 500.0 or z < -5.0 or z > 180.0:
            raise ValueError('out of bounds')

    node._validate_target_position = _validate

    def _send_goal(
        usv_id, x, y, z=0.0, yaw=0.0, use_yaw=False, step=1, nav_mode=0,
        is_lookahead=False, task_name='', is_yield_task=False, **_kwargs
    ):
        if not is_lookahead and not is_yield_task:
            node.target_yield_manager.cancel_yield_for(usv_id)
        gid = node._compute_goal_id(usv_id, step)
        node._usv_nav_target_cache[usv_id] = {
            'goal_id': gid,
            'x': float(x),
            'y': float(y),
            'z': float(z),
            'step': step,
            'paused': False,
            'reached': False,
            'is_yield_task': bool(is_yield_task),
        }
        sent_goals.append((usv_id, gid, float(x), float(y), float(z), bool(is_yield_task), task_name))
        return True

    node.send_nav_goal_via_topic = _send_goal
    node.target_yield_manager = TargetOccupancyYieldManager(node, return_clear_dwell_sec=2.0)
    return node, sent_goals, status_updates


@pytest.mark.parametrize(
    ('vehicle_type', 'platform_mode', 'approach_dist', 'alt_z'),
    [
        ('usv_diff', '2d', 5.0, 0.0),
        ('flying_sphere', '3d', 10.0, 4.0),
        ('vector_sphere', '3d', 10.0, 4.0),
        ('bionic_dolphin', '3d', 25.0, 6.0),
        ('bionic_airship', '3d', 110.0, 18.0),
    ],
)
def test_all_airframes_temporary_yield_and_safe_return(
    vehicle_type, platform_mode, approach_dist, alt_z
):
    """Verify idle vehicle B vacates A's target across all 5 airframes, stays put if A parks, and returns once A leaves."""
    prof = AIRFRAME_YIELD_PROFILES[vehicle_type]
    node, sent_goals, _ = _make_fake_gs_for_yield(
        vehicle_type=vehicle_type,
        platform_mode=platform_mode,
        start_a=(-approach_dist, 0.0, alt_z),
        goal_a=(0.0, 0.0, alt_z),
        idle_b=(0.0, 0.0, alt_z),
    )
    mgr = node.target_yield_manager

    # 1) Tick at t=10s -> idle usv_01 occupying (0,0,alt_z) must immediately receive an isolated yield goal
    mgr.tick(10.0)
    assert mgr.is_yielding('usv_01')
    assert len(sent_goals) == 1
    uid, gid, yx, yy, yz, is_yield, _ = sent_goals[-1]
    assert uid == 'usv_01' and is_yield is True
    assert gid == GroundStationNode._compute_goal_id('usv_01', YIELD_STEP_CODE)

    # Yield point must clear G_A's collision + reach envelope and NOT move head-on toward approaching usv_02 (-X)
    clear_dist = math.hypot(yx - 0.0, yy - 0.0)
    min_expected_clear = 1.85 * (2.0 * prof.r_xy) + prof.reach_xy
    assert clear_dist >= min_expected_clear - 0.05
    assert yx > -0.35 * clear_dist  # never straight into approaching A at (-approach_dist, 0)
    if platform_mode == '3d':
        assert yz > alt_z

    # Simulate usv_01 reaching its yield point
    node.usv_states['usv_01']['position'] = {'x': yx, 'y': yy, 'z': yz}
    node._usv_nav_target_cache['usv_01']['reached'] = True
    assert mgr.on_yield_goal_result('usv_01', gid, True) is True
    assert mgr.records['usv_01'].phase == 'holding_yield'

    # 2) Terminal-park check: usv_02 arrives AND stays parked at (0, 0, alt_z) -> usv_01 must NOT ping-pong back!
    node.usv_states['usv_02']['position'] = {'x': 0.0, 'y': 0.0, 'z': alt_z}
    node._usv_nav_target_cache['usv_02']['reached'] = True
    mgr.tick(15.0)
    mgr.tick(20.0)
    assert len(sent_goals) == 1  # No return command issued while usv_02 occupies (0,0,alt_z)!

    # 3) Pass-through check: usv_02 moves away to its next distant waypoint -> after dwell, usv_01 returns to (0,0,alt_z)
    far_x = 4.0 * (2.0 * prof.r_xy) + 15.0
    node.usv_states['usv_02']['position'] = {'x': far_x, 'y': far_x, 'z': alt_z}
    node._usv_nav_target_cache['usv_02'] = {
        'goal_id': 200003,
        'x': far_x * 1.5,
        'y': far_x * 1.5,
        'z': alt_z,
        'step': 3,
        'paused': False,
        'reached': False,
        'is_yield_task': False,
    }
    mgr.tick(25.0)  # Starts dwell timer
    assert len(sent_goals) == 1
    mgr.tick(27.5)  # Dwell >= 2.0s satisfied -> dispatches return goal!
    assert len(sent_goals) == 2
    r_uid, r_gid, rx, ry, rz, r_is_yield, _ = sent_goals[-1]
    assert r_uid == 'usv_01' and r_is_yield is True
    assert r_gid == GroundStationNode._compute_goal_id('usv_01', YIELD_RETURN_STEP_CODE)
    assert (rx, ry, rz) == pytest.approx((0.0, 0.0, alt_z))

    # Finish return -> record cleaned up cleanly
    assert mgr.on_yield_goal_result('usv_01', r_gid, True) is True
    assert not mgr.is_yielding('usv_01')


def test_real_mission_goal_overrides_temporary_yield_immediately():
    """Verify sending a real mission/manual goal to a yielding vehicle cancels yielding immediately."""
    node, sent_goals, _ = _make_fake_gs_for_yield(
        vehicle_type='bionic_dolphin',
        platform_mode='3d',
        start_a=(-25.0, 0.0, 6.0),
        goal_a=(0.0, 0.0, 6.0),
        idle_b=(0.0, 0.0, 6.0),
    )
    node.target_yield_manager.tick(1.0)
    assert node.target_yield_manager.is_yielding('usv_01')

    # Dispatch real mission goal to usv_01 -> must cancel yield state
    node.send_nav_goal_via_topic('usv_01', 30.0, 15.0, z=6.0, step=2, is_yield_task=False)
    assert not node.target_yield_manager.is_yielding('usv_01')
    assert node._usv_nav_target_cache['usv_01']['is_yield_task'] is False


def test_dolphin_rl_policy_interference_free_roll_and_non_interruptible_lock():
    """Verify trained bionic_dolphin_rl_policy.pt rolls when clear, abandons when interfered, and never stops once started."""
    import torch

    spec = get_vehicle_spec('bionic_dolphin')
    ckpt_path = Path(__file__).resolve().parents[2] / 'usv_control' / 'models' / 'bionic_dolphin_rl_policy.pt'
    ckpt = torch.load(str(ckpt_path), map_location='cpu', weights_only=False)
    policy = load_hetero_3d_policy(ckpt)

    # 1) Corridor checker: clear vs interfered
    assert is_roll_corridor_clear_3d(
        spec=spec, pos=(0.0, 0.0, 6.0), yaw=0.0, vel_world=(1.0, 0.0, 0.0),
        route_goal=(20.0, 0.0, 6.0), neighbors=[],
    ) is True

    nb_blocker = NeighborState3D(
        agent_id='usv_03', x=7.5, y=0.8, z=6.0, yaw=math.pi,
        vx=-0.4, vy=0.0, vz=0.0, vehicle_type='bionic_dolphin',
    )
    assert is_roll_corridor_clear_3d(
        spec=spec, pos=(0.0, 0.0, 6.0), yaw=0.0, vel_world=(1.0, 0.0, 0.0),
        route_goal=(20.0, 0.0, 6.0), neighbors=[nb_blocker],
    ) is False

    # 2) RL Policy candidate cue (±0.50) with NO interference -> full roll rate (> +1.8 / < -1.8 rad/s)
    cand_pos = encode_roll_trigger_cue(
        roll_target_rad=2.0 * math.pi, roll_accum_rad=0.0, roll_started=False, roll_done=False
    )
    assert cand_pos == pytest.approx(ROLL_CUE_CANDIDATE_MAG)
    obs_clear = build_hetero_3d_observation(
        spec=spec, pos=(0.0, 0.0, 6.0), yaw=0.0, vel_world=(1.0, 0.0, 0.0), omega=0.0,
        route_start=(-15.0, 0.0, 6.0), route_goal=(15.0, 0.0, 6.0), prev_cmd=(1.0, 0.0, 0.0),
        neighbors=[], max_neighbors=policy.max_neighbors, ego_id='usv_02', roll_trigger_cue=cand_pos,
    )
    act_clear = policy.predict(obs_clear)
    assert float(act_clear[5]) > 1.80

    # 3) RL Policy candidate cue (±0.50) WITH interfering neighbor -> abandons roll (below start gate 0.42 * max_roll_rate)
    obs_interfered = build_hetero_3d_observation(
        spec=spec, pos=(0.0, 0.0, 6.0), yaw=0.0, vel_world=(1.0, 0.0, 0.0), omega=0.0,
        route_start=(-15.0, 0.0, 6.0), route_goal=(15.0, 0.0, 6.0), prev_cmd=(1.0, 0.0, 0.0),
        neighbors=[nb_blocker], max_neighbors=policy.max_neighbors, ego_id='usv_02', roll_trigger_cue=cand_pos,
    )
    act_interfered = policy.predict(obs_interfered)
    assert abs(float(act_interfered[5])) < 0.42 * spec.max_roll_rate

    # 4) Once roll has STARTED (committed cue > ROLL_CUE_COMMITTED_GATE), policy keeps rolling even with neighbor present!
    comm_cue = encode_roll_trigger_cue(
        roll_target_rad=2.0 * math.pi, roll_accum_rad=1.2, roll_started=True, roll_done=False
    )
    assert comm_cue > ROLL_CUE_COMMITTED_GATE
    obs_committed = build_hetero_3d_observation(
        spec=spec, pos=(0.0, 0.0, 6.0), yaw=0.0, vel_world=(1.0, 0.0, 0.0), omega=0.0,
        route_start=(-15.0, 0.0, 6.0), route_goal=(15.0, 0.0, 6.0), prev_cmd=(1.0, 0.0, 0.0),
        neighbors=[nb_blocker], max_neighbors=policy.max_neighbors, ego_id='usv_02', roll_trigger_cue=comm_cue,
    )
    act_committed = policy.predict(obs_committed)
    assert float(act_committed[5]) > 1.0
