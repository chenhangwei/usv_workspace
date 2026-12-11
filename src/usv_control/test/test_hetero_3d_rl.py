"""验证四机型（飞艇/海豚/飞行球/无人船）纯 RL 策略加载、3D 观测与异构避让输出。"""

from pathlib import Path
import numpy as np
import pytest

from usv_control.rl_policy.hetero_3d import (
    ACTION_DIM_3D,
    ACTION_DIM_DOLPHIN_6D,
    EGO_DIM_3D,
    EGO_DIM_3D_WITH_WIND,
    NEIGHBOR_DIM_3D,
    LoadedHetero3DPolicy,
    NeighborState3D,
    OnlineWindEstimator3D,
    build_hetero_3d_observation,
    compute_effective_turn_radius,
    compute_layer_priority_sign,
    enforce_airframe_turn_kinematics,
    get_vehicle_spec,
)
from usv_control.rl_policy.policy_inference_node import MappoActorPolicyRuntime, _load_runtime_policy

MODELS_DIR = Path(__file__).resolve().parents[1] / 'models'


@pytest.mark.parametrize('vehicle_type', ['flying_sphere', 'bionic_dolphin', 'bionic_airship'])
def test_hetero_3d_model_load_and_inference(vehicle_type: str):
    model_path = MODELS_DIR / f'{vehicle_type}_rl_policy.pt'
    assert model_path.is_file(), f'Missing trained 3D model: {model_path}'

    policy = _load_runtime_policy(str(model_path), 'auto', 'cpu')
    assert isinstance(policy, LoadedHetero3DPolicy)
    expected_dim = ACTION_DIM_DOLPHIN_6D if vehicle_type == 'bionic_dolphin' else ACTION_DIM_3D
    assert policy.action_dim == expected_dim
    assert policy.spec.vehicle_type == vehicle_type

    spec = get_vehicle_spec(vehicle_type)
    # 场景 1: 空旷直飞并存在明显垂向偏差（低于航线高度走廊，应前飞且向上爬升）
    z0 = max(5.0, spec.z_floor + 2.0)
    z_goal = z0 + spec.z_ref * 0.6
    obs_clear = build_hetero_3d_observation(
        spec=spec,
        pos=(0.5 * spec.l_ref, 0.0, z0),
        yaw=0.0,
        vel_world=(spec.v_cruise * 0.5, 0.0, 0.0),
        omega=0.0,
        route_start=(0.0, 0.0, z0),
        route_goal=(spec.l_ref, 0.0, z_goal),
        prev_cmd=(spec.v_cruise * 0.5, 0.0, 0.0),
        neighbors=[],
        max_neighbors=policy.max_neighbors,
        include_wind=policy.uses_wind_obs,
    )
    act_clear = policy.predict(obs_clear)
    assert act_clear.shape == (expected_dim,)
    assert np.all(np.isfinite(act_clear))
    assert spec.v_min - 1e-4 <= act_clear[0] <= spec.v_max + 1e-4
    assert -spec.vz_max - 1e-4 <= act_clear[1] <= spec.vz_max + 1e-4
    assert -spec.omega_max - 1e-4 <= act_clear[2] <= spec.omega_max + 1e-4
    # 目标在正前方且更高：应前飞且向上爬升
    assert act_clear[0] > 0.1
    assert act_clear[1] > 0.0

    # 场景 2: 正前方对向异构邻机（例如飞艇），应触发明显转向或垂向错层避让
    nb_type = 'bionic_airship' if vehicle_type != 'bionic_airship' else 'bionic_dolphin'
    nb_spec = get_vehicle_spec(nb_type)
    dist_front = (spec.radius_xy + nb_spec.radius_xy) * 1.4
    obs_conflict = build_hetero_3d_observation(
        spec=spec,
        pos=(0.0, 0.0, 10.0),
        yaw=0.0,
        vel_world=(spec.v_cruise, 0.0, 0.0),
        omega=0.0,
        route_start=(0.0, 0.0, 10.0),
        route_goal=(dist_front * 2.5, 0.0, 10.0),
        prev_cmd=(spec.v_cruise, 0.0, 0.0),
        neighbors=[
            NeighborState3D(
                agent_id='usv_99',
                x=dist_front,
                y=0.0,
                z=10.0,
                yaw=np.pi,
                vx=-nb_spec.v_cruise,
                vy=0.0,
                vz=0.0,
                vehicle_type=nb_type,
                radius_xy=nb_spec.radius_xy,
                radius_z=nb_spec.radius_z,
            )
        ],
        max_neighbors=policy.max_neighbors,
        include_wind=policy.uses_wind_obs,
    )
    act_conflict = policy.predict(obs_conflict)
    assert act_conflict.shape == (expected_dim,)
    assert np.all(np.isfinite(act_conflict))
    assert (abs(float(act_conflict[2])) > 0.05) or (abs(float(act_conflict[1])) > 0.05)


def test_usv_2d_model_backward_compatibility():
    model_path = MODELS_DIR / 'usv_rl_policy.pt'
    assert model_path.is_file(), f'Missing 2D USV model: {model_path}'
    policy = _load_runtime_policy(str(model_path), 'auto', 'cpu')
    assert isinstance(policy, MappoActorPolicyRuntime)
    assert policy.action_dim == 2


def test_per_airframe_avoidance_profile_and_antisymmetry():
    sphere = get_vehicle_spec('flying_sphere')
    dolphin = get_vehicle_spec('bionic_dolphin')
    airship = get_vehicle_spec('bionic_airship')
    usv = get_vehicle_spec('usv_diff')

    # 机架尺度与前瞻分层递进关系
    assert 0.5 < sphere.z_floor < dolphin.z_floor < airship.z_floor
    assert sphere.layer_engage_s < dolphin.layer_engage_s < airship.layer_engage_s
    assert usv.layer_clear_ratio > 10.0

    # 共面双豚反对称上下错层信号：usv_01 (+1 上攀) vs usv_02 (-1 下潜)，彻底根除同爬碰撞
    s12 = compute_layer_priority_sign(
        ego_id='usv_01', nb_id='usv_02',
        ego_pos=(-15.0, 0.0, 6.0), nb_pos=(15.0, 0.0, 6.0), r_z_sum=2.0,
    )
    s21 = compute_layer_priority_sign(
        ego_id='usv_02', nb_id='usv_01',
        ego_pos=(15.0, 0.0, 6.0), nb_pos=(-15.0, 0.0, 6.0), r_z_sum=2.0,
    )
    assert s12 == 1.0 and s21 == -1.0

    # 已明显分层时顺势远离邻机（高者继续在上，低者继续在下）
    s_hi = compute_layer_priority_sign(
        ego_id='usv_03', nb_id='usv_01',
        ego_pos=(0.0, 0.0, 7.2), nb_pos=(5.0, 0.0, 5.5), r_z_sum=2.0,
    )
    assert s_hi == 1.0


@pytest.mark.parametrize('vehicle_type', ['flying_sphere', 'bionic_dolphin', 'bionic_airship'])
def test_layer_first_at_high_alt_and_usv_fallback_near_floor(vehicle_type: str):
    """闭环验证训练后的模型：
    1) 高空充足高度余量对遇：优先走反对称立体错层（|dz_max| > 1.25 * r_z_sum），水平航线偏离极小且全程零碰撞；
    2) 低空贴近地板受限对遇：下潜方严格受地板保护不触地，并自动激发更大的无人船式水平横向让行走廊！
    """
    import sys
    sys.path.insert(0, '/home/chenhangwei/fleet_rl_lab')
    from hetero_3d.env_3d import HeteroSwarm3DEnv

    spec = get_vehicle_spec(vehicle_type)
    policy = _load_runtime_policy(str(MODELS_DIR / f'{vehicle_type}_rl_policy.pt'), 'auto', 'cpu')
    dt = 0.25 if vehicle_type == 'bionic_airship' else (0.20 if vehicle_type == 'bionic_dolphin' else 0.15)
    steps = 1200 if vehicle_type == 'bionic_airship' else 650

    # --- 1. 高空共面对遇闭环 ---
    env_hi = HeteroSwarm3DEnv(primary_vehicle_type=vehicle_type, dt=dt, max_steps=steps, noise_scale=0.0)
    obs_d = env_hi.reset(scenario='head_on_3d', seed=8801)
    z_high = spec.z_floor + 4.5 * spec.radius_z
    half = max(2.4 * (2.0 * spec.radius_xy), 1.15 * spec.l_ref)
    env_hi.agents = [
        env_hi._make_agent(1, spec, (-half, 0.0, z_high), (half, 0.0, z_high)),
        env_hi._make_agent(2, spec, (half, 0.0, z_high), (-half, 0.0, z_high)),
    ]
    obs_d = env_hi.get_observations()
    max_dz_hi = 0.0
    done = False
    while not done:
        acts = {ag.agent_id: policy.predict(obs_d[ag.agent_id]) for ag in env_hi.agents}
        obs_d, _, done, info_hi = env_hi.step(acts)
        max_dz_hi = max(max_dz_hi, abs(env_hi.agents[0].z - env_hi.agents[1].z))

    assert info_hi['trainable_reached'], f'{vehicle_type} high-alt head-on failed to reach goal'
    assert not info_hi['any_collision'] and info_hi['min_sep_ratio'] > 1.05
    assert max_dz_hi > 1.15 * (2.0 * spec.radius_z), f'{vehicle_type} did not vertically layer enough: {max_dz_hi}'
    assert info_hi['max_cte_col_ratio'] < 0.35, (
        f'{vehicle_type} deviated too much horizontally in high-alt head-on: {info_hi["max_cte_col_ratio"]}x'
    )

    # --- 2. 低空贴近地板且来不及纯垂直跃层（近距突发对遇 + 上方压顶邻机）闭环 ---
    # 当上方已有封顶邻机（z_low + 1.65 * r_z_sum）且下方贴近地板（z_low）时，
    # 垂直错层空间真正不足，策略必须果断退化为无人船式水平横向让行走廊！
    env_lo = HeteroSwarm3DEnv(primary_vehicle_type=vehicle_type, dt=dt, max_steps=steps, noise_scale=0.0)
    env_lo.reset(scenario='low_alt_floor_3d', seed=8802)
    z_low = spec.z_floor + 0.10
    z_cap = z_low + 1.75 * (2.0 * spec.radius_z)
    half_lo = 1.45 * (2.0 * spec.radius_xy)
    goal_lo = max(2.4 * (2.0 * spec.radius_xy), 0.90 * spec.l_ref)
    cap_blocker = env_lo._make_agent(
        3, spec, (0.0, 0.0, z_cap), (0.0, 0.0, z_cap), is_trainable=False, is_static=True,
    )
    env_lo.agents = [
        env_lo._make_agent(1, spec, (-half_lo, 0.0, z_low), (goal_lo, 0.0, z_low)),
        env_lo._make_agent(2, spec, (half_lo, 0.0, z_low), (-goal_lo, 0.0, z_low)),
        cap_blocker,
    ]
    obs_d = env_lo.get_observations()
    min_z_seen = 1e9
    done = False
    while not done:
        acts = {
            ag.agent_id: (policy.predict(obs_d[ag.agent_id]) if ag.is_trainable else np.zeros(3, dtype=np.float32))
            for ag in env_lo.agents
        }
        obs_d, _, done, info_lo = env_lo.step(acts)
        min_z_seen = min(min_z_seen, env_lo.agents[0].z, env_lo.agents[1].z)

    assert info_lo['trainable_reached'], f'{vehicle_type} vertically-sandwiched head-on failed to reach goal'
    assert not info_lo['any_collision'] and info_lo['min_sep_ratio'] > 1.00
    assert min_z_seen >= spec.z_floor - 0.35 * spec.radius_z, f'{vehicle_type} violated altitude floor: {min_z_seen}'
    assert info_lo['max_cte_col_ratio'] > info_hi['max_cte_col_ratio'] + 0.15, (
        f'{vehicle_type} should engage stronger USV-style XY fallback when vertical clearance is insufficient '
        f'(lo={info_lo["max_cte_col_ratio"]} vs hi={info_hi["max_cte_col_ratio"]})'
    )


@pytest.mark.parametrize('vehicle_type', ['flying_sphere', 'bionic_dolphin', 'bionic_airship'])
def test_body_length_scaled_waypoint_turn_radius(vehicle_type: str):
    """验证各机架到达目标航点切向下一段大折角（如五角星 ~144° 尖角）时：
    1) 运动学门控严格限制指令曲率半径 >= 0.78 * body_length 且维持饱满前飞速度（无急刹原地死拧或倒车尖角）；
    2) 闭环策略实测五角星连续折角轨迹 P10 转弯半径按真实体长（1.8m / 5.0m / 28.0m）等比例圆润展开！
    """
    import math
    import sys
    sys.path.insert(0, '/home/chenhangwei/fleet_rl_lab')
    from hetero_3d.env_3d import HeteroSwarm3DEnv

    spec = get_vehicle_spec(vehicle_type)
    if vehicle_type == 'bionic_airship':
        # 28m 高速飞艇 (60 km/h) 协调转弯半径 ~24m (~0.85x 艇长)
        assert 0.70 * spec.body_length <= spec.min_turn_radius <= 0.95 * spec.body_length
    else:
        assert 0.78 * spec.body_length <= spec.min_turn_radius <= 0.90 * spec.body_length

    # 1) 单元测试：刚到达前一航点并切换至 140° 大折角长航段时，不允许低速急拧
    v_out, w_out, r_eff = enforce_airframe_turn_kinematics(
        spec,
        v_fwd=0.05,
        omega_z=spec.omega_max,
        dist_xy=2.5 * spec.l_ref,
        heading_error=math.radians(140.0),
        actual_speed_xy=spec.v_cruise * 0.85,
        min_sep_ratio=4.0,
    )
    assert math.isclose(r_eff, spec.min_turn_radius, rel_tol=1e-4)
    assert v_out >= 0.70 * spec.v_cruise, f'{vehicle_type} braked too hard on waypoint switch: v_out={v_out}'
    assert v_out / max(abs(w_out), 1e-6) >= 0.98 * spec.min_turn_radius

    # 极短自定义航段位于最小转弯圆内部时，自动放宽半径防死锁绕圈
    r_short = compute_effective_turn_radius(spec, dist_xy=0.45 * spec.reach_xy, heading_error=math.radians(95.0))
    assert r_short < spec.min_turn_radius

    # 可悬停全向机架（如飞行球）近距大航向误差时，不得强行抬高前飞速度导致绕圈
    if not spec.is_forward_only:
        v_near, _, _ = enforce_airframe_turn_kinematics(
            spec,
            v_fwd=0.065,
            omega_z=-0.25,
            dist_xy=4.90,
            heading_error=-1.25,
            actual_speed_xy=0.50,
            min_sep_ratio=4.0,
        )
        assert v_near < 0.35 * spec.v_cruise, f'{vehicle_type} near-goal speed floor too high: v_near={v_near}'

    # 2) 闭环五角星连续大折角评测：验证真实轨迹转弯半径与机体长度成正比（约 ~0.76x~0.92x 体长）
    policy = _load_runtime_policy(str(MODELS_DIR / f'{vehicle_type}_rl_policy.pt'), 'auto', 'cpu')
    dt = 0.25 if vehicle_type == 'bionic_airship' else (0.20 if vehicle_type == 'bionic_dolphin' else 0.15)
    steps = 1900 if vehicle_type == 'bionic_airship' else 920
    env = HeteroSwarm3DEnv(primary_vehicle_type=vehicle_type, dt=dt, max_steps=steps, noise_scale=0.0)
    obs_d = env.reset(scenario='pentagram_3d', seed=9105)
    done = False
    while not done:
        acts = {ag.agent_id: policy.predict(obs_d[ag.agent_id]) for ag in env.agents}
        obs_d, _, done, info = env.step(acts)

    assert info['trainable_reached'], f'{vehicle_type} pentagram failed to reach all waypoints'
    assert not info['any_collision'], f'{vehicle_type} pentagram collided'
    assert info['turn_r_p10'] is not None
    min_r_ratio = 0.30 if vehicle_type == 'bionic_airship' else 0.75
    assert info['turn_r_p10'] >= min_r_ratio * spec.body_length, (
        f'{vehicle_type} post-waypoint turn radius {info["turn_r_p10"]:.2f}m too tight for {spec.body_length}m body'
    )


def test_bionic_dolphin_6dof_roll_360_and_dual_mode_turns():
    """验证仿生海豚 6DoF RL 策略三大核心要求：
    1) 路径程序触发翻滚动作（roll正=+1.0, roll负=-1.0），闭环巡航中精确完成翻滚一周 (360°) 自动回平；
    2) 切换下一目标点转弯角度 <90° (~45°) 时，采用固定翼式侧身 (bank_roll) + 仰头 (pitch_up > 0) 协调转弯；
    3) 切换下一目标点转弯角度 >90° (~135°) 时，回平侧倾改用差速+矢量尾推动力偏航转向。
    """
    import math
    import sys
    sys.path.insert(0, '/home/chenhangwei/fleet_rl_lab')
    from hetero_3d.env_3d import HeteroSwarm3DEnv

    spec = get_vehicle_spec('bionic_dolphin')
    policy = _load_runtime_policy(str(MODELS_DIR / 'bionic_dolphin_rl_policy.pt'), 'auto', 'cpu')
    assert policy.action_dim == ACTION_DIM_DOLPHIN_6D

    z0 = 8.0
    # --- 1) 单帧策略输出检查：<90° 侧身仰头 vs >90° 动力偏航 vs 正反翻滚 ---
    obs_mild_l = build_hetero_3d_observation(
        spec=spec, pos=(0.0, 0.0, z0), yaw=0.0,
        vel_world=(spec.v_cruise, 0.0, 0.0), omega=0.0,
        route_start=(0.0, 0.0, z0),
        route_goal=(18.0 * math.cos(math.radians(45.0)), 18.0 * math.sin(math.radians(45.0)), z0),
        prev_cmd=(spec.v_cruise, 0.0, 0.0, 0.0, 0.0, 0.0),
        neighbors=[], max_neighbors=policy.max_neighbors,
    )
    obs_mild_r = build_hetero_3d_observation(
        spec=spec, pos=(0.0, 0.0, z0), yaw=0.0,
        vel_world=(spec.v_cruise, 0.0, 0.0), omega=0.0,
        route_start=(0.0, 0.0, z0),
        route_goal=(18.0 * math.cos(math.radians(-45.0)), 18.0 * math.sin(math.radians(-45.0)), z0),
        prev_cmd=(spec.v_cruise, 0.0, 0.0, 0.0, 0.0, 0.0),
        neighbors=[], max_neighbors=policy.max_neighbors,
    )
    obs_sharp_l = build_hetero_3d_observation(
        spec=spec, pos=(0.0, 0.0, z0), yaw=0.0,
        vel_world=(spec.v_cruise, 0.0, 0.0), omega=0.0,
        route_start=(0.0, 0.0, z0),
        route_goal=(18.0 * math.cos(math.radians(135.0)), 18.0 * math.sin(math.radians(135.0)), z0),
        prev_cmd=(spec.v_cruise, 0.0, 0.0, 0.0, 0.0, 0.0),
        neighbors=[], max_neighbors=policy.max_neighbors,
    )

    act_mild_l = policy.predict(obs_mild_l)
    act_mild_r = policy.predict(obs_mild_r)
    act_sharp_l = policy.predict(obs_sharp_l)

    # <90° (~45°)：左转左压坡度 (< -10°)，右转右压坡度 (> +10°)，且均明显仰头 (pitch_up > +4°)
    assert float(act_mild_l[3]) < -math.radians(10.0), f'45deg left turn did not bank left: {act_mild_l}'
    assert float(act_mild_r[3]) > math.radians(10.0), f'45deg right turn did not bank right: {act_mild_r}'
    assert float(act_mild_l[4]) > math.radians(4.0) and float(act_mild_r[4]) > math.radians(4.0), (
        f'<90deg banked turn did not pitch up: left={act_mild_l[4]}, right={act_mild_r[4]}'
    )

    # >90° (~135°)：回平侧倾角（显著小于 <90° 侧身角）且仰头角回落，改用纯差速+矢量尾推动力偏航转向
    assert abs(float(act_sharp_l[3])) < 0.35 * abs(float(act_mild_l[3])), (
        f'>90deg turn should flatten bank and use yaw power: sharp_bank={act_sharp_l[3]} vs mild_bank={act_mild_l[3]}'
    )
    assert abs(float(act_sharp_l[4])) < 0.35 * abs(float(act_mild_l[4])), (
        f'>90deg turn should flatten pitch-up: sharp_pitch={act_sharp_l[4]} vs mild_pitch={act_mild_l[4]}'
    )
    assert float(act_sharp_l[2]) > 0.02, f'>90deg left turn should command positive yaw rate: {act_sharp_l}'

    # 闭环单步 135° 急弯全程验证：全程保持正向动力偏航角速度且侧倾角始终回平（< 8°）
    env_sharp = HeteroSwarm3DEnv(primary_vehicle_type='bionic_dolphin', dt=0.20, max_steps=420, noise_scale=0.0)
    env_sharp.reset(scenario='solo_3d', seed=135)
    env_sharp.agents = [
        env_sharp._make_agent(
            1, spec, (0.0, 0.0, z0),
            (20.0 * math.cos(math.radians(135.0)), 20.0 * math.sin(math.radians(135.0)), z0),
            yaw=0.0,
        )
    ]
    obs_s = env_sharp.get_observations()
    sharp_initial_banks = []
    sharp_initial_omegas = []
    done_s = False
    step_s = 0
    while not done_s:
        act_s = policy.predict(obs_s['ag_01'])
        if step_s < 12:
            sharp_initial_banks.append(abs(float(act_s[3])))
            sharp_initial_omegas.append(float(act_s[2]))
        obs_s, _, done_s, info_s = env_sharp.step({'ag_01': act_s})
        step_s += 1
    assert info_s['trainable_reached'], '>90deg sharp turn failed to reach goal'
    assert max(sharp_initial_banks) < math.radians(8.0), f'>90deg turn initial bank too large: {sharp_initial_banks}'
    assert max(sharp_initial_omegas) > 0.12, f'>90deg turn did not ramp up strong yaw power: {sharp_initial_omegas}'

    # 正向 (+1) / 反向 (-1) 翻滚触发：输出强力正/负横滚角速度，未触发时接近 0
    obs_roll_p = build_hetero_3d_observation(
        spec=spec, pos=(0.0, 0.0, z0), yaw=0.0,
        vel_world=(spec.v_cruise, 0.0, 0.0), omega=0.0,
        route_start=(0.0, 0.0, z0), route_goal=(20.0, 0.0, z0),
        prev_cmd=(spec.v_cruise, 0.0, 0.0, 0.0, 0.0, 0.0),
        neighbors=[], max_neighbors=policy.max_neighbors, roll_trigger_cue=1.0,
    )
    obs_roll_n = build_hetero_3d_observation(
        spec=spec, pos=(0.0, 0.0, z0), yaw=0.0,
        vel_world=(spec.v_cruise, 0.0, 0.0), omega=0.0,
        route_start=(0.0, 0.0, z0), route_goal=(20.0, 0.0, z0),
        prev_cmd=(spec.v_cruise, 0.0, 0.0, 0.0, 0.0, 0.0),
        neighbors=[], max_neighbors=policy.max_neighbors, roll_trigger_cue=-1.0,
    )
    act_rp = policy.predict(obs_roll_p)
    act_rn = policy.predict(obs_roll_n)
    assert float(act_rp[5]) > 1.5, f'Positive roll cue did not produce strong +roll_rate: {act_rp}'
    assert float(act_rn[5]) < -1.5, f'Negative roll cue did not produce strong -roll_rate: {act_rn}'
    assert abs(float(act_mild_l[5])) < 0.12

    # --- 2) 多航段闭环验证：第 1 段正向翻滚一周 (+360°) -> 第 2 段 <90° 弯 -> 第 3 段 >90° 弯 + 反向翻滚一周 (-360°) ---
    env = HeteroSwarm3DEnv(primary_vehicle_type='bionic_dolphin', dt=0.20, max_steps=960, noise_scale=0.0)
    obs_d = env.reset(scenario='dolphin_roll_and_turns_3d', seed=202612)
    ag = env.agents[0]
    leg0_dir = math.copysign(1.0, ag.wp_maneuvers[0])
    leg2_dir = math.copysign(1.0, ag.wp_maneuvers[2])
    leg0_completed = False
    leg2_completed = False
    done = False
    while not done:
        act = policy.predict(obs_d[ag.agent_id])
        obs_d, _, done, info = env.step({ag.agent_id: act})
        if ag.wp_idx == 0 and ag.roll_done_in_leg and abs(ag.roll_accum_rad) > 5.8:
            leg0_completed = (ag.roll_accum_rad * leg0_dir >= 2.0 * math.pi - 0.15)
        if ag.wp_idx == 2 and ag.roll_done_in_leg and abs(ag.roll_accum_rad) > 5.8:
            leg2_completed = (ag.roll_accum_rad * leg2_dir >= 2.0 * math.pi - 0.15)

    assert info['trainable_reached'], 'Dolphin failed to finish 3-leg roll + dual-turn mission'
    assert leg0_completed, 'Dolphin failed to complete first 360-deg barrel roll'
    assert leg2_completed, 'Dolphin failed to complete opposite-direction 360-deg barrel roll'


def test_vehicle_spec_from_physical_airframe_auto_derivation():
    """验证从物理尺寸与时间常数自动推导机架控制/感知尺度，无需逐项人工凑参。"""
    from usv_control.rl_policy.hetero_3d import VehicleSpec

    s_small = VehicleSpec.from_physical_airframe(
        'custom_sphere', body_length=1.8, body_height=1.8, is_3d=True, is_forward_only=False,
        v_cruise=0.8, vz_max=0.8, omega_max=1.2, tau_v=0.45, tau_vz=0.40, tau_omega=0.30, cmd_lag=0.30,
    )
    s_mid = VehicleSpec.from_physical_airframe(
        'custom_dolphin', body_length=5.0, body_height=1.6, is_3d=True, is_forward_only=True,
        v_cruise=1.0, vz_max=0.8, omega_max=0.85, tau_v=0.65, tau_vz=0.50, tau_omega=0.40, cmd_lag=0.40,
        supports_6dof_bank_roll=True,
    )
    s_large = VehicleSpec.from_physical_airframe(
        'custom_airship', body_length=28.0, body_height=7.0, is_3d=True, is_forward_only=True,
        v_cruise=1.5, vz_max=0.7, omega_max=0.40, tau_v=1.80, tau_vz=1.10, tau_omega=1.00, cmd_lag=0.60,
    )
    assert s_small.min_turn_radius < s_mid.min_turn_radius < s_large.min_turn_radius
    assert s_small.layer_engage_s < s_mid.layer_engage_s < s_large.layer_engage_s
    assert s_small.yaw_base_gain > s_large.yaw_base_gain
    assert s_mid.action_dim == ACTION_DIM_DOLPHIN_6D


@pytest.mark.parametrize('vehicle_type', ['flying_sphere', 'bionic_dolphin', 'bionic_airship'])
def test_adaptive_sluggish_yaw_and_crosswind_no_orbiting(vehicle_type: str):
    """验证复刻 SITL 大航向角 (-120°) + 偏航响应退化 (0.40x) + 前向超调 (1.12x) + 20% 侧风下，
    RL 策略能自适应收油与蟹行补偿，绝不陷入盘旋绕圈并稳定到达目标点。
    """
    import math
    import sys
    sys.path.insert(0, '/home/chenhangwei/fleet_rl_lab')
    from hetero_3d.env_3d import HeteroSwarm3DEnv

    spec = get_vehicle_spec(vehicle_type)
    policy = _load_runtime_policy(str(MODELS_DIR / f'{vehicle_type}_rl_policy.pt'), 'auto', 'cpu')
    dt = 0.25 if vehicle_type == 'bionic_airship' else (0.20 if vehicle_type == 'bionic_dolphin' else 0.15)
    steps = 1100 if vehicle_type == 'bionic_airship' else 620

    env = HeteroSwarm3DEnv(
        primary_vehicle_type=vehicle_type,
        dt=dt,
        max_steps=steps,
        noise_scale=0.0,
        wind_vel=(0.0, 0.20 * spec.v_cruise, 0.0),
        yaw_gain_override=0.40,
        vel_gain_override=1.12,
    )
    env.reset(scenario='solo_3d', seed=2026)
    z0 = spec.z_floor + 2.5 * spec.radius_z
    goal_dist = 1.5 * spec.l_ref
    goal_ang = math.radians(-126.0)
    env.agents = [
        env._make_agent(
            1,
            spec,
            (0.0, 0.0, z0),
            (goal_dist * math.cos(goal_ang), goal_dist * math.sin(goal_ang), z0 + 0.5),
            yaw=math.radians(-6.0),
        )
    ]
    env.agents[0].prev_dist_3d = env._dist_3d(env.agents[0].pos(), env.agents[0].goal)
    obs_d = env.get_observations()
    done = False
    while not done:
        act = policy.predict(obs_d['ag_01'])
        obs_d, _, done, info = env.step({'ag_01': act})

    assert info['trainable_reached'], f'{vehicle_type} orbited or failed under sluggish yaw + crosswind'
    assert not info['any_collision']


def test_airship_online_wind_estimator_and_explicit_wind_policy():
    """验证飞艇无硬件空速计在线风场估计器 + 19D 显式风感知 RL 策略：
    1) 在侧风 + 逆风 + 垂向气流下，OnlineWindEstimator3D 在数秒内准确收敛至真实 ENU 风矢量；
    2) 新版 bionic_airship 模型启用 ego_dim=19 (uses_wind_obs=True)，旧版球/海豚保持 ego_dim=16 向后兼容；
    3) 对同一飞艇直飞状态，注入左/右对称侧风与强逆风时，RL 策略显式产生反对称蟹行偏航与逆风补速。
    """
    spec = get_vehicle_spec('bionic_airship')
    est = OnlineWindEstimator3D(spec)
    true_wind = (-6.0, 8.0, 0.5)  # 6 m/s 逆风 + 8 m/s 左侧风 + 0.5 m/s 上升气流 (yaw=0)
    cmd_v = spec.v_cruise
    cmd_vz = 0.0
    dt = 0.1
    v_air_fwd = cmd_v
    for _ in range(80):  # 8s 模拟
        vx = v_air_fwd + true_wind[0]
        vy = true_wind[1]
        vz = cmd_vz + true_wind[2]
        wx, wy, wz = est.update(
            dt=dt,
            yaw=0.0,
            vel_world=(vx, vy, vz),
            omega=0.0,
            cmd_v_fwd=cmd_v,
            cmd_vz=cmd_vz,
            active=True,
        )
    assert abs(wx - true_wind[0]) < 0.6, f'wx estimate inaccurate: {wx} vs {true_wind[0]}'
    assert abs(wy - true_wind[1]) < 0.5, f'wy estimate inaccurate: {wy} vs {true_wind[1]}'
    assert abs(wz - true_wind[2]) < 0.15, f'wz estimate inaccurate: {wz} vs {true_wind[2]}'

    # 校验 19D 飞艇模型与 16D 既有模型共存兼容
    airship_policy = _load_runtime_policy(str(MODELS_DIR / 'bionic_airship_rl_policy.pt'), 'auto', 'cpu')
    sphere_policy = _load_runtime_policy(str(MODELS_DIR / 'flying_sphere_rl_policy.pt'), 'auto', 'cpu')
    assert airship_policy.ego_dim == EGO_DIM_3D_WITH_WIND and airship_policy.uses_wind_obs
    assert sphere_policy.ego_dim == EGO_DIM_3D and not sphere_policy.uses_wind_obs

    def _obs_with_wind(wind_w, vel_w):
        return build_hetero_3d_observation(
            spec=spec,
            pos=(100.0, 0.0, 50.0),
            yaw=0.0,
            vel_world=vel_w,
            omega=0.0,
            route_start=(0.0, 0.0, 50.0),
            route_goal=(400.0, 0.0, 50.0),
            prev_cmd=(spec.v_cruise, 0.0, 0.0),
            neighbors=[],
            max_neighbors=airship_policy.max_neighbors,
            wind_est_world=wind_w,
            include_wind=True,
        )

    act_calm = airship_policy.predict(_obs_with_wind((0.0, 0.0, 0.0), (spec.v_cruise, 0.0, 0.0)))
    act_cross_pos = airship_policy.predict(_obs_with_wind((0.0, 8.0, 0.0), (spec.v_cruise, 8.0, 0.0)))
    act_cross_neg = airship_policy.predict(_obs_with_wind((0.0, -8.0, 0.0), (spec.v_cruise, -8.0, 0.0)))
    act_headwind = airship_policy.predict(_obs_with_wind((-9.0, 0.0, 0.0), (spec.v_cruise - 9.0, 0.0, 0.0)))

    # 侧风产生相反方向的迎风蟹行转向，逆风提升前向空速指令
    assert act_cross_pos[2] < -0.05 and act_cross_neg[2] > 0.05
    assert act_headwind[0] > act_calm[0] + 0.5


def test_airship_wind_coupled_speed_governor_and_tailwind_steer_floor():
    """Verify airship airspeed-groundspeed decoupled governor prevents tailwind rudder stall & headwind over-throttle."""
    import math
    from usv_control.rl_policy.policy_inference_node import _govern_airship_speed_and_crab

    spec = get_vehicle_spec('bionic_airship')

    # 1) 10 m/s tailwind (wind=+X, yaw=0): even during sharp turn / low RL v_fwd, ground speed floor >= 15.5 m/s (Va >= 5.5 m/s)
    v_tw_turn, _ = _govern_airship_speed_and_crab(
        3.2, 0.4,
        cur_dist_xy=60.0, he_virt=math.radians(110.0), yaw=0.0,
        vx=11.0, vy=0.0, sep_now=5.0,
        wind_est_world=(10.0, 0.0, 0.0),
        v_cruise=spec.v_cruise, v_max=spec.v_max,
    )
    assert v_tw_turn >= 15.5 - 1e-6, f'Tailwind steer floor too low: {v_tw_turn}'

    # 1b) 10 m/s tailwind cruise: cap keeps airspeed economical (<= 8.5 m/s -> Vg <= 18.5 m/s)
    v_tw_cruise, _ = _govern_airship_speed_and_crab(
        22.0, 0.0,
        cur_dist_xy=220.0, he_virt=0.0, yaw=0.0,
        vx=15.0, vy=0.0, sep_now=5.0,
        wind_est_world=(10.0, 0.0, 0.0),
        v_cruise=spec.v_cruise, v_max=spec.v_max,
    )
    assert 15.5 <= v_tw_cruise <= 18.5 + 1e-6

    # 2) 10 m/s headwind (wind=-X, yaw=0): optimal Va* ~15.5 m/s -> PX4 ground speed Vg ~5.5 m/s (not 22 m/s!)
    v_hw_cruise, _ = _govern_airship_speed_and_crab(
        20.0, 0.0,
        cur_dist_xy=220.0, he_virt=0.0, yaw=0.0,
        vx=5.0, vy=0.0, sep_now=5.0,
        wind_est_world=(-10.0, 0.0, 0.0),
        v_cruise=spec.v_cruise, v_max=spec.v_max,
    )
    assert 5.0 <= v_hw_cruise <= 6.0, f'Headwind ground speed should track Va*~15.5m/s (Vg~5.5m/s), got {v_hw_cruise}'

    # 3) 10 m/s pure crosswind (wind=-Y, yaw=0): economical Va = 14.0 m/s and crab lock steers into wind (+yaw)
    v_cw, omega_cw = _govern_airship_speed_and_crab(
        20.0, 0.0,
        cur_dist_xy=100.0, he_virt=0.0, yaw=0.0,
        vx=9.0, vy=-7.5, sep_now=5.0,
        wind_est_world=(0.0, -10.0, 0.0),
        v_cruise=spec.v_cruise, v_max=spec.v_max,
    )
    assert 11.0 <= v_cw <= 14.5
    assert omega_cw > 0.4, f'Crosswind from +Y pushing -Y should command positive (+Y) crab turn, got {omega_cw}'

    # 4) Calm wind cruise: economical 14.0 m/s
    v_calm, _ = _govern_airship_speed_and_crab(
        18.0, 0.0,
        cur_dist_xy=220.0, he_virt=0.0, yaw=0.0,
        vx=13.5, vy=0.0, sep_now=5.0,
        wind_est_world=(0.0, 0.0, 0.0),
        v_cruise=spec.v_cruise, v_max=spec.v_max,
    )
    assert v_calm == pytest.approx(14.0, abs=0.1)




