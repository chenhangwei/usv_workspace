import importlib.util
from pathlib import Path

import pytest
from launch import LaunchContext


path = Path(__file__).parents[1] / 'launch' / 'usv_sitl_agent_launch.py'
spec = importlib.util.spec_from_file_location('usv_sitl_agent_launch', path)
module = importlib.util.module_from_spec(spec)
spec.loader.exec_module(module)


@pytest.mark.parametrize('nav_mode,expected_rl_enabled', [
    ('rl', 'true'),
    ('position', 'false'),
])
def test_vector_sphere_launch_supports_rl_and_position(monkeypatch, nav_mode, expected_rl_enabled):
    context = LaunchContext()
    context.launch_configurations.update({
        'namespace': 'usv_05', 'instance_id': '__auto__', 'instance': '__auto__',
        'vehicle_type': 'vector_sphere', 'nav_mode': nav_mode,
        'rl_model': '__auto__', 'rl_policy_model': '__auto__',
        'rl_policy_device': 'cpu', 'rl_publish_rate': '10',
        'rl_cruise_speed': '__auto__', 'rl_encounter_type': 'auto',
        'px4_dir': '/tmp/px4', 'xrce_agent_bin': '/tmp/agent', 'agent_port': '8888',
        'start_agent': 'false', 'headless': 'true', 'gui': '__auto__',
        'standalone_world': 'false', 'gz_world': 'default',
        'spawn_x': '__auto__', 'spawn_y': '__auto__', 'spawn_z': '__auto__',
        'x': '__auto__', 'y': '__auto__', 'z': '__auto__', 'yaw': '__auto__',
        'spawn_yaw': '0', 'platform_mode': '__auto__', 'use_setpoint_6dof': '__auto__',
        'reach_xy_threshold': '__auto__', 'reach_z_threshold': '__auto__',
        'enable_log_collector': 'false', 'domain_id': '99',
    })
    monkeypatch.setattr(module.FindPackageShare, 'perform', lambda self, context: '/tmp/control')
    commands = []
    original = module.ExecuteProcess

    def capture(*args, **kwargs):
        commands.append(kwargs['cmd'])
        return original(*args, **kwargs)

    monkeypatch.setattr(module, 'ExecuteProcess', capture)
    module._setup_agent(context)
    assert 'PX4_SYS_AUTOSTART=4026' in commands[0][-1]
    assert 'PX4_SIM_MODEL=vector_sphere' in commands[0][-1]
    assert 'vehicle_type:=vector_sphere' in commands[1]
    assert f'nav_mode:={nav_mode}' in commands[1]
    assert f'rl_policy_enabled:={expected_rl_enabled}' in commands[1]

