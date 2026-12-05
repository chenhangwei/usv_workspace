#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Unit tests for the Phase 1 spatio-temporal LED light engine."""

import json

from usv_led.led_effect_engine import (
    LedEffectEngine,
    PRIORITY_CUE,
    PRIORITY_MANEUVER,
    PRIORITY_SAFETY,
    VehicleMotionState,
    parse_led_command,
)


def test_parse_legacy_and_choreographer_and_json_commands():
    now = 100.0

    legacy = parse_led_command('color_select|10,20,30', now)
    assert legacy is not None
    assert legacy.effect == 'solid'
    assert legacy.color == (10, 20, 30)

    choreo_rainbow = parse_led_command('rainbow', now)
    assert choreo_rainbow is not None
    assert choreo_rainbow.effect == 'gradient_flow'
    assert choreo_rainbow.palette == 'rainbow'

    choreo_breath = parse_led_command('breath_blue', now)
    assert choreo_breath is not None
    assert choreo_breath.effect == 'breath'
    assert choreo_breath.color == (0, 0, 255)

    xml_num = parse_led_command('1', now)
    assert xml_num is not None
    assert xml_num.effect == 'gradient_flow'

    noop = parse_led_command('0', now)
    assert noop is None

    js = parse_led_command(
        json.dumps({
            'effect': 'ripple_3d',
            'palette': 'aurora',
            'origin': [1.0, 2.0, 3.0],
            'start_time': 95.0,
            'wave_speed': 5.0,
        }),
        now,
    )
    assert js is not None
    assert js.effect == 'ripple_3d'
    assert js.origin == (1.0, 2.0, 3.0)
    assert js.start_time == 95.0


def test_pixel_count_adaptation_and_degradation():
    now = 10.0
    spec = parse_led_command(
        json.dumps({
            'effect': 'comet',
            'color': [255, 255, 255],
            'secondary_color': [0, 0, 60],
            'start_time': 10.0,
            'period_s': 2.0,
        }),
        now,
    )
    assert spec is not None

    # 多像素载具（如 12 段可寻址海豚灯带）：产生差异化逐段流光
    multi = LedEffectEngine(pixel_count=12)
    multi.set_effect(spec, now)
    pixels_multi, _, mode_multi = multi.render(now + 0.5)
    assert mode_multi == 'comet'
    assert len(pixels_multi) == 12
    assert len(set(pixels_multi)) > 1

    # 单像素载具（整条同色）：优雅降级为 1 组平滑亮度值
    single = LedEffectEngine(pixel_count=1)
    single.set_effect(spec, now)
    pixels_single, summary_single, mode_single = single.render(now + 0.5)
    assert mode_single == 'comet'
    assert len(pixels_single) == 1
    assert pixels_single[0] == summary_single


def test_priority_stack_safety_and_maneuver_auto_restore():
    engine = LedEffectEngine(pixel_count=4)
    t0 = 100.0

    # 1. 常规演出灯效 (CUE)
    cue = parse_led_command('aurora', t0)
    assert cue is not None
    assert cue.priority == PRIORITY_CUE
    engine.set_effect(cue, t0)
    _, _, mode = engine.render(t0 + 0.1)
    assert mode == 'gradient_flow'

    # 2. 海豚翻滚联动 (MANEUVER) 临时接管，到期自动恢复
    engine.trigger_maneuver_fx('roll', t0 + 1.0, duration_s=2.0)
    assert engine.active_spec(t0 + 1.5).priority == PRIORITY_MANEUVER
    _, _, mode_roll = engine.render(t0 + 1.5)
    assert mode_roll == 'comet'

    # 到期后自动回到 gradient_flow
    _, _, mode_after_roll = engine.render(t0 + 3.2)
    assert mode_after_roll == 'gradient_flow'

    # 3. 低电压安全层 (SAFETY) 最高优先级，退出后恢复原演出灯效
    engine.set_low_battery(True, t0 + 4.0)
    assert engine.active_spec(t0 + 4.2).priority == PRIORITY_SAFETY
    _, rgb_low, mode_low = engine.render(t0 + 4.3)
    assert mode_low == 'low_battery_breath'
    assert rgb_low[1] == 0 and rgb_low[2] == 0

    engine.set_low_battery(False, t0 + 5.0)
    _, _, mode_restored = engine.render(t0 + 5.1)
    assert mode_restored == 'gradient_flow'


def test_3d_spatial_fields_respond_to_position_and_altitude():
    engine = LedEffectEngine(pixel_count=1)
    t0 = 50.0
    spec = parse_led_command(
        json.dumps({'effect': 'aurora_altitude', 'palette': 'aurora', 'start_time': t0}),
        t0,
    )
    assert spec is not None
    engine.set_effect(spec, t0)

    _, rgb_surface, _ = engine.render(t0 + 1.0, VehicleMotionState(x=0.0, y=0.0, z=0.0))
    _, rgb_airship, _ = engine.render(t0 + 1.0, VehicleMotionState(x=0.0, y=0.0, z=15.0))
    assert rgb_surface != rgb_airship

    # 3D 涟漪在不同距离相位不同
    ripple = parse_led_command(
        json.dumps({
            'effect': 'ripple_3d',
            'palette': 'rainbow',
            'origin': [0.0, 0.0, 0.0],
            'wavelength': 10.0,
            'wave_speed': 2.0,
            'start_time': t0,
        }),
        t0,
    )
    assert ripple is not None
    engine.set_effect(ripple, t0)
    _, rgb_near, _ = engine.render(t0 + 0.5, VehicleMotionState(x=0.0, y=0.0, z=0.0))
    _, rgb_far, _ = engine.render(t0 + 0.5, VehicleMotionState(x=0.0, y=0.0, z=5.0))
    assert rgb_near != rgb_far
