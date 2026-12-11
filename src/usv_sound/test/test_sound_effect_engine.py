#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Focused unit tests for the upgraded spatio-temporal swarm sound engine."""

import json
import struct

from usv_sound.sound_effect_engine import (
    PRIORITY_CUE,
    PRIORITY_MANEUVER,
    PRIORITY_SAFETY,
    SoundEffectEngine,
    VehicleAudioState,
    compute_sync_trigger_delay,
    parse_sound_command,
    scale_pcm16,
    synthesize_pcm16,
)


def test_parse_legacy_pipe_and_json_sound_commands():
    now = 100.0

    start = parse_sound_command('sound_start', now)
    assert start is not None and start.mode == 'ambient_random'

    stop = parse_sound_command('sound_stop', now)
    assert stop is not None and stop.mode == 'stop'

    vol = parse_sound_command('sound_volume|0.45', now)
    assert vol is not None and vol.mode == 'volume_only' and abs(vol.volume - 0.45) < 1e-6

    once = parse_sound_command('sound_play|gaga102', now)
    assert once is not None and once.mode == 'play_once' and once.sound_type == 'gaga102'

    js = parse_sound_command(
        json.dumps({
            'target': 'sound',
            'mode': 'spatial_wave',
            'sound_type': 'synth_chord',
            'origin': [0, 0, 2],
            'wave_speed': 5.0,
            'volume': 0.7,
            'start_time': 102.0,
        }),
        now,
    )
    assert js is not None
    assert js.mode == 'spatial_wave'
    assert js.origin == (0.0, 0.0, 2.0)
    assert abs(js.volume - 0.7) < 1e-6


def test_priority_stack_safety_restore_and_maneuver_pop():
    engine = SoundEffectEngine(default_volume=0.8)
    t0 = 50.0

    # 1. 初始静音时触发低电压告警 -> 安全层接管 -> 退出低电压后必须恢复为静音（修复旧版永不停播 bug）
    assert not engine.is_active()
    engine.set_low_battery(True, t0)
    assert engine.is_active()
    assert engine.active_spec().priority == PRIORITY_SAFETY
    engine.set_low_battery(False, t0 + 5.0)
    assert not engine.is_active()

    # 2. 正常开启和弦齐鸣 -> 翻滚机动临时插入 -> 播完弹出自动恢复和弦齐鸣
    chorus = parse_sound_command('sound_chorus', t0 + 10.0)
    engine.apply_spec(chorus)
    assert engine.active_spec().priority == PRIORITY_CUE
    assert engine.active_spec().mode == 'chorus'

    engine.trigger_maneuver_sound('roll', t0 + 12.0)
    assert engine.active_spec().priority == PRIORITY_MANEUVER
    assert engine.active_spec().sound_type == 'synth_dolphin'

    engine.complete_layer(PRIORITY_MANEUVER)
    assert engine.active_spec().mode == 'chorus'

    # 3. 仅调音量不中断当前声场
    vol_spec = parse_sound_command('sound_volume|0.3', t0 + 15.0)
    engine.apply_spec(vol_spec)
    assert abs(engine.volume - 0.3) < 1e-6
    assert engine.active_spec().mode == 'chorus'


def test_3d_spatial_and_domino_sync_delays():
    t0 = 100.0
    spatial = parse_sound_command(
        json.dumps({
            'mode': 'spatial_wave',
            'origin': [0, 0, 0],
            'wave_speed': 5.0,
            'period_s': 10.0,
            'start_time': t0,
        }),
        t0,
    )
    d_near = compute_sync_trigger_delay(spatial, t0, VehicleAudioState(x=0.0, y=0.0, z=0.0))
    d_far = compute_sync_trigger_delay(spatial, t0, VehicleAudioState(x=3.0, y=4.0, z=0.0))
    assert abs(d_near - 0.0) < 1e-6
    assert abs(d_far - 1.0) < 1e-6

    domino = parse_sound_command(
        json.dumps({'mode': 'domino_wave', 'domino_step_s': 0.5, 'period_s': 6.0, 'start_time': t0}),
        t0,
    )
    assert abs(compute_sync_trigger_delay(domino, t0, VehicleAudioState(agent_index=0)) - 0.0) < 1e-6
    assert abs(compute_sync_trigger_delay(domino, t0, VehicleAudioState(agent_index=3)) - 1.5) < 1e-6


def test_pcm_volume_scaling_and_harmonic_synthesizer():
    raw = struct.pack('<4h', 10000, -10000, 20000, -20000)
    half = scale_pcm16(raw, 0.5)
    assert struct.unpack('<4h', half) == (5000, -5000, 10000, -10000)
    assert scale_pcm16(raw, 0.0) == b'\x00' * 8

    # 不同 agent_index 生成不同声部频率的合成波形
    c0 = synthesize_pcm16('synth_chord', agent_index=0, sample_rate=8000, volume=0.8)
    c2 = synthesize_pcm16('synth_chord', agent_index=2, sample_rate=8000, volume=0.8)
    dol = synthesize_pcm16('synth_dolphin', agent_index=1, sample_rate=8000, volume=0.8)
    assert len(c0) > 1000 and c0 != c2
    assert len(dol) > 1000
