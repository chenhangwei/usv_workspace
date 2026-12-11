#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
集群时空声场引擎 (Spatio-Temporal Swarm Sound Engine)

核心特性：
1. 四层优先级栈：SAFETY(100) > MANEUVER(80) > CUE(50) > AMBIENT(10)
   - 低电压告警最高优先级接管，退出低电压后严格恢复原有状态（若原为静音则自动停止）。
   - 翻滚机动等特技音效临时触发，结束后自动回到下层声场。
2. 全局时钟时空声场：
   - ambient_random: 自然随机循环（使用配置参数 min/max_play_interval 与 min/max_play_count）
   - play_once: 指定音色单次播报
   - chorus: 基于 Chrony 全局同步时间戳的集群和弦齐鸣（不同载具按 agent_index 分工声部）
   - domino_wave: 按载具序号依次发声的多米诺声浪接力
   - spatial_wave: 按载具 3D 坐标到源点的物理距离延迟 (dist / wave_speed) 触发的 3D 立体声浪
3. 软件音量缩放与内置 PCM 合成音色回退：
   - 对 16-bit WAV 数据支持无爆音增益缩放 (volume ∈ [0.0, 1.0])。
   - 当指定合成音色（如 synth_chord / synth_dolphin / synth_ping / synth_alarm）或 WAV 缺失时，
     自动生成柔和包络的 16-bit PCM 波形，确保跨机型与无素材环境均可稳定发声。
4. 全协议兼容：支持旧版 sound_start / sound_stop、简单管道指令与结构化 JSON 协议。
"""

from dataclasses import dataclass
import json
import math
import struct
from typing import Any, Dict, List, Optional, Tuple

# ==================== 优先级常量 ====================
PRIORITY_AMBIENT = 10
PRIORITY_CUE = 50
PRIORITY_MANEUVER = 80
PRIORITY_SAFETY = 100

# 五声音阶和弦频率 (Hz)，按 agent_index 分配不同声部，集群齐鸣天然和谐
PENTATONIC_CHORD_HZ: List[float] = [
    261.63,  # C4
    293.66,  # D4
    329.63,  # E4
    392.00,  # G4
    440.00,  # A4
    523.25,  # C5
    587.33,  # D5
    659.25,  # E5
]


@dataclass
class VehicleAudioState:
    """机载空间与运动状态，用于 3D 空间声浪与声部映射。"""
    x: float = 0.0
    y: float = 0.0
    z: float = 0.0
    speed: float = 0.0
    roll: float = 0.0
    agent_index: int = 0


@dataclass
class SoundSceneSpec:
    """结构化集群声场规格。"""
    mode: str = 'stop'               # stop | ambient_random | play_once | chorus | domino_wave | spatial_wave
    priority: int = PRIORITY_CUE
    sound_type: str = ''             # 指定 WAV 名或内置合成音色 (synth_chord / synth_dolphin / synth_ping / synth_alarm)
    volume: Optional[float] = None   # None 表示保持当前全局音量；[0.0, 1.0] 表示覆盖音量
    start_time: float = 0.0          # 全局同步起始时间戳 (Chrony 秒)
    period_s: float = 6.0            # 周期 (s)，用于 chorus / domino_wave / spatial_wave 循环
    repeat_count: int = 0            # 0 表示持续循环（或 play_once 默认 1 次）；>0 表示播放指定轮次后自动结束
    domino_step_s: float = 0.45      # 多米诺相邻载具延迟 (s)
    origin: Tuple[float, float, float] = (0.0, 0.0, 0.0)  # 3D 空间声浪中心
    wave_speed: float = 6.0          # 3D 空间声浪传播速度 (m/s)
    min_interval_s: float = 2.0      # ambient_random 最小间隔
    max_interval_s: float = 10.0     # ambient_random 最大间隔
    min_count: int = 1               # ambient_random 单轮最少次数
    max_count: int = 3               # ambient_random 单轮最多次数
    source_tag: str = ''


def parse_sound_command(
    raw_cmd: str,
    now: float,
    default_min_interval: float = 2.0,
    default_max_interval: float = 10.0,
    default_min_count: int = 1,
    default_max_count: int = 3,
) -> Optional[SoundSceneSpec]:
    """
    将地面站声音指令解析为统一的 SoundSceneSpec。

    支持：
    1. 结构化 JSON：{"mode": "chorus", "start_time": ..., "volume": 0.8, ...}
    2. 音量控制：sound_volume|0.7 或 {"volume": 0.7}（返回 mode='volume_only'）
    3. 经典指令：sound_start / sound_stop
    4. 快捷管道指令：sound_play|gaga101、sound_chorus、sound_domino、sound_spatial
    """
    if not isinstance(raw_cmd, str):
        return None
    text = raw_cmd.strip()
    if not text:
        return None

    # 1. 结构化 JSON 协议
    if text.startswith('{'):
        try:
            data = json.loads(text)
        except json.JSONDecodeError:
            return None
        if not isinstance(data, dict):
            return None

        vol = None
        if 'volume' in data and data['volume'] is not None:
            try:
                vol = max(0.0, min(1.0, float(data['volume'])))
            except (TypeError, ValueError):
                vol = None

        raw_mode = str(data.get('mode') or data.get('effect') or '').strip().lower()
        if not raw_mode:
            if vol is not None:
                return SoundSceneSpec(mode='volume_only', priority=PRIORITY_CUE, volume=vol, start_time=now, source_tag='volume')
            return None

        origin_raw = data.get('origin', (0.0, 0.0, 0.0))
        origin = (
            float(origin_raw[0]) if len(origin_raw) > 0 else 0.0,
            float(origin_raw[1]) if len(origin_raw) > 1 else 0.0,
            float(origin_raw[2]) if len(origin_raw) > 2 else 0.0,
        )
        return SoundSceneSpec(
            mode=raw_mode,
            priority=int(data.get('priority', PRIORITY_CUE)),
            sound_type=str(data.get('sound_type') or data.get('sound') or '').strip(),
            volume=vol,
            start_time=float(data.get('start_time', now)),
            period_s=max(0.5, float(data.get('period_s', 6.0))),
            repeat_count=max(0, int(data.get('repeat_count', 1 if raw_mode == 'play_once' else 0))),
            domino_step_s=max(0.05, float(data.get('domino_step_s', 0.45))),
            origin=origin,
            wave_speed=max(0.2, float(data.get('wave_speed', 6.0))),
            min_interval_s=max(0.2, float(data.get('min_interval_s', default_min_interval))),
            max_interval_s=max(0.2, float(data.get('max_interval_s', default_max_interval))),
            min_count=max(1, int(data.get('min_count', default_min_count))),
            max_count=max(1, int(data.get('max_count', default_max_count))),
            source_tag=str(data.get('source_tag', 'json_cmd')),
        )

    lower = text.lower()

    # 2. 经典指令
    if lower == 'sound_start':
        return SoundSceneSpec(
            mode='ambient_random',
            priority=PRIORITY_CUE,
            start_time=now,
            min_interval_s=default_min_interval,
            max_interval_s=default_max_interval,
            min_count=default_min_count,
            max_count=default_max_count,
            source_tag='sound_start',
        )

    if lower in ('sound_stop', 'sound_off', 'mute'):
        return SoundSceneSpec(mode='stop', priority=PRIORITY_CUE, start_time=now, source_tag='sound_stop')

    # 3. 快捷管道指令
    if lower.startswith('sound_volume|'):
        try:
            vol = max(0.0, min(1.0, float(text.split('|', 1)[1].strip())))
            return SoundSceneSpec(mode='volume_only', priority=PRIORITY_CUE, volume=vol, start_time=now, source_tag='volume')
        except ValueError:
            return None

    if lower.startswith('sound_play|'):
        stype = text.split('|', 1)[1].strip()
        if not stype:
            return None
        return SoundSceneSpec(
            mode='play_once',
            priority=PRIORITY_CUE,
            sound_type=stype,
            start_time=now,
            repeat_count=1,
            source_tag='sound_play',
        )

    if lower == 'sound_chorus':
        return SoundSceneSpec(
            mode='chorus',
            priority=PRIORITY_CUE,
            sound_type='synth_chord',
            start_time=now,
            period_s=4.5,
            source_tag='sound_chorus',
        )

    if lower == 'sound_domino':
        return SoundSceneSpec(
            mode='domino_wave',
            priority=PRIORITY_CUE,
            sound_type='synth_ping',
            start_time=now,
            period_s=5.0,
            domino_step_s=0.45,
            source_tag='sound_domino',
        )

    if lower == 'sound_spatial':
        return SoundSceneSpec(
            mode='spatial_wave',
            priority=PRIORITY_CUE,
            sound_type='synth_chord',
            start_time=now,
            period_s=6.0,
            wave_speed=6.0,
            source_tag='sound_spatial',
        )

    return None


def compute_sync_trigger_delay(
    spec: SoundSceneSpec,
    now: float,
    vehicle: VehicleAudioState,
) -> float:
    """
    计算基于 Chrony 全局时钟的下一次同步触发等待时长（秒）。
    支持 chorus（同时齐鸣）、domino_wave（按序号依次延迟）、spatial_wave（按 3D 距离延迟）。
    """
    period = max(0.5, float(spec.period_s))
    if spec.mode == 'domino_wave':
        phase_delay = max(0, int(vehicle.agent_index)) * float(spec.domino_step_s)
    elif spec.mode == 'spatial_wave':
        dist_3d = math.sqrt(
            (vehicle.x - spec.origin[0]) ** 2
            + (vehicle.y - spec.origin[1]) ** 2
            + (vehicle.z - spec.origin[2]) ** 2
        )
        phase_delay = dist_3d / max(0.2, float(spec.wave_speed))
    else:
        phase_delay = 0.0

    first_trigger = spec.start_time + phase_delay
    if now <= first_trigger:
        return first_trigger - now

    elapsed = now - first_trigger
    cycles = math.floor(elapsed / period) + 1
    next_trigger = first_trigger + cycles * period
    return max(0.0, next_trigger - now)


def scale_pcm16(raw_bytes: bytes, volume: float) -> bytes:
    """对 16-bit signed little-endian PCM 音频块执行平滑音量缩放。"""
    vol = max(0.0, min(1.0, float(volume)))
    if not raw_bytes or vol >= 0.999:
        return raw_bytes
    if vol <= 0.001:
        return b'\x00' * len(raw_bytes)
    n_samples = len(raw_bytes) // 2
    if n_samples == 0:
        return raw_bytes
    samples = struct.unpack(f'<{n_samples}h', raw_bytes[:n_samples * 2])
    scaled = [max(-32768, min(32767, int(s * vol))) for s in samples]
    return struct.pack(f'<{n_samples}h', *scaled)


def synthesize_pcm16(
    preset: str,
    agent_index: int = 0,
    sample_rate: int = 22050,
    volume: float = 0.8,
) -> bytes:
    """
    内置纯 Python 16-bit 单声道 PCM 合成器，用于和弦齐鸣、空间涟漪、海豚翻滚与告警音色。
    """
    kind = (preset or 'synth_chord').strip().lower()
    vol = max(0.0, min(1.0, float(volume)))
    base_freq = PENTATONIC_CHORD_HZ[max(0, int(agent_index)) % len(PENTATONIC_CHORD_HZ)]

    if kind == 'synth_alarm':
        duration_s = 0.75
        n = int(sample_rate * duration_s)
        out = []
        for i in range(n):
            t = i / float(sample_rate)
            # 双音急促告警
            freq = 880.0 if int(t * 6.0) % 2 == 0 else 660.0
            env = math.sin(math.pi * min(1.0, t / duration_s))
            val = 0.75 * env * math.sin(2.0 * math.pi * freq * t)
            out.append(max(-32768, min(32767, int(val * 32767 * vol))))
        return struct.pack(f'<{n}h', *out)

    if kind == 'synth_dolphin':
        # 上扬清脆海豚鸣叫滑音 (700Hz -> 1850Hz -> 1200Hz)
        duration_s = 0.65
        n = int(sample_rate * duration_s)
        out = []
        phase = 0.0
        for i in range(n):
            t = i / float(sample_rate)
            frac = t / duration_s
            freq = 700.0 + 1150.0 * math.sin(math.pi * frac) + 120.0 * math.sin(2.0 * math.pi * 14.0 * t)
            phase += 2.0 * math.pi * freq / sample_rate
            env = math.sin(math.pi * frac) ** 0.7
            val = 0.65 * env * (0.75 * math.sin(phase) + 0.25 * math.sin(2.0 * phase))
            out.append(max(-32768, min(32767, int(val * 32767 * vol))))
        return struct.pack(f'<{n}h', *out)

    if kind == 'synth_ping':
        # 清透水滴/钟声衰减
        duration_s = 0.55
        n = int(sample_rate * duration_s)
        out = []
        for i in range(n):
            t = i / float(sample_rate)
            attack = min(1.0, t / 0.015)
            decay = math.exp(-5.5 * t)
            val = 0.7 * attack * decay * (
                0.75 * math.sin(2.0 * math.pi * base_freq * t)
                + 0.25 * math.sin(2.0 * math.pi * base_freq * 2.0 * t)
            )
            out.append(max(-32768, min(32767, int(val * 32767 * vol))))
        return struct.pack(f'<{n}h', *out)

    # 默认 synth_chord：温暖泛音和弦（不同 agent_index 演奏五声音阶不同声部）
    duration_s = 1.1
    n = int(sample_rate * duration_s)
    out = []
    for i in range(n):
        t = i / float(sample_rate)
        attack = min(1.0, t / 0.08)
        release = min(1.0, max(0.0, (duration_s - t) / 0.25))
        env = attack * release
        val = 0.65 * env * (
            0.65 * math.sin(2.0 * math.pi * base_freq * t)
            + 0.25 * math.sin(2.0 * math.pi * base_freq * 1.5 * t)
            + 0.10 * math.sin(2.0 * math.pi * base_freq * 2.0 * t)
        )
        out.append(max(-32768, min(32767, int(val * 32767 * vol))))
    return struct.pack(f'<{n}h', *out)


class SoundEffectEngine:
    """四层优先级集群声场状态机（与 LedEffectEngine 对称设计）。"""

    def __init__(self, default_volume: float = 0.85):
        self._layers: Dict[int, SoundSceneSpec] = {}
        self.volume: float = max(0.0, min(1.0, float(default_volume)))
        self._version: int = 0

    @property
    def version(self) -> int:
        return self._version

    def apply_spec(self, spec: SoundSceneSpec) -> None:
        if spec.volume is not None:
            self.volume = max(0.0, min(1.0, float(spec.volume)))

        if spec.mode == 'volume_only':
            return

        if spec.mode == 'stop':
            self._layers.pop(spec.priority, None)
            if spec.priority == PRIORITY_CUE:
                self._layers.pop(PRIORITY_AMBIENT, None)
            self._version += 1
            return

        self._layers[spec.priority] = spec
        self._version += 1

    def set_low_battery(self, active: bool, now: float, moon_type: str = 'moon101') -> None:
        """最高优先级低电压安全声音层；退出后自动恢复下层（若原本静音则自动停止）。"""
        if active:
            self._layers[PRIORITY_SAFETY] = SoundSceneSpec(
                mode='ambient_random',
                priority=PRIORITY_SAFETY,
                sound_type=moon_type or 'synth_alarm',
                start_time=now,
                min_interval_s=1.5,
                max_interval_s=3.0,
                min_count=1,
                max_count=2,
                source_tag='low_battery_alert',
            )
            self._version += 1
        else:
            if PRIORITY_SAFETY in self._layers:
                self._layers.pop(PRIORITY_SAFETY, None)
                self._version += 1

    def trigger_maneuver_sound(self, maneuver_name: str, now: float) -> None:
        """触发机动联动单次音效（如海豚翻滚欢呼），播完后自动弹出该层。"""
        name = (maneuver_name or '').lower()
        stype = 'synth_dolphin' if name == 'roll' else 'synth_ping'
        self._layers[PRIORITY_MANEUVER] = SoundSceneSpec(
            mode='play_once',
            priority=PRIORITY_MANEUVER,
            sound_type=stype,
            start_time=now,
            repeat_count=1,
            source_tag=f'maneuver_{name}',
        )
        self._version += 1

    def complete_layer(self, priority: int) -> None:
        """单次或有限次数播报完成后弹出对应优先级层。"""
        if priority in self._layers:
            self._layers.pop(priority, None)
            self._version += 1

    def active_spec(self) -> Optional[SoundSceneSpec]:
        if not self._layers:
            return None
        return self._layers[max(self._layers.keys())]

    def is_active(self) -> bool:
        spec = self.active_spec()
        return spec is not None and spec.mode != 'stop'
