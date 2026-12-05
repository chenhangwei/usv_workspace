#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
集群 LED 时空光场引擎 (Spatio-Temporal Light Engine)

核心特性：
1. 硬件自适应：按单机 pixel_count（可寻址段数）自动渲染像素级流光/渐变，
   当 pixel_count == 1 时自动优雅降级为整条平滑动态灯效。
2. 四层优先级栈：SAFETY(100) > MANEUVER(80) > CUE(50) > AMBIENT(10)，
   彻底避免低电量、翻滚联动、传染、手动指令之间相互覆盖错乱。
3. 全局时钟时空场：基于同步时间戳 t_sync 与载具 3D 坐标 (x, y, z)，
   机载端零带宽计算 3D 涟漪、空间扫光、海空分层极光、多米诺接力波。
4. 全协议兼容：同时支持结构化 JSON、旧版管道命令及 choreographer/XML 简写。
"""

from dataclasses import dataclass, field
import json
import math
import random
from typing import Any, Dict, List, Optional, Sequence, Tuple

RGB = Tuple[int, int, int]

# ==================== 优先级常量 ====================
PRIORITY_AMBIENT = 10
PRIORITY_CUE = 50
PRIORITY_MANEUVER = 80
PRIORITY_SAFETY = 100

# ==================== 预设美学色板 ====================
PALETTES: Dict[str, List[RGB]] = {
    'aurora': [(0, 140, 255), (0, 235, 170), (130, 60, 255), (0, 200, 255)],
    'sunset': [(255, 190, 40), (255, 95, 20), (230, 30, 80), (255, 140, 30)],
    'cyber': [(0, 240, 255), (255, 20, 170), (120, 30, 255), (0, 180, 255)],
    'ocean': [(10, 40, 180), (0, 170, 235), (140, 235, 255), (20, 90, 210)],
    'rainbow': [
        (255, 30, 30),
        (255, 140, 0),
        (255, 230, 0),
        (0, 220, 80),
        (0, 210, 255),
        (40, 80, 255),
        (165, 30, 255),
    ],
    'fire': [(180, 15, 0), (255, 75, 0), (255, 185, 20), (255, 110, 0)],
    'starlight': [(255, 240, 200), (120, 200, 255), (255, 210, 100), (210, 235, 255)],
}

NAMED_COLORS: Dict[str, RGB] = {
    'red': (255, 0, 0),
    'green': (0, 255, 0),
    'blue': (0, 0, 255),
    'white': (255, 255, 255),
    'yellow': (255, 220, 0),
    'purple': (160, 32, 240),
    'cyan': (0, 230, 255),
    'orange': (255, 120, 0),
    'gold': (255, 195, 30),
    'pink': (255, 60, 160),
}


def clamp_byte(value: float) -> int:
    return max(0, min(255, int(round(value))))


def sanitize_rgb(color: Sequence[Any], default: RGB = (255, 0, 0)) -> RGB:
    try:
        if len(color) < 3:
            return default
        return (clamp_byte(float(color[0])), clamp_byte(float(color[1])), clamp_byte(float(color[2])))
    except (TypeError, ValueError):
        return default


def lerp_rgb(c1: RGB, c2: RGB, t: float) -> RGB:
    t = max(0.0, min(1.0, float(t)))
    return (
        clamp_byte(c1[0] + (c2[0] - c1[0]) * t),
        clamp_byte(c1[1] + (c2[1] - c1[1]) * t),
        clamp_byte(c1[2] + (c2[2] - c1[2]) * t),
    )


def scale_rgb(color: RGB, factor: float) -> RGB:
    f = max(0.0, min(1.0, float(factor)))
    return (
        clamp_byte(color[0] * f),
        clamp_byte(color[1] * f),
        clamp_byte(color[2] * f),
    )


def sample_palette(colors: List[RGB], phase: float) -> RGB:
    """按 [0, 1) 周期相位在色板中平滑循环采样。"""
    if not colors:
        return (255, 255, 255)
    if len(colors) == 1:
        return colors[0]
    p = float(phase) % 1.0
    scaled = p * len(colors)
    idx0 = int(math.floor(scaled)) % len(colors)
    idx1 = (idx0 + 1) % len(colors)
    frac = scaled - math.floor(scaled)
    return lerp_rgb(colors[idx0], colors[idx1], frac)


@dataclass
class VehicleMotionState:
    """机载运动与空间状态，用于时空光场与运动耦合计算。"""
    x: float = 0.0
    y: float = 0.0
    z: float = 0.0
    speed: float = 0.0
    roll: float = 0.0
    yaw: float = 0.0
    agent_index: int = 0


@dataclass
class LedEffectSpec:
    """结构化 LED 光效规格。"""
    effect: str = 'off'
    priority: int = PRIORITY_CUE
    color: RGB = (255, 0, 0)
    secondary_color: RGB = (0, 0, 0)
    palette: str = 'aurora'
    custom_colors: Optional[List[RGB]] = None
    start_time: float = 0.0
    duration_s: float = 0.0          # <= 0 表示持续生效，> 0 到期自动退出该优先级层
    period_s: float = 4.0            # 周期（秒）
    transition_s: float = 1.5        # 平滑过渡时长（秒）
    hold_s: float = 10.0             # 旧版 color_switching / random_color_change 停留时长
    min_brightness: float = 0.12     # 呼吸/波浪最低亮度，避免完全熄灭丢失定位
    brightness: float = 1.0          # 整体亮度上限 [0.0, 1.0]
    origin: Tuple[float, float, float] = (0.0, 0.0, 0.0)
    direction: Tuple[float, float, float] = (1.0, 0.0, 0.0)
    wave_speed: float = 4.0          # 空间波/涟漪传播速度 (m/s)
    wavelength: float = 12.0         # 空间波长 (m)
    phase_offset: float = 0.0        # 相位偏移 [0, 1)
    domino_step_s: float = 0.35      # 多米诺相邻载具延迟 (s)
    tail_ratio: float = 0.35         # 彗星流光尾迹占灯带比例
    source_tag: str = ''             # 来源标识（如 maneuver / infection / cue / safety）

    def resolve_palette(self) -> List[RGB]:
        if self.custom_colors:
            return self.custom_colors
        if self.palette in PALETTES:
            return PALETTES[self.palette]
        return [self.color, self.secondary_color]


def parse_led_command(
    raw_cmd: str,
    now: float,
    default_transition_s: float = 2.0,
    default_hold_s: float = 10.0,
    default_color_list: Optional[List[RGB]] = None,
) -> Optional[LedEffectSpec]:
    """
    将任意 LED 指令解析为统一的 LedEffectSpec。

    支持：
    1. 结构化 JSON：{"effect": "ripple_3d", "palette": "aurora", ...}
    2. 旧版管道指令：color_select|r,g,b, color_infect|r,g,b, color_switching, random_color_change, led_off
    3. 编排器/XML 简写：rainbow, red, breath_blue, 1, 2 等
    """
    if not isinstance(raw_cmd, str):
        return None
    text = raw_cmd.strip()
    if not text or text == '0':
        return None

    # 1. 结构化 JSON 协议
    if text.startswith('{'):
        try:
            data = json.loads(text)
        except json.JSONDecodeError:
            return None
        if not isinstance(data, dict):
            return None

        effect = str(data.get('effect') or data.get('mode') or 'solid').strip().lower()
        priority = int(data.get('priority', PRIORITY_CUE))
        color = sanitize_rgb(data.get('color', (255, 0, 0)))
        secondary = sanitize_rgb(data.get('secondary_color', (0, 0, 0)), default=(0, 0, 0))
        palette = str(data.get('palette', 'aurora')).strip().lower()

        custom_colors = None
        if isinstance(data.get('colors'), list) and data['colors']:
            custom_colors = [sanitize_rgb(c) for c in data['colors']]

        start_time = float(data.get('start_time', now))
        origin_raw = data.get('origin', (0.0, 0.0, 0.0))
        origin = (
            float(origin_raw[0]) if len(origin_raw) > 0 else 0.0,
            float(origin_raw[1]) if len(origin_raw) > 1 else 0.0,
            float(origin_raw[2]) if len(origin_raw) > 2 else 0.0,
        )
        dir_raw = data.get('direction', (1.0, 0.0, 0.0))
        dx = float(dir_raw[0]) if len(dir_raw) > 0 else 1.0
        dy = float(dir_raw[1]) if len(dir_raw) > 1 else 0.0
        dz = float(dir_raw[2]) if len(dir_raw) > 2 else 0.0
        norm = math.sqrt(dx * dx + dy * dy + dz * dz)
        direction = (dx / norm, dy / norm, dz / norm) if norm > 1e-6 else (1.0, 0.0, 0.0)

        return LedEffectSpec(
            effect=effect,
            priority=priority,
            color=color,
            secondary_color=secondary,
            palette=palette,
            custom_colors=custom_colors,
            start_time=start_time,
            duration_s=float(data.get('duration_s', 0.0)),
            period_s=max(0.2, float(data.get('period_s', 4.0))),
            transition_s=max(0.0, float(data.get('transition_s', default_transition_s))),
            hold_s=max(0.2, float(data.get('hold_s', default_hold_s))),
            min_brightness=max(0.0, min(1.0, float(data.get('min_brightness', 0.12)))),
            brightness=max(0.0, min(1.0, float(data.get('brightness', 1.0)))),
            origin=origin,
            direction=direction,
            wave_speed=max(0.1, float(data.get('wave_speed', 4.0))),
            wavelength=max(0.5, float(data.get('wavelength', 12.0))),
            phase_offset=float(data.get('phase_offset', 0.0)),
            domino_step_s=max(0.05, float(data.get('domino_step_s', 0.35))),
            tail_ratio=max(0.05, min(1.0, float(data.get('tail_ratio', 0.35)))),
            source_tag=str(data.get('source_tag', 'json_cmd')),
        )

    lower = text.lower()

    # 2. 旧版管道协议
    if lower.startswith('color_select|'):
        parts = text.split('|', 1)[1].split(',')
        if len(parts) != 3:
            return None
        rgb = sanitize_rgb(parts)
        return LedEffectSpec(
            effect='solid',
            priority=PRIORITY_CUE,
            color=rgb,
            start_time=now,
            transition_s=default_transition_s,
            source_tag='color_select',
        )

    if lower.startswith('color_infect|'):
        parts = text.split('|', 1)[1].split(',')
        if len(parts) != 3:
            return None
        rgb = sanitize_rgb(parts)
        return LedEffectSpec(
            effect='color_infect',
            priority=PRIORITY_CUE + 5,
            color=rgb,
            start_time=now,
            transition_s=default_transition_s,
            source_tag='infection',
        )

    if lower == 'led_off' or lower == 'off':
        return LedEffectSpec(effect='off', priority=PRIORITY_CUE, color=(0, 0, 0), start_time=now, source_tag='off')

    if lower == 'color_switching':
        return LedEffectSpec(
            effect='color_switching',
            priority=PRIORITY_CUE,
            custom_colors=default_color_list or PALETTES['rainbow'],
            start_time=now,
            transition_s=default_transition_s,
            hold_s=default_hold_s,
            source_tag='color_switching',
        )

    if lower == 'random_color_change':
        return LedEffectSpec(
            effect='random_color_change',
            priority=PRIORITY_CUE,
            start_time=now,
            transition_s=default_transition_s,
            hold_s=default_hold_s,
            source_tag='random_color_change',
        )

    # 3. 编排器 / XML 简写协议兼容
    if lower in ('rainbow', 'aurora', 'sunset', 'cyber', 'ocean', 'fire', 'starlight'):
        return LedEffectSpec(
            effect='gradient_flow',
            priority=PRIORITY_CUE,
            palette=lower,
            start_time=now,
            period_s=6.0,
            source_tag='preset_palette',
        )

    if lower in NAMED_COLORS:
        return LedEffectSpec(
            effect='solid',
            priority=PRIORITY_CUE,
            color=NAMED_COLORS[lower],
            start_time=now,
            transition_s=default_transition_s,
            source_tag='named_color',
        )

    if lower.startswith('breath_'):
        cname = lower[len('breath_'):]
        rgb = NAMED_COLORS.get(cname, (0, 180, 255))
        return LedEffectSpec(
            effect='breath',
            priority=PRIORITY_CUE,
            color=rgb,
            start_time=now,
            period_s=3.5,
            min_brightness=0.15,
            source_tag='breath_preset',
        )

    # XML 数值简写（如 仿生海豚演示 XML 中的 led="1" / led="2"）
    if lower == '1':
        return LedEffectSpec(
            effect='gradient_flow',
            priority=PRIORITY_CUE,
            palette='aurora',
            start_time=now,
            period_s=5.0,
            source_tag='xml_preset_1',
        )
    if lower == '2':
        return LedEffectSpec(
            effect='comet',
            priority=PRIORITY_CUE,
            color=(255, 195, 30),
            secondary_color=(20, 60, 180),
            start_time=now,
            period_s=2.0,
            source_tag='xml_preset_2',
        )

    return None


class LedEffectEngine:
    """
    集群 LED 光场渲染引擎（纯计算，支持逐像素与单像素自动降级）。
    """

    def __init__(
        self,
        pixel_count: int = 1,
        default_transition_s: float = 2.0,
        default_hold_s: float = 10.0,
    ):
        self.pixel_count = max(1, int(pixel_count))
        self.default_transition_s = max(0.0, float(default_transition_s))
        self.default_hold_s = max(0.2, float(default_hold_s))

        # 优先级图层字典: priority -> LedEffectSpec
        self._layers: Dict[int, LedEffectSpec] = {}

        # 平滑过渡缓存
        self._last_primary_color: RGB = (0, 0, 0)
        self._solid_start_color: RGB = (0, 0, 0)
        self._solid_start_time: float = 0.0
        self._active_spec_key: Optional[Tuple[int, str, float]] = None

        # color_switching / random_color_change 内部状态
        self._switch_index: int = 0
        self._switch_in_transition: bool = False
        self._switch_last_time: float = 0.0
        self._switch_start_color: RGB = (255, 0, 0)
        self._switch_target_color: RGB = (255, 0, 0)

    def set_effect(self, spec: LedEffectSpec, now: float) -> None:
        """设置指定优先级层的光效；若设置常规 CUE 效果，自动清除传染残留层。"""
        if spec.priority == PRIORITY_CUE and spec.source_tag != 'infection':
            # 普通指令覆盖传染临时层
            self._layers.pop(PRIORITY_CUE + 5, None)
        self._layers[spec.priority] = spec

        # 切换到新 solid/color_infect 时记录平滑渐变起点
        if spec.effect in ('solid', 'color_infect'):
            self._solid_start_color = self._last_primary_color
            self._solid_start_time = now
        elif spec.effect in ('color_switching', 'random_color_change'):
            colors = spec.resolve_palette()
            self._switch_index = 0
            self._switch_in_transition = False
            self._switch_last_time = now
            self._switch_start_color = self._last_primary_color
            self._switch_target_color = colors[0] if colors else (255, 0, 0)

    def clear_priority(self, priority: int) -> None:
        self._layers.pop(priority, None)

    def clear_source_tag(self, source_tag: str) -> None:
        for prio in [p for p, s in self._layers.items() if s.source_tag == source_tag]:
            self._layers.pop(prio, None)

    def set_low_battery(self, active: bool, now: float) -> None:
        """设置/取消低电压最高优先级安全告警灯效。"""
        if active:
            self._layers[PRIORITY_SAFETY] = LedEffectSpec(
                effect='breath',
                priority=PRIORITY_SAFETY,
                color=(255, 0, 0),
                secondary_color=(0, 0, 0),
                start_time=now,
                period_s=1.2,
                min_brightness=0.0,
                source_tag='low_battery_breath',
            )
        else:
            self._layers.pop(PRIORITY_SAFETY, None)

    def trigger_maneuver_fx(self, maneuver_name: str, now: float, duration_s: float = 4.0) -> None:
        """触发运动特技联动灯效（到期后自动退出，恢复下层演出灯效）。"""
        name = maneuver_name.lower()
        if name == 'roll':
            spec = LedEffectSpec(
                effect='comet',
                priority=PRIORITY_MANEUVER,
                color=(255, 245, 180),
                secondary_color=(0, 180, 255),
                start_time=now,
                duration_s=duration_s,
                period_s=0.65,
                tail_ratio=0.5,
                source_tag='maneuver_roll',
            )
        elif name == 'sync_arrive':
            spec = LedEffectSpec(
                effect='pulse',
                priority=PRIORITY_MANEUVER,
                color=(0, 255, 200),
                secondary_color=(255, 220, 80),
                start_time=now,
                duration_s=duration_s,
                period_s=0.8,
                source_tag='maneuver_sync_arrive',
            )
        else:
            spec = LedEffectSpec(
                effect='pulse',
                priority=PRIORITY_MANEUVER,
                color=(255, 255, 255),
                start_time=now,
                duration_s=duration_s,
                period_s=0.7,
                source_tag=f'maneuver_{name}',
            )
        self._layers[PRIORITY_MANEUVER] = spec

    def active_spec(self, now: float) -> Optional[LedEffectSpec]:
        """获取当前生效的最高优先级光效，同时自动清理过期层。"""
        expired = [
            prio
            for prio, spec in self._layers.items()
            if spec.duration_s > 0.0 and (now - spec.start_time) >= spec.duration_s
        ]
        for prio in expired:
            self._layers.pop(prio, None)

        if not self._layers:
            return None
        top_prio = max(self._layers.keys())
        return self._layers[top_prio]

    def is_high_frequency_needed(self, now: float) -> bool:
        spec = self.active_spec(now)
        if spec is None or spec.effect == 'off':
            return False
        if spec.effect in ('solid', 'color_infect'):
            if spec.transition_s <= 0.0:
                return False
            return (now - self._solid_start_time) < spec.transition_s
        return True

    def render(self, now: float, vehicle: Optional[VehicleMotionState] = None) -> Tuple[List[RGB], RGB, str]:
        """
        渲染当前时刻的 LED 帧。

        Returns:
            (pixels, summary_rgb, mode_label)
            - pixels: 长度为 self.pixel_count 的 RGB 列表（直接用于驱动灯带）
            - summary_rgb: 代表色（用于回传地面站与 3D 视图光晕显示）
            - mode_label: 当前生效模式名称
        """
        v = vehicle or VehicleMotionState()
        spec = self.active_spec(now)
        if spec is None or spec.effect == 'off':
            pixels = [(0, 0, 0)] * self.pixel_count
            self._last_primary_color = (0, 0, 0)
            return pixels, (0, 0, 0), 'led_off'

        eff = spec.effect
        t = max(0.0, now - spec.start_time)
        n = self.pixel_count

        if eff in ('solid', 'color_infect'):
            if spec.transition_s > 1e-3:
                alpha = min(1.0, max(0.0, (now - self._solid_start_time) / spec.transition_s))
                # smoothstep 缓动，视觉过渡更丝滑
                alpha = alpha * alpha * (3.0 - 2.0 * alpha)
                rgb = lerp_rgb(self._solid_start_color, spec.color, alpha)
            else:
                rgb = spec.color
            rgb = scale_rgb(rgb, spec.brightness)
            pixels = [rgb] * n

        elif eff == 'breath':
            wave = 0.5 * (1.0 - math.cos(2.0 * math.pi * (t / spec.period_s + spec.phase_offset)))
            level = spec.min_brightness + (1.0 - spec.min_brightness) * wave
            base = lerp_rgb(spec.secondary_color, spec.color, level)
            rgb = scale_rgb(base, spec.brightness)
            pixels = [rgb] * n

        elif eff == 'pulse':
            # 快速冲高 + 指数回落的心跳/能量脉冲
            cycle = (t / spec.period_s + spec.phase_offset) % 1.0
            envelope = math.exp(-5.5 * cycle)
            level = spec.min_brightness + (1.0 - spec.min_brightness) * envelope
            base = lerp_rgb(spec.secondary_color, spec.color, level)
            rgb = scale_rgb(base, spec.brightness)
            pixels = [rgb] * n

        elif eff == 'comet':
            cycle = (t / spec.period_s + spec.phase_offset) % 1.0
            if n == 1:
                # 单段灯带优雅降级为高亮脉冲呼吸
                envelope = 0.25 + 0.75 * (0.5 * (1.0 + math.sin(2.0 * math.pi * cycle)))
                rgb = scale_rgb(lerp_rgb(spec.secondary_color, spec.color, envelope), spec.brightness)
                pixels = [rgb]
            else:
                head = cycle * n
                tail_len = max(1.0, spec.tail_ratio * n)
                pixels = []
                for idx in range(n):
                    dist = (head - idx) % n
                    if dist <= tail_len:
                        intensity = (1.0 - dist / tail_len) ** 1.8
                        px = lerp_rgb(spec.secondary_color, spec.color, intensity)
                    else:
                        px = scale_rgb(spec.secondary_color, 0.25)
                    pixels.append(scale_rgb(px, spec.brightness))
                rgb = scale_rgb(spec.color, spec.brightness)

        elif eff == 'gradient_flow':
            palette = spec.resolve_palette()
            base_phase = (t / spec.period_s + spec.phase_offset) % 1.0
            if n == 1:
                rgb = scale_rgb(sample_palette(palette, base_phase), spec.brightness)
                pixels = [rgb]
            else:
                pixels = [
                    scale_rgb(sample_palette(palette, base_phase + idx / float(n)), spec.brightness)
                    for idx in range(n)
                ]
                rgb = pixels[0]

        elif eff == 'spatial_wave':
            palette = spec.resolve_palette()
            proj = (
                (v.x - spec.origin[0]) * spec.direction[0]
                + (v.y - spec.origin[1]) * spec.direction[1]
                + (v.z - spec.origin[2]) * spec.direction[2]
            )
            phase = ((proj - spec.wave_speed * t) / spec.wavelength + spec.phase_offset) % 1.0
            # 叠加柔和亮度波峰，突出光浪扫过的层次
            crest = spec.min_brightness + (1.0 - spec.min_brightness) * (
                0.5 * (1.0 + math.cos(2.0 * math.pi * phase))
            )
            color = sample_palette(palette, phase)
            rgb = scale_rgb(color, crest * spec.brightness)
            pixels = [rgb] * n

        elif eff == 'ripple_3d':
            palette = spec.resolve_palette()
            dist_3d = math.sqrt(
                (v.x - spec.origin[0]) ** 2
                + (v.y - spec.origin[1]) ** 2
                + (v.z - spec.origin[2]) ** 2
            )
            phase = ((dist_3d - spec.wave_speed * t) / spec.wavelength + spec.phase_offset) % 1.0
            crest = spec.min_brightness + (1.0 - spec.min_brightness) * (
                0.5 * (1.0 + math.cos(2.0 * math.pi * phase))
            )
            color = sample_palette(palette, phase)
            rgb = scale_rgb(color, crest * spec.brightness)
            pixels = [rgb] * n

        elif eff == 'aurora_altitude':
            palette = spec.resolve_palette()
            # 0m(水面) ~ 18m(高空飞艇) 映射到色板区间，叠加缓慢时间流动
            z_norm = max(0.0, min(1.0, v.z / 18.0))
            time_drift = (t / max(2.0, spec.period_s)) * 0.25
            base_phase = (z_norm * 0.75 + time_drift + spec.phase_offset) % 1.0
            shimmer = 0.72 + 0.28 * math.sin(2.0 * math.pi * (t / spec.period_s) + v.z * 0.4)
            if n == 1:
                rgb = scale_rgb(sample_palette(palette, base_phase), shimmer * spec.brightness)
                pixels = [rgb]
            else:
                pixels = [
                    scale_rgb(
                        sample_palette(palette, base_phase + 0.15 * (idx / float(n))),
                        shimmer * spec.brightness,
                    )
                    for idx in range(n)
                ]
                rgb = pixels[n // 2]

        elif eff == 'domino':
            palette = spec.resolve_palette()
            delay = max(0, v.agent_index) * spec.domino_step_s
            local_t = (t - delay) % spec.period_s
            # 触发后快速点亮再指数衰减
            envelope = math.exp(-4.0 * (local_t / spec.period_s))
            level = spec.min_brightness + (1.0 - spec.min_brightness) * envelope
            color = sample_palette(palette, (v.agent_index * 0.14 + t / (spec.period_s * 3.0)) % 1.0)
            rgb = scale_rgb(color, level * spec.brightness)
            pixels = [rgb] * n

        elif eff == 'motion_coupled':
            palette = spec.resolve_palette()
            # 速度 0~2.0 m/s 映射为色相与亮度：静止柔和低亮，高速明亮高色温
            spd_norm = max(0.0, min(1.0, v.speed / 2.0))
            pulse = 0.5 * (1.0 + math.sin(2.0 * math.pi * t / max(0.8, 3.0 - 2.0 * spd_norm)))
            level = (0.25 + 0.75 * spd_norm) * (0.75 + 0.25 * pulse)
            color = sample_palette(palette, 0.1 + 0.7 * spd_norm)
            rgb = scale_rgb(color, level * spec.brightness)
            pixels = [rgb] * n

        elif eff in ('color_switching', 'random_color_change'):
            colors = spec.resolve_palette()
            if not self._switch_in_transition:
                if (now - self._switch_last_time) >= spec.hold_s:
                    self._switch_in_transition = True
                    self._switch_start_color = self._last_primary_color
                    if eff == 'color_switching':
                        self._switch_index = (self._switch_index + 1) % len(colors)
                        self._switch_target_color = colors[self._switch_index]
                    else:
                        # 优先从柔和色板附近抖动，避免刺眼脏色
                        base_c = random.choice(PALETTES['rainbow'])
                        self._switch_target_color = (
                            clamp_byte(base_c[0] + random.randint(-30, 30)),
                            clamp_byte(base_c[1] + random.randint(-30, 30)),
                            clamp_byte(base_c[2] + random.randint(-30, 30)),
                        )
                    self._switch_last_time = now
                rgb = self._switch_target_color
            else:
                dur = max(0.1, spec.transition_s)
                alpha = min(1.0, (now - self._switch_last_time) / dur)
                rgb = lerp_rgb(self._switch_start_color, self._switch_target_color, alpha)
                if alpha >= 1.0:
                    self._switch_in_transition = False
                    self._switch_last_time = now
            rgb = scale_rgb(rgb, spec.brightness)
            pixels = [rgb] * n

        else:
            rgb = scale_rgb(spec.color, spec.brightness)
            pixels = [rgb] * n

        self._last_primary_color = rgb
        mode_label = spec.source_tag if spec.priority == PRIORITY_SAFETY else eff
        return pixels, rgb, mode_label
