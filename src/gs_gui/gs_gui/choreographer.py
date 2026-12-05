#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
表演编排器 — 自然语言 → 集群表演 XML

核心流程：
1. 用户输入自然语言描述（如 "3艘USV画五角星，半径6米，红色灯光"）
2. LLM 解析为结构化编排计划 (JSON)
3. shape_library 计算精确坐标
4. 生成标准 XML 路径文件，可直接由 ClusterTaskManager 执行

支持的 LLM 后端：
- 本地 Ollama (默认)
- OpenAI 兼容 API（vLLM / llama.cpp / LM Studio）
"""

import json
import logging
import math
import os
import xml.etree.ElementTree as ET
from dataclasses import dataclass, field, asdict
from typing import List, Dict, Tuple, Optional, Any
from xml.dom import minidom

from common_utils import assign_followers_to_slots
from gs_gui.shape_library import (
    SHAPE_REGISTRY, FORMATION_REGISTRY,
    Waypoint, StepAssignment,
    circle, ellipse, star, polygon, figure_eight, heart,
    zigzag, spiral, line, wave,
    helix_3d, dolphin_wave_3d, vertical_orbit,
    formation_circle, formation_star, formation_line, formation_v, formation_grid,
    formation_helix_3d, formation_crown_3d, formation_mothership_escort, formation_sky_water_mirror,
    distribute_paths_to_usvs, formation_to_steps,
    rotate_points, scale_points, translate_points,
)

logger = logging.getLogger(__name__)

# 仅重心在 X 轴心的仿生海豚支持主动 360° 翻滚；飞行球/双矢量球/飞艇/水面船禁翻滚
ROLL_CAPABLE_VEHICLE_TYPES = {"bionic_dolphin", "dolphin"}

# 集群时空光场简写 -> 标准 JSON 场景展开模板
SWARM_LED_PRESETS: Dict[str, Dict[str, Any]] = {
    "ripple_3d": {"effect": "ripple_3d", "palette": "aurora", "origin": [0, 0, 2], "wave_speed": 4.0, "wavelength": 14.0},
    "spatial_wave": {"effect": "spatial_wave", "palette": "cyber", "direction": [1, 0, 0], "wave_speed": 5.0, "wavelength": 16.0},
    "aurora_altitude": {"effect": "aurora_altitude", "palette": "aurora", "period_s": 6.0},
    "domino": {"effect": "domino", "palette": "sunset", "period_s": 4.0, "domino_step_s": 0.4},
    "comet": {"effect": "comet", "color": [0, 220, 255], "secondary_color": [20, 40, 120], "period_s": 2.0},
    "motion_coupled": {"effect": "motion_coupled", "palette": "ocean"},
}


def serialize_led_spec(led: Any, led_scene: Optional[Dict[str, Any]] = None) -> str:
    """将 SegmentPlan 中的 led / led_scene 标准化为 XML led 属性字符串。"""
    if isinstance(led_scene, dict) and led_scene:
        return json.dumps(led_scene, ensure_ascii=False, separators=(",", ":"))
    if isinstance(led, dict):
        return json.dumps(led, ensure_ascii=False, separators=(",", ":"))
    text = str(led or "0").strip()
    lower = text.lower()
    if lower in SWARM_LED_PRESETS:
        return json.dumps(SWARM_LED_PRESETS[lower], ensure_ascii=False, separators=(",", ":"))
    return text


# ────────────────────── 编排计划数据结构 ──────────────────────

@dataclass
class SegmentPlan:
    """单个编排段落。"""
    type: str                    # "path_trace" | "formation" | "maneuver"
    shape: str = ""              # SHAPE_REGISTRY 或 FORMATION_REGISTRY 中的 key
    params: Dict[str, Any] = field(default_factory=dict)
    velocity: float = 0.5
    nav_mode: str = "async"
    led: str = "0"
    led_scene: Optional[Dict[str, Any]] = None
    sync_timeout: float = 10.0
    yaw_mode: str = "auto"
    maneuver_type: Optional[str] = None          # "rotate" | "spin" | "roll"
    maneuver_circles: Optional[float] = None
    maneuver_direction: Optional[str] = None     # "clockwise" | "ccw" | "positive" | "negative"
    maneuver_trigger_progress: Optional[float] = None
    description: str = ""


@dataclass
class ChoreographyPlan:
    """完整编排计划。"""
    title: str = "未命名表演"
    usv_ids: List[str] = field(default_factory=lambda: ["usv_01", "usv_02", "usv_03"])
    # 可选异构机型配置: {usv_id: {"vehicle_type": ..., "platform_mode": "2d"|"3d", "default_altitude": float}}
    vehicle_profiles: Dict[str, Dict[str, Any]] = field(default_factory=dict)
    segments: List[SegmentPlan] = field(default_factory=list)


# ────────────────────── 系统提示词 ──────────────────────

SYSTEM_PROMPT = """你是一个水面无人船（USV）集群表演编排助手。用户会用自然语言描述想要的表演动作，你需要将其转换为结构化的 JSON 编排计划。

## 可用图形 (shape)

路径图形（USV沿路径移动）:
- "circle": 圆形。参数: center=[x,y], radius=float, num_points=int
- "ellipse": 椭圆。参数: center=[x,y], a=float(x半轴), b=float(y半轴), num_points=int
- "star": 五角星。参数: center=[x,y], radius=float, num_points=int(角数)
- "polygon": 正多边形。参数: center=[x,y], radius=float, num_sides=int
- "figure_eight": 8字形。参数: center=[x,y], radius=float, num_points=int
- "heart": 心形。参数: center=[x,y], size=float, num_points=int
- "zigzag": Z字形。参数: start=[x,y], end=[x,y], amplitude=float, num_zigs=int
- "spiral": 螺旋。参数: center=[x,y], start_radius=float, end_radius=float, num_turns=float
- "line": 直线。参数: start=[x,y], end=[x,y], num_points=int
- "wave": 波浪。参数: start=[x,y], end=[x,y], amplitude=float, wavelength=float
- "helix_3d": 3D螺旋上升/下降。参数: center=[x,y], radius=float, z_start=float, z_end=float, num_turns=float, num_points=int
- "dolphin_wave_3d": 仿生海豚3D跃浪。参数: start=[x,y], end=[x,y], z_base=float, z_amp=float, num_waves=float
- "vertical_orbit": 立体倾斜环绕轨道。参数: center=[x,y], radius=float, z_base=float, z_amp=float, num_points=int

队形图形（多载具同时到达组成2D/3D图案）:
- "circle": 圆形队列。参数: center=[x,y], radius=float
- "star": 星形队列。参数: center=[x,y], radius=float, num_points=int
- "line": 一字排列。参数: center=[x,y], spacing=float, heading=float(弧度)
- "v_shape": V字形队列。参数: center=[x,y], spacing_along=float, spacing_cross=float, heading=float
- "grid": 网格排列。参数: center=[x,y], spacing=float, cols=int, rows=int
- "helix_3d": 3D螺旋阶梯队形。参数: center=[x,y], radius=float, z_base=float, z_step=float
- "crown_3d": 立体皇冠/莲花队形。参数: center=[x,y], radius=float, z_base=float, z_amp=float
- "mothership_escort": 母舰立体护航队形。参数: center=[x,y], radius=float, z_top=float, z_step=float
- "sky_water_mirror": 天地镜像队形。参数: center=[x,y], radius=float, z_high=float, z_low=float

## LED 时空光场与灯效 (led 或 led_scene)
- "0": 保持不变
- 预设集群光场: "ripple_3d" (3D球面涟漪), "spatial_wave" (海空扫光), "aurora_altitude" (高度分层极光), "domino" (多米诺接力波), "comet" (彗星流光), "motion_coupled" (速度耦合)
- 美学色板流光: "aurora", "sunset", "cyber", "ocean", "rainbow", "fire", "starlight"
- 纯色/呼吸: "red", "green", "blue", "white", "yellow", "purple", "cyan", "gold", "breath_red", "breath_blue", "breath_green"
- 结构化光场: 可传 "led_scene": {"effect": "ripple_3d", "palette": "aurora", "origin": [0,0,2], "wave_speed": 4.0}

## 导航模式 (nav_mode)
- "async": 异步，各载具独立导航不等待
- "sync": 同步，所有载具到达后才进行下一步
- "rotate": 到达后原地旋转
- "terminal": 终止导航

## 机动动作 (maneuver)
- "rotate": 原地旋转。circles=圈数, direction="clockwise"/"ccw"
- "spin": 高速旋转。circles=圈数, direction="clockwise"/"ccw"
- "roll": 巡航360°横滚翻滚（⚠️仅仿生海豚 bionic_dolphin 支持，飞行球/飞艇/水面船禁止翻滚）。circles=1, direction="positive"/"negative", trigger_progress=0.5

## 输出格式

严格输出以下 JSON 格式，不要输出其他内容：

```json
{
  "title": "表演标题",
  "usv_ids": ["usv_01", "usv_02", "usv_03"],
  "segments": [
    {
      "type": "path_trace",
      "shape": "star",
      "params": {"center": [0, 0], "radius": 6.0, "num_points": 5},
      "velocity": 0.5,
      "nav_mode": "async",
      "led": "rainbow",
      "description": "三艘船各自沿五角星路径巡航"
    },
    {
      "type": "formation",
      "shape": "circle",
      "params": {"center": [0, 0], "radius": 4.0},
      "velocity": 0.5,
      "nav_mode": "sync",
      "led": "red",
      "sync_timeout": 15.0,
      "description": "集合成圆形队列"
    },
    {
      "type": "maneuver",
      "maneuver_type": "rotate",
      "maneuver_circles": 2,
      "maneuver_direction": "clockwise",
      "nav_mode": "sync",
      "description": "原地旋转两圈"
    }
  ]
}
```

## 注意事项
1. 坐标单位是米，原点 (0,0) 是表演区域中心
2. 速度单位 m/s，无人船安全速度范围 0.2-1.0
3. 半径建议不超过 15m
4. 选择合理的点数让轨迹平滑但不过于密集（建议每米1-2个点）
5. path_trace 类型中，多艘USV可以跟踪同一形状但起始偏移不同，或跟踪不同形状
6. 参数中的 center/start/end 用 [x, y] 列表格式
"""


# ────────────────────── LLM 客户端 ──────────────────────

class LLMClient:
    """OpenAI 兼容 API 客户端，支持 Ollama / vLLM / LM Studio 等。"""

    def __init__(self, base_url: str = "http://localhost:11434/v1",
                 model: str = "gemma3:27b",
                 api_key: str = "ollama",
                 timeout: float = 60.0):
        self.base_url = base_url.rstrip("/")
        self.model = model
        self.api_key = api_key
        self.timeout = timeout

    def chat(self, system_prompt: str, user_message: str) -> str:
        """发送聊天请求并返回 LLM 响应文本。"""
        import urllib.request
        import urllib.error

        url = f"{self.base_url}/chat/completions"
        payload = {
            "model": self.model,
            "messages": [
                {"role": "system", "content": system_prompt},
                {"role": "user", "content": user_message}
            ],
            "temperature": 0.3,
            "max_tokens": 4096,
        }

        data = json.dumps(payload).encode("utf-8")
        req = urllib.request.Request(
            url,
            data=data,
            headers={
                "Content-Type": "application/json",
                "Authorization": f"Bearer {self.api_key}"
            },
            method="POST"
        )

        try:
            with urllib.request.urlopen(req, timeout=self.timeout) as resp:
                body = json.loads(resp.read().decode("utf-8"))
                return body["choices"][0]["message"]["content"]
        except urllib.error.URLError as e:
            raise ConnectionError(f"LLM 服务连接失败 ({self.base_url}): {e}")
        except (KeyError, IndexError, json.JSONDecodeError) as e:
            raise ValueError(f"LLM 响应格式错误: {e}")


# ────────────────────── 计划解析 ──────────────────────

def parse_plan_json(raw: str) -> ChoreographyPlan:
    """从 LLM 输出中提取并解析 JSON 编排计划。"""
    # 尝试提取 JSON 块
    text = raw.strip()
    # 处理 markdown 代码块
    if "```json" in text:
        start = text.index("```json") + 7
        end = text.index("```", start)
        text = text[start:end].strip()
    elif "```" in text:
        start = text.index("```") + 3
        end = text.index("```", start)
        text = text[start:end].strip()

    # 尝试找到 JSON 对象
    brace_start = text.find("{")
    brace_end = text.rfind("}")
    if brace_start >= 0 and brace_end > brace_start:
        text = text[brace_start:brace_end + 1]

    data = json.loads(text)

    plan = ChoreographyPlan(
        title=data.get("title", "未命名表演"),
        usv_ids=data.get("usv_ids", ["usv_01", "usv_02", "usv_03"]),
    )

    for seg_data in data.get("segments", []):
        # 标准化 params 中的 list → tuple
        params = seg_data.get("params", {})
        for key in ("center", "start", "end"):
            if key in params and isinstance(params[key], list):
                params[key] = tuple(params[key])

        segment = SegmentPlan(
            type=seg_data.get("type", "path_trace"),
            shape=seg_data.get("shape", ""),
            params=params,
            velocity=float(seg_data.get("velocity", 0.5)),
            nav_mode=seg_data.get("nav_mode", "async"),
            led=str(seg_data.get("led", "0")),
            led_scene=seg_data.get("led_scene") if isinstance(seg_data.get("led_scene"), dict) else None,
            sync_timeout=float(seg_data.get("sync_timeout", 10.0)),
            yaw_mode=seg_data.get("yaw_mode", "auto"),
            maneuver_type=seg_data.get("maneuver_type"),
            maneuver_circles=seg_data.get("maneuver_circles"),
            maneuver_direction=seg_data.get("maneuver_direction"),
            maneuver_trigger_progress=seg_data.get("maneuver_trigger_progress"),
            description=seg_data.get("description", ""),
        )
        plan.segments.append(segment)

    return plan


# ────────────────────── 坐标生成 ──────────────────────

def _generate_path_trace_steps(
    segment: SegmentPlan,
    usv_ids: List[str]
) -> List[StepAssignment]:
    """将 path_trace 段落转为 StepAssignment 列表。"""
    shape_name = segment.shape
    if shape_name not in SHAPE_REGISTRY:
        logger.warning(f"未知形状 '{shape_name}'，跳过")
        return []

    shape_info = SHAPE_REGISTRY[shape_name]
    func = shape_info["func"]

    # 合并默认参数和用户参数
    params = dict(shape_info["params"])
    params.update(segment.params)

    # 生成基础路径
    base_path = func(**params)

    if not base_path:
        return []

    num_usvs = len(usv_ids)
    num_points = len(base_path)

    # 为每艘 USV 生成偏移的路径（在同一条路径上起始点偏移）
    paths = []
    for i in range(num_usvs):
        offset = int(num_points * i / num_usvs)
        path = base_path[offset:] + base_path[:offset]
        paths.append(path)

    steps = distribute_paths_to_usvs(paths, usv_ids)

    # 设置每步的参数
    for step in steps:
        step.nav_mode = segment.nav_mode
        step.velocity = segment.velocity
        step.led = segment.led
        step.yaw_mode = segment.yaw_mode

    return steps


def _generate_formation_steps(
    segment: SegmentPlan,
    usv_ids: List[str]
) -> List[StepAssignment]:
    """将 formation 段落转为 StepAssignment 列表。"""
    shape_name = segment.shape
    if shape_name not in FORMATION_REGISTRY:
        logger.warning(f"未知队形 '{shape_name}'，跳过")
        return []

    func = FORMATION_REGISTRY[shape_name]["func"]
    params = dict(segment.params)
    params["count"] = len(usv_ids)

    points = func(**params)

    formation_list = [points]  # 单步队形
    return formation_to_steps(
        formation_list, usv_ids,
        nav_mode=segment.nav_mode,
        velocity=segment.velocity,
        led=segment.led,
        sync_timeout=segment.sync_timeout,
    )


def _generate_maneuver_steps(
    segment: SegmentPlan,
    usv_ids: List[str]
) -> List[StepAssignment]:
    """将 maneuver 段落转为 StepAssignment。"""
    # 原地机动不需要改变坐标，使用 (0, 0) 占位
    # 实际坐标会在发送时使用当前位置
    positions = {uid: Waypoint(0.0, 0.0) for uid in usv_ids}

    circles = segment.maneuver_circles or 1
    if segment.maneuver_direction == "ccw":
        circles = -circles

    return [StepAssignment(
        positions=positions,
        nav_mode=segment.nav_mode,
        velocity=segment.velocity,
        led=segment.led,
        sync_timeout=segment.sync_timeout,
        maneuver_type=segment.maneuver_type,
        maneuver_circles=circles,
        maneuver_direction=segment.maneuver_direction,
    )]


def _apply_vehicle_constraints(
    steps: List[StepAssignment],
    vehicle_profiles: Dict[str, Dict[str, Any]],
    segment: SegmentPlan,
) -> List[StepAssignment]:
    """
    应用异构载具物理约束：
    1. 2D 水面载具强制 z=0.0；3D 载具若路径 z==0 则按 default_altitude 自动分层。
    2. roll 翻滚机动仅下发给 bionic_dolphin；严禁下发给飞行球/双矢量球/飞艇/水面船。
    3. 标准化 led / led_scene 为机载可解析格式。
    """
    led_str = serialize_led_spec(segment.led, segment.led_scene)
    is_roll = (segment.maneuver_type or "").lower() in ("roll", "barrel_roll", "flip_roll")

    for idx, step in enumerate(steps):
        step.led = led_str
        for uid, wp in list(step.positions.items()):
            prof = vehicle_profiles.get(uid, {}) or {}
            pm = str(prof.get("platform_mode", "")).lower()
            vtype = str(prof.get("vehicle_type", "")).lower()
            def_alt = float(prof.get("default_altitude", 0.0) or 0.0)

            if pm == "2d" or vtype in ("usv", "usv_diff"):
                step.positions[uid] = Waypoint(wp.x, wp.y, 0.0)
            elif abs(wp.z) < 1e-4 and def_alt > 0.0:
                step.positions[uid] = Waypoint(wp.x, wp.y, def_alt)

            # 巡航翻滚仅允许仿生海豚执行（且挂在合适航段上）
            if is_roll and (not vehicle_profiles or vtype in ROLL_CAPABLE_VEHICLE_TYPES):
                if idx == len(steps) // 2 or len(steps) == 1:
                    step.per_usv_maneuvers[uid] = {
                        "type": "roll",
                        "circles": abs(float(segment.maneuver_circles or 1.0)),
                        "direction": segment.maneuver_direction or "positive",
                        "trigger_progress": (
                            float(segment.maneuver_trigger_progress)
                            if segment.maneuver_trigger_progress is not None
                            else 0.5
                        ),
                    }
        if is_roll:
            # 改用 per_usv_maneuvers 精确控制，避免广播给不支持翻滚的机型
            step.maneuver_type = None
            step.maneuver_circles = None
            step.maneuver_direction = None

    return steps


def plan_to_steps(plan: ChoreographyPlan) -> List[StepAssignment]:
    """将编排计划转换为完整的步骤列表（含异构约束与最优无交叉队形匹配）。"""
    all_steps: List[StepAssignment] = []
    last_positions: Dict[str, Tuple[float, float, float]] = {}
    pmodes = {
        uid: str((plan.vehicle_profiles.get(uid, {}) or {}).get("platform_mode", "3d")).lower()
        for uid in plan.usv_ids
    }

    for segment in plan.segments:
        if segment.type == "path_trace":
            steps = _generate_path_trace_steps(segment, plan.usv_ids)
        elif segment.type == "formation":
            # 若存在上一步位置，对目标队形槽位做最优无交叉指派
            ordered_ids = list(plan.usv_ids)
            if last_positions and segment.shape in FORMATION_REGISTRY:
                func = FORMATION_REGISTRY[segment.shape]["func"]
                params = dict(segment.params)
                params["count"] = len(ordered_ids)
                pts = func(**params)
                slot_world = [(p.x, p.y, p.z) for p in pts]
                ordered_ids = assign_followers_to_slots(ordered_ids, last_positions, slot_world, pmodes)
            steps = _generate_formation_steps(segment, ordered_ids)
        elif segment.type == "maneuver":
            steps = _generate_maneuver_steps(segment, plan.usv_ids)
        else:
            logger.warning(f"未知段落类型 '{segment.type}'，跳过")
            continue

        steps = _apply_vehicle_constraints(steps, plan.vehicle_profiles, segment)
        all_steps.extend(steps)
        if steps:
            last_positions = {
                uid: (wp.x, wp.y, wp.z)
                for uid, wp in steps[-1].positions.items()
            }
    return all_steps


# ────────────────────── XML 生成 ──────────────────────

def steps_to_xml(steps: List[StepAssignment]) -> str:
    """将步骤列表转换为标准集群路径 XML 字符串。"""
    root = ET.Element("cluster", type="formation")

    for idx, step in enumerate(steps, 1):
        step_elem = ET.SubElement(root, "step",
                                  number=str(idx),
                                  nav_mode=step.nav_mode)
        if step.nav_mode == "sync":
            step_elem.set("sync_timeout", f"{step.sync_timeout:.1f}")

        usvs_elem = ET.SubElement(step_elem, "usvs")

        for usv_id, wp in sorted(step.positions.items()):
            usv_elem = ET.SubElement(usvs_elem, "usv", led=step.led)

            id_elem = ET.SubElement(usv_elem, "usv_id")
            id_elem.text = usv_id

            pos_elem = ET.SubElement(usv_elem, "position")
            x_elem = ET.SubElement(pos_elem, "x")
            x_elem.text = f"{wp.x:.3f}"
            y_elem = ET.SubElement(pos_elem, "y")
            y_elem.text = f"{wp.y:.3f}"
            z_elem = ET.SubElement(pos_elem, "z")
            z_elem.text = f"{wp.z:.3f}"

            yaw_elem = ET.SubElement(usv_elem, "yaw", mode=step.yaw_mode)
            if step.yaw_value is not None:
                val_elem = ET.SubElement(yaw_elem, "value")
                val_elem.text = f"{step.yaw_value:.1f}"

            vel_elem = ET.SubElement(usv_elem, "velocity")
            val_elem = ET.SubElement(vel_elem, "value")
            val_elem.text = f"{step.velocity:.3f}"

            per_m = step.per_usv_maneuvers.get(usv_id)
            if per_m:
                maneuver_attrs = {"type": str(per_m["type"])}
                if per_m.get("circles") is not None:
                    maneuver_attrs["circles"] = str(abs(per_m["circles"]))
                if per_m.get("direction"):
                    maneuver_attrs["direction"] = str(per_m["direction"])
                if per_m.get("trigger_progress") is not None:
                    maneuver_attrs["trigger_progress"] = f"{float(per_m['trigger_progress']):.2f}"
                ET.SubElement(usv_elem, "maneuver", **maneuver_attrs)
            elif step.maneuver_type:
                maneuver_attrs = {"type": step.maneuver_type}
                if step.maneuver_circles is not None:
                    maneuver_attrs["circles"] = str(abs(step.maneuver_circles))
                if step.maneuver_direction:
                    maneuver_attrs["direction"] = step.maneuver_direction
                if step.maneuver_trigger_progress is not None:
                    maneuver_attrs["trigger_progress"] = f"{float(step.maneuver_trigger_progress):.2f}"
                ET.SubElement(usv_elem, "maneuver", **maneuver_attrs)

    # 格式化为带缩进的 XML
    rough_string = ET.tostring(root, encoding="unicode")
    parsed = minidom.parseString(rough_string)
    pretty = parsed.toprettyxml(indent="  ", encoding=None)
    # 去掉 minidom 添加的 XML 声明
    lines = pretty.split("\n")
    if lines and lines[0].startswith("<?xml"):
        lines[0] = '<?xml version="1.0" encoding="utf-8"?>'
    return "\n".join(ln for ln in lines if ln.strip())


def save_xml(xml_string: str, filepath: str) -> str:
    """保存 XML 到文件。"""
    os.makedirs(os.path.dirname(filepath) or ".", exist_ok=True)
    with open(filepath, "w", encoding="utf-8") as f:
        f.write(xml_string)
    return filepath


# ────────────────────── 主编排器 ──────────────────────

class Choreographer:
    """表演编排器 — 连接自然语言输入和 XML 输出的桥梁。"""

    def __init__(self, llm_base_url: str = "http://localhost:11434/v1",
                 llm_model: str = "gemma3:27b",
                 llm_api_key: str = "ollama"):
        self.llm = LLMClient(
            base_url=llm_base_url,
            model=llm_model,
            api_key=llm_api_key,
        )
        self._last_plan: Optional[ChoreographyPlan] = None
        self._last_xml: Optional[str] = None

    @property
    def last_plan(self) -> Optional[ChoreographyPlan]:
        return self._last_plan

    @property
    def last_xml(self) -> Optional[str]:
        return self._last_xml

    def generate_from_text(self, user_input: str,
                           usv_ids: Optional[List[str]] = None) -> str:
        """
        自然语言 → XML 全流程。

        Args:
            user_input: 用户的自然语言描述
            usv_ids: 可用的 USV ID 列表，会追加到提示词中

        Returns:
            生成的 XML 字符串
        """
        # 补充 USV 信息到用户输入
        enhanced_input = user_input
        if usv_ids:
            enhanced_input += f"\n\n可用的USV: {', '.join(usv_ids)}"

        # LLM 生成编排计划
        raw_response = self.llm.chat(SYSTEM_PROMPT, enhanced_input)
        logger.info(f"LLM 原始响应:\n{raw_response}")

        # 解析 JSON 计划
        plan = parse_plan_json(raw_response)

        # 如果用户指定了 USV IDs，覆盖 LLM 的选择
        if usv_ids:
            plan.usv_ids = usv_ids

        self._last_plan = plan

        # 计算坐标并生成 XML
        steps = plan_to_steps(plan)
        if not steps:
            raise ValueError("编排计划未生成任何有效步骤")

        xml_str = steps_to_xml(steps)
        self._last_xml = xml_str
        return xml_str

    def generate_from_plan(self, plan: ChoreographyPlan) -> str:
        """从编排计划直接生成 XML（跳过 LLM）。"""
        self._last_plan = plan
        steps = plan_to_steps(plan)
        if not steps:
            raise ValueError("编排计划未生成任何有效步骤")
        xml_str = steps_to_xml(steps)
        self._last_xml = xml_str
        return xml_str

    def quick_shape(self, shape: str, usv_ids: List[str],
                    **kwargs) -> str:
        """快速生成单个形状的 XML（不经过 LLM）。"""
        plan = ChoreographyPlan(
            title=f"{shape} 表演",
            usv_ids=usv_ids,
            segments=[SegmentPlan(
                type="path_trace",
                shape=shape,
                params=kwargs,
            )]
        )
        return self.generate_from_plan(plan)

    def quick_formation(self, formation: str, usv_ids: List[str],
                        **kwargs) -> str:
        """快速生成单个队形的 XML（不经过 LLM）。"""
        plan = ChoreographyPlan(
            title=f"{formation} 队形",
            usv_ids=usv_ids,
            segments=[SegmentPlan(
                type="formation",
                shape=formation,
                params=kwargs,
                nav_mode="sync",
            )]
        )
        return self.generate_from_plan(plan)


def build_heterogeneous_showcase_plan(
    usv_ids: Optional[List[str]] = None,
    vehicle_profiles: Optional[Dict[str, Dict[str, Any]]] = None,
) -> ChoreographyPlan:
    """
    内置四幕《海空极光交响》异构声光电示范剧目（可直接导出 XML 运行或预演）：
    - 第1幕：母舰立体护航同步集结 + 海空分层极光 (aurora_altitude)
    - 第2幕：3D 立体倾斜环绕 + 仿生海豚巡航翻滚 + 3D 球面涟漪 (ripple_3d)
    - 第3幕：立体皇冠/莲花绽放同步变阵 + 多米诺日落光波 (domino)
    - 第4幕：天地镜像收官 + 空间扫光 (spatial_wave)
    """
    ids = list(usv_ids or ["usv_01", "usv_02", "usv_03", "usv_04"])
    profiles = vehicle_profiles or {
        "usv_01": {"vehicle_type": "bionic_airship", "platform_mode": "3d", "default_altitude": 15.0},
        "usv_02": {"vehicle_type": "bionic_dolphin", "platform_mode": "3d", "default_altitude": 6.0},
        "usv_03": {"vehicle_type": "flying_sphere", "platform_mode": "3d", "default_altitude": 2.5},
        "usv_04": {"vehicle_type": "usv_diff", "platform_mode": "2d", "default_altitude": 0.0},
    }
    return ChoreographyPlan(
        title="海空极光交响（四幕异构立体大秀）",
        usv_ids=ids,
        vehicle_profiles=profiles,
        segments=[
            SegmentPlan(
                type="formation",
                shape="mothership_escort",
                params={"center": (0.0, 0.0), "radius": 18.0, "z_top": 15.0, "z_step": 4.5},
                velocity=0.8,
                nav_mode="sync",
                sync_timeout=60.0,
                led="aurora_altitude",
                description="第1幕：母舰高空就位，海空立体护航集结",
            ),
            SegmentPlan(
                type="path_trace",
                shape="vertical_orbit",
                params={"center": (0.0, 0.0), "radius": 16.0, "z_base": 6.0, "z_amp": 2.0, "num_points": 8},
                velocity=1.0,
                nav_mode="async",
                led="ripple_3d",
                maneuver_type="roll",
                maneuver_circles=1.0,
                maneuver_direction="positive",
                maneuver_trigger_progress=0.5,
                description="第2幕：立体环绕巡航，仿生海豚中段翻滚，全群3D涟漪光场",
            ),
            SegmentPlan(
                type="formation",
                shape="crown_3d",
                params={"center": (0.0, 0.0), "radius": 14.0, "z_base": 5.0, "z_amp": 2.5},
                velocity=0.8,
                nav_mode="sync",
                sync_timeout=60.0,
                led="domino",
                description="第3幕：立体皇冠同步绽放，多米诺日落接力光波",
            ),
            SegmentPlan(
                type="formation",
                shape="sky_water_mirror",
                params={"center": (0.0, 0.0), "radius": 12.0, "z_high": 9.5, "z_low": 2.0},
                velocity=0.6,
                nav_mode="terminal",
                led="spatial_wave",
                description="第4幕：天地镜像收官定格，赛博空间扫光",
            ),
        ],
    )
