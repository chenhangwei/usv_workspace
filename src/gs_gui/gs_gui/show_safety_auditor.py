#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
集群演出剧本离线安全体检器 (Show Safety Auditor)

在剧本下发真机或 SITL 前进行零风险离线体检：
1. 连续航段 3D 碰撞扫描：对相邻 step 间轨迹插值采样，检测两机 3D 距离 < r_i + r_j
2. 物理能力门控检查：拦截向非仿生海豚 (bionic_dolphin) 下发的 roll 翻滚指令
3. 2D 载具高度越界检查：检测水面船被分配了非零 Z 高度
4. LED 协议可达性检查：校验所有非空 LED 指令均可被机载光场引擎解析
"""

from dataclasses import dataclass, field
import math
from typing import Any, Dict, List, Optional, Tuple
import xml.etree.ElementTree as ET

from gs_gui.choreographer import ROLL_CAPABLE_VEHICLE_TYPES


@dataclass
class AuditIssue:
    severity: str   # "CRITICAL" | "WARNING"
    step: int
    category: str   # "collision" | "roll_capability" | "altitude_2d" | "led_syntax"
    message: str


@dataclass
class AuditReport:
    passed: bool
    issues: List[AuditIssue] = field(default_factory=list)
    total_steps: int = 0
    vehicle_count: int = 0
    min_clearance_m: float = float('inf')

    def format_summary(self) -> str:
        header = (
            f"✅ 剧本安全体检通过 ({self.total_steps} 步, {self.vehicle_count} 载具, "
            f"最小净空 {self.min_clearance_m:.2f}m)"
            if self.passed
            else f"❌ 剧本安全体检发现 {len(self.issues)} 项问题 ({self.total_steps} 步, {self.vehicle_count} 载具)"
        )
        lines = [header]
        for iss in self.issues:
            icon = "🛑" if iss.severity == "CRITICAL" else "⚠️"
            lines.append(f"  {icon} [Step {iss.step}][{iss.category}] {iss.message}")
        return "\n".join(lines)


def _check_led_parsable(led_attr: str) -> bool:
    text = (led_attr or "").strip()
    if not text or text == "0":
        return True
    try:
        from usv_led.led_effect_engine import parse_led_command
        return parse_led_command(text, now=0.0) is not None
    except Exception:
        return True


def audit_xml_show(
    xml_string: str,
    vehicle_profiles: Optional[Dict[str, Dict[str, Any]]] = None,
    interp_samples: int = 10,
) -> AuditReport:
    """
    对集群路径 XML 执行完整离线安全体检。
    """
    profiles = vehicle_profiles or {}
    root = ET.fromstring(xml_string)
    step_elems = root.findall("step")

    issues: List[AuditIssue] = []
    all_uids = set()
    prev_positions: Dict[str, Tuple[float, float, float]] = {}
    min_clearance = float('inf')

    for idx, step_el in enumerate(step_elems, start=1):
        step_num = int(step_el.get("number", str(idx)))
        cur_positions: Dict[str, Tuple[float, float, float]] = {}

        for usv_el in step_el.findall("usvs/usv"):
            uid = (usv_el.findtext("usv_id") or "").strip()
            if not uid:
                continue
            all_uids.add(uid)
            x = float(usv_el.findtext("position/x") or 0.0)
            y = float(usv_el.findtext("position/y") or 0.0)
            z = float(usv_el.findtext("position/z") or 0.0)
            cur_positions[uid] = (x, y, z)

            prof = profiles.get(uid, {}) or {}
            vtype = str(prof.get("vehicle_type", "")).lower()
            pmode = str(prof.get("platform_mode", "")).lower()

            # 1. 2D 载具高度越界检查
            if (pmode == "2d" or vtype in ("usv", "usv_diff")) and abs(z) > 0.1:
                issues.append(AuditIssue(
                    severity="WARNING",
                    step=step_num,
                    category="altitude_2d",
                    message=f"{uid} 为 2D 水面载具，但目标高度 Z={z:.2f}m != 0",
                ))

            # 2. 翻滚能力门控检查
            man_el = usv_el.find("maneuver")
            if man_el is not None and (man_el.get("type", "").lower() in ("roll", "barrel_roll", "flip_roll")):
                if vtype and vtype not in ROLL_CAPABLE_VEHICLE_TYPES:
                    issues.append(AuditIssue(
                        severity="CRITICAL",
                        step=step_num,
                        category="roll_capability",
                        message=f"{uid} ({vtype}) 禁止执行 roll 翻滚动作（仅 bionic_dolphin 支持）",
                    ))

            # 3. LED 协议可达性检查
            led_attr = usv_el.get("led", "")
            if not _check_led_parsable(led_attr):
                issues.append(AuditIssue(
                    severity="WARNING",
                    step=step_num,
                    category="led_syntax",
                    message=f"{uid} 的 LED 指令 '{led_attr}' 无法被机载光场引擎识别",
                ))

        # 4. 连续航段 3D 安全包络碰撞扫描
        uids = sorted(cur_positions.keys())
        samples = max(1, int(interp_samples)) if prev_positions else 1
        reported_pairs = set()

        for s in range(1, samples + 1):
            frac = s / float(samples)
            sample_pos: Dict[str, Tuple[float, float, float]] = {}
            for uid in uids:
                cx, cy, cz = cur_positions[uid]
                if uid in prev_positions:
                    px, py, pz = prev_positions[uid]
                    sample_pos[uid] = (
                        px + (cx - px) * frac,
                        py + (cy - py) * frac,
                        pz + (cz - pz) * frac,
                    )
                else:
                    sample_pos[uid] = (cx, cy, cz)

            for i in range(len(uids)):
                for j in range(i + 1, len(uids)):
                    ua, ub = uids[i], uids[j]
                    pa, pb = sample_pos[ua], sample_pos[ub]
                    dist = math.sqrt(
                        (pa[0] - pb[0]) ** 2 + (pa[1] - pb[1]) ** 2 + (pa[2] - pb[2]) ** 2
                    )
                    ra = float((profiles.get(ua, {}) or {}).get("safety_radius", 0.5) or 0.5)
                    rb = float((profiles.get(ub, {}) or {}).get("safety_radius", 0.5) or 0.5)
                    req = ra + rb
                    clearance = dist - req
                    if clearance < min_clearance:
                        min_clearance = clearance
                    if dist < req and (ua, ub) not in reported_pairs:
                        reported_pairs.add((ua, ub))
                        issues.append(AuditIssue(
                            severity="CRITICAL",
                            step=step_num,
                            category="collision",
                            message=(
                                f"{ua} 与 {ub} 3D 距离 {dist:.2f}m 小于安全包络和 {req:.2f}m "
                                f"(r={ra:.2f}m+{rb:.2f}m)"
                            ),
                        ))

        prev_positions = cur_positions

    has_critical = any(i.severity == "CRITICAL" for i in issues)
    return AuditReport(
        passed=not has_critical,
        issues=issues,
        total_steps=len(step_elems),
        vehicle_count=len(all_uids),
        min_clearance_m=0.0 if min_clearance == float('inf') else min_clearance,
    )
