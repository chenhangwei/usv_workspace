#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Focused end-to-end tests for Phase 3 3D choreography, capability gating & LED XML round-trip."""

import json
import tempfile
import xml.etree.ElementTree as ET

from gs_gui.choreographer import (
    Choreographer,
    build_heterogeneous_showcase_plan,
)
from gs_gui.cluster_task_manager import ClusterTaskManager
from gs_gui.shape_library import (
    FORMATION_REGISTRY,
    SHAPE_REGISTRY,
    dolphin_wave_3d,
    formation_mothership_escort,
    helix_3d,
)
from usv_led.led_effect_engine import parse_led_command


def test_3d_shapes_and_formations_registered_with_altitude():
    for key in ("helix_3d", "dolphin_wave_3d", "vertical_orbit"):
        assert key in SHAPE_REGISTRY
    for key in ("helix_3d", "crown_3d", "mothership_escort", "sky_water_mirror"):
        assert key in FORMATION_REGISTRY

    h_pts = helix_3d((0.0, 0.0), radius=6.0, z_start=2.0, z_end=10.0, num_points=10)
    assert h_pts[0].z == 2.0 and h_pts[-1].z == 10.0

    d_pts = dolphin_wave_3d((-10.0, 0.0), (10.0, 0.0), z_base=6.0, z_amp=2.0, num_points=12)
    assert max(p.z for p in d_pts) > 6.5 and min(p.z for p in d_pts) < 5.5

    m_pts = formation_mothership_escort((0.0, 0.0), radius=12.0, count=4, z_top=15.0, z_step=4.0)
    assert m_pts[0].z == 15.0 and any(p.z < 12.0 for p in m_pts[1:])


def test_heterogeneous_showcase_roll_gating_and_led_xml_roundtrip():
    plan = build_heterogeneous_showcase_plan()
    choreo = Choreographer()
    xml_str = choreo.generate_from_plan(plan)

    root = ET.fromstring(xml_str)
    steps = root.findall("step")
    assert len(steps) >= 4

    dolphin_rolls = 0
    for step in steps:
        for usv in step.findall("usvs/usv"):
            uid = usv.findtext("usv_id")
            z_val = float(usv.findtext("position/z"))
            led_attr = usv.get("led", "")
            maneuver = usv.find("maneuver")

            # 2D 水面船全程 z == 0.0
            if uid == "usv_04":
                assert abs(z_val) < 1e-6

            # 只有仿生海豚 (usv_02) 允许执行 roll 翻滚，飞行球/飞艇/水面船严禁翻滚
            if maneuver is not None and maneuver.get("type") == "roll":
                assert uid == "usv_02"
                dolphin_rolls += 1

            # XML 中的 LED 属性必须可被机载光场引擎无损解析
            spec = parse_led_command(led_attr, now=100.0)
            assert spec is not None
            assert spec.effect in ("aurora_altitude", "ripple_3d", "domino", "spatial_wave")

    assert dolphin_rolls == 1

    # 端到端验证 ClusterTaskManager._parse_xml_content 能够无报错解析生成的 XML
    with tempfile.NamedTemporaryFile(mode="w", suffix=".xml", encoding="utf-8", delete=True) as f:
        f.write(xml_str)
        f.flush()
        mgr = ClusterTaskManager(None, lambda *_: None, lambda *_: None)
        parsed = mgr._parse_xml_content(f.name)
        assert len(parsed) == len(steps) * 4
        # 确认解析出的海豚翻滚 maneuver_type == 2 且 LED JSON 保留完整
        roll_items = [item for item in parsed if item.get("maneuver_type") == 2]
        assert len(roll_items) == 1
        assert roll_items[0]["usv_id"] == "usv_02"
        led_payload = json.loads(roll_items[0]["led"])
        assert led_payload["effect"] == "ripple_3d"
