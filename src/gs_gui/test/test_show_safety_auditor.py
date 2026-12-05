#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Focused unit tests for Phase 4 offline show safety auditor."""

from gs_gui.choreographer import Choreographer, build_heterogeneous_showcase_plan
from gs_gui.show_safety_auditor import audit_xml_show


def test_auditor_catches_collision_illegal_roll_2d_altitude_and_bad_led():
    bad_xml = """<?xml version="1.0" encoding="utf-8"?>
<cluster type="formation">
  <step number="1" nav_mode="sync">
    <usvs>
      <usv led="unknown_bogus_fx">
        <usv_id>usv_03</usv_id>
        <position><x>0.0</x><y>0.0</y><z>2.0</z></position>
        <maneuver type="roll" circles="1" direction="positive" />
      </usv>
      <usv led="aurora">
        <usv_id>usv_04</usv_id>
        <position><x>0.5</x><y>0.0</y><z>2.0</z></position>
      </usv>
    </usvs>
  </step>
</cluster>
"""
    profiles = {
        "usv_03": {"vehicle_type": "flying_sphere", "platform_mode": "3d", "safety_radius": 1.125},
        "usv_04": {"vehicle_type": "usv_diff", "platform_mode": "2d", "safety_radius": 0.375},
    }
    report = audit_xml_show(bad_xml, vehicle_profiles=profiles)
    assert not report.passed
    categories = {iss.category for iss in report.issues}
    assert "collision" in categories
    assert "roll_capability" in categories
    assert "altitude_2d" in categories
    assert "led_syntax" in categories


def test_auditor_passes_valid_heterogeneous_showcase_with_safe_radii():
    plan = build_heterogeneous_showcase_plan()
    xml_str = Choreographer().generate_from_plan(plan)
    # 赋予合理测试安全半径（1.5m~3m），验证剧本本身无翻滚越权、无2D高度违规、无非法LED
    profiles = {
        "usv_01": {"vehicle_type": "bionic_airship", "platform_mode": "3d", "safety_radius": 2.0},
        "usv_02": {"vehicle_type": "bionic_dolphin", "platform_mode": "3d", "safety_radius": 2.0},
        "usv_03": {"vehicle_type": "flying_sphere", "platform_mode": "3d", "safety_radius": 1.125},
        "usv_04": {"vehicle_type": "usv_diff", "platform_mode": "2d", "safety_radius": 0.375},
    }
    report = audit_xml_show(xml_str, vehicle_profiles=profiles)
    assert report.passed, report.format_summary()
    assert not report.issues
