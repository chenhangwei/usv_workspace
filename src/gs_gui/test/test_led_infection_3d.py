#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Focused unit tests for 3D LED infection and JSON LED command routing."""

import json
import queue
from types import SimpleNamespace

from gs_gui.command_processor import CommandProcessor
from gs_gui.led_infection import LedInfectionHandler


def _make_mock_node():
    node = SimpleNamespace()
    node.INFECTION_DISTANCE_SQUARED = 4.0
    node.usv_states = {}
    node._usv_current_led_state = {}
    node._usv_led_modes = {}
    node._usv_infection_sources = {}
    node._usv_infecting = set()
    node.publish_queue = queue.Queue()
    node.usv_manager = SimpleNamespace(led_pubs={'usv_01': 'pub_01', 'usv_02': 'pub_02'})
    return node


def test_3d_distance_prevents_surface_airship_false_infection():
    node = _make_mock_node()
    # 水平坐标完全重合 (0, 0)，但高度差 15m (0m 船 vs 15m 飞艇)
    node.usv_states = {
        'usv_01': {'namespace': 'usv_01', 'position': {'x': 0.0, 'y': 0.0, 'z': 15.0}, 'safety_radius': 1.0},
        'usv_02': {'namespace': 'usv_02', 'position': {'x': 0.0, 'y': 0.0, 'z': 0.0}, 'safety_radius': 0.375},
    }
    node._usv_current_led_state = {
        'usv_01': {'mode': 'solid', 'color': [0, 255, 200]},
        'usv_02': {'mode': 'solid', 'color': [255, 0, 0]},
    }
    handler = LedInfectionHandler(node)
    handler.check_usv_infect()

    assert len(node._usv_infecting) == 0
    assert node.publish_queue.empty()


def test_3d_infection_triggers_and_restores_via_clear_infect():
    node = _make_mock_node()
    node.usv_states = {
        'usv_01': {'namespace': 'usv_01', 'position': {'x': 0.0, 'y': 0.0, 'z': 2.0}},
        'usv_02': {'namespace': 'usv_02', 'position': {'x': 1.0, 'y': 0.0, 'z': 2.0}},
    }
    node._usv_current_led_state = {
        'usv_01': {'mode': 'solid', 'color': [0, 200, 255]},
        'usv_02': {'mode': 'solid', 'color': [255, 0, 0]},
    }
    handler = LedInfectionHandler(node)
    handler.check_usv_infect()

    assert 'usv_02' in node._usv_infecting
    assert not node.publish_queue.empty()

    # 移出 3D 距离范围后，应发送 clear_infect 无损恢复
    while not node.publish_queue.empty():
        node.publish_queue.get_nowait()

    node.usv_states['usv_02']['position'] = {'x': 10.0, 'y': 0.0, 'z': 2.0}
    handler.check_usv_infect()
    assert 'usv_02' not in node._usv_infecting
    pub, msg = node.publish_queue.get_nowait()
    assert pub == 'pub_02'
    assert msg.data == 'clear_infect'


def test_command_processor_identifies_json_and_preset_led_commands():
    cp = CommandProcessor(SimpleNamespace())
    assert cp._identify_command_type(json.dumps({'effect': 'ripple_3d', 'palette': 'aurora'})) == 'led'
    assert cp._identify_command_type('aurora') == 'led'
    assert cp._identify_command_type('breath_blue') == 'led'
    assert cp._identify_command_type('clear_infect') == 'led'
    assert cp._identify_command_type('sound_start') == 'sound'
