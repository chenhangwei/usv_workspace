#!/usr/bin/env python3
# -*- coding: utf-8 -*-
#
# Copyright (c) 2026 chenhangwei
# 
# This file is part of the USV Workspace project.
# 
# Implementation of   init  .
#
# Author: chenhangwei
# Date: 2026-01-26
"""
Common utilities package for USV project.

This package provides reusable utility classes for:
- Parameter loading with validation
- Resource management (serial ports, processes)
- Thread safety decorators
- Performance monitoring
"""

__version__ = '1.0.0'

from .param_loader import ParamLoader, ParamValidator
from .serial_manager import SerialResourceManager
from .process_tracker import ProcessTracker
from .thread_safety import thread_safe, ThreadSafeDict
from .geo_utils import GeoUtils
from .terrain_map import (
    CorridorObstacle,
    DEFAULT_OBSTACLE_HEIGHT_M,
    DEFAULT_OBSTACLE_RADIUS_M,
    OfflineTerrainManager,
    PointObstacle,
    ProfileSample,
    WaypointAltitudeCheck,
)
from .formation_geometry import (
    DynamicFormationParams,
    FormationCalculator,
    FormationOffset,
    FormationType,
    FormationYawMode,
    apply_dynamic_modifiers,
    assign_followers_to_slots,
    compute_desired_yaw,
    local_offset_to_enu,
    smoothstep_offset,
    validate_heterogeneous_spacing,
)

__all__ = [
    'ParamLoader',
    'ParamValidator',
    'SerialResourceManager',
    'ProcessTracker',
    'thread_safe',
    'ThreadSafeDict',
    'GeoUtils',
    'CorridorObstacle',
    'DEFAULT_OBSTACLE_HEIGHT_M',
    'DEFAULT_OBSTACLE_RADIUS_M',
    'OfflineTerrainManager',
    'PointObstacle',
    'ProfileSample',
    'WaypointAltitudeCheck',
    'DynamicFormationParams',
    'FormationCalculator',
    'FormationOffset',
    'FormationType',
    'FormationYawMode',
    'apply_dynamic_modifiers',
    'assign_followers_to_slots',
    'compute_desired_yaw',
    'local_offset_to_enu',
    'smoothstep_offset',
    'validate_heterogeneous_spacing',
]
