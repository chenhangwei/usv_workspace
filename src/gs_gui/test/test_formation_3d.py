#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Focused unit tests for Phase 2 3D heterogeneous formation geometry & morphing."""

import math

from common_utils.formation_geometry import (
    DynamicFormationParams,
    FormationCalculator,
    FormationOffset,
    FormationType,
    FormationYawMode,
    apply_dynamic_modifiers,
    assign_followers_to_slots,
    compute_desired_yaw,
    smoothstep_offset,
    validate_heterogeneous_spacing,
)


def test_3d_heterogeneous_formations_have_vertical_structure():
    mothership = FormationCalculator.compute_offsets(FormationType.MOTHERSHIP_ESCORT, 4, 6.0, 6.0, 2.5)
    assert len(mothership) == 4
    zs = {round(o.vertical, 2) for o in mothership}
    assert zs == {-2.5, -5.0}

    mirror = FormationCalculator.compute_offsets(FormationType.SKY_WATER_MIRROR, 4, 5.0, 5.0, 3.0)
    assert [o.vertical for o in mirror] == [3.0, -3.0, 3.0, -3.0]

    helix = FormationCalculator.compute_offsets(FormationType.HELIX_3D, 4, 4.0, 4.0, 1.5)
    assert helix[0].vertical < helix[1].vertical < helix[2].vertical < helix[3].vertical

    crown = FormationCalculator.compute_offsets(FormationType.CROWN_3D, 4, 5.0, 5.0, 2.0)
    assert crown[0].vertical > 0.0 and crown[1].vertical < 0.0


def test_dynamic_modifiers_orbit_breathing_and_3d_wave():
    base = FormationOffset(along=4.0, cross=0.0, vertical=0.0)
    dyn = DynamicFormationParams(
        orbit_angular_vel=math.pi / 2.0,
        breathing_amp=0.25,
        breathing_period=4.0,
        wave_3d_amp=1.0,
        wave_3d_period=4.0,
    )
    out = apply_dynamic_modifiers(base, FormationType.ESCORT, 0, 4.0, elapsed=1.0, dyn=dyn)
    assert abs(out.along) < 1e-5
    assert abs(out.cross - 5.0) < 1e-4
    assert abs(out.vertical - 1.0) < 1e-4


def test_smoothstep_morph_and_altitude_stagger():
    old = FormationOffset(-2.0, -2.0, 0.0)
    new = FormationOffset(-2.0, 2.0, 0.0)

    mid = smoothstep_offset(old, new, 0.5, stagger_dz=1.0)
    assert abs(mid.cross) < 1e-6
    assert abs(mid.vertical - 1.0) < 1e-6

    end = smoothstep_offset(old, new, 1.0, stagger_dz=1.0)
    assert abs(end.cross - 2.0) < 1e-6
    assert abs(end.vertical) < 1e-6


def test_optimal_slot_assignment_avoids_crossing_and_respects_2d_boat():
    followers = ['usv_02', 'usv_03', 'usv_04']
    current_pos = {
        'usv_02': (10.0, 0.0, 6.0),
        'usv_03': (-10.0, 0.0, 2.0),
        'usv_04': (0.0, -5.0, 0.0),
    }
    slots = [
        (-9.0, 0.0, 2.5),
        (9.0, 0.0, 6.0),
        (0.0, -4.0, 0.0),
    ]
    pmodes = {'usv_02': '3d', 'usv_03': '3d', 'usv_04': '2d'}

    ordered = assign_followers_to_slots(followers, current_pos, slots, pmodes)
    assert ordered == ['usv_03', 'usv_02', 'usv_04']


def test_heterogeneous_safety_envelope_and_yaw_modes():
    tight = FormationCalculator.compute_offsets(FormationType.ESCORT, 2, 5.0, 5.0, 0.0)
    ok, scale = validate_heterogeneous_spacing(tight, follower_radii=[3.125, 1.125], leader_radius=17.5)
    assert not ok
    assert scale > 4.0

    yaw_in, enable_in = compute_desired_yaw(FormationYawMode.INWARD, 0.0, (0.0, 0.0), (5.0, 0.0))
    assert enable_in is True
    assert abs(abs(yaw_in) - math.pi) < 1e-5
