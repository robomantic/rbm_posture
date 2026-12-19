#!/usr/bin/env python3
# Copyright 2026 Gereon Buescher
# Copyright 2026 Robomantic
# SPDX-License-Identifier: GPL-2.0-only

import os
import sys
import tempfile
import unittest
from collections import OrderedDict

HERE = os.path.abspath(os.path.dirname(__file__))
SRC = os.path.abspath(os.path.join(HERE, '..', 'src'))
if SRC not in sys.path:
    sys.path.insert(0, SRC)

from sr_gui_cyberglove_calibrator.posture_calibration_core import (  # noqa: E402
    ADC_MAX,
    AutoRangeConfig,
    CalibrationError,
    SensorCalibrationState,
    merge_live_states,
    parse_calibration_xml,
    safe_write_calibration,
    validate_calibration_map,
)


class PostureCalibrationCorePwlTest(unittest.TestCase):
    def test_two_point_legacy_extrapolation_unchanged(self):
        state = SensorCalibrationState.from_points('MCP', [(1000.0, -30.0), (3000.0, 90.0)])
        self.assertTrue(state.supports_delta1_editing)
        self.assertEqual(state.interior_count, 0)
        self.assertAlmostEqual(state.local_angle(500.0), -60.0)
        self.assertAlmostEqual(state.local_angle(3500.0), 120.0)
        self.assertEqual(state.to_points(), [(1000.0, -30.0), (3000.0, 90.0)])

    def test_first_interior_uses_current_adc_and_is_neutral_inside_rom(self):
        state = SensorCalibrationState.from_points('MCP', [(1000.0, -30.0), (3000.0, 90.0)])
        before = [state.local_angle(raw) for raw in (1200.0, 2000.0, 2800.0)]
        state.raw_current = 2000.0
        role, point = state.add_interior()
        self.assertEqual(role, 'interior_1')
        self.assertEqual(point, (2000.0, 30.0))
        self.assertEqual(before, [state.local_angle(raw) for raw in (1200.0, 2000.0, 2800.0)])
        self.assertAlmostEqual(state.local_angle(500.0), -30.0)
        self.assertAlmostEqual(state.local_angle(3500.0), 90.0)

    def test_additional_interior_uses_widest_free_raw_interval(self):
        state = SensorCalibrationState.from_points('MCP', [(1000.0, -30.0), (3000.0, 90.0)])
        state.raw_current = 2000.0
        state.add_interior()
        state.set_angle_for_role('interior_1', 45.0)
        before = [state.local_angle(raw) for raw in (1250.0, 1500.0, 1750.0, 2500.0)]
        role, point = state.add_interior()
        self.assertEqual(role, 'interior_1')
        self.assertAlmostEqual(point[0], 1500.0)
        self.assertAlmostEqual(point[1], 7.5)
        self.assertEqual([p[0] for p in state.to_points()], [1000.0, 1500.0, 2000.0, 3000.0])
        self.assertEqual(before, [state.local_angle(raw) for raw in (1250.0, 1500.0, 1750.0, 2500.0)])

    def test_reversed_polarity_multiple_nodes(self):
        state = SensorCalibrationState.from_points('MCP', [(3200.0, -30.0), (1000.0, 90.0)])
        state.raw_current = 2100.0
        state.add_interior()
        self.assertTrue(state.is_inverted)
        self.assertEqual([p[0] for p in state.to_points()], [3200.0, 2100.0, 1000.0])
        role, point = state.add_interior()
        self.assertEqual(role, 'interior_1')
        self.assertAlmostEqual(point[0], 2650.0)
        self.assertEqual([p[0] for p in state.to_points()], [3200.0, 2650.0, 2100.0, 1000.0])
        state.set_raw_for_role('interior_2', 2200.0)
        state.set_angle_for_role('interior_2', 5.0)
        self.assertAlmostEqual(state.local_angle(2200.0), 5.0)

    def test_interior_nodes_cannot_cross_neighbours(self):
        state = SensorCalibrationState.from_points(
            'MCP', [(1000.0, -30.0), (1500.0, 0.0), (2200.0, 30.0), (3000.0, 90.0)]
        )
        with self.assertRaises(CalibrationError):
            state.set_raw_for_role('interior_1', 2300.0)
        with self.assertRaises(CalibrationError):
            state.set_angle_for_role('interior_2', -5.0)
        with self.assertRaises(CalibrationError):
            state.set_raw_for_role('rom_min', 1600.0)

    def test_rom_angle_roles_cannot_cross_interior_nodes(self):
        state = SensorCalibrationState.from_points(
            'MCP', [(1000.0, -30.0), (1500.0, 0.0), (2200.0, 30.0), (3000.0, 90.0)]
        )
        with self.assertRaises(CalibrationError):
            state.set_angle_for_role('rom_min', 10.0)
        with self.assertRaises(CalibrationError):
            state.set_angle_for_role('rom_max', 20.0)

    def test_remove_selected_interior_compacts_roles_and_final_removal_restores_extrapolation(self):
        state = SensorCalibrationState.from_points(
            'MCP', [(1000.0, -30.0), (1500.0, 0.0), (2200.0, 30.0), (3000.0, 90.0)]
        )
        self.assertTrue(state.remove_interior('interior_1'))
        self.assertEqual(state.raw_nodes(), [('rom_min', 1000.0), ('interior_1', 2200.0), ('rom_max', 3000.0)])
        self.assertTrue(state.remove_interior('interior_1'))
        self.assertEqual(state.interior_count, 0)
        self.assertAlmostEqual(state.local_angle(3500.0), 120.0)

    def test_five_point_round_trip(self):
        calibration = OrderedDict([
            ('MCP', [(800.0, -50.0), (1200.0, -30.0), (2000.0, 0.0), (3000.0, 90.0), (3500.0, 100.0)]),
            ('PIP', [(3300.0, 0.0), (1200.0, 100.0)]),
        ])
        self.assertEqual(validate_calibration_map(calibration), [])
        with tempfile.TemporaryDirectory() as directory:
            path = os.path.join(directory, 'bend.cal')
            safe_write_calibration(path, calibration)
            loaded = parse_calibration_xml(path)
        self.assertEqual(loaded, calibration)

    def test_invalid_non_monotonic_map_rejected(self):
        calibration = OrderedDict([
            ('MCP', [(1000.0, -30.0), (2500.0, 0.0), (2000.0, 90.0)]),
        ])
        errors = validate_calibration_map(calibration)
        self.assertTrue(any('strictly monotonic' in error for error in errors))

    def test_monotonic_legacy_four_point_becomes_role_editable(self):
        points = [(100.0, -30.0), (900.0, 0.0), (1800.0, 40.0), (3000.0, 90.0)]
        state = SensorCalibrationState.from_points('legacy', points)
        self.assertTrue(state.supports_delta1_editing)
        self.assertEqual(state.interior_count, 2)
        self.assertEqual(state.to_points(), points)

    def test_non_role_resolvable_legacy_points_are_preserved_read_only(self):
        points = [(100.0, -30.0), (1800.0, 40.0), (900.0, 50.0), (3000.0, 90.0)]
        state = SensorCalibrationState.from_points('legacy', points)
        self.assertFalse(state.supports_delta1_editing)
        base = OrderedDict([('legacy', list(points))])
        merged = merge_live_states(base, OrderedDict([('legacy', state)]))
        self.assertEqual(merged['legacy'], points)

    def test_auto_narrow_never_crosses_nearest_interior_nodes(self):
        state = SensorCalibrationState.from_points(
            'MCP', [(1000.0, -30.0), (1500.0, 0.0), (2500.0, 45.0), (3000.0, 90.0)]
        )
        cfg = AutoRangeConfig(
            persistence_s=0.0,
            expansion_epsilon_adc=0.0,
            contraction_enabled=True,
            contraction_rate_adc_s=5000.0,
            min_span_adc=1.0,
        )
        state.last_auto_update_time = 0.0
        state.update_auto(2000.0, 1.0, cfg)
        low, high = sorted((state.raw_a, state.raw_b))
        self.assertLessEqual(low, 1499.0)
        self.assertGreaterEqual(high, 2501.0)

    def test_collapse_does_not_delete_interior_nodes(self):
        state = SensorCalibrationState.from_points(
            'MCP', [(1000.0, -30.0), (1500.0, 0.0), (2500.0, 45.0), (3000.0, 90.0)]
        )
        state.raw_current = 2200.0
        before = state.to_points()
        self.assertFalse(state.collapse_to_current())
        self.assertEqual(state.to_points(), before)

    def test_inversion_mirrors_raw_coordinates_and_preserves_angles(self):
        original = [(800.0, -30.0), (1500.0, 0.0), (2200.0, 45.0), (3200.0, 90.0)]
        state = SensorCalibrationState.from_points('MCP', original)
        self.assertFalse(state.is_inverted)
        state.invert_raw()
        self.assertTrue(state.is_inverted)
        expected_raws = [ADC_MAX - p[0] for p in original]
        self.assertEqual([p[0] for p in state.to_points()], expected_raws)
        self.assertEqual([p[1] for p in state.to_points()], [p[1] for p in original])
        state.invert_raw()
        self.assertFalse(state.is_inverted)
        for got, expected in zip(state.to_points(), original):
            self.assertAlmostEqual(got[0], expected[0])
            self.assertAlmostEqual(got[1], expected[1])

    def test_explicit_interior_insertion_can_target_a_free_location(self):
        state = SensorCalibrationState.from_points('MCP', [(1000.0, -30.0), (3000.0, 90.0)])
        role, point = state.add_interior(raw=1750.0)
        self.assertEqual(role, 'interior_1')
        self.assertAlmostEqual(point[0], 1750.0)
        self.assertAlmostEqual(point[1], 15.0)


if __name__ == '__main__':
    unittest.main(verbosity=2)
