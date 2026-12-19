#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Dependency-light source checks for D145b GUI finishing fixes."""

import ast
from pathlib import Path
import unittest

PKG = Path(__file__).resolve().parents[1]
CAL = PKG / "src" / "sr_gui_cyberglove_calibrator" / "cyberglove_calibrator.py"


def function_source(path, name):
    text = path.read_text(encoding="utf-8")
    tree = ast.parse(text)
    matches = []
    for node in ast.walk(tree):
        if isinstance(node, (ast.FunctionDef, ast.AsyncFunctionDef)) and node.name == name:
            lines = text.splitlines()
            matches.append("\n".join(lines[node.lineno - 1: node.end_lineno]))
    if not matches:
        raise AssertionError("function not found: %s" % name)
    return matches[-1]


class D145bSurfaceFinishTest(unittest.TestCase):
    def test_exact_editor_respects_hidden_column_on_node_selection(self):
        enabled = function_source(CAL, "_update_enabled_state")
        visibility = function_source(CAL, "sync_cell_visibility")
        apply_cols = function_source(CAL, "_apply_column_visibility")
        self.assertIn("self.sync_cell_visibility()", enabled)
        self.assertIn("self._table.isColumnHidden(col)", visibility)
        self.assertIn("(4, self.exact_widget)", visibility)
        self.assertIn("row.sync_cell_visibility()", apply_cols)
        self.assertNotIn("widget.setVisible(not compact)", enabled)

    def test_per_row_revert_is_enabled_only_for_changed_calibration(self):
        dirty = function_source(CAL, "_row_calibration_dirty")
        refresh = function_source(CAL, "_refresh_row_revert_state")
        body = function_source(CAL, "_update_enabled_state")
        self.assertIn("self.state.to_points() != self.baseline_points", dirty)
        self.assertIn("self.reset_button.setEnabled(bool(sensor_active and self._row_calibration_dirty()))", refresh)
        self.assertIn("self._refresh_row_revert_state()", body)

    def test_auto_narrow_rate_is_integer_display(self):
        text = CAL.read_text(encoding="utf-8")
        self.assertIn("self.narrow_rate.setDecimals(0)", text)
        self.assertIn("self.narrow_rate.setSingleStep(1.0)", text)
        self.assertIn('self.narrow_rate.setSuffix(" ADC/s")', text)

    def test_calibration_auto_controls_have_user_tooltips(self):
        text = CAL.read_text(encoding="utf-8")
        self.assertIn("self.narrow_enabled.setToolTip", text)
        self.assertIn("self.narrow_rate.setToolTip", text)
        self.assertIn("self.collapse_button.setToolTip", text)
        self.assertIn("outer raw-ADC range", text)
        self.assertIn("sensors with interior nodes are left unchanged", text)

    def test_main_persistence_and_task_actions_have_user_tooltips(self):
        text = CAL.read_text(encoding="utf-8")
        for token in (
            "self.reset_button.setToolTip",
            "self.load_button.setToolTip",
            "self.save_button.setToolTip",
            "self.export_button.setToolTip",
            "self.columns_button.setToolTip",
            "self.mapping_load_button.setToolTip",
            "self.mapping_revert_button.setToolTip",
            "self.mapping_save_button.setToolTip",
            "self.kinematic_open_button.setToolTip",
            "self.kinematic_validate_button.setToolTip",
            "self.kinematic_save_draft_button.setToolTip",
            "self.kinematic_revert_button.setToolTip",
        ):
            self.assertIn(token, text)

    def test_tiny_map_has_a_compact_expand_restore_control(self):
        helper = function_source(CAL, "_set_hand_map_open_visual")
        self.assertIn("button.setToolTip", helper)
        self.assertIn("Open large hand/sensor map", helper)
        self.assertIn("Hide large hand/sensor map", helper)

    def test_expert_help_debug_controls_have_concise_user_tooltips(self):
        text = CAL.read_text(encoding="utf-8")
        self.assertIn("self.instructions_toggle.setToolTip", text)
        self.assertIn("self.debug_toggle.setToolTip", text)
        self.assertIn("self.expert_toggle.setToolTip", text)
        self.assertEqual(text.count("self.expert_toggle.setToolTip"), 1)


if __name__ == "__main__":
    unittest.main()
