#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Dependency-light source checks for D144a surface refinement."""

import ast
from pathlib import Path
import unittest

PKG = Path(__file__).resolve().parents[1]
CAL = PKG / "src" / "sr_gui_cyberglove_calibrator" / "cyberglove_calibrator.py"


def function_source(path, name):
    text = path.read_text(encoding="utf-8")
    tree = ast.parse(text)
    for node in ast.walk(tree):
        if isinstance(node, (ast.FunctionDef, ast.AsyncFunctionDef)) and node.name == name:
            lines = text.splitlines()
            return "\n".join(lines[node.lineno - 1: node.end_lineno])
    raise AssertionError("function not found: %s" % name)


class D144aSurfaceRefinementTest(unittest.TestCase):
    def test_tabs_have_user_facing_individual_help_and_hw_label(self):
        text = CAL.read_text(encoding="utf-8")
        self.assertIn('self.task_tabs.addTab("HW Ch. Mapping")', text)
        self.assertIn("setTabToolTip(0", text)
        self.assertIn("setTabToolTip(1", text)
        self.assertIn("setTabToolTip(2", text)
        self.assertNotIn("all tabs reuse the same sensor table and state", text)

    def test_tab_strip_uses_native_full_width_qtabbar_baseline(self):
        text = CAL.read_text(encoding="utf-8")
        self.assertIn("self.task_tabs.setDrawBase(True)", text)
        self.assertIn("self.task_tabs.setSizePolicy(QtWidgets.QSizePolicy.Expanding, QtWidgets.QSizePolicy.Fixed)", text)
        self.assertIn("tab_line.addWidget(self.task_tabs, 1)", text)
        self.assertNotIn("self.task_tab_rule = QtWidgets.QFrame()", text)
        self.assertNotIn("self.task_tab_rule_tail", text)

    def test_expert_parameters_are_compact_unboxed_top_band_controls(self):
        text = CAL.read_text(encoding="utf-8")
        self.assertIn("self.proto_group = QtWidgets.QWidget()", text)
        self.assertNotIn('QtWidgets.QGroupBox("Expert parameters")', text)
        self.assertIn("tl.addWidget(self.proto_group", text)
        self.assertIn('self.columns_button.setText("Columns…")', text)

    def test_each_task_has_independent_column_state(self):
        text = CAL.read_text(encoding="utf-8")
        self.assertIn("self._task_column_states", text)
        self.assertIn("0: (True, True, True, True)", text)
        self.assertIn("1: (False, False, False, False)", text)
        self.assertIn("2: (False, True, False, False)", text)
        self.assertIn("columns_{}_{}", text)
        body = function_source(CAL, "_set_task_mode")
        self.assertIn("self._capture_task_column_state(old_mode)", body)
        self.assertIn("self._load_task_column_state(index)", body)

    def test_kinematic_mode_no_longer_overwrites_other_task_column_preferences(self):
        body = function_source(CAL, "_set_kinematic_mapping_enabled")
        self.assertNotIn("_kinematic_saved_columns", body)
        self.assertNotIn("action.setChecked(False)", body)

    def test_disabled_calibration_flags_use_disabled_palette_not_blue(self):
        body = function_source(CAL, "paintEvent")
        # MappingBar.paintEvent is the first paintEvent in this module containing flag_colour.
        self.assertIn("QPalette.Disabled", CAL.read_text(encoding="utf-8"))
        text = CAL.read_text(encoding="utf-8")
        self.assertIn("flag_colour = FLAG_BLUE if self.isEnabled() else", text)
        self.assertIn("self.isEnabled() and role == self._selected_role", text)


if __name__ == "__main__":
    unittest.main()
