#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Dependency-light source checks for D144 shared task tabs."""

import ast
from pathlib import Path
import unittest

PKG = Path(__file__).resolve().parents[1]
CAL = PKG / "src" / "sr_gui_cyberglove_calibrator" / "cyberglove_calibrator.py"
HAND = PKG / "src" / "sr_gui_cyberglove_calibrator" / "posture_hand_svg.py"


def function_source(path, name):
    text = path.read_text(encoding="utf-8")
    tree = ast.parse(text)
    for node in ast.walk(tree):
        if isinstance(node, (ast.FunctionDef, ast.AsyncFunctionDef)) and node.name == name:
            lines = text.splitlines()
            return "\n".join(lines[node.lineno - 1: node.end_lineno])
    raise AssertionError("function not found: %s" % name)


class D144TaskTabsTest(unittest.TestCase):
    def test_task_selector_is_tab_bar_not_three_full_tab_pages(self):
        text = CAL.read_text(encoding="utf-8")
        self.assertIn("self.task_tabs = QtWidgets.QTabBar()", text)
        self.assertIn('self.task_tabs.addTab("Calibration")', text)
        self.assertIn('self.task_tabs.addTab("Kinematic Mapping")', text)
        self.assertIn('self.task_tabs.addTab("HW Ch. Mapping")', text)
        self.assertNotIn("self.task_tabs = QtWidgets.QTabWidget()", text)
        self.assertEqual(text.count("self.calibration_table = QtWidgets.QTableWidget"), 1)

    def test_calibration_is_default_and_tabs_drive_existing_mode_controllers(self):
        text = CAL.read_text(encoding="utf-8")
        self.assertIn("self.task_tabs.setCurrentIndex(0)", text)
        body = function_source(CAL, "_set_task_mode")
        self.assertIn("self.kinematic_mapping_box.setChecked(index == 1)", body)
        self.assertIn("self.remap_unlock.setChecked(index == 2)", body)
        self.assertIn("self.mode_storage_stack.setCurrentIndex(index)", body)

    def test_storage_rows_share_one_fixed_stack_slot(self):
        text = CAL.read_text(encoding="utf-8")
        self.assertIn("self.mode_storage_stack = QtWidgets.QStackedWidget()", text)
        self.assertIn("self.mode_storage_stack.addWidget(self.calibration_storage)", text)
        self.assertIn("self.mode_storage_stack.addWidget(self.kinematic_controls)", text)
        self.assertIn("self.mode_storage_stack.addWidget(self.mapping_controls)", text)

    def test_expert_is_capability_gate_not_table_visibility_gate(self):
        body = function_source(CAL, "_set_expert_visible")
        self.assertIn("self.expert_container.setVisible(True)", body)
        self.assertIn("self.task_tabs.setTabEnabled(1, visible)", body)
        self.assertIn("self.task_tabs.setTabEnabled(2, visible)", body)
        self.assertIn("self.proto_group.setVisible", body)
        self.assertNotIn("self.expert_container.setVisible(visible)", body)

    def test_hand_map_editing_is_available_only_in_kinematic_task(self):
        body = function_source(CAL, "_ensure_hand_map_dialog")
        self.assertIn('getattr(self, "_task_mode", 0) == 1', body)
        self.assertIn("dialog.set_task_editor_available(edit_mapping)", body)

    def test_non_kinematic_hand_map_keeps_inspection_but_disables_mutation_tabs(self):
        body = function_source(HAND, "set_task_editor_available")
        self.assertIn("self.set_layout_available(available)", body)
        self.assertIn("self.ports_box.setEnabled(True)", body)
        self.assertIn('self.weights_box.setEnabled(hasattr(self.view, "set_weights_visible"))', body)
        self.assertIn('self.fit_view_button.setEnabled(hasattr(self.view, "fit_scene"))', body)
        hand_text = HAND.read_text(encoding="utf-8")
        self.assertIn("self.editor_tabs.setTabEnabled(0, available)", hand_text)
        self.assertIn("self.editor_tabs.setTabEnabled(1, available and graph_edit_supported)", hand_text)

    def test_hw_task_has_independent_default_column_profile(self):
        text = CAL.read_text(encoding="utf-8")
        self.assertIn("2: (False, True, False, False)", text)
        body = function_source(CAL, "_set_task_mode")
        self.assertIn("self._load_task_column_state(index)", body)

    def test_tabs_surface_clean_dirty_state(self):
        body = function_source(CAL, "_refresh_task_tab_labels")
        self.assertIn('"*" if self._session_modified', body)
        self.assertIn('"*" if self._mapping_dirty', body)
        self.assertIn('self._kinematic_tab_dirty', body)
        self.assertIn('"✓"', body)


if __name__ == "__main__":
    unittest.main()
