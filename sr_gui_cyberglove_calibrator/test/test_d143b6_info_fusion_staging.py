#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Dependency-light source checks for D143B6 final pre-tab cleanup."""

import ast
from pathlib import Path
import unittest

PKG = Path(__file__).resolve().parents[1]
SRC = PKG / "src" / "sr_gui_cyberglove_calibrator"
CAL = SRC / "cyberglove_calibrator.py"
SCENE = SRC / "posture_scene_view.py"


def function_source(path, name):
    text = path.read_text(encoding="utf-8")
    tree = ast.parse(text)
    for node in ast.walk(tree):
        if isinstance(node, (ast.FunctionDef, ast.AsyncFunctionDef)) and node.name == name:
            lines = text.splitlines()
            return "\n".join(lines[node.lineno - 1: node.end_lineno])
    raise AssertionError("function not found: %s in %s" % (name, path))


class D143B6InfoFusionStagingTest(unittest.TestCase):
    def test_help_and_debug_share_scrollable_stacked_panel(self):
        text = CAL.read_text(encoding="utf-8")
        self.assertIn("self.instructions_panel=QtWidgets.QPlainTextEdit()", text)
        self.assertIn("self.debug_panel=QtWidgets.QPlainTextEdit()", text)
        self.assertIn("self.lower_middle.addWidget(self.instructions_panel)", text)
        self.assertIn("self.lower_middle.addWidget(self.debug_panel)", text)
        self.assertNotIn("self.instructions_panel=QtWidgets.QLabel", text)

    def test_help_and_debug_are_mutually_exclusive(self):
        help_toggle = function_source(CAL, "_toggle_instructions")
        debug_toggle = function_source(CAL, "_toggle_debug_panel")
        self.assertIn("self.debug_toggle.setChecked(False)", help_toggle)
        self.assertIn("self.instructions_toggle.setChecked(False)", debug_toggle)
        self.assertIn("setCurrentWidget(self.instructions_panel)", help_toggle)
        self.assertIn("setCurrentWidget(self.debug_panel)", debug_toggle)

    def test_lower_pane_stays_open_for_either_information_view(self):
        body = function_source(CAL, "_fit_lower_pane_to_content")
        self.assertIn("self.debug_toggle.isChecked()", body)
        self.assertIn("self.instructions_toggle.isChecked()", body)

    def test_dynamic_fusion_default_uses_unplaced_sensor_column_and_lower_scene(self):
        body = function_source(SCENE, "_default_dynamic_fusion_position")
        self.assertIn("rect.bottom() - 30.0", body)
        self.assertIn("self._unplaced_sensor_ids", body)
        self.assertIn("unplaced[0].pos().x()", body)

    def test_dynamic_fusion_restores_saved_schema3_layout_before_default(self):
        body = function_source(SCENE, "_create_dynamic_fusion_item")
        self.assertIn("self._editor_model.layout.get", body)
        self.assertIn("if layout is not None", body)
        self.assertIn("item.setRotation(float(layout.rotation))", body)
        self.assertIn("self._default_dynamic_fusion_position()", body)


if __name__ == "__main__":
    unittest.main()
