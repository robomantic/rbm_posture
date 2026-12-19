#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Dependency-light source checks for D145c calibration-surface finishing."""

import ast
from pathlib import Path
import unittest

PKG = Path(__file__).resolve().parents[1]
CAL = PKG / "src" / "sr_gui_cyberglove_calibrator" / "cyberglove_calibrator.py"


def function_source(path, name):
    text = path.read_text(encoding="utf-8")
    tree = ast.parse(text)
    lines = text.splitlines()
    matches = []
    for node in ast.walk(tree):
        if isinstance(node, (ast.FunctionDef, ast.AsyncFunctionDef)) and node.name == name:
            matches.append("\n".join(lines[node.lineno - 1: node.end_lineno]))
    if not matches:
        raise AssertionError("function not found: %s" % name)
    return matches[-1]


class D145cCalibrationSurfaceFinishTest(unittest.TestCase):
    def test_interior_node_visual_labels_are_plain_numbers(self):
        body = function_source(CAL, "_role_label")
        self.assertIn('return role.split("_", 1)[1]', body)
        self.assertNotIn('return "|" +', body)

    def test_calibration_header_names_angle_range(self):
        text = CAL.read_text(encoding="utf-8")
        self.assertIn('Raw ADC 0 ─── 4095\\nAngle min ─── max', text)
        self.assertIn('Raw ADC 4095 ─── 0\\nAngle min ─── max', text)

    def test_exact_editor_header_uses_min_inter_max_without_pipe(self):
        text = CAL.read_text(encoding="utf-8")
        self.assertIn('<min     inter     max>\\nmin°     inter°     max°', text)
        self.assertNotIn('<       |n       >\\nraw / angle', text)

    def test_spinbox_edit_refreshes_row_revert_immediately(self):
        body = function_source(CAL, "_on_editor_changed")
        self.assertIn("self._refresh_row_revert_state()", body)
        self.assertLess(body.index("self._refresh_row_revert_state()"), body.index("self.calibrationChanged.emit"))

    def test_row_revert_refresh_is_event_driven(self):
        refresh = function_source(CAL, "_refresh_row_revert_state")
        self.assertIn("self._row_calibration_dirty()", refresh)
        self.assertNotIn("QTimer", refresh)

    def test_tiny_map_restores_diagonal_expand_glyph(self):
        body = function_source(CAL, "_set_hand_map_open_visual")
        self.assertIn('button.setText("↙" if opened else "↗")', body)
        self.assertIn("button.setIcon(QtGui.QIcon())", body)
        self.assertNotIn("SP_TitleBarMaxButton", body)

    def test_start_calib_uses_standard_height_and_light_blue_button_palette(self):
        text = CAL.read_text(encoding="utf-8")
        self.assertIn('self.run_button.setObjectName("StartCalibButton")', text)
        self.assertIn('run_palette.setColor(QtGui.QPalette.Button, ROW_HOVER)', text)
        self.assertNotIn('self.run_button.setMinimumHeight(36)', text)

    def test_help_uses_numbered_interior_nodes_without_pipe_notation(self):
        text = CAL.read_text(encoding="utf-8")
        self.assertIn("1…n are interior calibration nodes", text)
        self.assertNotIn("|1…|n are interior calibration nodes", text)


if __name__ == "__main__":
    unittest.main()
