#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Dependency-light source checks for D145a UI cleanup."""

import ast
from pathlib import Path
import unittest

PKG = Path(__file__).resolve().parents[1]
CAL = PKG / "src" / "sr_gui_cyberglove_calibrator" / "cyberglove_calibrator.py"
HAND = PKG / "src" / "sr_gui_cyberglove_calibrator" / "posture_hand_svg.py"
SCENE = PKG / "src" / "sr_gui_cyberglove_calibrator" / "posture_scene_view.py"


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


class D145aSurfaceCleanupTest(unittest.TestCase):
    def test_expert_switch_moved_to_help_debug_row(self):
        text = CAL.read_text(encoding="utf-8")
        bottom = text.index("self.bottom_controls = QtWidgets.QWidget()")
        expert = text.index('self.expert_toggle = QtWidgets.QCheckBox("Expert")')
        self.assertGreater(expert, bottom)
        self.assertIn("bottom.addSpacing(6); bottom.addWidget(self.expert_toggle)", text)

    def test_tiny_hand_is_narrower_without_translucent_overlay_bar(self):
        text = CAL.read_text(encoding="utf-8")
        self.assertIn("map_compact.setFixedSize(88, 118)", text)
        self.assertIn("self.hand_map_small.setMinimumSize(88,118)", text)
        self.assertIn('map_tools.setStyleSheet("background: transparent;")', text)
        self.assertIn("self.hand_map_open.setAutoRaise(True)", text)
        self.assertNotIn("rgba(245,245,245,185)", text)

    def test_calibration_reset_follows_dirty_state(self):
        body = function_source(CAL, "_refresh_task_tab_labels")
        self.assertIn('self.reset_button.setEnabled(bool(self._session_modified))', body)

    def test_fit_screen_is_not_dialog_default_action(self):
        text = HAND.read_text(encoding="utf-8")
        self.assertIn('self.fit_view_button = QtWidgets.QPushButton("Fit screen")', text)
        self.assertIn("self.fit_view_button.setAutoDefault(False)", text)
        self.assertIn("self.fit_view_button.setDefault(False)", text)

    def test_non_kinematic_map_is_pure_view_surface(self):
        body = function_source(HAND, "set_task_editor_available")
        self.assertIn("self.editor_tabs.setVisible(available)", body)
        self.assertIn("self.editor_stack.setVisible(available)", body)
        self.assertIn("self.ports_box.setEnabled(True)", body)
        self.assertIn("self.fit_view_button.setEnabled", body)

    def test_touchpad_pixel_scroll_pans_while_discrete_wheel_still_zooms(self):
        wheel = function_source(SCENE, "wheelEvent")
        pan = function_source(SCENE, "_pan_by_viewport_delta")
        self.assertIn("event.pixelDelta()", wheel)
        self.assertIn("self._pan_by_viewport_delta(pixel)", wheel)
        self.assertIn("event.angleDelta().y()", wheel)
        self.assertIn("self._zoom_at", wheel)
        self.assertIn("self.centerOn", pan)
        self.assertNotIn("setPos", pan)


if __name__ == "__main__":
    unittest.main()
