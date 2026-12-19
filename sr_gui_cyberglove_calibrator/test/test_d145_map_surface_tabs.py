#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Dependency-light source checks for D145 enlarged map surface."""

import ast
from pathlib import Path
import unittest

PKG = Path(__file__).resolve().parents[1]
HAND = PKG / "src" / "sr_gui_cyberglove_calibrator" / "posture_hand_svg.py"
SCENE = PKG / "src" / "sr_gui_cyberglove_calibrator" / "posture_scene_view.py"


def function_source(path, name):
    text = path.read_text(encoding="utf-8")
    tree = ast.parse(text)
    for node in ast.walk(tree):
        if isinstance(node, (ast.FunctionDef, ast.AsyncFunctionDef)) and node.name == name:
            lines = text.splitlines()
            return "\n".join(lines[node.lineno - 1: node.end_lineno])
    raise AssertionError("function not found: %s" % name)


class D145MapSurfaceTabsTest(unittest.TestCase):
    def test_enlarged_map_uses_layout_topology_tabs_not_visible_mode_checkboxes(self):
        text = HAND.read_text(encoding="utf-8")
        self.assertIn("self.editor_tabs = QtWidgets.QTabBar()", text)
        self.assertIn('self.editor_tabs.addTab("Layout")', text)
        self.assertIn('self.editor_tabs.addTab("Topology")', text)
        self.assertIn("self.layout_box.setVisible(False)", text)
        self.assertIn("self.topology_box.setVisible(False)", text)

    def test_global_inspection_row_keeps_xray_ports_weights_fit_and_validation(self):
        text = HAND.read_text(encoding="utf-8")
        self.assertIn('self.xray_box = QtWidgets.QCheckBox("X-ray")', text)
        self.assertIn('self.ports_box = QtWidgets.QCheckBox("Ports")', text)
        self.assertIn('self.weights_box = QtWidgets.QCheckBox("Weights")', text)
        self.assertIn('self.fit_view_button = QtWidgets.QPushButton("Fit screen")', text)
        self.assertIn('self.topology_status_label = QtWidgets.QLabel("VALID")', text)

    def test_layout_page_owns_transform_and_layout_profile_controls(self):
        text = HAND.read_text(encoding="utf-8")
        self.assertIn('active_caption = QtWidgets.QLabel("Active:")', text)
        self.assertIn('self.layout_x = QtWidgets.QDoubleSpinBox()', text)
        self.assertIn('self.layout_path_label = QtWidgets.QLabel("Layout:")', text)
        self.assertIn('self.layout_save = QtWidgets.QPushButton("Save active")', text)
        self.assertIn("layout_page_box.addLayout(path_tools)", text)

    def test_topology_page_owns_fusion_and_direct_connection_help(self):
        text = HAND.read_text(encoding="utf-8")
        self.assertIn('self.add_fusion_button = QtWidgets.QPushButton("+ Fusion")', text)
        self.assertIn("Drag between ports to connect", text)
        self.assertIn("topology_page_box.addWidget(self.fusion_box)", text)
        self.assertIn("self.topology_revert.setVisible(False)", text)

    def test_graph_persistence_is_not_visible_in_detached_map(self):
        text = HAND.read_text(encoding="utf-8")
        self.assertIn("Mapping-graph persistence is deliberately owned by the main", text)
        self.assertIn("self.graph_path_edit.setVisible(False)", text)
        self.assertIn("hidden_graph_control.setVisible(False)", text)

    def test_task_gate_hides_mutation_surface_but_keeps_inspection_controls(self):
        body = function_source(HAND, "set_task_editor_available")
        self.assertIn("self.editor_tabs.setVisible(available)", body)
        self.assertIn("self.editor_stack.setVisible(available)", body)
        self.assertIn("self.ports_box.setEnabled(True)", body)
        self.assertIn('self.weights_box.setEnabled(hasattr(self.view, "set_weights_visible"))', body)
        hand_text = HAND.read_text(encoding="utf-8")
        self.assertIn("self.editor_tabs.setTabEnabled(0, available)", hand_text)
        self.assertIn("self.editor_tabs.setTabEnabled(1, available and graph_edit_supported)", hand_text)

    def test_scene_has_wheel_zoom_fit_and_middle_button_pan(self):
        text = SCENE.read_text(encoding="utf-8")
        self.assertIn("def fit_scene(self):", text)
        self.assertIn("def _zoom_at(self, viewport_pos, factor):", text)
        self.assertIn("def wheelEvent(self, event)", text)
        press = function_source(SCENE, "mousePressEvent")
        # AST returns the first mousePressEvent in the module, so verify the view
        # handler from full source instead of relying on that helper here.
        self.assertIn("if event.button() == QtCore.Qt.MiddleButton:", text)
        self.assertIn("self.centerOn(centre + (previous - current))", text)

    def test_scene_attempts_native_pinch_without_mutating_scene_coordinates(self):
        text = SCENE.read_text(encoding="utf-8")
        self.assertIn("self.grabGesture(QtCore.Qt.PinchGesture)", text)
        self.assertIn("def _gesture_event(self, event):", text)
        zoom = function_source(SCENE, "_zoom_at")
        self.assertIn("self.scale(applied, applied)", zoom)
        self.assertNotIn("setPos", zoom)
        self.assertNotIn("set_layout_transform", zoom)


if __name__ == "__main__":
    unittest.main()
