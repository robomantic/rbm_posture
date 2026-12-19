#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Dependency-light source regression checks for D143B5 pre-tab cleanup.

These checks intentionally avoid ROS/Qt imports.  They protect the small GUI
behaviour contracts introduced by D143B5 while the existing core tests continue
to cover calibration and graph semantics.
"""

import ast
from pathlib import Path
import unittest

PKG = Path(__file__).resolve().parents[1]
SRC = PKG / "src" / "sr_gui_cyberglove_calibrator"
CAL = SRC / "cyberglove_calibrator.py"
SCENE = SRC / "posture_scene_view.py"
HAND = SRC / "posture_hand_svg.py"


def function_source(path, name):
    text = path.read_text(encoding="utf-8")
    tree = ast.parse(text)
    for node in ast.walk(tree):
        if isinstance(node, (ast.FunctionDef, ast.AsyncFunctionDef)) and node.name == name:
            lines = text.splitlines()
            return "\n".join(lines[node.lineno - 1: node.end_lineno])
    raise AssertionError("function not found: %s in %s" % (name, path))


class D143B5PreTabCleanupTest(unittest.TestCase):
    def test_raw_bar_background_has_no_persistent_tooltip(self):
        text = CAL.read_text(encoding="utf-8")
        start = text.index("class MappingBar")
        end = text.index("    def set_selected_role", start)
        init = text[start:end]
        self.assertIn('if mode == self.RAW:', init)
        self.assertIn('self.setToolTip("")', init)
        self.assertIn("complete explanation belongs in Help / keys", init)

    def test_single_row_control_change_does_not_refresh_all_rows(self):
        text = CAL.read_text(encoding="utf-8")
        tree = ast.parse(text)
        function = next(node for node in ast.walk(tree)
                        if isinstance(node, ast.FunctionDef) and node.name == "_on_row_controls_changed")
        calls = []
        for node in ast.walk(function):
            if isinstance(node, ast.Call) and isinstance(node.func, ast.Attribute):
                calls.append(node.func.attr)
        self.assertNotIn("_refresh_hierarchy_ui", calls)
        self.assertIn("_refresh_header", calls)

    def test_interior_selection_outline_is_limited_to_active_row(self):
        body = function_source(CAL, "set_selected")
        self.assertIn("active_role = self._selected_node_role if self._selected else None", body)
        self.assertIn("self.raw_bar.set_selected_role(active_role)", body)
        sync = function_source(CAL, "sync_bars")
        self.assertIn("active_role = self._selected_node_role if self._selected else None", sync)

    def test_live_mapping_metadata_setters_are_idempotent(self):
        source_label = function_source(CAL, "set_source_label")
        self.assertIn("if value == self._source_label", source_label)
        mapping_available = function_source(CAL, "set_mapping_available")
        self.assertIn("if available == self._mapping_available", mapping_available)
        full_text = function_source(CAL, "setFullText")
        self.assertIn("if value == self._full_text", full_text)

    def test_registered_fusion_creation_exposes_existing_runtime_types(self):
        text = SCENE.read_text(encoding="utf-8")
        for fusion_type in (
            "relative_abduction_v1",
            "elastic_chain_v1",
            "neutral_rotation_v1",
            "opposition_coupling_v1",
        ):
            self.assertIn(fusion_type, text)
        body = function_source(SCENE, "add_registered_fusion_node")
        self.assertIn("set_fusion_implementation", body)
        self.assertIn("add_port", body)
        self.assertNotIn("connect(", body)

    def test_fusion_button_offers_registered_and_unconfigured_paths(self):
        body = function_source(HAND, "_add_draft_fusion")
        self.assertIn("fusion_creation_options", body)
        self.assertIn("add_registered_fusion_node", body)
        self.assertIn("add_draft_fusion_node", body)
        self.assertIn("Unconfigured draft fusion", body)


if __name__ == "__main__":
    unittest.main()
