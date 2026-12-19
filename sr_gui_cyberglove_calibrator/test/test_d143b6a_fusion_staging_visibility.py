#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Dependency-light source checks for D143B6a fusion staging visibility."""

import ast
from pathlib import Path
import unittest

PKG = Path(__file__).resolve().parents[1]
SCENE = PKG / "src" / "sr_gui_cyberglove_calibrator" / "posture_scene_view.py"


def function_source(path, name):
    text = path.read_text(encoding="utf-8")
    tree = ast.parse(text)
    lines = text.splitlines()
    for node in ast.walk(tree):
        if isinstance(node, (ast.FunctionDef, ast.AsyncFunctionDef)) and node.name == name:
            return "\n".join(lines[node.lineno - 1: node.end_lineno])
    raise AssertionError("function not found: %s in %s" % (name, path))


class D143B6aFusionStagingVisibilityTest(unittest.TestCase):
    def test_new_dynamic_fusion_is_positioned_by_visible_glyph_centre(self):
        body = function_source(SCENE, "_create_dynamic_fusion_item")
        self.assertIn("staging_center = self._default_dynamic_fusion_position()", body)
        self.assertIn("item.boundingRect().center()", body)
        self.assertIn("item.setPos(staging_center - item.boundingRect().center())", body)

    def test_saved_schema3_layout_remains_authoritative(self):
        body = function_source(SCENE, "_create_dynamic_fusion_item")
        saved = body.index("if layout is not None")
        saved_pos = body.index("item.setPos(QtCore.QPointF(float(layout.x), float(layout.y)))")
        default = body.index("staging_center = self._default_dynamic_fusion_position()")
        self.assertLess(saved, saved_pos)
        self.assertLess(saved_pos, default)

    def test_fix_does_not_change_default_staging_anchor_policy(self):
        body = function_source(SCENE, "_default_dynamic_fusion_position")
        self.assertIn("rect.bottom() - 30.0", body)
        self.assertIn("self._unplaced_sensor_ids", body)
        self.assertIn("unplaced[0].pos().x()", body)


if __name__ == "__main__":
    unittest.main()
