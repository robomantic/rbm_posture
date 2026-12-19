#!/usr/bin/env python3
# -*- coding: utf-8 -*-
# Copyright 2026 Gereon Buescher
# Copyright 2026 Robomantic
# SPDX-License-Identifier: GPL-2.0-only

"""Dependency-light regression tests for D143B3 live-preview semantics."""

import copy
import pathlib
import unittest

from sr_gui_cyberglove_calibrator.posture_graph_editor_core import (
    MappingGraphEditorModel,
    SensorInventoryItem,
    schema3_ghost_payload,
    current_model_preview_payload,
)


HERE = pathlib.Path(__file__).resolve().parent
SRC = HERE.parent / "src" / "sr_gui_cyberglove_calibrator"


def _source_function(path, function_name):
    text = path.read_text(encoding="utf-8")
    marker = "    def {}(".format(function_name)
    start = text.index(marker)
    next_def = text.find("\n    def ", start + len(marker))
    return text[start:] if next_def < 0 else text[start:next_def]


class D143B3PreviewSemanticsTest(unittest.TestCase):
    def _valid_model(self):
        model = MappingGraphEditorModel()
        model.set_published_sensors([SensorInventoryItem("G_IndexPIJ")])
        model.ensure_vdof("vdof_index_PIP", "Index PIP flex")
        model.set_model_recipients(
            [("vdof_index_PIP", "in_flex")], required=[("vdof_index_PIP", "in_flex")])
        result = model.attempt_edit(
            lambda candidate: candidate.set_direct_weight(
                "G_IndexPIJ", "vdof_index_PIP", "in_flex", 1.0))
        self.assertTrue(result.accepted)
        self.assertTrue(result.report.semantic_commit_ready)
        return model

    @staticmethod
    def _source_payload():
        return {
            "schema_version": 2,
            "kind": "rbm_posture_mapping",
            "scope": "semantic_mapping_v1",
            "nodes": {"G_IndexPIJ": {}, "vdof_index_PIP": {}},
            "edges": [],
            "model_projection": {"outputs": {
                "index_middle_joint": {
                    "from": {"node": "vdof_index_PIP", "port": "in_flex"}
                }
            }},
        }

    def test_committed_weight_change_reaches_preview_payload(self):
        model = self._valid_model()
        result = model.attempt_edit(
            lambda candidate: candidate.set_direct_weight(
                "G_IndexPIJ", "vdof_index_PIP", "in_flex", 0.625))
        self.assertTrue(result.accepted)
        self.assertTrue(result.report.semantic_commit_ready)
        ghost = schema3_ghost_payload(model, self._source_payload())
        preview, omitted = current_model_preview_payload(ghost)
        self.assertEqual([], omitted)
        self.assertEqual(1, len(preview["edges"]))
        self.assertAlmostEqual(0.625, preview["edges"][0]["weight"])

    def test_incomplete_draft_does_not_mutate_previous_valid_preview_snapshot(self):
        model = self._valid_model()
        valid_preview, _ = current_model_preview_payload(
            schema3_ghost_payload(model, self._source_payload()))
        held_snapshot = copy.deepcopy(valid_preview)
        result = model.attempt_edit(
            lambda candidate: candidate.set_direct_weight(
                "G_IndexPIJ", "vdof_index_PIP", "in_flex", None))
        self.assertTrue(result.accepted)
        self.assertFalse(result.report.semantic_commit_ready)
        # The runtime may keep this already-published copy while the editor is
        # incomplete; the editor mutation cannot alter it by reference.
        self.assertEqual(held_snapshot, valid_preview)
        self.assertEqual(1, len(valid_preview["edges"]))
        self.assertEqual(0, len(model.connections))

    def test_shared_dialog_configuration_setters_are_idempotent(self):
        source = SRC / "posture_scene_view.py"
        published = _source_function(source, "set_published_sensors")
        fusion = _source_function(source, "set_fusion_descriptors")
        legacy = _source_function(source, "set_legacy_mapping_path")
        self.assertIn("if names == self._published_sensor_ids:", published)
        self.assertLess(published.index("if names == self._published_sensor_ids:"),
                        published.index("self._rebuild_editor_model()"))
        self.assertIn("if incoming == self._fusion_descriptors:", fusion)
        self.assertIn("candidate == self._legacy_mapping_path", legacy)
        self.assertIn("candidate_transposed == self._legacy_mapping_transposed", legacy)

    def test_incomplete_refresh_holds_preview_instead_of_reverting_editor(self):
        source = _source_function(SRC / "cyberglove_calibrator.py",
                                  "_refresh_kinematic_mapping_matrix")
        self.assertIn("PREVIEW HOLD (last valid snapshot)", source)
        self.assertNotIn("_stop_mapping_preview(", source)
        self.assertIn("semantic_commit_ready", source)
        self.assertIn("_schedule_mapping_preview_reload()", source)

    def test_runtime_publish_generation_remains_atomic_boundary(self):
        source = _source_function(SRC / "cyberglove_calibrator.py",
                                  "_publish_mapping_preview_payload")
        payload_at = source.index("rospy.set_param(self.mapping_graph_param, payload)")
        operator_at = source.index("rospy.set_param(self.mapping_graph_operator_param")
        lease_at = source.index("rospy.set_param(self.mapping_graph_operator_lease_param")
        generation_at = source.index("rospy.set_param(self.mapping_graph_reload_generation_param")
        self.assertLess(payload_at, operator_at)
        self.assertLess(operator_at, lease_at)
        self.assertLess(lease_at, generation_at)


if __name__ == "__main__":
    unittest.main()
