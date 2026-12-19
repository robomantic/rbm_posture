#!/usr/bin/env python3
# -*- coding: utf-8 -*-
# Copyright 2026 Gereon Buescher
# Copyright 2026 Robomantic
# SPDX-License-Identifier: GPL-2.0-only

"""Dependency-light regression tests for D143B4 mapping persistence."""

import pathlib
import tempfile
import unittest

import yaml

from sr_gui_cyberglove_calibrator.posture_mapping_graph import (
    MappingGraph,
    load_graph_profile,
    save_graph_payload,
)

HERE = pathlib.Path(__file__).resolve().parent
PKG = HERE.parent
SRC = PKG / "src" / "sr_gui_cyberglove_calibrator"
REMAPPERS = PKG.parent / "sr_remappers"


def _schema3_payload():
    return {
        "schema_version": 3,
        "kind": "rbm_posture_mapping",
        "scope": "semantic_mapping_v1",
        "nodes": {
            "G_ThumbRotate": {"role": "sensor"},
            "fusion_thumb_cmc": {
                "role": "fusion",
                "status": "active",
                "implementation": "opposition_coupling_v1",
                "ports": [
                    {"id": "in_rotation", "direction": "input", "semantic": "rotation"},
                    {"id": "out_cmc_rot", "direction": "output", "semantic": "cmc_rot"},
                ],
            },
            "vdof_thumb_CMC": {"role": "vdof"},
        },
        "edges": [
            {"id": "e1", "from": {"node": "G_ThumbRotate", "port": "out"},
             "to": {"node": "fusion_thumb_cmc", "port": "in_rotation"}},
            {"id": "e2", "from": {"node": "fusion_thumb_cmc", "port": "out_cmc_rot"},
             "to": {"node": "vdof_thumb_CMC", "port": "in_rot"}},
        ],
        "model_projection": {"outputs": {}},
    }


class D143B4MappingPersistenceTest(unittest.TestCase):
    def test_python_profile_loader_accepts_schema3(self):
        graph = MappingGraph.from_dict(_schema3_payload())
        self.assertEqual(2, len(graph.edges))
        self.assertIn("fusion_thumb_cmc", graph.fusion_nodes)
        self.assertEqual("opposition_coupling_v1",
                         graph.fusion_nodes["fusion_thumb_cmc"]["type"])

    def test_atomic_payload_save_makes_collision_safe_backups(self):
        with tempfile.TemporaryDirectory() as td:
            path = pathlib.Path(td) / "posture_mapping.yaml"
            path.write_text(yaml.safe_dump(_schema3_payload()), encoding="utf-8")
            saved1, backup1 = save_graph_payload(_schema3_payload(), str(path), backup=True)
            saved2, backup2 = save_graph_payload(_schema3_payload(), str(path), backup=True)
            self.assertEqual(str(path), saved1)
            self.assertEqual(str(path), saved2)
            self.assertTrue(path.is_file())
            self.assertTrue(pathlib.Path(backup1).is_file())
            self.assertTrue(pathlib.Path(backup2).is_file())
            self.assertNotEqual(backup1, backup2)
            self.assertEqual(3, load_graph_profile(str(path)).metadata["source_schema_version"])

    def test_open_map_is_non_authoritative_and_validate_can_activate(self):
        scene = (SRC / "posture_scene_view.py").read_text(encoding="utf-8")
        gui = (SRC / "cyberglove_calibrator.py").read_text(encoding="utf-8")
        self.assertIn("def load_draft_graph(self, path):", scene)
        self.assertIn("Active authority is untouched", scene)
        self.assertIn("def activate_draft_graph(self):", scene)
        self.assertIn('addButton("Activate"', gui)
        self.assertIn("save_graph_payload(payload, self._graph_path, backup=True)", scene)
        self.assertIn("_publish_mapping_preview_payload(payload, False)", gui)


    def test_open_map_keeps_current_model_recipients_and_revert_clears_source(self):
        scene = (SRC / "posture_scene_view.py").read_text(encoding="utf-8")
        self.assertIn("recipients = self._model_projection_recipients()", scene)
        revert = scene.split("def revert_topology_draft(self):", 1)[1].split("def _attempt_editor_edit", 1)[0]
        self.assertIn('self._draft_source_path = ""', revert)
        self.assertIn("self._draft_source_data = None", revert)

    def test_open_dialog_exposes_backups_and_save_draft_does_not_duplicate_suffix(self):
        gui = (SRC / "cyberglove_calibrator.py").read_text(encoding="utf-8")
        self.assertIn("*.yaml.bak-*", gui)
        self.assertIn('root.endswith(".draft")', gui)
        self.assertIn("Replace current MappingGraph draft?", gui)
        self.assertIn("active MappingGraph and runtime authority are not changed", gui)

    def test_active_schema3_reopens_from_persistent_editor_representation(self):
        scene = (SRC / "posture_scene_view.py").read_text(encoding="utf-8")
        rebuild = scene.split("def _rebuild_editor_model(self):", 1)[1].split("def _sync_editor_scene_from_model", 1)[0]
        self.assertIn("MappingGraphEditorModel.from_schema3(persistent)", rebuild)
        self.assertIn("self._editor_source_edge_count = len(persistent.get", rebuild)
        self.assertIn("return", rebuild)

    def test_schema3_runtime_omits_model_unbound_edges_instead_of_rejecting(self):
        loader = (REMAPPERS / "src" / "posture_mapping_ros_loader.cpp").read_text(encoding="utf-8")
        self.assertNotIn('if (error) *error = "direct edge target is not projected to the hand model";', loader)
        self.assertNotIn('if (error) *error = "fusion edge target is not projected to the hand model";', loader)
        self.assertIn("this particular hand model", loader)
        self.assertIn("CMC rotation", loader)

    def test_cpp_loader_regression_target_covers_thumb_rotation(self):
        test = (REMAPPERS / "test" / "test_posture_mapping_ros_loader.cpp").read_text(encoding="utf-8")
        cmake = (REMAPPERS / "CMakeLists.txt").read_text(encoding="utf-8")
        self.assertIn("Schema3ThumbRotationMayRemainSemanticOnly", test)
        self.assertIn("Schema3DirectModelUnboundEdgeIsIgnored", test)
        self.assertIn("test_posture_mapping_ros_loader", cmake)


if __name__ == "__main__":
    unittest.main()
