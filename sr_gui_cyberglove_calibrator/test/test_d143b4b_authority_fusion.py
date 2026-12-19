#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Focused dependency-light tests for D143B4b fusion removal persistence."""

import unittest

from sr_gui_cyberglove_calibrator.posture_graph_editor_core import (
    DIR_INPUT,
    DIR_OUTPUT,
    MappingGraphEditorModel,
    SensorInventoryItem,
    schema3_ghost_payload,
)


class D143B4bFusionRemovalTest(unittest.TestCase):
    def test_active_connected_fusion_can_be_removed_with_explicit_disconnect(self):
        model = MappingGraphEditorModel()
        model.set_published_sensors([SensorInventoryItem("G_ThumbRotate")])
        model.ensure_vdof("vdof_thumb_CMC", "Thumb CMC")
        model.add_fusion_node("fusion_thumb_cmc")
        model.add_port("fusion_thumb_cmc", DIR_INPUT, semantic="rotation", port_id="in_rot")
        model.add_port("fusion_thumb_cmc", DIR_OUTPUT, semantic="cmc_flex", port_id="out_flex")
        model.set_fusion_implementation(
            "fusion_thumb_cmc", "opposition_coupling_v1", active=True)
        model.connect("G_ThumbRotate", "fusion_thumb_cmc", second_port="in_rot")
        model.connect("fusion_thumb_cmc", "vdof_thumb_CMC",
                      first_port="out_flex", second_port="in_flex")

        model.remove_fusion_node("fusion_thumb_cmc", disconnect=True)

        self.assertNotIn("fusion_thumb_cmc", model.nodes)
        self.assertFalse(model.connections)
        self.assertNotIn("fusion_thumb_cmc", model.to_schema3()["nodes"])

    def test_schema2_ghost_does_not_resurrect_removed_runtime_fusion(self):
        model = MappingGraphEditorModel()
        model.set_published_sensors([SensorInventoryItem("G_ThumbRotate")])
        model.ensure_vdof("vdof_thumb_CMC", "Thumb CMC")
        source = {
            "schema_version": 2,
            "kind": "rbm_posture_mapping",
            "scope": "semantic_mapping_v1",
            "nodes": {
                "fusion_thumb_cmc": {
                    "type": "opposition_coupling_v1",
                    "parameters": {"rotation_flex_gain": 1.0},
                }
            },
            "edges": [],
            "model_projection": {"outputs": {}},
        }
        ghost = schema3_ghost_payload(model, source, {
            "fusion_thumb_cmc": {
                "type": "opposition_coupling_v1",
                "rotation_flex_gain": 1.0,
            }
        })

        self.assertNotIn("fusion_thumb_cmc", ghost["nodes"])
        self.assertFalse(ghost["edges"])


if __name__ == "__main__":
    unittest.main()
