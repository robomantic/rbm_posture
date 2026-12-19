#!/usr/bin/env python3
# -*- coding: utf-8 -*-
# SPDX-License-Identifier: GPL-2.0-only

import unittest
import xml.etree.ElementTree as ET

from sr_gui_cyberglove_calibrator.posture_graph_editor_core import (
    DIAG_INCOMPLETE,
    DIAG_INVALID,
    DIAG_MODEL_UNBOUND,
    DIR_INPUT,
    DIR_OUTPUT,
    Connection,
    Endpoint,
    GraphEditError,
    GraphNode,
    MappingGraphEditorModel,
    SensorInventoryItem,
    schema3_ghost_payload,
    current_model_preview_payload,
)

from sr_gui_cyberglove_calibrator.posture_svg_geometry import (
    preview_svg_bytes, semantic_instance_affine, semantic_instance_parent_affine,
    semantic_instance_svg_bytes, semantic_port_source_spec,
    svg_semantic_instance_port_catalog,
)
from sr_gui_cyberglove_calibrator.posture_ui_theme import load_ui_theme


class TestPostureGraphEditorCore(unittest.TestCase):

    def make_model(self):
        model = MappingGraphEditorModel()
        model.set_published_sensors([
            SensorInventoryItem("G_IndexMPJ", semantic_id="sensor_index_mcp", display_name="Index MCP"),
            SensorInventoryItem("G_PalmArch", semantic_id="sensor_palm_arch", display_name="Palm arch"),
        ])
        model.ensure_vdof("index_MCP_flex", "Index MCP flex")
        model.ensure_vdof("thumb_CMC_flex", "Thumb CMC flex")
        model.mark_clean()
        return model

    def test_published_but_unconnected_sensor_stays_visible(self):
        model = self.make_model()
        self.assertEqual(["sensor_index_mcp", "sensor_palm_arch"], model.visible_sensor_ids())
        self.assertEqual(["sensor_index_mcp", "sensor_palm_arch"], model.unconnected_sensor_ids())

    def test_direct_sensor_to_vdof_creates_no_fusion_port(self):
        model = self.make_model()
        edge = model.connect("sensor_index_mcp", "index_MCP_flex")
        self.assertEqual("sensor_index_mcp", edge.source.node)
        self.assertEqual("index_MCP_flex", edge.target.node)
        self.assertEqual(["sensor_palm_arch"], model.unconnected_sensor_ids())

    def test_noodle_to_fusion_body_creates_persistent_input_port(self):
        model = self.make_model()
        model.add_fusion_node("fusion_test")
        edge = model.connect("sensor_index_mcp", "fusion_test")
        port = model.nodes["fusion_test"].ports[edge.target.port]
        self.assertEqual(DIR_INPUT, port.direction)
        self.assertEqual("Index MCP", port.label)
        port_id = port.id
        model.disconnect(edge.id)
        self.assertIn(port_id, model.nodes["fusion_test"].ports)

    def test_noodle_from_fusion_body_to_joint_creates_output_port(self):
        model = self.make_model()
        model.add_fusion_node("fusion_test")
        edge = model.connect("thumb_CMC_flex", "fusion_test")  # drag order deliberately reversed
        port = model.nodes["fusion_test"].ports[edge.source.port]
        self.assertEqual(DIR_OUTPUT, port.direction)
        self.assertEqual("Thumb CMC flex", port.label)

    def test_port_label_can_change_without_changing_port_identity(self):
        model = self.make_model()
        model.add_fusion_node("fusion_test")
        edge = model.connect("sensor_index_mcp", "fusion_test")
        port_id = edge.target.port
        revision = model.topology_revision
        model.rename_port("fusion_test", port_id, "proximal input")
        self.assertEqual(port_id, model.nodes["fusion_test"].ports[port_id].id)
        self.assertEqual("proximal input", model.nodes["fusion_test"].ports[port_id].label)
        self.assertEqual(revision, model.topology_revision)

    def test_connected_port_requires_unsnap_before_delete(self):
        model = self.make_model()
        model.add_fusion_node("fusion_test")
        edge = model.connect("sensor_index_mcp", "fusion_test")
        with self.assertRaises(GraphEditError):
            model.delete_port("fusion_test", edge.target.port)
        model.disconnect(edge.id)
        model.delete_port("fusion_test", edge.target.port)
        self.assertNotIn(edge.target.port, model.nodes["fusion_test"].ports)

    def test_fusion_to_fusion_is_rejected(self):
        model = self.make_model()
        model.add_fusion_node("fusion_a")
        model.add_fusion_node("fusion_b")
        with self.assertRaises(GraphEditError):
            model.connect("fusion_a", "fusion_b")

    def test_connected_draft_node_blocks_authority(self):
        model = self.make_model()
        model.add_fusion_node("fusion_test")
        edge = model.connect("sensor_index_mcp", "fusion_test")
        self.assertFalse(model.authority_ready())
        issues = "\n".join(model.executable_issues())
        self.assertIn("no active implementation", issues)
        self.assertIn("no semantic role", issues)
        model.assign_port_semantic("fusion_test", edge.target.port, "input_angle")
        out = model.add_port("fusion_test", DIR_OUTPUT, "output", semantic="output_angle")
        model.connect("fusion_test", "thumb_CMC_flex", first_port=out.id)
        model.set_fusion_implementation("fusion_test", "future_static_v1", active=True)
        self.assertTrue(model.authority_ready())

    def test_unconnected_draft_node_is_editor_valid(self):
        model = self.make_model()
        model.add_fusion_node("future_fusion")
        self.assertTrue(model.authority_ready())

    def test_layout_move_does_not_change_topology_revision(self):
        model = self.make_model()
        model.add_fusion_node("fusion_test")
        topology_revision = model.topology_revision
        model.mark_clean()
        model.set_layout("fusion_test", 10, 20, rotation=5)
        self.assertEqual(topology_revision, model.topology_revision)
        self.assertFalse(model.topology_dirty)
        self.assertTrue(model.layout_dirty)

    def test_remove_connected_fusion_requires_explicit_disconnect(self):
        model = self.make_model()
        model.add_fusion_node("fusion_test")
        model.connect("sensor_index_mcp", "fusion_test")
        with self.assertRaises(GraphEditError):
            model.remove_fusion_node("fusion_test")
        model.remove_fusion_node("fusion_test", disconnect=True)
        self.assertNotIn("fusion_test", model.nodes)
        self.assertFalse(model.connections)

    def test_wrong_existing_port_direction_is_rejected(self):
        model = self.make_model()
        model.add_fusion_node("fusion_test")
        output = model.add_port("fusion_test", DIR_OUTPUT, "wrong side")
        with self.assertRaises(GraphEditError):
            model.connect("sensor_index_mcp", "fusion_test", second_port=output.id)

    def test_schema3_roundtrip_preserves_port_ids_and_connections(self):
        model = self.make_model()
        model.add_fusion_node("fusion_test")
        in_edge = model.connect("sensor_index_mcp", "fusion_test")
        out_edge = model.connect("fusion_test", "thumb_CMC_flex")
        model.assign_port_semantic("fusion_test", in_edge.target.port, "input_angle")
        model.assign_port_semantic("fusion_test", out_edge.source.port, "output_angle")
        model.set_fusion_implementation("fusion_test", "test_static_v1", active=True)

        payload = model.to_schema3()
        restored = MappingGraphEditorModel.from_schema3(payload)
        self.assertEqual(in_edge.target.port, restored.connections[in_edge.id].target.port)
        self.assertEqual(out_edge.source.port, restored.connections[out_edge.id].source.port)
        self.assertEqual("input_angle", restored.nodes["fusion_test"].ports[in_edge.target.port].semantic)
        self.assertEqual("output_angle", restored.nodes["fusion_test"].ports[out_edge.source.port].semantic)

    def test_sensor_display_name_does_not_replace_ros_source_name(self):
        model = self.make_model()
        item = model.published_sensors()[0]
        self.assertEqual("G_IndexMPJ", item.source_name)
        self.assertEqual("sensor_index_mcp", item.graph_id)
        self.assertEqual("Index MCP", item.label)

    def test_direct_vdof_semantic_port_is_preserved(self):
        model = self.make_model()
        edge = model.connect("sensor_index_mcp", "index_MCP_flex", second_port="in_flex")
        self.assertEqual("in_flex", edge.target.port)

    def test_fusion_vdof_semantic_port_is_preserved(self):
        model = self.make_model()
        model.ensure_vdof("thumb_CMC", "Thumb CMC")
        model.add_fusion_node("fusion_test")
        output = model.add_port("fusion_test", DIR_OUTPUT, "CMC abduction", semantic="cmc_abd")
        edge = model.connect("fusion_test", "thumb_CMC", first_port=output.id, second_port="in_abd")
        self.assertEqual(output.id, edge.source.port)
        self.assertEqual("in_abd", edge.target.port)

    def test_connection_lookup_reports_persistent_port_attachment(self):
        model = self.make_model()
        model.add_fusion_node("fusion_test")
        edge = model.connect("sensor_index_mcp", "fusion_test")
        self.assertTrue(model.port_connected("fusion_test", edge.target.port))
        self.assertEqual(edge.id, model.connection_for_endpoint("fusion_test", edge.target.port).id)
        model.disconnect(edge.id)
        self.assertFalse(model.port_connected("fusion_test", edge.target.port))
        self.assertIn(edge.target.port, model.nodes["fusion_test"].ports)

    def test_occupied_fusion_input_rejects_implicit_swap(self):
        model = self.make_model()
        model.add_fusion_node("fusion_test")
        port = model.add_port("fusion_test", DIR_INPUT, "persistent")
        first = model.connect("sensor_index_mcp", "fusion_test", second_port=port.id)
        with self.assertRaises(GraphEditError) as ctx:
            model.connect("sensor_palm_arch", "fusion_test", second_port=port.id)
        self.assertIn("disconnect it first", str(ctx.exception))
        self.assertEqual(first.id, model.connection_for_endpoint("fusion_test", port.id).id)

    def test_explicit_unsnap_allows_rewire_of_same_fusion_port(self):
        model = self.make_model()
        model.add_fusion_node("fusion_test")
        port = model.add_port("fusion_test", DIR_INPUT, "persistent")
        first = model.connect("sensor_index_mcp", "fusion_test", second_port=port.id)
        model.disconnect(first.id)
        second = model.connect("sensor_palm_arch", "fusion_test", second_port=port.id)
        self.assertEqual(port.id, second.target.port)
        self.assertEqual("sensor_palm_arch", second.source.node)


    def test_same_sensor_cannot_feed_same_fusion_twice(self):
        model = self.make_model()
        model.add_fusion_node("fusion_test")
        first = model.connect("sensor_index_mcp", "fusion_test")
        ports_before = tuple(model.nodes["fusion_test"].ports)
        with self.assertRaises(GraphEditError) as ctx:
            model.connect("sensor_index_mcp", "fusion_test")
        self.assertIn("already feeds this fusion node", str(ctx.exception))
        self.assertEqual(ports_before, tuple(model.nodes["fusion_test"].ports))
        self.assertEqual(1, len(model.connections))
        self.assertIn(first.id, model.connections)

    def test_reconnect_persistent_port_does_not_change_its_identity(self):
        model = self.make_model()
        model.add_fusion_node("fusion_test")
        port = model.add_port("fusion_test", DIR_INPUT, "persistent")
        first = model.connect("sensor_index_mcp", "fusion_test", second_port=port.id)
        model.disconnect(first.id)
        second = model.connect("sensor_palm_arch", "fusion_test", second_port=port.id)
        self.assertEqual(port.id, second.target.port)
        self.assertEqual("persistent", model.nodes["fusion_test"].ports[port.id].label)

    def test_multiple_direct_sources_to_one_dof_are_valid_additive_owners(self):
        model = self.make_model()
        model.set_model_recipients([Endpoint("index_MCP_flex", "in_flex")])
        model.connect("sensor_index_mcp", "index_MCP_flex", second_port="in_flex")
        model.connect("sensor_palm_arch", "index_MCP_flex", second_port="in_flex")
        report = model.validate()
        self.assertFalse(report.has_invalid)
        self.assertTrue(report.current_model_ready)

    def test_direct_and_fusion_cannot_own_same_dof(self):
        model = self.make_model()
        model.set_model_recipients([Endpoint("index_MCP_flex", "in_flex")])
        model.connect("sensor_index_mcp", "index_MCP_flex", second_port="in_flex")
        node = model.add_fusion_node("fusion_test")
        inp = model.add_port(node.id, DIR_INPUT, "in", semantic="input")
        out = model.add_port(node.id, DIR_OUTPUT, "out", semantic="output")
        model.connect("sensor_palm_arch", node.id, second_port=inp.id)
        model.set_fusion_implementation(node.id, "test_static_v1", active=True)
        model.connect(node.id, "index_MCP_flex", first_port=out.id, second_port="in_flex")
        report = model.validate()
        self.assertTrue(report.has_invalid)
        self.assertIn("mixed_output_owners", [d.code for d in report.diagnostics])

    def test_transaction_rejects_invalid_owner_without_partial_mutation(self):
        model = self.make_model()
        model.set_model_recipients([Endpoint("index_MCP_flex", "in_flex")])
        direct = model.connect("sensor_index_mcp", "index_MCP_flex", second_port="in_flex")
        node = model.add_fusion_node("fusion_test")
        inp = model.add_port(node.id, DIR_INPUT, "in", semantic="input")
        out = model.add_port(node.id, DIR_OUTPUT, "out", semantic="output")
        model.connect("sensor_palm_arch", node.id, second_port=inp.id)
        model.set_fusion_implementation(node.id, "test_static_v1", active=True)
        before_ids = tuple(model.connections)
        result = model.attempt_edit(
            lambda candidate: candidate.connect(
                node.id, "index_MCP_flex", first_port=out.id, second_port="in_flex"))
        self.assertFalse(result.accepted)
        self.assertTrue(result.report.has_invalid)
        self.assertEqual(before_ids, tuple(model.connections))
        self.assertIn(direct.id, model.connections)
        self.assertIsNone(model.connection_for_endpoint(node.id, out.id))

    def test_transaction_accepts_incomplete_multistep_rewire_draft(self):
        model = self.make_model()
        model.set_model_recipients([Endpoint("index_MCP_flex", "in_flex")])
        edge = model.connect("sensor_index_mcp", "index_MCP_flex", second_port="in_flex")
        result = model.attempt_edit(lambda candidate: candidate.disconnect(edge.id))
        self.assertTrue(result.accepted)
        self.assertEqual(DIAG_INCOMPLETE, result.report.state)
        self.assertFalse(result.report.semantic_commit_ready)
        self.assertFalse(model.connections)

    def test_model_unbound_edge_is_semantically_valid_but_not_current_model_ready(self):
        model = self.make_model()
        model.ensure_vdof("thumb_CMC", "Thumb CMC")
        model.set_model_recipients([Endpoint("thumb_CMC", "in_flex")], required=[])
        edge = model.connect("sensor_index_mcp", "thumb_CMC", second_port="in_rot")
        report = model.validate()
        self.assertFalse(report.has_invalid)
        self.assertFalse(report.has_incomplete)
        self.assertTrue(report.has_model_unbound)
        self.assertTrue(report.semantic_commit_ready)
        self.assertFalse(report.current_model_ready)
        self.assertEqual(DIAG_MODEL_UNBOUND, report.dominant_for_connection(edge.id).state)

    def test_required_model_recipient_without_input_is_incomplete(self):
        model = self.make_model()
        target = Endpoint("index_MCP_flex", "in_flex")
        model.set_model_recipients([target], required=[target])
        report = model.validate()
        self.assertTrue(report.has_incomplete)
        self.assertIn("required_input_open", [d.code for d in report.diagnostics])
        self.assertEqual(DIAG_INCOMPLETE, report.dominant_for_endpoint(target.node, target.port).state)

    def test_unpublished_persistent_sensor_source_is_incomplete_not_invalid(self):
        model = self.make_model()
        model.nodes["sensor_future"] = GraphNode("sensor_future", "sensor", "Future")
        model.set_model_recipients([Endpoint("index_MCP_flex", "in_flex")])
        model.connections["future_edge"] = Connection(
            "future_edge", Endpoint("sensor_future", "out"), Endpoint("index_MCP_flex", "in_flex"))
        report = model.validate()
        states = [d.state for d in report.diagnostics if d.code == "source_unbound"]
        self.assertEqual([DIAG_INCOMPLETE], states)
        self.assertFalse(report.has_invalid)

    def test_direct_weight_roundtrip_and_update(self):
        model = self.make_model()
        edge = model.connect("sensor_index_mcp", "index_MCP_flex", second_port="in_flex", weight=0.5)
        self.assertAlmostEqual(0.5, edge.weight)
        updated = model.set_direct_weight("sensor_index_mcp", "index_MCP_flex", "in_flex", -0.25)
        self.assertEqual(edge.id, updated.id)
        self.assertAlmostEqual(-0.25, updated.weight)
        data = model.to_schema3()
        raw = [e for e in data["edges"] if e["id"] == edge.id][0]
        self.assertAlmostEqual(-0.25, raw["weight"])
        clone = MappingGraphEditorModel.from_schema3(data)
        self.assertAlmostEqual(-0.25, clone.connections[edge.id].weight)

    def test_clear_direct_weight_removes_edge_and_can_leave_incomplete_draft(self):
        model = self.make_model()
        target = Endpoint("index_MCP_flex", "in_flex")
        model.set_model_recipients([target], required=[target])
        model.connect("sensor_index_mcp", "index_MCP_flex", second_port="in_flex", weight=1.0)
        result = model.attempt_edit(
            lambda candidate: candidate.set_direct_weight("sensor_index_mcp", "index_MCP_flex", "in_flex", None))
        self.assertTrue(result.accepted)
        self.assertTrue(result.report.has_incomplete)
        self.assertIsNone(model.direct_connection("sensor_index_mcp", "index_MCP_flex", "in_flex"))

    def test_weight_edit_cannot_bypass_fusion_output_ownership(self):
        model = self.make_model()
        model.add_fusion_node("fusion_test")
        out = model.add_port("fusion_test", DIR_OUTPUT, semantic="index_MCP_flex", port_id="out_flex")
        model.set_fusion_implementation("fusion_test", "dummy", active=True)
        model.connect("fusion_test", "index_MCP_flex", first_port=out.id, second_port="in_flex")
        result = model.attempt_edit(
            lambda candidate: candidate.set_direct_weight("sensor_index_mcp", "index_MCP_flex", "in_flex", 0.5))
        self.assertFalse(result.accepted)
        self.assertEqual(DIAG_INVALID, result.report.state)
        self.assertIsNone(model.direct_connection("sensor_index_mcp", "index_MCP_flex", "in_flex"))

    def test_schema2_ghost_migration_preserves_projection_and_direct_weight(self):
        model = MappingGraphEditorModel()
        model.set_published_sensors([SensorInventoryItem("G_IndexPIJ")])
        model.ensure_vdof("vdof_index_PIP", "Index PIP flex")
        model.connect("G_IndexPIJ", "vdof_index_PIP", second_port="in_flex", weight=0.5)
        model.mark_clean()
        source = {
            "schema_version": 2,
            "kind": "rbm_posture_mapping",
            "scope": "semantic_mapping_v1",
            "legacy_linear_mapping": {"migration_status": "imported_test"},
            "nodes": {"G_IndexPIJ": {}, "vdof_index_PIP": {}},
            "edges": [],
            "model_projection": {"outputs": {
                "index_middle_joint": {"from": {"node": "vdof_index_PIP", "port": "in_flex"}}
            }},
        }
        ghost = schema3_ghost_payload(model, source)
        self.assertEqual(3, ghost["schema_version"])
        self.assertEqual("imported_test", ghost["legacy_linear_mapping"]["migration_status"])
        self.assertEqual("vdof_index_PIP", ghost["model_projection"]["outputs"]["index_middle_joint"]["from"]["node"])
        self.assertEqual("sensor", ghost["nodes"]["G_IndexPIJ"]["role"])
        self.assertEqual("vdof", ghost["nodes"]["vdof_index_PIP"]["role"])
        self.assertEqual(1, len(ghost["edges"]))
        self.assertAlmostEqual(0.5, ghost["edges"][0]["weight"])

    def test_schema2_ghost_migration_preserves_and_completes_fusion_parameters(self):
        model = MappingGraphEditorModel()
        node = model.add_fusion_node("fusion_thumb_cmc")
        model.set_fusion_implementation("fusion_thumb_cmc", "opposition_coupling_v1", active=True)
        model.add_port("fusion_thumb_cmc", DIR_INPUT, semantic="rotation", port_id="in_rot")
        model.add_port("fusion_thumb_cmc", DIR_INPUT, semantic="abduction", port_id="in_abd")
        model.add_port("fusion_thumb_cmc", DIR_OUTPUT, semantic="cmc_flex", port_id="out_flex")
        model.mark_clean()
        source = {
            "schema_version": 2,
            "kind": "rbm_posture_mapping",
            "scope": "semantic_mapping_v1",
            "nodes": {"fusion_thumb_cmc": {
                "type": "opposition_coupling_v1",
                "parameters": {"rotation_flex_gain": 0.6}
            }},
            "edges": [],
            "model_projection": {"outputs": {}},
        }
        ghost = schema3_ghost_payload(model, source, {
            "fusion_thumb_cmc": {
                "rotation_flex_gain": 0.5,
                "rotation_abd_gain": 0.25,
                "rotation_limit_deg": 35.0,
            }
        })
        fusion = ghost["nodes"]["fusion_thumb_cmc"]
        self.assertEqual("fusion", fusion["role"])
        self.assertEqual("opposition_coupling_v1", fusion["implementation"])
        # Source metadata wins when present; descriptor fills only missing values.
        self.assertAlmostEqual(0.6, fusion["parameters"]["rotation_flex_gain"])
        self.assertAlmostEqual(0.25, fusion["parameters"]["rotation_abd_gain"])
        self.assertAlmostEqual(35.0, fusion["parameters"]["rotation_limit_deg"])

    def test_current_model_preview_omits_only_unprojected_vdof_edges(self):
        payload = {
            "schema_version": 3,
            "kind": "rbm_posture_mapping",
            "scope": "semantic_mapping_v1",
            "nodes": {
                "sensor": {"role": "sensor"},
                "vdof_bound": {"role": "vdof"},
                "vdof_future": {"role": "vdof"},
            },
            "edges": [
                {"id": "bound", "from": {"node": "sensor", "port": "out"}, "to": {"node": "vdof_bound", "port": "in_flex"}, "weight": 1.0},
                {"id": "future", "from": {"node": "sensor", "port": "out"}, "to": {"node": "vdof_future", "port": "in_rot"}, "weight": 0.5},
            ],
            "model_projection": {"outputs": {
                "some_joint": {"from": {"node": "vdof_bound", "port": "in_flex"}}
            }},
        }
        preview, omitted = current_model_preview_payload(payload)
        self.assertEqual(["future"], omitted)
        self.assertEqual(["bound"], [edge["id"] for edge in preview["edges"]])
        # Filtering is non-destructive; the semantic draft still owns both edges.
        self.assertEqual(2, len(payload["edges"]))

    def test_edit_exception_does_not_consume_ids_or_create_ports(self):
        model = self.make_model()
        model.add_fusion_node("fusion_test")
        before_ports = tuple(model.nodes["fusion_test"].ports)
        before_revision = model.topology_revision
        result = model.attempt_edit(
            lambda candidate: candidate.connect("sensor_index_mcp", "fusion_test", second_port="missing"))
        self.assertFalse(result.accepted)
        self.assertEqual(DIAG_INVALID, result.report.state)
        self.assertEqual(before_ports, tuple(model.nodes["fusion_test"].ports))
        self.assertEqual(before_revision, model.topology_revision)



class TestSemanticSvgExtraction(unittest.TestCase):

    SAMPLE = b"""<svg xmlns='http://www.w3.org/2000/svg' xmlns:xlink='http://www.w3.org/1999/xlink' viewBox='0 0 100 100'>
      <defs>
        <g id='sensor_flex'><rect x='10' y='10' width='4' height='20'/><use id='port_out_sensor_flex' xlink:href='#port_out'/></g>
        <g id='fusion_node'><rect x='20' y='20' width='8' height='8'/><use id='port_in_fusion_node' xlink:href='#port_in'/><use id='port_out_fusion_node' xlink:href='#port_out'/></g>
        <g id='2dof'><circle cx='40' cy='40' r='5'/><use id='port_in_2dof_flex' xlink:href='#port_in'/><use id='port_in_2dof_abd' xlink:href='#port_in'/></g>
        <path id='port_in' d='M 0 0 L 1 0 L 0 1 z'/><path id='port_out' d='M 0 0 L 1 1 L 1 0 z'/>
      </defs>
      <g id='sensors' transform='translate(-13,3)'>
        <use id='G_IndexMPJ' xlink:href='#sensor_flex' transform='matrix(1,0,0,1,7,9)'/>
      </g>
      <g id='virtual_dof_overlays'>
        <use id='fusion_finger_abduction' xlink:href='#fusion_node' transform='translate(2,4)'/>
        <use id='vdof_index_MCP' xlink:href='#2dof'/>
      </g>
    </svg>"""

    def test_isolated_sensor_keeps_source_viewbox_and_authored_transform_chain(self):
        data = semantic_instance_svg_bytes(self.SAMPLE, "G_IndexMPJ")
        self.assertTrue(data)
        root = ET.fromstring(data)
        self.assertEqual("0 0 100 100", root.attrib.get("viewBox"))
        text = data.decode("utf-8")
        self.assertIn("translate(-13,3)", text)
        self.assertIn("matrix(1,0,0,1,7,9)", text)


    def test_parent_affine_recovers_authored_sensor_layer_translation(self):
        affine = semantic_instance_parent_affine(self.SAMPLE, "G_IndexMPJ")
        self.assertEqual([1.0, 0.0, 0.0, 1.0, -13.0, 3.0], affine)

    def test_port_source_spec_uses_real_primitive_and_full_instance_chain(self):
        primitive, affine = semantic_port_source_spec(self.SAMPLE, "G_IndexMPJ", "out")
        self.assertEqual("port_out", primitive)
        # sensors layer (-13,+3) followed by instance translation (+7,+9).
        self.assertAlmostEqual(-6.0, affine[4], places=12)
        self.assertAlmostEqual(12.0, affine[5], places=12)


    def test_complete_instance_affine_keeps_local_prototype_frame(self):
        affine = semantic_instance_affine(self.SAMPLE, "G_IndexMPJ")
        # sensors layer (-13,+3) + instance (+7,+9) = (-6,+12)
        self.assertAlmostEqual(-6.0, affine[4], places=12)
        self.assertAlmostEqual(12.0, affine[5], places=12)

    def test_compact_preview_filters_virtual_layer_and_unpublished_sensor(self):
        data = preview_svg_bytes(self.SAMPLE, {}, published_sensors=["G_IndexMPJ"], xray=True)
        self.assertTrue(data)
        text = data.decode("utf-8")
        self.assertIn("G_IndexMPJ", text)
        self.assertNotIn("fusion_finger_abduction", text)
        self.assertNotIn("vdof_index_MCP", text)

    def test_semantic_catalog_keeps_fusion_and_joint_instances_addressable(self):
        catalog = svg_semantic_instance_port_catalog(self.SAMPLE)
        self.assertIn("fusion_finger_abduction", catalog)
        self.assertIn("vdof_index_MCP", catalog)
        self.assertEqual("fusion_node", catalog["fusion_finger_abduction"]["prototype"])
        self.assertEqual("2dof", catalog["vdof_index_MCP"]["prototype"])


class TestPostureUiTheme(unittest.TestCase):

    def test_packaged_theme_exposes_visual_scale_and_noodle_widths(self):
        theme, source = load_ui_theme(path="/path/that/does/not/exist")
        self.assertEqual(1, int(theme.get("schema_version", -1)))
        self.assertGreater(float(theme["port"]["tangent_length"]), 0.0)
        self.assertGreater(float(theme["noodle"]["normal_width"]), 0.0)
        self.assertGreater(float(theme["glyph"]["port_scale"]), 0.0)
        self.assertTrue(str(theme["diagnostic"]["invalid_colour"]).startswith("#"))
        self.assertTrue(str(theme["diagnostic"]["open_colour"]).startswith("#"))
        self.assertGreater(float(theme["diagnostic"]["noodle_width"]), 0.0)
        self.assertTrue(source)


if __name__ == "__main__":
    unittest.main()
