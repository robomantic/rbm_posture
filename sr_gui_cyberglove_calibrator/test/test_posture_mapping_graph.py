#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
import os
import tempfile
import unittest
from pathlib import Path

from sr_gui_cyberglove_calibrator.posture_mapping_graph import (
    MappingGraph, compare_legacy_linear_equivalence, ensure_default_graph_profile,
    import_legacy_linear_map, load_graph_profile, packaged_graph_path,
    parse_legacy_linear_map, save_graph_profile,
)


class MappingGraphTest(unittest.TestCase):
    def setUp(self):
        self.descriptors = {
            'fusion_finger_abduction': {
                'type': 'elastic_chain_v1',
                'inputs': ['G_MiddleIndexAb', 'G_RingMiddleAb', 'G_PinkieRingAb'],
                'outputs': ['index_MCP_abd', 'middle_MCP_abd', 'ring_MCP_abd', 'little_MCP_abd'],
                'legacy_mode': False,
                'limit_deg': 40.0,
                'topic': '/right/derived/joint_states',
            },
            'fusion_thumb_cmc': {
                'type': 'opposition_coupling_v1',
                'inputs': ['G_ThumbRotate', 'G_ThumbAb'],
                'outputs': ['thumb_CMC_flex', 'thumb_CMC_abd', 'thumb_CMC_rot'],
                'rotation_flex_gain': 0.50,
                'rotation_abd_gain': 0.25,
                'rotation_limit_deg': 35.0,
                'topic': '/right/derived/joint_states',
            },
        }
        self.fixture = str(Path(__file__).resolve().parent / 'fixtures' / 'glove_to_human_2603.map')

    def test_packaged_profile_loads_and_validates(self):
        graph = load_graph_profile(packaged_graph_path())
        self.assertEqual(12, len(graph.edges))
        self.assertEqual(7, len(graph.edges_for_fusion('fusion_finger_abduction')))
        self.assertEqual(5, len(graph.edges_for_fusion('fusion_thumb_cmc')))
        self.assertTrue(graph.validate())

    def test_packaged_profile_matches_current_runtime_descriptors(self):
        persisted = load_graph_profile(packaged_graph_path())
        runtime = MappingGraph.from_fusion_descriptors(self.descriptors)
        matches, message = persisted.runtime_match(runtime)
        self.assertTrue(matches, message)

    def test_legacy_profile_schema1_is_still_readable(self):
        old = load_graph_profile(packaged_graph_path()).to_dict()
        old['schema_version'] = 1
        old['scope'] = 'fusion_subgraph_v1'
        with tempfile.TemporaryDirectory() as td:
            path = os.path.join(td, 'old.yaml')
            import yaml
            with open(path, 'w') as f:
                yaml.safe_dump(old, f, sort_keys=False)
            graph = load_graph_profile(path)
            self.assertEqual(12, len(graph.edges))
            self.assertFalse(graph.has_legacy_linear_import())

    def test_legacy_map_parses_named_16x20_matrix(self):
        legacy = parse_legacy_linear_map(self.fixture, transposed=False)
        self.assertEqual(16, len(legacy.input_order))
        self.assertEqual(20, len(legacy.output_order))
        self.assertEqual('G_PinkieRingAb', legacy.input_order[0])
        self.assertEqual('G_RingMiddleAb', legacy.input_order[-1])
        self.assertEqual('thumb_distal_joint', legacy.output_order[0])

    def test_legacy_import_creates_14_direct_edges_and_projection(self):
        graph = load_graph_profile(packaged_graph_path())
        legacy = parse_legacy_linear_map(self.fixture)
        merged = import_legacy_linear_map(graph, legacy)
        self.assertEqual(14, len(merged.direct_edges()))
        self.assertEqual(26, len(merged.edges))
        projection = merged.metadata['model_projection']['outputs']
        self.assertEqual(20, len(projection))
        self.assertEqual('fusion', projection['thumb_proximal_joint']['owner'])
        self.assertEqual('direct', projection['index_proximal_joint']['owner'])

    def test_legacy_linear_import_is_numerically_equivalent(self):
        graph = load_graph_profile(packaged_graph_path())
        legacy = parse_legacy_linear_map(self.fixture)
        merged = import_legacy_linear_map(graph, legacy)
        ok, message = compare_legacy_linear_equivalence(merged, legacy)
        self.assertTrue(ok, message)
        self.assertIn('14 direct edges', message)
        self.assertIn('19 vectors', message)

    def test_direct_weight_change_is_detected(self):
        graph = load_graph_profile(packaged_graph_path())
        legacy = parse_legacy_linear_map(self.fixture)
        merged = import_legacy_linear_map(graph, legacy)
        edges = list(merged.edges)
        for i, edge in enumerate(edges):
            if not edge.fusion_id:
                edges[i] = edge._replace(weight=edge.weight + 0.125)
                break
        changed = MappingGraph(edges, fusion_nodes=merged.fusion_nodes, metadata=merged.metadata)
        ok, message = compare_legacy_linear_equivalence(changed, legacy)
        self.assertFalse(ok)
        self.assertIn('mismatch', message)

    def test_runtime_fusion_match_ignores_imported_direct_edges(self):
        graph = load_graph_profile(packaged_graph_path())
        legacy = parse_legacy_linear_map(self.fixture)
        merged = import_legacy_linear_map(graph, legacy)
        runtime = MappingGraph.from_fusion_descriptors(self.descriptors)
        ok, message = merged.runtime_match(runtime)
        self.assertTrue(ok, message)

    def test_yaml_round_trip_preserves_imported_weights(self):
        graph = load_graph_profile(packaged_graph_path())
        legacy = parse_legacy_linear_map(self.fixture)
        graph = import_legacy_linear_map(graph, legacy)
        with tempfile.TemporaryDirectory() as td:
            path = os.path.join(td, 'mapping.yaml')
            save_graph_profile(graph, path, backup=False)
            again = load_graph_profile(path)
            self.assertEqual(graph.topology_signature(), again.topology_signature())
            self.assertEqual(graph.direct_weight_signature(), again.direct_weight_signature())
            ok, message = compare_legacy_linear_equivalence(again, legacy)
            self.assertTrue(ok, message)

    def test_default_profile_creation_is_non_destructive(self):
        with tempfile.TemporaryDirectory() as td:
            path = os.path.join(td, 'posture_mapping.yaml')
            actual, graph, created = ensure_default_graph_profile(path)
            self.assertTrue(created)
            self.assertEqual(os.path.abspath(path), actual)
            self.assertTrue(Path(path).is_file())
            actual2, graph2, created2 = ensure_default_graph_profile(path)
            self.assertFalse(created2)
            self.assertEqual(graph.topology_signature(), graph2.topology_signature())

    def test_duplicate_edges_rejected(self):
        descriptors = {'fusion_thumb_cmc': {
            'type': 'opposition_coupling_v1',
            'inputs': ['G_ThumbRotate', 'G_ThumbRotate'],
            'outputs': [],
        }}
        with self.assertRaises(ValueError):
            MappingGraph.from_fusion_descriptors(descriptors)

    def test_transposed_legacy_map_is_refused_explicitly(self):
        with self.assertRaises(ValueError):
            parse_legacy_linear_map(self.fixture, transposed=True)


if __name__ == '__main__':
    unittest.main()
