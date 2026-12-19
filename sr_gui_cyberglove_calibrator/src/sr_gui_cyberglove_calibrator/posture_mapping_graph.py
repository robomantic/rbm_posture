#!/usr/bin/env python3
# -*- coding: utf-8 -*-
# Copyright 2026 Gereon Buescher
# Copyright 2026 Robomantic
# SPDX-License-Identifier: GPL-2.0-only

"""Validated semantic posture-mapping graph and legacy-map migration support.

D129 extends the D128 fusion-only YAML profile with an equivalence-gated
migration path for the historical direct linear ``.map`` matrix.  The running
C++ remapper still owns execution in D129.  The YAML graph is therefore a
validated editor/migration model until a later Delta explicitly switches the
runtime consumer after numerical equivalence has been demonstrated.
"""
from __future__ import annotations

import copy
import hashlib
import math
import os
import re
import shutil
import tempfile
import time
from collections import namedtuple
from pathlib import Path

import yaml

SCHEMA_VERSION = 2
GRAPH_KIND = "rbm_posture_mapping"
GRAPH_SCOPE = "semantic_mapping_v1"
LEGACY_SCOPE = "fusion_subgraph_v1"

GraphEdge = namedtuple("GraphEdge", "source source_port target target_port fusion_id weight")
GraphEdge.__new__.__defaults__ = ("", 1.0)

LegacyLinearMap = namedtuple(
    "LegacyLinearMap",
    "path sha256 input_order output_order matrix transposed",
)

LEGACY_CANONICAL_ORDER_16 = (
    "G_PinkieRingAb", "G_ThumbIJ", "G_ThumbMPJ", "G_IndexPIJ",
    "G_IndexMPJ", "G_MiddlePIJ", "G_MiddleMPJ", "G_RingPIJ",
    "G_RingMPJ", "G_PinkieMPJ", "G_PinkiePIJ", "G_PalmArch",
    "G_ThumbRotate", "G_ThumbAb", "G_MiddleIndexAb", "G_RingMiddleAb",
)

_OUTPUT_TO_VDOF_PORT = {
    "index_MCP_abd": ("vdof_index_MCP", "in_abd"),
    "middle_MCP_abd": ("vdof_middle_MCP", "in_abd"),
    "ring_MCP_abd": ("vdof_ring_MCP", "in_abd"),
    "little_MCP_abd": ("vdof_little_MCP", "in_abd"),
    "thumb_CMC_flex": ("vdof_thumb_CMC", "in_flex"),
    "thumb_CMC_abd": ("vdof_thumb_CMC", "in_abd"),
    "thumb_CMC_rot": ("vdof_thumb_CMC", "in_rot"),
}

# Historical human-hand model output -> semantic virtual DoF/port.
# This is the model-projection bridge used only for equivalence testing and
# migration.  It keeps semantic DoFs independent of URDF/model joint names.
_LEGACY_MODEL_PROJECTION = {
    "thumb_distal_joint": ("vdof_thumb_IP", "in_flex"),
    "thumb_middle_joint": ("vdof_thumb_MCP", "in_flex"),
    "thumb_abduction_joint": ("vdof_thumb_CMC", "in_abd"),
    "thumb_proximal_joint": ("vdof_thumb_CMC", "in_flex"),
    "index_middle_joint": ("vdof_index_PIP", "in_flex"),
    "index_distal_joint": ("vdof_index_DIP", "in_flex"),
    "index_proximal_joint": ("vdof_index_MCP", "in_flex"),
    "index_abduction_joint": ("vdof_index_MCP", "in_abd"),
    "middle_middle_joint": ("vdof_middle_PIP", "in_flex"),
    "middle_distal_joint": ("vdof_middle_DIP", "in_flex"),
    "middle_proximal_joint": ("vdof_middle_MCP", "in_flex"),
    "middle_abduction_joint": ("vdof_middle_MCP", "in_abd"),
    "ring_middle_joint": ("vdof_ring_PIP", "in_flex"),
    "ring_distal_joint": ("vdof_ring_DIP", "in_flex"),
    "ring_proximal_joint": ("vdof_ring_MCP", "in_flex"),
    "ring_abduction_joint": ("vdof_ring_MCP", "in_abd"),
    "little_middle_joint": ("vdof_little_PIP", "in_flex"),
    "little_distal_joint": ("vdof_little_DIP", "in_flex"),
    "little_proximal_joint": ("vdof_little_MCP", "in_flex"),
    "little_abduction_joint": ("vdof_little_MCP", "in_abd"),
}

_FINGER_FUSION_PROJECTION_OUTPUTS = {
    "index_abduction_joint", "middle_abduction_joint",
    "ring_abduction_joint", "little_abduction_joint",
}
_THUMB_FUSION_PROJECTION_OUTPUTS = {"thumb_proximal_joint", "thumb_abduction_joint"}
_SENSOR_RE = re.compile(r"G_[A-Za-z0-9_]+")


def default_graph_path():
    return os.path.expanduser("~/.ros/rbm_posture/posture_mapping.yaml")


def packaged_graph_path():
    return str(Path(__file__).resolve().parent / "resources" / "posture_mapping_default.yaml")


def _edge_key(edge):
    return (edge.source, edge.source_port, edge.target, edge.target_port)


def _node_kind(node_id):
    if str(node_id).startswith("G_"):
        return "sensor"
    if str(node_id).startswith("fusion_"):
        return "fusion"
    if str(node_id).startswith("vdof_"):
        return "virtual_dof"
    return "unknown"


def _file_sha256(path):
    h = hashlib.sha256()
    with open(path, "rb") as stream:
        for block in iter(lambda: stream.read(1 << 20), b""):
            h.update(block)
    return h.hexdigest()


def parse_legacy_linear_map(path, transposed=False):
    """Parse the historical whitespace matrix while preserving names/order.

    D129 intentionally supports the active RBM row-major path only.  A
    transposed legacy mapping must first be converted explicitly; silently
    guessing its semantics would defeat the migration/equivalence gate.
    """
    path = os.path.abspath(os.path.expanduser(str(path)))
    if transposed:
        raise ValueError("D129 legacy-map migration requires transposed=false")
    if not os.path.isfile(path):
        raise ValueError("legacy mapping file not found: {}".format(path))

    comment_inputs = []
    output_order = []
    matrix = []
    data_started = False
    with open(path, "r", encoding="utf-8", errors="replace") as stream:
        for raw in stream:
            line = raw.strip()
            if not line:
                continue
            if line.startswith("#"):
                if not data_started:
                    for name in _SENSOR_RE.findall(line):
                        if name not in comment_inputs:
                            comment_inputs.append(name)
                continue
            data_started = True
            fields = line.replace("\t", " ").split()
            if not fields:
                continue
            output_name = fields[0]
            values = []
            for token in fields[1:]:
                try:
                    values.append(float(token))
                except ValueError:
                    continue
            if not values:
                raise ValueError("legacy mapping row has no numeric coefficients: {}".format(output_name))
            if matrix and len(values) != len(matrix[0]):
                raise ValueError("legacy mapping has inconsistent row width")
            output_order.append(str(output_name))
            matrix.append(tuple(values))

    if not matrix:
        raise ValueError("legacy mapping contains no matrix rows")
    width = len(matrix[0])
    if len(comment_inputs) == width:
        input_order = tuple(comment_inputs)
    elif width == len(LEGACY_CANONICAL_ORDER_16):
        input_order = tuple(LEGACY_CANONICAL_ORDER_16)
    else:
        raise ValueError(
            "legacy mapping input order is unavailable for {} columns".format(width)
        )
    if len(set(input_order)) != len(input_order):
        raise ValueError("legacy mapping input order contains duplicate sensor identities")
    if len(set(output_order)) != len(output_order):
        raise ValueError("legacy mapping contains duplicate output joint names")
    return LegacyLinearMap(
        path=path,
        sha256=_file_sha256(path),
        input_order=tuple(input_order),
        output_order=tuple(output_order),
        matrix=tuple(matrix),
        transposed=False,
    )


def _fusion_owned_model_outputs(graph):
    owned = set()
    if "fusion_finger_abduction" in graph.fusion_nodes:
        owned.update(_FINGER_FUSION_PROJECTION_OUTPUTS)
    if "fusion_thumb_cmc" in graph.fusion_nodes:
        owned.update(_THUMB_FUSION_PROJECTION_OUTPUTS)
    return owned


class MappingGraph(object):
    """Validated shallow Sensor -> [Fusion] -> virtual-DoF graph."""

    def __init__(self, edges=(), fusion_nodes=None, metadata=None):
        self.edges = tuple(edges)
        self.fusion_nodes = copy.deepcopy(dict(fusion_nodes or {}))
        self.metadata = copy.deepcopy(dict(metadata or {}))

    @classmethod
    def from_fusion_descriptors(cls, descriptors):
        edges = []
        fusion_nodes = {}
        for fusion_id, descriptor in sorted(dict(descriptors or {}).items()):
            fusion_id = str(fusion_id)
            inputs = [str(x) for x in (descriptor.get("inputs", []) or [])]
            outputs = [str(x) for x in (descriptor.get("outputs", []) or [])]
            params = {}
            for key, value in sorted(dict(descriptor).items()):
                if key in ("inputs", "outputs", "type", "topic", "projected_outputs"):
                    continue
                if isinstance(value, (str, int, float, bool)) or value is None:
                    params[str(key)] = value
            fusion_nodes[fusion_id] = {
                "type": str(descriptor.get("type", "unknown")),
                "parameters": params,
            }
            for sensor_id in inputs:
                if sensor_id.startswith("G_"):
                    edges.append(GraphEdge(sensor_id, "out", fusion_id, "in", fusion_id, 1.0))
            for output_name in outputs:
                target = _OUTPUT_TO_VDOF_PORT.get(output_name)
                if target:
                    edges.append(GraphEdge(fusion_id, "out", target[0], target[1], fusion_id, 1.0))
        graph = cls(edges, fusion_nodes=fusion_nodes, metadata={"source": "runtime_descriptors"})
        graph.validate()
        return graph

    @classmethod
    def from_dict(cls, data):
        data = dict(data or {})
        schema = int(data.get("schema_version", 0))
        if schema not in (1, SCHEMA_VERSION, 3):
            raise ValueError("unsupported posture mapping schema_version: {}".format(schema))
        if str(data.get("kind", "")) != GRAPH_KIND:
            raise ValueError("unexpected posture mapping kind: {!r}".format(data.get("kind")))
        scope = str(data.get("scope", ""))
        if schema == 1:
            if scope != LEGACY_SCOPE:
                raise ValueError("unsupported schema-1 posture mapping scope: {!r}".format(scope))
        elif scope != GRAPH_SCOPE:
            raise ValueError("unsupported posture mapping scope: {!r}".format(scope))

        nodes = dict(data.get("nodes", {}) or {})
        fusion_nodes = {}
        for node_id, spec in nodes.items():
            spec = dict(spec or {})
            kind = str(spec.get("kind", ""))
            role = str(spec.get("role", ""))
            if kind == "fusion" or role == "fusion":
                fusion_nodes[str(node_id)] = {
                    "type": str(spec.get("implementation", spec.get("type", "unknown"))),
                    "parameters": copy.deepcopy(dict(spec.get("parameters", {}) or {})),
                }

        edges = []
        for row in list(data.get("edges", []) or []):
            row = dict(row or {})
            source = dict(row.get("from", {}) or {})
            target = dict(row.get("to", {}) or {})
            sid = str(source.get("node", "")); tid = str(target.get("node", ""))
            fusion_id = tid if tid.startswith("fusion_") else (sid if sid.startswith("fusion_") else "")
            weight = float(row.get("weight", 1.0))
            edges.append(GraphEdge(
                sid, str(source.get("port", "")),
                tid, str(target.get("port", "")), fusion_id, weight,
            ))

        metadata = {
            "source_schema_version": schema,
            "legacy_linear_mapping": copy.deepcopy(dict(data.get("legacy_linear_mapping", {}) or {})),
            "model_projection": copy.deepcopy(dict(data.get("model_projection", {}) or {})),
        }
        graph = cls(edges, fusion_nodes=fusion_nodes, metadata=metadata)
        graph.validate(nodes=nodes)
        return graph

    def to_dict(self):
        node_ids = set()
        for edge in self.edges:
            node_ids.add(edge.source); node_ids.add(edge.target)
        nodes = {}
        for node_id in sorted(node_ids):
            kind = _node_kind(node_id)
            spec = {"kind": kind}
            if kind == "fusion":
                f = self.fusion_nodes.get(node_id, {})
                spec["type"] = str(f.get("type", "unknown"))
                params = copy.deepcopy(dict(f.get("parameters", {}) or {}))
                if params:
                    spec["parameters"] = params
            nodes[node_id] = spec

        rows = []
        for edge in sorted(self.edges, key=_edge_key):
            row = {
                "from": {"node": edge.source, "port": edge.source_port},
                "to": {"node": edge.target, "port": edge.target_port},
            }
            if abs(float(edge.weight) - 1.0) > 1.0e-12:
                row["weight"] = float(edge.weight)
            rows.append(row)

        data = {
            "schema_version": SCHEMA_VERSION,
            "kind": GRAPH_KIND,
            "scope": GRAPH_SCOPE,
            "nodes": nodes,
            "edges": rows,
        }
        legacy = dict(self.metadata.get("legacy_linear_mapping", {}) or {})
        if legacy:
            data["legacy_linear_mapping"] = legacy
        projection = dict(self.metadata.get("model_projection", {}) or {})
        if projection:
            data["model_projection"] = projection
        return data

    def validate(self, nodes=None):
        nodes = dict(nodes or {})
        seen = set()
        for edge in self.edges:
            if not edge.source or not edge.target or not edge.source_port or not edge.target_port:
                raise ValueError("mapping edge requires source/target nodes and ports")
            if edge.source.startswith("fusion_") and edge.target.startswith("fusion_"):
                raise ValueError("fusion-to-fusion edges are not supported")
            if not (edge.source.startswith("G_") or edge.source.startswith("fusion_")):
                raise ValueError("invalid graph source: {}".format(edge.source))
            if not (edge.target.startswith("fusion_") or edge.target.startswith("vdof_")):
                raise ValueError("invalid graph target: {}".format(edge.target))
            if not math.isfinite(float(edge.weight)):
                raise ValueError("mapping edge weight must be finite: {}".format(_edge_key(edge)))
            key = _edge_key(edge)
            if key in seen:
                raise ValueError("duplicate mapping edge: {}".format(key))
            seen.add(key)
            if nodes and (edge.source not in nodes or edge.target not in nodes):
                raise ValueError("edge references undefined node: {}".format(key))
        for fusion_id in self.fusion_nodes:
            if not fusion_id.startswith("fusion_"):
                raise ValueError("invalid fusion id: {}".format(fusion_id))
        return True

    def direct_edges(self):
        return tuple(edge for edge in self.edges if not edge.fusion_id)

    def fusion_edges(self):
        return tuple(edge for edge in self.edges if edge.fusion_id)

    def edges_for_fusion(self, fusion_id):
        return tuple(edge for edge in self.edges if edge.fusion_id == fusion_id)

    def topology_signature(self, fusion_only=False):
        edges = self.fusion_edges() if fusion_only else self.edges
        return tuple(sorted(_edge_key(edge) for edge in edges))

    def direct_weight_signature(self):
        return tuple(sorted(
            (_edge_key(edge), round(float(edge.weight), 12)) for edge in self.direct_edges()
        ))

    def fusion_type_signature(self):
        return tuple(sorted((fid, str(spec.get("type", "unknown"))) for fid, spec in self.fusion_nodes.items()))

    def fusion_parameter_signature(self):
        rows = []
        for fusion_id, spec in sorted(self.fusion_nodes.items()):
            params = dict(spec.get("parameters", {}) or {})
            for key, value in sorted(params.items()):
                if isinstance(value, float):
                    value = round(value, 9)
                rows.append((fusion_id, str(key), value))
        return tuple(rows)

    def runtime_match(self, runtime_graph):
        """Compare only the fusion subgraph currently published by C++ runtime."""
        if runtime_graph is None:
            return False, "runtime graph unavailable"
        if self.topology_signature(fusion_only=True) != runtime_graph.topology_signature(fusion_only=True):
            return False, "fusion topology differs from live remapper"
        if self.fusion_type_signature() != runtime_graph.fusion_type_signature():
            return False, "fusion type differs from live remapper"
        if self.fusion_parameter_signature() != runtime_graph.fusion_parameter_signature():
            return False, "fusion parameters differ from live remapper"
        return True, "fusion graph matches live remapper"

    def has_legacy_linear_import(self):
        meta = dict(self.metadata.get("legacy_linear_mapping", {}) or {})
        return bool(self.direct_edges()) and str(meta.get("migration_status", "")).startswith("imported")


def import_legacy_linear_map(graph, legacy_map):
    """Return graph + direct edges + model projection for one row-major .map."""
    if legacy_map.transposed:
        raise ValueError("transposed legacy maps are not supported by D129 migration")
    graph.validate()
    owned = _fusion_owned_model_outputs(graph)
    direct_edges = []
    projection_outputs = {}
    unknown_nonzero = []

    for output_name, row in zip(legacy_map.output_order, legacy_map.matrix):
        semantic = _LEGACY_MODEL_PROJECTION.get(output_name)
        if semantic is None:
            if any(abs(float(x)) > 1.0e-12 for x in row):
                unknown_nonzero.append(output_name)
            continue
        vdof, port = semantic
        owner = "fusion" if output_name in owned else "direct"
        projection_outputs[output_name] = {
            "from": {"node": vdof, "port": port},
            "gain": 1.0,
            "owner": owner,
        }
        if owner != "direct":
            continue
        for sensor, weight in zip(legacy_map.input_order, row):
            weight = float(weight)
            if abs(weight) <= 1.0e-12:
                continue
            direct_edges.append(GraphEdge(sensor, "out", vdof, port, "", weight))

    if unknown_nonzero:
        raise ValueError(
            "legacy mapping has non-zero outputs without semantic projection: {}".format(
                ", ".join(sorted(unknown_nonzero)))
        )

    # Replace only direct edges; fusion topology/parameters remain untouched.
    merged_edges = tuple(graph.fusion_edges()) + tuple(direct_edges)
    metadata = copy.deepcopy(graph.metadata)
    metadata["legacy_linear_mapping"] = {
        "authority": "external_legacy_map",
        "migration_status": "imported_equivalent_not_runtime",
        "source_path": legacy_map.path,
        "source_sha256": legacy_map.sha256,
        "input_order": list(legacy_map.input_order),
        "output_order": list(legacy_map.output_order),
        "transposed": bool(legacy_map.transposed),
    }
    metadata["model_projection"] = {
        "target": "legacy_human_hand_v1",
        "outputs": projection_outputs,
    }
    merged = MappingGraph(merged_edges, fusion_nodes=graph.fusion_nodes, metadata=metadata)
    merged.validate()
    return merged


def _legacy_matrix_output(legacy_map, sensor_values):
    values = [float(sensor_values.get(name, 0.0)) for name in legacy_map.input_order]
    result = {}
    for output_name, row in zip(legacy_map.output_order, legacy_map.matrix):
        result[output_name] = sum(float(v) * float(w) for v, w in zip(values, row))
    return result


def _graph_direct_vdofs(graph, sensor_values):
    result = {}
    for edge in graph.direct_edges():
        key = (edge.target, edge.target_port)
        result[key] = result.get(key, 0.0) + float(sensor_values.get(edge.source, 0.0)) * float(edge.weight)
    return result


def _graph_projected_direct_outputs(graph, sensor_values):
    vdofs = _graph_direct_vdofs(graph, sensor_values)
    projection = dict(graph.metadata.get("model_projection", {}) or {})
    outputs = dict(projection.get("outputs", {}) or {})
    result = {}
    for output_name, spec in outputs.items():
        spec = dict(spec or {})
        if str(spec.get("owner", "direct")) != "direct":
            continue
        source = dict(spec.get("from", {}) or {})
        key = (str(source.get("node", "")), str(source.get("port", "")))
        result[str(output_name)] = vdofs.get(key, 0.0) * float(spec.get("gain", 1.0))
    return result


def _equivalence_vectors(input_order):
    names = tuple(input_order)
    vectors = []
    vectors.append(dict((name, 0.0) for name in names))
    vectors.append(dict((name, 1.0) for name in names))
    vectors.append(dict((name, (idx + 1) * 0.125 - 0.75) for idx, name in enumerate(names)))
    for basis_name in names:
        row = dict((name, 0.0) for name in names)
        row[basis_name] = 1.0
        vectors.append(row)
    return tuple(vectors)


def compare_legacy_linear_equivalence(graph, legacy_map, tolerance=1.0e-10):
    """Compare only matrix-owned outputs; fusion outputs are gated separately."""
    if not graph.direct_edges():
        return False, "legacy linear mapping has not been imported"
    vectors = _equivalence_vectors(legacy_map.input_order)
    projection = dict(graph.metadata.get("model_projection", {}) or {})
    outputs = dict(projection.get("outputs", {}) or {})
    direct_output_names = sorted(
        name for name, spec in outputs.items()
        if str(dict(spec or {}).get("owner", "direct")) == "direct"
    )
    if not direct_output_names:
        return False, "graph contains no direct model-projection outputs"
    for vector_index, sensor_values in enumerate(vectors):
        expected = _legacy_matrix_output(legacy_map, sensor_values)
        actual = _graph_projected_direct_outputs(graph, sensor_values)
        for output_name in direct_output_names:
            error = abs(float(actual.get(output_name, 0.0)) - float(expected.get(output_name, 0.0)))
            if error > float(tolerance):
                return False, (
                    "legacy linear mismatch at vector {} output {}: error {:.6g}".format(
                        vector_index, output_name, error
                    )
                )
    return True, "linear equivalence PASS · {} direct edges · {} vectors".format(
        len(graph.direct_edges()), len(vectors)
    )


def load_graph_profile(path):
    path = os.path.abspath(os.path.expanduser(str(path)))
    with open(path, "r", encoding="utf-8") as stream:
        data = yaml.safe_load(stream) or {}
    return MappingGraph.from_dict(data)


def save_graph_payload(data, path, backup=True):
    """Atomically persist one validated MappingGraph dictionary.

    Schema 2 and schema 3 are both accepted.  MappingGraph.from_dict performs
    the structural/name validation shared by the GUI and migration code before
    any active file is touched.
    """
    data = copy.deepcopy(dict(data or {}))
    MappingGraph.from_dict(data)
    path = os.path.abspath(os.path.expanduser(str(path)))
    parent = os.path.dirname(path)
    os.makedirs(parent, exist_ok=True)
    backup_path = ""
    if backup and os.path.isfile(path):
        stamp = time.strftime("%Y%m%d-%H%M%S")
        base_backup = path + ".bak-" + stamp
        backup_path = base_backup
        suffix = 1
        while os.path.exists(backup_path):
            backup_path = base_backup + "-{}".format(suffix)
            suffix += 1
        shutil.copy2(path, backup_path)
    payload = yaml.safe_dump(data, default_flow_style=False, sort_keys=False)
    fd, tmp_name = tempfile.mkstemp(prefix="." + os.path.basename(path) + ".", dir=parent, text=True)
    try:
        with os.fdopen(fd, "w", encoding="utf-8") as stream:
            stream.write(payload)
            stream.flush(); os.fsync(stream.fileno())
        os.replace(tmp_name, path)
    finally:
        if os.path.exists(tmp_name):
            os.unlink(tmp_name)
    return path, backup_path


def save_graph_profile(graph, path, backup=True):
    graph.validate()
    saved, _backup = save_graph_payload(graph.to_dict(), path, backup=backup)
    return saved


def ensure_default_graph_profile(path=None):
    path = os.path.abspath(os.path.expanduser(str(path or default_graph_path())))
    if os.path.isfile(path):
        graph = load_graph_profile(path)
        return path, graph, False
    source = packaged_graph_path()
    graph = load_graph_profile(source)
    save_graph_profile(graph, path, backup=False)
    return path, graph, True
