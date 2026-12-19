#!/usr/bin/env python3
# -*- coding: utf-8 -*-
#
# Copyright 2026 Gereon Buescher
# Copyright 2026 Robomantic
#
# SPDX-License-Identifier: GPL-2.0-only

"""Scene-independent editor model for RBM posture MappingGraph topology.

D137 deliberately keeps graphical placement separate from executable mapping
semantics.  The QGraphics layer can therefore move/rotate items without
silently changing the graph, while snap/unsnap operations are expressed as
explicit topology edits here.

The core is dependency-light (standard library only) so it can be unit-tested
without ROS or Qt.  It models:

* the currently published physical-sensor inventory (view availability only);
* persistent fusion-node ports with stable IDs;
* noodle creation/disconnection;
* draft/unconfigured fusion nodes;
* schema-3 graph serialisation;
* independent layout state/revision.

It does not execute fusion mathematics.  Runtime authority remains the
responsibility of sr_remappers and its validated static fusion registry.
"""

from __future__ import annotations

import copy
import math
from collections import OrderedDict
from dataclasses import dataclass, field
from typing import Callable, Dict, Iterable, List, Optional, Sequence, Set, Tuple


ROLE_SENSOR = "sensor"
ROLE_FUSION = "fusion"
ROLE_VDOF = "vdof"

DIR_INPUT = "input"
DIR_OUTPUT = "output"

STATUS_DRAFT = "draft"
STATUS_ACTIVE = "active"

DEFAULT_SIGNAL_KIND = "angle"
DEFAULT_UNIT = "deg"

DIAG_VALID = "valid"
DIAG_INCOMPLETE = "incomplete"
DIAG_MODEL_UNBOUND = "model_unbound"
DIAG_INVALID = "invalid"

_DIAG_PRIORITY = {
    DIAG_VALID: 0,
    DIAG_MODEL_UNBOUND: 1,
    DIAG_INCOMPLETE: 2,
    DIAG_INVALID: 3,
}


class GraphEditError(ValueError):
    """Raised when an editor operation would create an invalid graph state."""


@dataclass(frozen=True)
class Endpoint:
    node: str
    port: str


@dataclass(frozen=True)
class GraphDiagnostic:
    """One whole-graph validation finding shared by all editor views."""

    state: str
    code: str
    message: str
    connection_ids: Tuple[str, ...] = ()
    endpoints: Tuple[Endpoint, ...] = ()
    nodes: Tuple[str, ...] = ()

    @property
    def blocks_semantic_commit(self) -> bool:
        return self.state in (DIAG_INVALID, DIAG_INCOMPLETE)

    @property
    def blocks_current_model(self) -> bool:
        return self.state in (DIAG_INVALID, DIAG_INCOMPLETE, DIAG_MODEL_UNBOUND)


@dataclass
class GraphValidationReport:
    diagnostics: List[GraphDiagnostic] = field(default_factory=list)

    @property
    def state(self) -> str:
        if not self.diagnostics:
            return DIAG_VALID
        return max((d.state for d in self.diagnostics),
                   key=lambda state: _DIAG_PRIORITY.get(state, -1))

    @property
    def has_invalid(self) -> bool:
        return any(d.state == DIAG_INVALID for d in self.diagnostics)

    @property
    def has_incomplete(self) -> bool:
        return any(d.state == DIAG_INCOMPLETE for d in self.diagnostics)

    @property
    def has_model_unbound(self) -> bool:
        return any(d.state == DIAG_MODEL_UNBOUND for d in self.diagnostics)

    @property
    def semantic_commit_ready(self) -> bool:
        return not any(d.blocks_semantic_commit for d in self.diagnostics)

    @property
    def current_model_ready(self) -> bool:
        return not any(d.blocks_current_model for d in self.diagnostics)

    def for_connection(self, connection_id: str) -> List[GraphDiagnostic]:
        connection_id = str(connection_id)
        return [d for d in self.diagnostics if connection_id in d.connection_ids]

    def for_endpoint(self, node: str, port: str) -> List[GraphDiagnostic]:
        endpoint = Endpoint(str(node), str(port))
        return [d for d in self.diagnostics if endpoint in d.endpoints]

    def dominant_for_connection(self, connection_id: str) -> Optional[GraphDiagnostic]:
        values = self.for_connection(connection_id)
        return max(values, key=lambda d: _DIAG_PRIORITY.get(d.state, -1)) if values else None

    def dominant_for_endpoint(self, node: str, port: str) -> Optional[GraphDiagnostic]:
        values = self.for_endpoint(node, port)
        return max(values, key=lambda d: _DIAG_PRIORITY.get(d.state, -1)) if values else None

    def summary(self, limit: int = 2) -> str:
        if not self.diagnostics:
            return "valid"
        messages = []
        for diag in self.diagnostics:
            if diag.message not in messages:
                messages.append(diag.message)
        shown = messages[:max(1, int(limit))]
        text = "; ".join(shown)
        if len(messages) > len(shown):
            text += " (+%d more)" % (len(messages) - len(shown))
        return text


@dataclass
class GraphEditResult:
    accepted: bool
    report: GraphValidationReport
    value: object = None
    error: str = ""


@dataclass
class SensorInventoryItem:
    """One signal currently published by the glove.

    `source_name` is the name occurring in JointState/bag data.  `semantic_id`
    and `display_name` are intentionally separate so future profiles can add
    cleaner expert-facing identities without renaming historical ROS signals.
    """

    source_name: str
    semantic_id: str = ""
    display_name: str = ""
    signal_kind: str = DEFAULT_SIGNAL_KIND
    unit: str = DEFAULT_UNIT

    @property
    def graph_id(self) -> str:
        return self.semantic_id or self.source_name

    @property
    def label(self) -> str:
        return self.display_name or self.semantic_id or self.source_name


@dataclass
class FusionPort:
    id: str
    direction: str
    semantic: str = ""
    signal_kind: str = DEFAULT_SIGNAL_KIND
    unit: str = DEFAULT_UNIT
    label: str = ""

    def to_dict(self) -> Dict[str, object]:
        data = OrderedDict()
        data["id"] = self.id
        data["direction"] = self.direction
        if self.semantic:
            data["semantic"] = self.semantic
        if self.signal_kind:
            data["signal_kind"] = self.signal_kind
        if self.unit:
            data["unit"] = self.unit
        if self.label:
            data["label"] = self.label
        return data


@dataclass
class GraphNode:
    id: str
    role: str
    label: str = ""
    status: str = STATUS_ACTIVE
    implementation: str = ""
    ports: "OrderedDict[str, FusionPort]" = field(default_factory=OrderedDict)

    def is_fusion(self) -> bool:
        return self.role == ROLE_FUSION


@dataclass
class Connection:
    id: str
    source: Endpoint
    target: Endpoint
    weight: float = 1.0

    def to_dict(self) -> Dict[str, object]:
        data = OrderedDict([
            ("id", self.id),
            ("from", OrderedDict([("node", self.source.node), ("port", self.source.port)])),
            ("to", OrderedDict([("node", self.target.node), ("port", self.target.port)])),
        ])
        if abs(float(self.weight) - 1.0) > 1.0e-12:
            data["weight"] = float(self.weight)
        return data


@dataclass
class LayoutEntry:
    x: float = 0.0
    y: float = 0.0
    rotation: float = 0.0
    z: float = 0.0

    def to_dict(self) -> Dict[str, float]:
        return OrderedDict([
            ("x", float(self.x)),
            ("y", float(self.y)),
            ("rotation", float(self.rotation)),
            ("z", float(self.z)),
        ])


def schema3_ghost_payload(model, source_data, fusion_descriptors=None):
    """Return a non-destructive schema-3 ghost for a schema-2/3 source graph.

    The editor topology is authoritative for nodes/edges in the ghost.  Root
    metadata needed by the runtime (especially model_projection and legacy
    migration evidence) is preserved from the source graph.  Fusion parameters
    are preserved from source nodes and completed from read-only runtime
    descriptors when a schema-2 source omitted them.
    """
    if not isinstance(model, MappingGraphEditorModel):
        raise GraphEditError("schema-3 ghost requires a MappingGraphEditorModel")
    if not isinstance(source_data, dict):
        raise GraphEditError("active MappingGraph YAML does not contain a mapping")
    try:
        source_schema = int(source_data.get("schema_version", 0))
    except Exception:
        source_schema = 0
    if source_schema not in (2, 3):
        raise GraphEditError("draft migration supports MappingGraph schema_version 2 or 3")
    if str(source_data.get("kind", "")) != "rbm_posture_mapping" or \
            str(source_data.get("scope", "")) != "semantic_mapping_v1":
        raise GraphEditError("active MappingGraph has unexpected kind/scope")
    projection = source_data.get("model_projection", {}) or {}
    if not isinstance(projection, dict) or not isinstance(projection.get("outputs", {}), dict):
        raise GraphEditError("active MappingGraph model_projection.outputs is missing")

    generated = model.to_schema3()
    result = {}
    for key, value in source_data.items():
        if key not in ("schema_version", "kind", "scope", "nodes", "edges"):
            result[str(key)] = copy.deepcopy(value)
    result["schema_version"] = 3
    result["kind"] = "rbm_posture_mapping"
    result["scope"] = "semantic_mapping_v1"

    source_nodes = source_data.get("nodes", {}) or {}
    descriptors = fusion_descriptors or {}
    merged_nodes = OrderedDict()
    for node_id, node_spec in (generated.get("nodes", {}) or {}).items():
        old = source_nodes.get(node_id, {}) if isinstance(source_nodes, dict) else {}
        merged = copy.deepcopy(dict(old or {})) if isinstance(old, dict) else {}
        merged.update(copy.deepcopy(dict(node_spec or {})))
        node = model.nodes.get(str(node_id))
        if node is not None and node.role == ROLE_FUSION:
            params = dict(merged.get("parameters", {}) or {})
            descriptor = dict(descriptors.get(str(node_id), {}) or {})
            if str(node_id) == "fusion_finger_abduction":
                if "legacy_mode" in descriptor and "legacy_mode" not in params:
                    params["legacy_mode"] = bool(descriptor["legacy_mode"])
                if "limit_deg" in descriptor and "limit_deg" not in params:
                    params["limit_deg"] = float(descriptor["limit_deg"])
            elif str(node_id) == "fusion_thumb_cmc":
                for key in ("rotation_flex_gain", "rotation_abd_gain", "rotation_limit_deg"):
                    if key in descriptor and key not in params:
                        params[key] = float(descriptor[key])
            if params:
                merged["parameters"] = params
        merged_nodes[str(node_id)] = merged
    result["nodes"] = merged_nodes
    result["edges"] = [copy.deepcopy(edge.to_dict()) for edge in model.connections.values()]

    def plain(value):
        if isinstance(value, dict):
            return {str(key): plain(child) for key, child in value.items()}
        if isinstance(value, (list, tuple)):
            return [plain(child) for child in value]
        return value

    return plain(result)


def current_model_preview_payload(schema3_payload):
    """Filter only explicitly model-unbound vDoF edges from a schema-3 copy.

    Saved semantic drafts retain these edges.  This helper creates the shallow
    current-hand execution view required by the existing remapper evaluator,
    which cannot allocate outputs for vDoF endpoints absent from
    model_projection.outputs.
    """
    if not isinstance(schema3_payload, dict) or int(schema3_payload.get("schema_version", 0)) != 3:
        raise GraphEditError("current-model preview requires a schema-3 MappingGraph payload")
    payload = copy.deepcopy(schema3_payload)
    outputs = ((payload.get("model_projection", {}) or {}).get("outputs", {}) or {})
    if not isinstance(outputs, dict):
        raise GraphEditError("MappingGraph model_projection.outputs is missing")
    projected = set()
    for spec in outputs.values():
        source = (spec or {}).get("from", {}) if isinstance(spec, dict) else {}
        if isinstance(source, dict):
            node = str(source.get("node", "") or "")
            port = str(source.get("port", "") or "")
            if node and port:
                projected.add((node, port))
    nodes = payload.get("nodes", {}) or {}
    kept = []
    omitted = []
    for edge in payload.get("edges", []) or []:
        target = (edge or {}).get("to", {}) if isinstance(edge, dict) else {}
        node_id = str(target.get("node", "") or "") if isinstance(target, dict) else ""
        port_id = str(target.get("port", "") or "") if isinstance(target, dict) else ""
        role = str((nodes.get(node_id, {}) or {}).get("role", "")) if isinstance(nodes, dict) else ""
        if role == ROLE_VDOF and (node_id, port_id) not in projected:
            omitted.append(str((edge or {}).get("id", "") or "{}:{}".format(node_id, port_id)))
            continue
        kept.append(edge)
    payload["edges"] = kept
    return payload, omitted


class MappingGraphEditorModel:
    """Editable topology model shared by future table and QGraphics views."""

    def __init__(self, id_factory: Optional[Callable[[str], str]] = None):
        self.nodes: "OrderedDict[str, GraphNode]" = OrderedDict()
        self.connections: "OrderedDict[str, Connection]" = OrderedDict()
        self.layout: "OrderedDict[str, LayoutEntry]" = OrderedDict()
        self._published: "OrderedDict[str, SensorInventoryItem]" = OrderedDict()
        self._id_factory = id_factory
        self._next_port = 1
        self._next_fusion = 1
        self._next_edge = 1
        self.topology_revision = 0
        self.layout_revision = 0
        self.topology_dirty = False
        self.layout_dirty = False
        # Model projection is context, not graph state.  It comes from the
        # active hand/model profile and is deliberately not serialised into the
        # editable semantic graph.
        self._model_recipients: Set[Endpoint] = set()
        self._required_recipients: Set[Endpoint] = set()
        self._last_validation = GraphValidationReport()

    # ------------------------------------------------------------------
    # Identity helpers
    # ------------------------------------------------------------------
    def _new_id(self, prefix: str) -> str:
        if self._id_factory is not None:
            return str(self._id_factory(prefix))
        if prefix == "p":
            while True:
                candidate = "p%d" % self._next_port
                self._next_port += 1
                if not any(candidate in n.ports for n in self.nodes.values() if n.is_fusion()):
                    return candidate
        if prefix == "fusion":
            while True:
                candidate = "fusion_%d" % self._next_fusion
                self._next_fusion += 1
                if candidate not in self.nodes:
                    return candidate
        if prefix == "e":
            while True:
                candidate = "e%d" % self._next_edge
                self._next_edge += 1
                if candidate not in self.connections:
                    return candidate
        raise GraphEditError("unsupported ID prefix: %s" % prefix)

    def _touch_topology(self) -> None:
        self.topology_revision += 1
        self.topology_dirty = True

    def _touch_layout(self) -> None:
        self.layout_revision += 1
        self.layout_dirty = True

    # ------------------------------------------------------------------
    # Published physical sensor inventory (view state, not graph state)
    # ------------------------------------------------------------------
    def set_published_sensors(self, sensors: Iterable[object]) -> None:
        """Replace the live sensor inventory without marking the graph dirty.

        Entries may be plain source-name strings or SensorInventoryItem objects.
        Only these sensors should be rendered by the future mapping scene.
        """
        published: "OrderedDict[str, SensorInventoryItem]" = OrderedDict()
        for raw in sensors:
            item = raw if isinstance(raw, SensorInventoryItem) else SensorInventoryItem(str(raw))
            if not item.source_name:
                raise GraphEditError("published sensor source_name must not be empty")
            if item.graph_id in published:
                raise GraphEditError("duplicate published sensor graph identity: %s" % item.graph_id)
            published[item.graph_id] = item
        self._published = published

    def published_sensors(self) -> List[SensorInventoryItem]:
        return list(self._published.values())

    def visible_sensor_ids(self) -> List[str]:
        return list(self._published.keys())

    def unconnected_sensor_ids(self) -> List[str]:
        connected = set()
        for edge in self.connections.values():
            source_node = self.nodes.get(edge.source.node)
            if source_node is not None and source_node.role == ROLE_SENSOR:
                connected.add(source_node.id)
        return [sid for sid in self.visible_sensor_ids() if sid not in connected]

    def _ensure_sensor_node(self, sensor_id: str) -> GraphNode:
        existing = self.nodes.get(sensor_id)
        if existing is not None:
            if existing.role != ROLE_SENSOR:
                raise GraphEditError("node %r exists but is not a sensor" % sensor_id)
            return existing
        if sensor_id not in self._published:
            raise GraphEditError("sensor is not currently published: %s" % sensor_id)
        item = self._published[sensor_id]
        node = GraphNode(id=sensor_id, role=ROLE_SENSOR, label=item.label)
        self.nodes[sensor_id] = node
        self._touch_topology()
        return node

    # ------------------------------------------------------------------
    # Nodes and ports
    # ------------------------------------------------------------------
    def ensure_vdof(self, node_id: str, label: str = "") -> GraphNode:
        node_id = str(node_id)
        existing = self.nodes.get(node_id)
        if existing is not None:
            if existing.role != ROLE_VDOF:
                raise GraphEditError("node %r exists with role %s" % (node_id, existing.role))
            if label and existing.label != label:
                existing.label = label
            return existing
        node = GraphNode(id=node_id, role=ROLE_VDOF, label=label or node_id)
        self.nodes[node_id] = node
        self._touch_topology()
        return node

    def add_fusion_node(self, node_id: str = "", label: str = "") -> GraphNode:
        node_id = str(node_id or self._new_id("fusion"))
        if node_id in self.nodes:
            raise GraphEditError("node already exists: %s" % node_id)
        node = GraphNode(
            id=node_id,
            role=ROLE_FUSION,
            label=label or node_id,
            status=STATUS_DRAFT,
            implementation="",
        )
        self.nodes[node_id] = node
        self._touch_topology()
        return node

    def remove_fusion_node(self, node_id: str, disconnect: bool = False) -> None:
        node = self._require_fusion(node_id)
        attached = [cid for cid, edge in self.connections.items()
                    if edge.source.node == node_id or edge.target.node == node_id]
        if attached and not disconnect:
            raise GraphEditError("fusion node is still connected: %s" % node_id)
        for cid in attached:
            del self.connections[cid]
        self.layout.pop(node_id, None)
        del self.nodes[node_id]
        self._touch_topology()

    def _require_fusion(self, node_id: str) -> GraphNode:
        node = self.nodes.get(node_id)
        if node is None or node.role != ROLE_FUSION:
            raise GraphEditError("fusion node not found: %s" % node_id)
        return node

    def add_port(self,
                 fusion_id: str,
                 direction: str,
                 label: str = "",
                 semantic: str = "",
                 signal_kind: str = DEFAULT_SIGNAL_KIND,
                 unit: str = DEFAULT_UNIT,
                 port_id: str = "") -> FusionPort:
        node = self._require_fusion(fusion_id)
        if direction not in (DIR_INPUT, DIR_OUTPUT):
            raise GraphEditError("invalid port direction: %s" % direction)
        port_id = str(port_id or self._new_id("p"))
        if port_id in node.ports:
            raise GraphEditError("duplicate port ID on %s: %s" % (fusion_id, port_id))
        port = FusionPort(
            id=port_id,
            direction=direction,
            semantic=str(semantic or ""),
            signal_kind=str(signal_kind or DEFAULT_SIGNAL_KIND),
            unit=str(unit or DEFAULT_UNIT),
            label=str(label or port_id),
        )
        node.ports[port_id] = port
        self._touch_topology()
        return port

    def rename_port(self, fusion_id: str, port_id: str, label: str) -> None:
        port = self._require_port(fusion_id, port_id)
        port.label = str(label)
        # Label is expert-facing metadata.  It does not change topology or
        # computational semantics, so it deliberately does not bump topology.

    def assign_port_semantic(self, fusion_id: str, port_id: str, semantic: str) -> None:
        port = self._require_port(fusion_id, port_id)
        semantic = str(semantic or "")
        if port.semantic != semantic:
            port.semantic = semantic
            self._touch_topology()

    def delete_port(self, fusion_id: str, port_id: str) -> None:
        node = self._require_fusion(fusion_id)
        self._require_port(fusion_id, port_id)
        for edge in self.connections.values():
            if ((edge.source.node == fusion_id and edge.source.port == port_id) or
                    (edge.target.node == fusion_id and edge.target.port == port_id)):
                raise GraphEditError("port is still connected: %s.%s" % (fusion_id, port_id))
        del node.ports[port_id]
        self._touch_topology()

    def _require_port(self, fusion_id: str, port_id: str) -> FusionPort:
        node = self._require_fusion(fusion_id)
        try:
            return node.ports[port_id]
        except KeyError:
            raise GraphEditError("fusion port not found: %s.%s" % (fusion_id, port_id))

    def set_fusion_implementation(self, fusion_id: str, implementation: str, active: bool = True) -> None:
        node = self._require_fusion(fusion_id)
        implementation = str(implementation or "")
        status = STATUS_ACTIVE if active and implementation else STATUS_DRAFT
        if node.implementation != implementation or node.status != status:
            node.implementation = implementation
            node.status = status
            self._touch_topology()

    # ------------------------------------------------------------------
    # Connections / noodle operations
    # ------------------------------------------------------------------
    def connect(self,
                first_node: str,
                second_node: str,
                first_port: str = "",
                second_port: str = "",
                weight: float = 1.0) -> Connection:
        """Create one logical noodle and infer data-flow direction.

        Passing an empty port for a fusion endpoint means "drop on the fusion
        body".  A persistent port is then created automatically:

        sensor <-> fusion-body  => fusion input
        fusion-body <-> vdof    => fusion output

        The drag direction is irrelevant.  Fusion-to-fusion remains forbidden.
        """
        first_node = str(first_node)
        second_node = str(second_node)
        if first_node == second_node:
            raise GraphEditError("self connections are not supported")

        role_a = self._endpoint_role(first_node)
        role_b = self._endpoint_role(second_node)

        if role_a == ROLE_FUSION and role_b == ROLE_FUSION:
            raise GraphEditError("Fusion-to-Fusion connections are not supported")

        # Normalize to data-flow source -> target regardless of drawing order.
        if {role_a, role_b} == {ROLE_SENSOR, ROLE_FUSION}:
            sensor_id = first_node if role_a == ROLE_SENSOR else second_node
            fusion_id = second_node if role_b == ROLE_FUSION else first_node
            fusion_port = second_port if role_b == ROLE_FUSION else first_port
            self._ensure_sensor_node(sensor_id)
            # A single physical signal may feed several different graph nodes,
            # but repeating the same sensor into multiple ports of one fusion
            # block is almost always an accidental duplicate and makes the
            # program semantics ambiguous.  Keep the safe default one source
            # instance per fusion node; a future specialised block can expose
            # an explicit duplication primitive if a real use-case requires it.
            for existing in self.connections.values():
                if existing.source.node == sensor_id and existing.target.node == fusion_id:
                    raise GraphEditError(
                        "sensor already feeds this fusion node; disconnect it first: %s -> %s" %
                        (sensor_id, fusion_id)
                    )
            if not fusion_port:
                item = self._published[sensor_id]
                fusion_port = self.add_port(
                    fusion_id,
                    DIR_INPUT,
                    label=item.label,
                    signal_kind=item.signal_kind,
                    unit=item.unit,
                ).id
            port = self._require_port(fusion_id, fusion_port)
            if port.direction != DIR_INPUT:
                raise GraphEditError("sensor connection requires a fusion input port")
            source = Endpoint(sensor_id, "out")
            target = Endpoint(fusion_id, fusion_port)

        elif {role_a, role_b} == {ROLE_FUSION, ROLE_VDOF}:
            fusion_id = first_node if role_a == ROLE_FUSION else second_node
            vdof_id = second_node if role_b == ROLE_VDOF else first_node
            fusion_port = first_port if role_a == ROLE_FUSION else second_port
            self.ensure_vdof(vdof_id)
            if not fusion_port:
                vdof_label = self.nodes[vdof_id].label or vdof_id
                fusion_port = self.add_port(
                    fusion_id,
                    DIR_OUTPUT,
                    label=vdof_label,
                    signal_kind=DEFAULT_SIGNAL_KIND,
                    unit=DEFAULT_UNIT,
                ).id
            port = self._require_port(fusion_id, fusion_port)
            if port.direction != DIR_OUTPUT:
                raise GraphEditError("virtual-DoF connection requires a fusion output port")
            vdof_port = second_port if role_b == ROLE_VDOF else first_port
            source = Endpoint(fusion_id, fusion_port)
            target = Endpoint(vdof_id, vdof_port or "in")

        elif {role_a, role_b} == {ROLE_SENSOR, ROLE_VDOF}:
            sensor_id = first_node if role_a == ROLE_SENSOR else second_node
            vdof_id = second_node if role_b == ROLE_VDOF else first_node
            self._ensure_sensor_node(sensor_id)
            self.ensure_vdof(vdof_id)
            vdof_port = second_port if role_b == ROLE_VDOF else first_port
            source = Endpoint(sensor_id, "out")
            target = Endpoint(vdof_id, vdof_port or "in")

        else:
            raise GraphEditError("unsupported connection roles: %s <-> %s" % (role_a, role_b))

        self._reject_occupied_fusion_endpoint(source)
        self._reject_occupied_fusion_endpoint(target)
        self._reject_duplicate_connection(source, target)
        try:
            edge_weight = float(weight)
        except (TypeError, ValueError):
            raise GraphEditError("direct-edge weight must be numeric")
        if not math.isfinite(edge_weight):
            raise GraphEditError("direct-edge weight must be finite")
        edge = Connection(self._new_id("e"), source, target, edge_weight)
        self.connections[edge.id] = edge
        self._touch_topology()
        return edge

    def disconnect(self, connection_id: str) -> Connection:
        try:
            edge = self.connections.pop(connection_id)
        except KeyError:
            raise GraphEditError("connection not found: %s" % connection_id)
        # Persistent fusion ports intentionally remain.
        self._touch_topology()
        return edge

    def _endpoint_role(self, node_id: str) -> str:
        node = self.nodes.get(node_id)
        if node is not None:
            return node.role
        if node_id in self._published:
            return ROLE_SENSOR
        raise GraphEditError("unknown node: %s" % node_id)

    def _reject_occupied_fusion_endpoint(self, endpoint: Endpoint) -> None:
        """Keep every persistent fusion port single-connected.

        D139 deliberately does not auto-swap established noodles.  Rewiring a
        fusion interface therefore requires an explicit disconnect first.  A
        physical sensor output may still fan out through ordinary direct edges;
        the exclusivity applies only to first-class fusion ports.
        """
        node = self.nodes.get(endpoint.node)
        if node is None or node.role != ROLE_FUSION:
            return
        existing = self.connection_for_endpoint(endpoint.node, endpoint.port)
        if existing is not None:
            raise GraphEditError(
                "fusion port is already connected; disconnect it first: %s.%s" %
                (endpoint.node, endpoint.port)
            )

    def _reject_duplicate_connection(self, source: Endpoint, target: Endpoint) -> None:
        for edge in self.connections.values():
            if edge.source == source and edge.target == target:
                raise GraphEditError("connection already exists")

    def connection_for_endpoint(self, node_id: str, port_id: str) -> Optional[Connection]:
        """Return the first noodle attached to an endpoint, if any."""
        endpoint = Endpoint(str(node_id), str(port_id))
        for edge in self.connections.values():
            if edge.source == endpoint or edge.target == endpoint:
                return edge
        return None

    def port_connected(self, node_id: str, port_id: str) -> bool:
        return self.connection_for_endpoint(node_id, port_id) is not None

    def direct_connection(self, sensor_id: str, vdof_id: str, port_id: str) -> Optional[Connection]:
        target = Endpoint(str(vdof_id), str(port_id))
        for edge in self.connections.values():
            source_node = self.nodes.get(edge.source.node)
            if (edge.source.node == str(sensor_id) and edge.target == target and
                    source_node is not None and source_node.role == ROLE_SENSOR):
                return edge
        return None

    def set_direct_weight(self, sensor_id: str, vdof_id: str, port_id: str,
                          weight: Optional[float]) -> Optional[Connection]:
        """Create/update/remove one direct linear matrix coefficient.

        ``None`` removes the edge. Numeric zero remains an explicit zero-weight
        edge; clearing the matrix cell is the unambiguous disconnect gesture.
        """
        sensor_id = str(sensor_id); vdof_id = str(vdof_id); port_id = str(port_id)
        existing = self.direct_connection(sensor_id, vdof_id, port_id)
        if weight is None:
            if existing is not None:
                self.disconnect(existing.id)
            return None
        try:
            value = float(weight)
        except (TypeError, ValueError):
            raise GraphEditError("direct-edge weight must be numeric")
        if not math.isfinite(value):
            raise GraphEditError("direct-edge weight must be finite")
        if existing is not None:
            if abs(existing.weight - value) > 1.0e-12:
                existing.weight = value
                self._touch_topology()
            return existing
        return self.connect(sensor_id, vdof_id, second_port=port_id, weight=value)

    # ------------------------------------------------------------------
    # Draft transaction / validation context
    # ------------------------------------------------------------------
    @staticmethod
    def _normalise_endpoint(value) -> Endpoint:
        if isinstance(value, Endpoint):
            return Endpoint(str(value.node), str(value.port))
        if isinstance(value, (tuple, list)) and len(value) == 2:
            return Endpoint(str(value[0]), str(value[1]))
        if isinstance(value, dict):
            return Endpoint(str(value.get("node", "")), str(value.get("port", "")))
        raise GraphEditError("invalid endpoint descriptor: %r" % (value,))

    def set_model_recipients(self, recipients: Iterable[object], required: Optional[Iterable[object]] = None) -> None:
        """Set current hand-model projection endpoints without dirtying the graph."""
        self._model_recipients = set(self._normalise_endpoint(v) for v in (recipients or []))
        self._required_recipients = set(
            self._normalise_endpoint(v) for v in
            (self._model_recipients if required is None else (required or []))
        )
        self._last_validation = self.validate()

    @property
    def model_recipients(self) -> Set[Endpoint]:
        return set(self._model_recipients)

    @property
    def required_recipients(self) -> Set[Endpoint]:
        return set(self._required_recipients)

    @property
    def validation_report(self) -> GraphValidationReport:
        self._last_validation = self.validate()
        return self._last_validation

    def attempt_edit(self, edit: Callable[["MappingGraphEditorModel"], object]) -> GraphEditResult:
        """Apply one topology edit atomically to the draft graph.

        The callback operates on a deep copy.  Structurally INVALID results are
        refused and the current draft remains byte-for-byte unchanged.
        INCOMPLETE and MODEL_UNBOUND states are allowed to exist as drafts so an
        expert can perform multi-step rewiring, but they cannot become current
        model authority.
        """
        candidate = copy.deepcopy(self)
        try:
            value = edit(candidate)
        except GraphEditError as exc:
            report = GraphValidationReport([GraphDiagnostic(
                DIAG_INVALID, "edit_rejected", str(exc),
            )])
            return GraphEditResult(False, report, error=str(exc))
        report = candidate.validate()
        if report.has_invalid:
            return GraphEditResult(False, report, value=value, error=report.summary())
        self.__dict__.clear()
        self.__dict__.update(candidate.__dict__)
        self._last_validation = report
        return GraphEditResult(True, report, value=value)

    # ------------------------------------------------------------------
    # Layout state - deliberately independent from graph topology
    # ------------------------------------------------------------------
    def set_layout(self,
                   node_id: str,
                   x: float,
                   y: float,
                   rotation: Optional[float] = None,
                   z: Optional[float] = None) -> None:
        if node_id not in self.nodes and node_id not in self._published:
            raise GraphEditError("cannot lay out unknown node: %s" % node_id)
        old = self.layout.get(node_id, LayoutEntry())
        entry = LayoutEntry(
            x=float(x),
            y=float(y),
            rotation=float(old.rotation if rotation is None else rotation),
            z=float(old.z if z is None else z),
        )
        if self.layout.get(node_id) != entry:
            self.layout[node_id] = entry
            self._touch_layout()

    # ------------------------------------------------------------------
    # Validation / authority readiness
    # ------------------------------------------------------------------
    def validate(self) -> GraphValidationReport:
        diagnostics: List[GraphDiagnostic] = []

        def add(state, code, message, connection_ids=(), endpoints=(), nodes=()):
            diagnostics.append(GraphDiagnostic(
                str(state), str(code), str(message),
                tuple(str(v) for v in connection_ids),
                tuple(self._normalise_endpoint(v) for v in endpoints),
                tuple(str(v) for v in nodes),
            ))

        incoming_by_target: Dict[Endpoint, List[Connection]] = {}
        fusion_endpoint_counts: Dict[Endpoint, int] = {}
        seen_pairs: Set[Tuple[Endpoint, Endpoint]] = set()

        for edge in self.connections.values():
            source_node = self.nodes.get(edge.source.node)
            target_node = self.nodes.get(edge.target.node)
            source_role = source_node.role if source_node is not None else (
                ROLE_SENSOR if edge.source.node in self._published else "")
            target_role = target_node.role if target_node is not None else (
                ROLE_SENSOR if edge.target.node in self._published else "")

            if not source_role or not target_role:
                add(DIAG_INVALID, "unknown_endpoint",
                    "connection %s references an unknown node" % edge.id,
                    [edge.id], [edge.source, edge.target])
                continue

            pair = (edge.source, edge.target)
            if pair in seen_pairs:
                add(DIAG_INVALID, "duplicate_connection",
                    "connection is duplicated: %s.%s -> %s.%s" % (
                        edge.source.node, edge.source.port, edge.target.node, edge.target.port),
                    [edge.id], [edge.source, edge.target])
            seen_pairs.add(pair)

            allowed = ((source_role == ROLE_SENSOR and target_role == ROLE_VDOF) or
                       (source_role == ROLE_SENSOR and target_role == ROLE_FUSION) or
                       (source_role == ROLE_FUSION and target_role == ROLE_VDOF))
            if not allowed:
                add(DIAG_INVALID, "unsupported_topology",
                    "unsupported connection topology: %s -> %s" % (source_role, target_role),
                    [edge.id], [edge.source, edge.target])
                continue

            if source_role == ROLE_SENSOR and target_role == ROLE_VDOF:
                if not math.isfinite(float(edge.weight)):
                    add(DIAG_INVALID, "direct_weight_invalid",
                        "direct-edge weight is not finite: %s" % edge.id,
                        [edge.id], [edge.source, edge.target])

            if source_role == ROLE_SENSOR and edge.source.node not in self._published:
                add(DIAG_INCOMPLETE, "source_unbound",
                    "sensor source is not published by the connected glove: %s" % edge.source.node,
                    [edge.id], [edge.source], [edge.source.node])

            for endpoint, role, direction in ((edge.source, source_role, DIR_OUTPUT),
                                              (edge.target, target_role, DIR_INPUT)):
                if role != ROLE_FUSION:
                    continue
                node = self.nodes.get(endpoint.node)
                port = node.ports.get(endpoint.port) if node is not None else None
                if port is None:
                    add(DIAG_INVALID, "missing_fusion_port",
                        "connection references missing fusion port %s.%s" % (endpoint.node, endpoint.port),
                        [edge.id], [endpoint], [endpoint.node])
                    continue
                if port.direction != direction:
                    add(DIAG_INVALID, "fusion_port_direction",
                        "fusion port direction does not match connection: %s.%s" % (endpoint.node, endpoint.port),
                        [edge.id], [endpoint], [endpoint.node])
                fusion_endpoint_counts[endpoint] = fusion_endpoint_counts.get(endpoint, 0) + 1
                if not port.semantic:
                    add(DIAG_INCOMPLETE, "fusion_port_semantic_missing",
                        "connected fusion port has no semantic role: %s.%s" % (endpoint.node, endpoint.port),
                        [edge.id], [endpoint], [endpoint.node])

            if target_role == ROLE_VDOF:
                incoming_by_target.setdefault(edge.target, []).append(edge)
                if self._model_recipients and edge.target not in self._model_recipients:
                    add(DIAG_MODEL_UNBOUND, "model_recipient_missing",
                        "semantic DoF has no recipient in the current hand model: %s.%s" %
                        (edge.target.node, edge.target.port),
                        [edge.id], [edge.target], [edge.target.node])

        for endpoint, count in fusion_endpoint_counts.items():
            if count > 1:
                ids = [edge.id for edge in self.connections.values()
                       if edge.source == endpoint or edge.target == endpoint]
                add(DIAG_INVALID, "fusion_port_multi_connected",
                    "persistent fusion port is connected more than once: %s.%s" %
                    (endpoint.node, endpoint.port), ids, [endpoint], [endpoint.node])

        # One semantic DoF/axis has exactly one owner class.  Several direct
        # sensor contributions are intentionally additive.  A fusion output is
        # exclusive and must never silently overwrite an accumulated direct
        # value (or another fusion output) in the runtime.
        for target, incoming in incoming_by_target.items():
            direct = [edge for edge in incoming
                      if self.nodes.get(edge.source.node, GraphNode("", "")).role == ROLE_SENSOR]
            fusion = [edge for edge in incoming
                      if self.nodes.get(edge.source.node, GraphNode("", "")).role == ROLE_FUSION]
            if fusion and direct:
                add(DIAG_INVALID, "mixed_output_owners",
                    "DoF mixes direct-edge accumulation with fusion ownership: %s.%s" %
                    (target.node, target.port),
                    [edge.id for edge in incoming], [target], [target.node])
            elif len(fusion) > 1:
                add(DIAG_INVALID, "multiple_fusion_owners",
                    "DoF has more than one fusion owner: %s.%s" % (target.node, target.port),
                    [edge.id for edge in fusion], [target], [target.node])

        # Active typed fusion nodes need all defined inputs and at least one
        # useful output.  A connected draft is a legitimate intermediate edit
        # but cannot become authoritative yet.
        for node_id, node in self.nodes.items():
            if node.role != ROLE_FUSION:
                continue
            attached = [edge for edge in self.connections.values()
                        if edge.source.node == node_id or edge.target.node == node_id]
            if node.status != STATUS_ACTIVE or not node.implementation:
                if attached:
                    add(DIAG_INCOMPLETE, "fusion_unprogrammed",
                        "connected fusion node has no active implementation: %s" % node_id,
                        [edge.id for edge in attached], nodes=[node_id])
                continue

            input_ports = [p for p in node.ports.values() if p.direction == DIR_INPUT]
            output_ports = [p for p in node.ports.values() if p.direction == DIR_OUTPUT]
            for port in input_ports:
                if not self.port_connected(node_id, port.id):
                    add(DIAG_INCOMPLETE, "fusion_input_open",
                        "fusion input is open: %s.%s" % (node_id, port.id),
                        endpoints=[Endpoint(node_id, port.id)], nodes=[node_id])
            if not output_ports:
                add(DIAG_INCOMPLETE, "fusion_output_missing",
                    "fusion node defines no output ports: %s" % node_id, nodes=[node_id])
            elif not any(self.port_connected(node_id, p.id) for p in output_ports):
                add(DIAG_INCOMPLETE, "fusion_output_open",
                    "fusion node has no connected output: %s" % node_id,
                    endpoints=[Endpoint(node_id, p.id) for p in output_ports], nodes=[node_id])

        for endpoint in sorted(self._required_recipients, key=lambda e: (e.node, e.port)):
            if not incoming_by_target.get(endpoint):
                add(DIAG_INCOMPLETE, "required_input_open",
                    "required model input is open: %s.%s" % (endpoint.node, endpoint.port),
                    endpoints=[endpoint], nodes=[endpoint.node])

        return GraphValidationReport(diagnostics)

    def executable_issues(self) -> List[str]:
        report = self.validate()
        return [d.message for d in report.diagnostics if d.blocks_current_model]

    def authority_ready(self) -> bool:
        return self.validate().current_model_ready

    def _port_is_connected(self, fusion_id: str, port_id: str) -> bool:
        return self.port_connected(fusion_id, port_id)

    # ------------------------------------------------------------------
    # Persistence helpers
    # ------------------------------------------------------------------
    def to_schema3(self) -> Dict[str, object]:
        nodes = OrderedDict()
        for node_id, node in self.nodes.items():
            data = OrderedDict()
            data["role"] = node.role
            if node.label and node.label != node.id:
                data["label"] = node.label
            if node.role == ROLE_FUSION:
                data["status"] = node.status
                if node.implementation:
                    data["implementation"] = node.implementation
                data["ports"] = [port.to_dict() for port in node.ports.values()]
            nodes[node_id] = data

        data = OrderedDict()
        data["schema_version"] = 3
        data["kind"] = "rbm_posture_mapping"
        data["scope"] = "semantic_mapping_v1"
        data["nodes"] = nodes
        data["edges"] = [edge.to_dict() for edge in self.connections.values()]
        return data

    def layout_dict(self) -> Dict[str, object]:
        return OrderedDict((node_id, entry.to_dict()) for node_id, entry in self.layout.items())

    @classmethod
    def from_schema3(cls, data: Dict[str, object]) -> "MappingGraphEditorModel":
        if int(data.get("schema_version", 0)) != 3:
            raise GraphEditError("schema_version 3 required")
        model = cls()
        nodes = data.get("nodes", {}) or {}
        for node_id, raw in nodes.items():
            raw = raw or {}
            role = str(raw.get("role", ""))
            if role == ROLE_SENSOR:
                # Loaded graph sensor nodes may not currently be published; keep
                # them as persistent graph identities.  Visibility is still
                # controlled separately by set_published_sensors().
                model.nodes[str(node_id)] = GraphNode(str(node_id), ROLE_SENSOR, str(raw.get("label", node_id)))
            elif role == ROLE_VDOF:
                model.nodes[str(node_id)] = GraphNode(str(node_id), ROLE_VDOF, str(raw.get("label", node_id)))
            elif role == ROLE_FUSION:
                node = GraphNode(
                    id=str(node_id),
                    role=ROLE_FUSION,
                    label=str(raw.get("label", node_id)),
                    status=str(raw.get("status", STATUS_DRAFT)),
                    implementation=str(raw.get("implementation", "")),
                )
                for p_raw in raw.get("ports", []) or []:
                    port = FusionPort(
                        id=str(p_raw.get("id", "")),
                        direction=str(p_raw.get("direction", "")),
                        semantic=str(p_raw.get("semantic", "")),
                        signal_kind=str(p_raw.get("signal_kind", DEFAULT_SIGNAL_KIND)),
                        unit=str(p_raw.get("unit", DEFAULT_UNIT)),
                        label=str(p_raw.get("label", p_raw.get("id", ""))),
                    )
                    if not port.id or port.direction not in (DIR_INPUT, DIR_OUTPUT):
                        raise GraphEditError("invalid fusion port on %s" % node_id)
                    if port.id in node.ports:
                        raise GraphEditError("duplicate fusion port on %s: %s" % (node_id, port.id))
                    node.ports[port.id] = port
                model.nodes[node.id] = node
            else:
                raise GraphEditError("invalid node role %r on %s" % (role, node_id))

        for e_raw in data.get("edges", []) or []:
            source_raw = e_raw.get("from", {}) or {}
            target_raw = e_raw.get("to", {}) or {}
            source = Endpoint(str(source_raw.get("node", "")), str(source_raw.get("port", "")))
            target = Endpoint(str(target_raw.get("node", "")), str(target_raw.get("port", "")))
            if not source.node or not target.node:
                raise GraphEditError("edge endpoint node must not be empty")
            edge_id = str(e_raw.get("id", "") or model._new_id("e"))
            if edge_id in model.connections:
                raise GraphEditError("duplicate edge ID: %s" % edge_id)
            try:
                weight = float(e_raw.get("weight", 1.0))
            except (TypeError, ValueError):
                raise GraphEditError("edge weight must be numeric: %s" % edge_id)
            if not math.isfinite(weight):
                raise GraphEditError("edge weight must be finite: %s" % edge_id)
            model.connections[edge_id] = Connection(edge_id, source, target, weight)

        model.topology_revision = 0
        model.layout_revision = 0
        model.topology_dirty = False
        model.layout_dirty = False
        return model

    def mark_clean(self) -> None:
        self.topology_dirty = False
        self.layout_dirty = False
        self._last_validation = self.validate()
