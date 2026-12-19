#!/usr/bin/env python3
# -*- coding: utf-8 -*-
# Copyright 2026 Gereon Buescher
# Copyright 2026 Robomantic
# SPDX-License-Identifier: GPL-2.0-only

"""QGraphicsScene based large posture-map editor.

The small hand map intentionally remains on the mature HandSvgWidget path.
Only the enlarged editor uses Graphics View in D127.  SVG supplies immutable
artwork/prototypes; Qt scene items own transforms, ports, hit testing and
noodles.  Logical fusion topology is reconstructed from published runtime
fusion descriptors through MappingGraph.
"""
from __future__ import annotations

import copy
import math
import os
from typing import Dict, Optional

try:
    import yaml
except Exception:  # pragma: no cover - model-recipient diagnostics become unavailable
    yaml = None

from python_qt_binding import QtCore, QtGui, QtWidgets
try:
    from python_qt_binding import QtSvg
except Exception:  # pragma: no cover
    QtSvg = None
try:
    Signal = QtCore.Signal
except AttributeError:  # PyQt5 fallback
    Signal = QtCore.pyqtSignal

from sr_gui_cyberglove_calibrator.posture_mapping_graph import (
    MappingGraph, compare_legacy_linear_equivalence, default_graph_path,
    ensure_default_graph_profile, import_legacy_linear_map, load_graph_profile,
    parse_legacy_linear_map, save_graph_profile, save_graph_payload,
)
from sr_gui_cyberglove_calibrator.posture_graph_editor_core import (
    DIAG_INCOMPLETE, DIAG_INVALID, DIAG_MODEL_UNBOUND, DIAG_VALID,
    DIR_INPUT, DIR_OUTPUT, ROLE_FUSION, ROLE_SENSOR, ROLE_VDOF,
    Endpoint, GraphEditError, MappingGraphEditorModel, SensorInventoryItem,
    schema3_ghost_payload, current_model_preview_payload,
)
from sr_gui_cyberglove_calibrator.posture_svg_geometry import (
    LAYOUT_EDITABLE_IDS,
    PROTOTYPE_PORT_IDS,
    SENSOR_TO_SVG_ID,
    default_layout_path,
    load_layout_profile,
    layout_svg_bytes,
    resource_path,
    save_layout_profile,
    scene_scaffold_svg_bytes,
    semantic_instance_affine,
    semantic_instance_parent_affine,
    semantic_port_source_spec,
    semantic_port_id,
    svg_semantic_instance_port_catalog,
    _affine_from_transform,
)


from sr_gui_cyberglove_calibrator.posture_ui_theme import (
    THEME_MODULE_VERSION, load_ui_theme, theme_value,
)

SCENE_VIEW_VERSION = "D143B5"


def _qcolor(value, fallback="#000000"):
    text = str(value or fallback)
    if text.startswith("#") and len(text) == 9:
        # Theme uses #RRGGBBAA for readability; construct explicitly because
        # Qt 5 accepts multiple 8-digit conventions across bindings.
        try:
            return QtGui.QColor(int(text[1:3], 16), int(text[3:5], 16),
                                int(text[5:7], 16), int(text[7:9], 16))
        except Exception:
            pass
    colour = QtGui.QColor(text)
    return colour if colour.isValid() else QtGui.QColor(fallback)


# D138 GUI-side semantic descriptions mirror the registered *interfaces* only.
# The computation remains exclusively in sr_remappers' audited C++ registry.
# Unknown/future implementations remain draft-editable and are never guessed.
_FUSION_PORT_LIBRARY = {
    "relative_abduction_v1": (
        ("index_middle_abd", "Index-middle relative abduction"),
        ("middle_ring_abd", "Middle-ring relative abduction"),
        ("ring_little_abd", "Ring-little relative abduction"),
        ("index_mcp_abd", "Index MCP abduction"),
        ("middle_mcp_abd", "Middle MCP abduction"),
        ("ring_mcp_abd", "Ring MCP abduction"),
        ("little_mcp_abd", "Little MCP abduction"),
    ),
    "elastic_chain_v1": (
        ("index_middle_abd", "Index-middle relative abduction"),
        ("middle_ring_abd", "Middle-ring relative abduction"),
        ("ring_little_abd", "Ring-little relative abduction"),
        ("index_mcp_abd", "Index MCP abduction"),
        ("middle_mcp_abd", "Middle MCP abduction"),
        ("ring_mcp_abd", "Ring MCP abduction"),
        ("little_mcp_abd", "Little MCP abduction"),
    ),
    "neutral_rotation_v1": (
        ("rotation", "Thumb base rotation"),
        ("abduction", "Thumb base abduction"),
        ("cmc_flex", "Thumb CMC flexion"),
        ("cmc_abd", "Thumb CMC abduction"),
        ("cmc_rot", "Thumb CMC rotation"),
    ),
    "opposition_coupling_v1": (
        ("rotation", "Thumb base rotation"),
        ("abduction", "Thumb base abduction"),
        ("cmc_flex", "Thumb CMC flexion"),
        ("cmc_abd", "Thumb CMC abduction"),
        ("cmc_rot", "Thumb CMC rotation"),
    ),
}
_FUSION_INPUT_COUNTS = {
    "relative_abduction_v1": 3, "elastic_chain_v1": 3,
    "neutral_rotation_v1": 2, "opposition_coupling_v1": 2,
}

# User-facing creation presets for already audited/registered fusion kernels.
# They configure only implementation identity + typed ports; topology stays a
# deliberate DraftGraph edit and no sensor/vDoF noodles are guessed.
_FUSION_CREATE_LIBRARY = (
    {"label": "Finger abduction — relative", "type": "relative_abduction_v1",
     "preferred_id": "fusion_finger_abduction", "node_label": "Finger abduction"},
    {"label": "Finger abduction — elastic chain", "type": "elastic_chain_v1",
     "preferred_id": "fusion_finger_abduction", "node_label": "Finger abduction"},
    {"label": "Thumb CMC — neutral rotation", "type": "neutral_rotation_v1",
     "preferred_id": "fusion_thumb_cmc", "node_label": "Thumb CMC"},
    {"label": "Thumb CMC — opposition coupling", "type": "opposition_coupling_v1",
     "preferred_id": "fusion_thumb_cmc", "node_label": "Thumb CMC"},
)


def _qtransform_from_qmatrix(matrix):
    return QtGui.QTransform(
        float(matrix.m11()), float(matrix.m12()),
        float(matrix.m21()), float(matrix.m22()),
        float(matrix.dx()), float(matrix.dy()),
    )


def _qtransform_from_affine(values):
    values = values or [1.0, 0.0, 0.0, 1.0, 0.0, 0.0]
    a, b, c, d, e, f = [float(x) for x in values]
    return QtGui.QTransform(a, b, c, d, e, f)


def _map_point(matrix, point):
    try:
        return matrix.map(point)
    except Exception:
        return QtCore.QPointF(point)


class _PortItem(QtWidgets.QGraphicsObject):
    """One visible connection port owned by a semantic scene item.

    D139 renders the same authored SVG port primitives that are used inside the
    sensor/DoF/fusion glyphs.  The port is still a native child QGraphics item,
    so persistent semantic identity and hit testing remain independent from
    the SVG DOM while the visual language stays consistent.
    """
    def __init__(self, owner_view, node_id, port_id, role, direction, parent,
                 label="", semantic="", orientation_deg=None):
        super(_PortItem, self).__init__(parent)
        self.owner_view = owner_view
        self.node_id = str(node_id)
        self.port_id = str(port_id)
        self.role = str(role)
        self.direction = str(direction)
        self.label = str(label or semantic or role or port_id)
        self.semantic = str(semantic or "")
        theme = getattr(owner_view, "_theme", {})
        glyph_scale = float(theme_value(theme, "glyph", "port_scale", 1.0) or 1.0)
        port_scale = float(theme_value(theme, "port", "scale", 1.0) or 1.0)
        half = 3.4 * max(0.2, glyph_scale * port_scale)
        self._rect = QtCore.QRectF(-half, -half, 2.0 * half, 2.0 * half)
        self._hit_radius = float(theme_value(theme, "port", "hit_radius", 5.0) or 5.0)
        self._hover_width = float(theme_value(theme, "port", "hover_width", 1.2) or 1.2)
        if orientation_deg is None:
            rotation = float(theme_value(
                theme, "port",
                "input_rotation_deg" if self.direction == DIR_INPUT else "output_rotation_deg",
                90.0 if self.direction == DIR_INPUT else -90.0) or 0.0)
            orientation_deg = -90.0 + rotation  # base authored port points upward
        self.orientation_deg = float(orientation_deg)
        self._hovered = False
        self._diagnostic_state = ""
        self._diagnostic_code = ""
        self._diagnostic_message = ""
        self.setZValue(60.0)
        self.setAcceptHoverEvents(True)
        self.setAcceptedMouseButtons(QtCore.Qt.LeftButton | QtCore.Qt.RightButton)
        # Render the same base authored in/out glyphs everywhere.  The fusion
        # node's authored port <use> elements are retained only as placement
        # anchors; rendering those transformed <use> elements into a tiny target
        # rectangle changes their silhouette under QtSvg.
        self._svg_element = "port_out" if self.direction == DIR_OUTPUT else "port_in"

    def boundingRect(self):  # noqa: N802
        margin = max(2.0, self._hit_radius - self._rect.width() * 0.5)
        return QtCore.QRectF(self._rect.adjusted(-margin, -margin, margin, margin))

    def shape(self):  # noqa: N802
        path = QtGui.QPainterPath()
        r = max(self._hit_radius, self._rect.width() * 0.5)
        path.addEllipse(QtCore.QRectF(-r, -r, 2.0 * r, 2.0 * r))
        return path

    def tangent_scene_point(self, length=None):
        if length is None:
            length = float(theme_value(getattr(self.owner_view, "_theme", {}),
                                       "port", "tangent_length", 10.0) or 10.0)
        rad = math.radians(self.orientation_deg)
        local = QtCore.QPointF(math.cos(rad) * float(length),
                               math.sin(rad) * float(length))
        return self.mapToScene(local)

    def set_diagnostic(self, state="", code="", message=""):
        self._diagnostic_state = str(state or "")
        self._diagnostic_code = str(code or "")
        self._diagnostic_message = str(message or "")
        self.update()

    def flash_invalid(self, message=""):
        self.set_diagnostic(DIAG_INVALID, "edit_rejected", str(message or ""))
        delay = int(theme_value(getattr(self.owner_view, "_theme", {}),
                                "diagnostic", "flash_ms", 850) or 850)
        QtCore.QTimer.singleShot(max(50, delay), self.owner_view._apply_validation_diagnostics)

    def _diagnostic_colour(self):
        theme = getattr(self.owner_view, "_theme", {})
        if self._diagnostic_code == "required_input_open":
            return _qcolor(theme_value(theme, "diagnostic", "open_colour", "#72b85cff"))
        if self._diagnostic_state == DIAG_INVALID:
            return _qcolor(theme_value(theme, "diagnostic", "invalid_colour", "#e53935ff"))
        if self._diagnostic_state == DIAG_INCOMPLETE:
            return _qcolor(theme_value(theme, "diagnostic", "incomplete_colour", "#f0a000ff"))
        if self._diagnostic_state == DIAG_MODEL_UNBOUND:
            return _qcolor(theme_value(theme, "diagnostic", "model_unbound_colour", "#6e86a6ff"))
        return None

    def paint(self, painter, option, widget=None):
        del option, widget
        renderer = getattr(self.owner_view, "_source_renderer", None)
        if renderer is not None and renderer.elementExists(self._svg_element):
            # The base authored primitive points upward (-90 deg in scene
            # coordinates).  Port orientation is a first-class property used
            # both by the glyph and the noodle tangent.
            painter.save()
            centre = self._rect.center()
            painter.translate(centre)
            painter.rotate(self.orientation_deg + 90.0)
            painter.translate(-centre)
            renderer.render(painter, self._svg_element, self._rect)
            painter.restore()
        else:
            painter.setPen(QtCore.Qt.NoPen)
            painter.setBrush(QtGui.QBrush(QtGui.QColor(20, 20, 20, 235)))
            painter.drawEllipse(self._rect)
        if self._hovered:
            hover = theme_value(getattr(self.owner_view, "_theme", {}),
                                "sensor", "hover_colour", "#78c7e8")
            painter.setPen(QtGui.QPen(_qcolor(hover), self._hover_width))
            painter.setBrush(QtCore.Qt.NoBrush)
            painter.drawEllipse(self._rect.adjusted(-1.2, -1.2, 1.2, 1.2))
        diag_colour = self._diagnostic_colour()
        if diag_colour is not None:
            width = float(theme_value(getattr(self.owner_view, "_theme", {}),
                                      "diagnostic", "port_width", 2.2) or 2.2)
            painter.setPen(QtGui.QPen(diag_colour, width))
            painter.setBrush(QtCore.Qt.NoBrush)
            painter.drawEllipse(self._rect.adjusted(-2.0, -2.0, 2.0, 2.0))

    def _tooltip(self):
        semantic = (" · " + self.semantic) if self.semantic and self.semantic != self.label else ""
        base = "{}{} · {}".format(self.label, semantic, self.direction)
        if self._diagnostic_message:
            base += "\n" + self._diagnostic_message
        return base

    def hoverEnterEvent(self, event):  # noqa: N802
        self._hovered = True
        self.update()
        self.owner_view.elementHovered.emit(self.label)
        self.setToolTip(self._tooltip())
        super(_PortItem, self).hoverEnterEvent(event)

    def hoverLeaveEvent(self, event):  # noqa: N802
        self._hovered = False
        self.update()
        self.owner_view.elementHovered.emit(None)
        super(_PortItem, self).hoverLeaveEvent(event)

    def mousePressEvent(self, event):  # noqa: N802
        if event.button() == QtCore.Qt.LeftButton and self.owner_view.graph_edit_mode:
            self.owner_view._begin_noodle_drag(self, event.scenePos())
            event.accept()
            return
        super(_PortItem, self).mousePressEvent(event)

    def mouseMoveEvent(self, event):  # noqa: N802
        if self.owner_view.graph_edit_mode and self.owner_view._drag_source_port is self:
            self.owner_view._update_noodle_drag(event.scenePos())
            event.accept()
            return
        super(_PortItem, self).mouseMoveEvent(event)

    def mouseReleaseEvent(self, event):  # noqa: N802
        if event.button() == QtCore.Qt.LeftButton and self.owner_view._drag_source_port is self:
            self.owner_view._finish_noodle_drag(event.scenePos())
            event.accept()
            return
        super(_PortItem, self).mouseReleaseEvent(event)

    def contextMenuEvent(self, event):  # noqa: N802
        if self.owner_view.graph_edit_mode and self.node_id.startswith("fusion_"):
            self.owner_view._show_port_context_menu(self, event.screenPos())
            event.accept()
            return
        super(_PortItem, self).contextMenuEvent(event)


class _SemanticSvgItem(QtWidgets.QGraphicsObject):
    """One semantic clone rendered in its clean prototype coordinate frame.

    D142 moves the complete authored SVG instance transform into QGraphics and
    renders the referenced prototype locally.  Selection/hit geometry therefore
    rotates with the sensor instead of using the large axis-aligned bounds of a
    pre-rotated SVG <use>.  User layout offsets/rotation remain independent
    native QGraphics operations layered on top.
    """
    def __init__(self, owner_view, instance_id, prototype_id, renderer, authored_affine=None, editable=False):
        super(_SemanticSvgItem, self).__init__()
        self.owner_view = owner_view
        self.instance_id = str(instance_id)
        self.prototype_id = str(prototype_id)
        self.editable = bool(editable)
        self._renderer = renderer
        self._initialising = True
        self.ports = {}

        try:
            self._element_bounds = QtCore.QRectF(renderer.boundsOnElement(self.prototype_id))
        except Exception:
            self._element_bounds = QtCore.QRectF()
        if self._element_bounds.isNull() or self._element_bounds.isEmpty():
            self._element_bounds = QtCore.QRectF(0.0, 0.0, 1.0, 1.0)

        # The complete XML-derived affine maps prototype-local coordinates into
        # the canonical scene.  Do not bake this into the local geometry.
        self.setTransform(_qtransform_from_affine(authored_affine))
        self.setTransformOriginPoint(self._element_bounds.center())

        self.setFlag(QtWidgets.QGraphicsItem.ItemIsSelectable, True)
        self.setFlag(QtWidgets.QGraphicsItem.ItemIsFocusable, True)
        self.setFlag(QtWidgets.QGraphicsItem.ItemSendsGeometryChanges, True)
        self.setAcceptedMouseButtons(QtCore.Qt.LeftButton | QtCore.Qt.RightButton)
        self.setAcceptHoverEvents(True)

        self._selection_outline = QtWidgets.QGraphicsRectItem(self._element_bounds, self)
        active_colour = theme_value(getattr(owner_view, "_theme", {}),
                                    "sensor", "active_colour", "#287fb8")
        select_width = float(theme_value(getattr(owner_view, "_theme", {}),
                                         "sensor", "selection_width", 2.2) or 2.2)
        self._selection_outline.setPen(QtGui.QPen(_qcolor(active_colour), select_width))
        self._selection_outline.setBrush(QtGui.QBrush())
        self._selection_outline.setZValue(50.0)
        self._selection_outline.setAcceptedMouseButtons(QtCore.Qt.NoButton)
        self._selection_outline.setVisible(False)
        self._hover_visual = False
        self._selected_visual = False
        self._initialising = False

    def boundingRect(self):  # noqa: N802
        return QtCore.QRectF(self._element_bounds)

    def shape(self):  # noqa: N802
        # Local prototype bounds are deliberately used instead of the authored
        # instance's scene-axis-aligned box.  Because the item owns the SVG
        # transform, this narrow box rotates with diagonal sensors and no longer
        # masks neighbouring objects.
        margin = float(theme_value(getattr(self.owner_view, "_theme", {}),
                                   "sensor", "hit_margin", 2.0) or 2.0)
        path = QtGui.QPainterPath()
        path.addRect(self._element_bounds.adjusted(-margin, -margin, margin, margin))
        return path

    def paint(self, painter, option, widget=None):
        del option, widget
        if self._renderer is None:
            return
        self._renderer.render(painter, self.prototype_id, self._element_bounds)

    def set_layout_editable(self, enabled):
        self.setFlag(QtWidgets.QGraphicsItem.ItemIsMovable, bool(enabled) and self.editable)

    def _refresh_highlight(self):
        if self._selected_visual:
            colour = theme_value(getattr(self.owner_view, "_theme", {}),
                                 "sensor", "active_colour", "#287fb8")
            width = float(theme_value(getattr(self.owner_view, "_theme", {}),
                                      "sensor", "selection_width", 2.2) or 2.2)
            visible = True
        elif self._hover_visual and self.owner_view._is_sensor_id(self.instance_id):
            colour = theme_value(getattr(self.owner_view, "_theme", {}),
                                 "sensor", "hover_colour", "#78c7e8")
            width = float(theme_value(getattr(self.owner_view, "_theme", {}),
                                      "sensor", "hover_width", 1.7) or 1.7)
            visible = True
        else:
            visible = False
            colour = "#000000"
            width = 1.0
        self._selection_outline.setPen(QtGui.QPen(_qcolor(colour), width))
        self._selection_outline.setVisible(visible)

    def set_selected_visual(self, selected):
        self._selected_visual = bool(selected)
        self._refresh_highlight()

    def set_hovered_visual(self, hovered):
        self._hover_visual = bool(hovered)
        self._refresh_highlight()

    def hoverEnterEvent(self, event):  # noqa: N802
        if self.owner_view._is_sensor_id(self.instance_id):
            self.set_hovered_visual(True)
            self.owner_view.sensorHovered.emit(self.instance_id)
        self.owner_view.elementHovered.emit(self.instance_id)
        super(_SemanticSvgItem, self).hoverEnterEvent(event)

    def hoverLeaveEvent(self, event):  # noqa: N802
        if self.owner_view._is_sensor_id(self.instance_id):
            self.set_hovered_visual(False)
            self.owner_view.sensorHovered.emit(None)
        self.owner_view.elementHovered.emit(None)
        super(_SemanticSvgItem, self).hoverLeaveEvent(event)

    def mousePressEvent(self, event):  # noqa: N802
        if self.owner_view._is_sensor_id(self.instance_id):
            self.owner_view.sensorClicked.emit(self.instance_id)
        super(_SemanticSvgItem, self).mousePressEvent(event)

    def mouseDoubleClickEvent(self, event):  # noqa: N802
        if self.instance_id.startswith("fusion_"):
            self.owner_view.fusionNodeChanged.emit(self.instance_id)
            event.accept()
            return
        super(_SemanticSvgItem, self).mouseDoubleClickEvent(event)

    def contextMenuEvent(self, event):  # noqa: N802
        if self.owner_view.graph_edit_mode and self.instance_id.startswith("fusion_"):
            self.owner_view._show_fusion_context_menu(self.instance_id, event.screenPos())
            event.accept()
            return
        super(_SemanticSvgItem, self).contextMenuEvent(event)

    def itemChange(self, change, value):  # noqa: N802
        result = super(_SemanticSvgItem, self).itemChange(change, value)
        if self._initialising:
            return result
        if change == QtWidgets.QGraphicsItem.ItemSelectedHasChanged:
            self.set_selected_visual(bool(value))
            if bool(value):
                self.owner_view._scene_item_selected(self.instance_id)
        elif change in (
            QtWidgets.QGraphicsItem.ItemPositionHasChanged,
            QtWidgets.QGraphicsItem.ItemRotationHasChanged,
        ):
            self.owner_view._scene_item_transform_changed(self)
        return result


class _UnplacedSensorItem(QtWidgets.QGraphicsObject):
    """Published sensor without an authored SVG placement.

    D138 keeps it visible in a small side tray instead of inventing an
    anatomical location.  It owns a normal output port and can therefore be
    wired immediately; spatial placement is a later layout concern.
    """
    def __init__(self, owner_view, instance_id):
        super(_UnplacedSensorItem, self).__init__()
        self.owner_view = owner_view
        self.instance_id = str(instance_id)
        self.prototype_id = "unplaced_sensor"
        self.editable = False
        self.ports = {}
        scale = float(theme_value(getattr(owner_view, "_theme", {}),
                                  "glyph", "unplaced_sensor_scale", 1.0) or 1.0)
        half = 7.0 * max(0.2, scale)
        self._rect = QtCore.QRectF(-half, -half, 2.0 * half, 2.0 * half)
        self.setAcceptHoverEvents(True)
        self.setFlag(QtWidgets.QGraphicsItem.ItemIsSelectable, True)
        self.setAcceptedMouseButtons(QtCore.Qt.LeftButton)
        self.setToolTip("{} · published sensor · unplaced".format(self.instance_id))

    def boundingRect(self):  # noqa: N802
        return QtCore.QRectF(self._rect.adjusted(-1.0, -1.0, 1.0, 1.0))

    def paint(self, painter, option, widget=None):
        del option, widget
        active = theme_value(getattr(self.owner_view, "_theme", {}),
                             "sensor", "active_colour", "#287fb8")
        colour = _qcolor(active) if self.isSelected() else QtGui.QColor(90, 90, 90, 210)
        pen = QtGui.QPen(colour, 1.8 if self.isSelected() else 1.2)
        pen.setStyle(QtCore.Qt.DashLine)
        painter.setPen(pen)
        painter.setBrush(QtGui.QBrush(QtGui.QColor(235, 235, 235, 210)))
        painter.drawRoundedRect(self._rect, 2.0, 2.0)
        painter.drawLine(QtCore.QPointF(-3.0, -3.0), QtCore.QPointF(3.0, 3.0))
        painter.drawLine(QtCore.QPointF(-3.0, 3.0), QtCore.QPointF(3.0, -3.0))

    def set_layout_editable(self, enabled):
        del enabled

    def hoverEnterEvent(self, event):  # noqa: N802
        self.owner_view.sensorHovered.emit(self.instance_id)
        self.owner_view.elementHovered.emit(self.instance_id + " · unplaced")
        super(_UnplacedSensorItem, self).hoverEnterEvent(event)

    def hoverLeaveEvent(self, event):  # noqa: N802
        self.owner_view.sensorHovered.emit(None)
        self.owner_view.elementHovered.emit(None)
        super(_UnplacedSensorItem, self).hoverLeaveEvent(event)

    def itemChange(self, change, value):  # noqa: N802
        result = super(_UnplacedSensorItem, self).itemChange(change, value)
        if change == QtWidgets.QGraphicsItem.ItemSelectedHasChanged:
            self.update()
        return result

    def mousePressEvent(self, event):  # noqa: N802
        if event.button() == QtCore.Qt.LeftButton:
            self.owner_view.sensorClicked.emit(self.instance_id)
        super(_UnplacedSensorItem, self).mousePressEvent(event)


class _DynamicFusionSvgItem(QtWidgets.QGraphicsObject):
    """Fusion-node instance created by the expert editor.

    It renders the authored SVG ``fusion_node`` prototype, but owns its Qt
    transform and dynamic child ports independently from the SVG DOM.
    """
    def __init__(self, owner_view, instance_id, renderer, anchor_offsets=None):
        super(_DynamicFusionSvgItem, self).__init__()
        self.owner_view = owner_view
        self.instance_id = str(instance_id)
        self.prototype_id = "fusion_node"
        self.editable = True
        self._renderer = renderer
        self._initialising = True
        self.ports = {}
        try:
            self._element_bounds = QtCore.QRectF(renderer.boundsOnElement("fusion_node"))
        except Exception:
            self._element_bounds = QtCore.QRectF(-12.0, -12.0, 24.0, 24.0)
        if self._element_bounds.isNull() or self._element_bounds.isEmpty():
            self._element_bounds = QtCore.QRectF(-12.0, -12.0, 24.0, 24.0)
        self.setTransformOriginPoint(self._element_bounds.center())
        self.setScale(float(theme_value(getattr(owner_view, "_theme", {}),
                                        "glyph", "fusion_scale", 1.0) or 1.0))
        self.setFlag(QtWidgets.QGraphicsItem.ItemIsSelectable, True)
        self.setFlag(QtWidgets.QGraphicsItem.ItemIsFocusable, True)
        self.setFlag(QtWidgets.QGraphicsItem.ItemSendsGeometryChanges, True)
        self.setFlag(QtWidgets.QGraphicsItem.ItemIsMovable, True)
        self.setAcceptedMouseButtons(QtCore.Qt.LeftButton | QtCore.Qt.RightButton)
        self.setAcceptHoverEvents(True)
        self._selection_outline = QtWidgets.QGraphicsRectItem(self._element_bounds, self)
        active_colour = theme_value(getattr(owner_view, "_theme", {}),
                                    "sensor", "active_colour", "#287fb8")
        select_width = float(theme_value(getattr(owner_view, "_theme", {}),
                                         "sensor", "selection_width", 2.2) or 2.2)
        self._selection_outline.setPen(QtGui.QPen(_qcolor(active_colour), select_width))
        self._selection_outline.setBrush(QtGui.QBrush())
        self._selection_outline.setZValue(50.0)
        self._selection_outline.setAcceptedMouseButtons(QtCore.Qt.NoButton)
        self._selection_outline.setVisible(False)
        self._fusion_anchor_in = None
        self._fusion_anchor_out = None
        if anchor_offsets:
            center = self._element_bounds.center()
            self._fusion_anchor_in = center + QtCore.QPointF(*anchor_offsets[0])
            self._fusion_anchor_out = center + QtCore.QPointF(*anchor_offsets[1])
        self._initialising = False

    def boundingRect(self):  # noqa: N802
        return QtCore.QRectF(self._element_bounds)

    def paint(self, painter, option, widget=None):
        del option, widget
        if self._renderer is not None:
            self._renderer.render(painter, "fusion_node", self._element_bounds)

    def set_layout_editable(self, enabled):
        self.setFlag(QtWidgets.QGraphicsItem.ItemIsMovable, bool(enabled))

    def set_selected_visual(self, selected):
        self._selection_outline.setVisible(bool(selected))

    def hoverEnterEvent(self, event):  # noqa: N802
        self.owner_view.elementHovered.emit(self.instance_id)
        super(_DynamicFusionSvgItem, self).hoverEnterEvent(event)

    def hoverLeaveEvent(self, event):  # noqa: N802
        self.owner_view.elementHovered.emit(None)
        super(_DynamicFusionSvgItem, self).hoverLeaveEvent(event)

    def mouseDoubleClickEvent(self, event):  # noqa: N802
        self.owner_view.fusionNodeChanged.emit(self.instance_id)
        event.accept()

    def contextMenuEvent(self, event):  # noqa: N802
        if self.owner_view.graph_edit_mode:
            self.owner_view._show_fusion_context_menu(self.instance_id, event.screenPos())
            event.accept(); return
        super(_DynamicFusionSvgItem, self).contextMenuEvent(event)

    def itemChange(self, change, value):  # noqa: N802
        result = super(_DynamicFusionSvgItem, self).itemChange(change, value)
        if self._initialising:
            return result
        if change == QtWidgets.QGraphicsItem.ItemSelectedHasChanged:
            self.set_selected_visual(bool(value))
            if bool(value):
                self.owner_view._scene_item_selected(self.instance_id)
        elif change in (QtWidgets.QGraphicsItem.ItemPositionHasChanged,
                        QtWidgets.QGraphicsItem.ItemRotationHasChanged):
            self.owner_view._dynamic_fusion_transform_changed(self)
        return result


class _DraftNoodleItem(QtWidgets.QGraphicsPathItem):
    def __init__(self, source_port, parent=None):
        super(_DraftNoodleItem, self).__init__(parent)
        self.source_port = source_port
        self.setZValue(70.0)
        theme = getattr(source_port.owner_view, "_theme", {})
        pen = QtGui.QPen(
            _qcolor(theme_value(theme, "noodle", "draft_colour", "#00969bbe")),
            float(theme_value(theme, "noodle", "draft_width", 1.6) or 1.6))
        pen.setStyle(QtCore.Qt.DashLine)
        self.setPen(pen)
        self.setAcceptedMouseButtons(QtCore.Qt.NoButton)

    def update_to(self, scene_point):
        parent = self.parentItem()
        start = self.source_port.scenePos() if parent is None else self.source_port.mapToItem(parent, QtCore.QPointF())
        end = scene_point if parent is None else parent.mapFromScene(scene_point)
        path = QtGui.QPainterPath(start)
        if parent is None:
            c1 = self.source_port.tangent_scene_point()
        else:
            c1 = parent.mapFromScene(self.source_port.tangent_scene_point())
        # Cursor endpoint has no semantic direction yet; use a short mirrored
        # handle only for visual stability while dragging.
        handle = float(theme_value(getattr(self.source_port.owner_view, "_theme", {}),
                                   "port", "tangent_length", 10.0) or 10.0)
        sign = -1.0 if end.x() >= start.x() else 1.0
        c2 = QtCore.QPointF(end.x() + sign * handle, end.y())
        path.cubicTo(c1, c2, end)
        self.setPath(path)


class _NoodleWeightTextItem(QtWidgets.QGraphicsSimpleTextItem):
    """Screen-space weight annotation that forwards editing to its noodle."""
    def __init__(self, noodle):
        super(_NoodleWeightTextItem, self).__init__(noodle)
        self.noodle = noodle
        self.setAcceptedMouseButtons(QtCore.Qt.NoButton)
        self.setCursor(QtCore.Qt.PointingHandCursor)

    def mousePressEvent(self, event):  # noqa: N802
        if self.noodle is not None:
            if self.noodle.owner_view is not None:
                self.noodle.owner_view.activate_connection(self.noodle.connection_id)
            else:
                self.noodle.setSelected(True)
        event.accept()

    def mouseDoubleClickEvent(self, event):  # noqa: N802
        if (self.noodle is not None and self.noodle._edit_mode and
                self.noodle.weight_editable and self.noodle.owner_view is not None):
            self.noodle.owner_view.edit_connection_weight(self.noodle.connection_id)
        event.accept()


class _NoodleWeightBackgroundItem(QtWidgets.QGraphicsRectItem):
    """Clickable backing plate for the screen-space weight annotation."""
    def __init__(self, noodle):
        super(_NoodleWeightBackgroundItem, self).__init__(noodle)
        self.noodle = noodle
        self.setAcceptedMouseButtons(QtCore.Qt.NoButton)
        self.setCursor(QtCore.Qt.PointingHandCursor)

    def mousePressEvent(self, event):  # noqa: N802
        if self.noodle is not None:
            if self.noodle.owner_view is not None:
                self.noodle.owner_view.activate_connection(self.noodle.connection_id)
            else:
                self.noodle.setSelected(True)
        event.accept()

    def mouseDoubleClickEvent(self, event):  # noqa: N802
        if (self.noodle is not None and self.noodle._edit_mode and
                self.noodle.weight_editable and self.noodle.owner_view is not None):
            self.noodle.owner_view.edit_connection_weight(self.noodle.connection_id)
        event.accept()


class _NoodleItem(QtWidgets.QGraphicsPathItem):
    def __init__(self, source_port, target_port, parent=None, connection_id="", owner_view=None,
                 weight=1.0, weight_editable=False):
        super(_NoodleItem, self).__init__(parent)
        self.source_port = source_port
        self.target_port = target_port
        self.connection_id = str(connection_id or "")
        self.owner_view = owner_view
        self.weight = float(weight)
        self.weight_editable = bool(weight_editable)
        self._weight_label_bg = _NoodleWeightBackgroundItem(self)
        self._weight_label_bg.setZValue(2.9)
        self._weight_label = _NoodleWeightTextItem(self)
        self._weight_label.setZValue(3.0)
        # Weight annotations are screen text, not hand geometry.  Ignore the
        # inherited mirror/view transform so right-hand scene mirroring cannot
        # reverse the glyphs.  Their anchor position still follows the noodle.
        self._weight_label.setFlag(QtWidgets.QGraphicsItem.ItemIgnoresTransformations, True)
        self._weight_label_bg.setFlag(QtWidgets.QGraphicsItem.ItemIgnoresTransformations, True)
        font = self._weight_label.font(); font.setPointSizeF(max(7.0, font.pointSizeF() - 1.0)); self._weight_label.setFont(font)
        self._weight_label.setText("×{:g}".format(self.weight))
        self._weight_label.setToolTip("Direct mapping weight · double-click to edit in Topology mode")
        self._weight_label_bg.setToolTip("Direct mapping weight · double-click to edit in Topology mode")
        theme = getattr(self.owner_view, "_theme", {}) if self.owner_view is not None else {}
        self._weight_label_bg.setPen(QtGui.QPen(QtCore.Qt.NoPen))
        self._refresh_weight_style()
        self._weight_label.setVisible(False)
        self._weight_label_bg.setVisible(False)
        self._show_all_weights = False
        # Established mapping connections should remain legible even outside
        # Topology mode.  They sit above semantic glyph bodies but below ports;
        # Topology mode brightens them further for editing.
        self.setZValue(42.0)
        self.setFlag(QtWidgets.QGraphicsItem.ItemIsSelectable, True)
        self.setAcceptedMouseButtons(QtCore.Qt.LeftButton)
        self.setAcceptHoverEvents(True)
        self.setToolTip("Connection {} · select + Delete to unsnap".format(self.connection_id or ""))
        self._edit_mode = False
        self._diagnostic_state = ""
        self._diagnostic_code = ""
        self._diagnostic_message = ""
        self._refresh_pen()
        self.update_path()

    def mapping_edge_key(self):
        if self.owner_view is None:
            return None
        edge = self.owner_view._editor_model.connections.get(self.connection_id)
        if edge is None:
            return None
        if not (self.owner_view._editor_node_role(edge.source.node) == ROLE_SENSOR and
                self.owner_view._editor_node_role(edge.target.node) == ROLE_VDOF):
            return None
        return (str(edge.source.node), str(edge.target.node), str(edge.target.port))

    def _refresh_weight_style(self):
        theme = getattr(self.owner_view, "_theme", {}) if self.owner_view is not None else {}
        if self.isSelected():
            bg = _qcolor(theme_value(theme, "noodle", "weight_label_active_background", "#b2d7eeec"))
            fg = _qcolor(theme_value(theme, "noodle", "weight_label_active_text_colour", "#0b405fff"))
        else:
            bg = _qcolor(theme_value(theme, "noodle", "weight_label_background", "#d8dde0d8"))
            fg = _qcolor(theme_value(theme, "noodle", "weight_label_text_colour", "#111111ff"))
        self._weight_label_bg.setBrush(QtGui.QBrush(bg))
        self._weight_label.setBrush(QtGui.QBrush(fg))

    def _refresh_pen(self):
        theme = getattr(self.owner_view, "_theme", {}) if self.owner_view is not None else {}
        selected = bool(self.isSelected())
        diag_width = float(theme_value(theme, "diagnostic", "noodle_width", 2.6) or 2.6)
        if self._diagnostic_state == DIAG_INVALID:
            colour = _qcolor(theme_value(theme, "diagnostic", "invalid_colour", "#e53935ff"))
            width = diag_width
        elif self._diagnostic_state == DIAG_INCOMPLETE:
            colour = _qcolor(theme_value(theme, "diagnostic", "incomplete_colour", "#f0a000ff"))
            width = diag_width
        elif self._diagnostic_state == DIAG_MODEL_UNBOUND:
            colour = _qcolor(theme_value(theme, "diagnostic", "model_unbound_colour", "#6e86a6ff"))
            width = diag_width
        elif selected:
            colour = _qcolor(theme_value(theme, "noodle", "active_colour", "#00b4beff"))
            width = float(theme_value(theme, "noodle", "active_width", 3.2) or 3.2)
        elif self._edit_mode:
            colour = _qcolor(theme_value(theme, "noodle", "topology_colour", "#00a5afeb"))
            width = float(theme_value(theme, "noodle", "topology_width", 2.2) or 2.2)
        else:
            colour = _qcolor(theme_value(theme, "noodle", "normal_colour", "#235f69af"))
            width = float(theme_value(theme, "noodle", "normal_width", 1.35) or 1.35)
        pen = QtGui.QPen(colour, width)
        pen.setCapStyle(QtCore.Qt.RoundCap)
        pen.setJoinStyle(QtCore.Qt.RoundJoin)
        self.setPen(pen)

    def set_diagnostic(self, state="", code="", message=""):
        self._diagnostic_state = str(state or "")
        self._diagnostic_code = str(code or "")
        self._diagnostic_message = str(message or "")
        base = "Connection {} · select + Delete to unsnap".format(self.connection_id or "")
        if self._diagnostic_message:
            base += "\n" + self._diagnostic_message
        self.setToolTip(base)
        self._refresh_pen()

    def set_edit_mode(self, enabled):
        self._edit_mode = bool(enabled)
        # Noodles/weight badges are informative outside Topology mode but not
        # interactive, so neither their stroke nor annotation can occlude the
        # sensor/joint layer underneath.
        buttons = QtCore.Qt.LeftButton if self._edit_mode else QtCore.Qt.NoButton
        self.setAcceptedMouseButtons(buttons)
        self._weight_label.setAcceptedMouseButtons(buttons)
        self._weight_label_bg.setAcceptedMouseButtons(buttons)
        self._refresh_pen()

    def _description(self):
        source = getattr(self.source_port, "node_id", "")
        target = getattr(self.target_port, "node_id", "")
        suffix = " · ×{:g}".format(self.weight) if self.weight_editable else ""
        return "{} → {}{}".format(source or "source", target or "target", suffix)

    def _refresh_weight_visibility(self):
        visible = bool(self.weight_editable and (self.isSelected() or self._show_all_weights))
        self._weight_label.setVisible(visible)
        self._weight_label_bg.setVisible(visible)
        if visible:
            self._position_weight_label()

    def set_show_weight(self, enabled):
        self._show_all_weights = bool(enabled)
        self._refresh_weight_visibility()

    def hoverEnterEvent(self, event):  # noqa: N802
        if self.owner_view is not None:
            self.owner_view.elementHovered.emit(self._description())
        super(_NoodleItem, self).hoverEnterEvent(event)

    def hoverLeaveEvent(self, event):  # noqa: N802
        if self.owner_view is not None:
            self.owner_view.elementHovered.emit(None)
        super(_NoodleItem, self).hoverLeaveEvent(event)

    def itemChange(self, change, value):  # noqa: N802
        result = super(_NoodleItem, self).itemChange(change, value)
        if change == QtWidgets.QGraphicsItem.ItemSelectedHasChanged:
            self._refresh_pen()
            self._refresh_weight_style()
            self._refresh_weight_visibility()
            if (self.owner_view is not None and not self.owner_view._connection_selection_guard and
                    bool(value)):
                self.owner_view.activate_connection(self.connection_id)
        return result

    def _position_weight_label(self):
        if self.path().isEmpty():
            return
        point = self.path().pointAtPercent(0.5)
        rect = self._weight_label.boundingRect()
        pad_x, pad_y = 3.0, 1.5
        # Use the actual glyph bounding rectangle (including font bearings) for
        # both annotation and backing plate.  This keeps the translucent plate
        # centred after right-hand mirroring / ItemIgnoresTransformations.
        x = point.x() - rect.center().x()
        y = point.y() - rect.bottom() - 3.0
        self._weight_label.setPos(x, y)
        self._weight_label_bg.setRect(rect.adjusted(-pad_x, -pad_y, pad_x, pad_y))
        self._weight_label_bg.setPos(x, y)

    def mousePressEvent(self, event):  # noqa: N802
        if self._edit_mode and self.owner_view is not None:
            self.owner_view.activate_connection(self.connection_id)
            event.accept()
            return
        super(_NoodleItem, self).mousePressEvent(event)

    def mouseDoubleClickEvent(self, event):  # noqa: N802
        if self._edit_mode and self.weight_editable and self.owner_view is not None:
            self.owner_view.edit_connection_weight(self.connection_id)
            event.accept()
            return
        super(_NoodleItem, self).mouseDoubleClickEvent(event)

    def shape(self):  # noqa: N802
        stroker = QtGui.QPainterPathStroker()
        theme = getattr(self.owner_view, "_theme", {}) if self.owner_view is not None else {}
        stroker.setWidth(float(theme_value(theme, "noodle", "hit_width", 8.0) or 8.0))
        return stroker.createStroke(self.path())

    def update_path(self):
        if self.source_port is None or self.target_port is None:
            self.setPath(QtGui.QPainterPath())
            return
        parent = self.parentItem()
        if parent is None:
            start = self.source_port.scenePos()
            end = self.target_port.scenePos()
        else:
            start = self.source_port.mapToItem(parent, QtCore.QPointF(0.0, 0.0))
            end = self.target_port.mapToItem(parent, QtCore.QPointF(0.0, 0.0))
        if parent is None:
            c1 = self.source_port.tangent_scene_point()
            c2 = self.target_port.tangent_scene_point()
        else:
            c1 = parent.mapFromScene(self.source_port.tangent_scene_point())
            c2 = parent.mapFromScene(self.target_port.tangent_scene_point())
        path = QtGui.QPainterPath(start)
        path.cubicTo(c1, c2, end)
        self.setPath(path)
        self._position_weight_label()


class HandGraphSceneView(QtWidgets.QGraphicsView):
    """Large editor surface; mirrors the HandSvgWidget layout API."""

    sensorClicked = Signal(object)
    sensorHovered = Signal(object)
    elementHovered = Signal(object)
    elementActivated = Signal(object)
    doubleClicked = Signal()
    layoutDirtyChanged = Signal(bool)
    layoutSelectionChanged = Signal(object)
    layoutTransformChanged = Signal(object, float, float, float)
    topologyDirtyChanged = Signal(bool)
    topologyStatusChanged = Signal(object)
    fusionNodeChanged = Signal(object)
    mappingMatrixChanged = Signal()
    mappingEdgeActivated = Signal(object)

    def __init__(self, parent=None, mirror=False, xray=False):
        super(HandGraphSceneView, self).__init__(parent)
        self._theme, self._theme_source = load_ui_theme()
        self._mirror = bool(mirror)
        self._xray = bool(xray)
        self._ports_visible = False
        self._weights_visible = False
        self._graph_edit_mode = False
        self._connection_selection_guard = False
        self._active_connection_id = ""
        self._active_mapping_edge_key = None
        self._graph_edit_available = False
        self._published_sensor_ids = []
        self._editor_model = MappingGraphEditorModel()
        self._editor_baseline_revision = 0
        self._editor_source_edge_count = None
        self._editor_baseline_connection_count = None
        self._drag_source_port = None
        self._draft_noodle = None
        # View-level drag fallback.  Qt's QGraphicsItemGroup/event routing
        # differs subtly across bindings/window managers; keeping the drag
        # gesture in the view makes sensor activation and layout dragging
        # deterministic while item-local handlers remain useful for ports.
        self._mouse_layout_item = None
        self._mouse_layout_press_parent = None
        self._mouse_layout_start_pos = None
        self._fusion_anchor_offsets = None
        self._dynamic_fusion_ids = set()
        self._unplaced_sensor_ids = set()
        self._layout_available = False
        self._layout_mode = False
        self._layout_selected_id = None
        self._layout_path = default_layout_path()
        self._layout_overrides = load_layout_profile(self._layout_path)
        self._layout_saved_overrides = dict((k, dict(v)) for k, v in self._layout_overrides.items())
        self._layout_dirty = False
        self._selected_sensor = None
        self._hovered_sensor = None
        self._abduction_fusion_visible = False
        self._thumb_fusion_visible = False
        self._fusion_descriptors = {}
        self._runtime_graph = MappingGraph()
        self._graph_path, self._graph, _ = ensure_default_graph_profile(default_graph_path())
        # Optional non-authoritative file currently opened into the editor.
        # Runtime authority always remains _graph_path until explicit activation.
        self._draft_source_path = ""
        self._draft_source_data = None
        self._graph_match = False
        self._graph_status = "runtime graph unavailable"
        self._legacy_mapping_path = ""
        self._legacy_mapping_transposed = False
        self._legacy_map = None
        self._legacy_preview_graph = None
        self._legacy_equivalence = False
        self._legacy_status = "legacy map unavailable"
        self._semantic_items = {}
        self._ports = {}
        self._edges = []
        self._rendered_edge_count = 0
        self._unresolved_edge_count = 0
        self._unplaced_sensor_ids = set()
        self._background_item = None
        self._background_renderer = None
        self._source_renderer = None
        self._root_item = None
        self._scene = QtWidgets.QGraphicsScene(self)
        self.setScene(self._scene)
        self.setRenderHint(QtGui.QPainter.Antialiasing, True)
        self.setRenderHint(QtGui.QPainter.SmoothPixmapTransform, True)
        self.setFrameShape(QtWidgets.QFrame.NoFrame)
        self.setHorizontalScrollBarPolicy(QtCore.Qt.ScrollBarAlwaysOff)
        self.setVerticalScrollBarPolicy(QtCore.Qt.ScrollBarAlwaysOff)
        self.setDragMode(QtWidgets.QGraphicsView.NoDrag)
        self.setTransformationAnchor(QtWidgets.QGraphicsView.AnchorViewCenter)
        self.setResizeAnchor(QtWidgets.QGraphicsView.AnchorViewCenter)
        self._auto_fit_view = True
        self._fit_scale = 1.0
        self._middle_pan_last_pos = None
        try:
            self.grabGesture(QtCore.Qt.PinchGesture)
        except Exception:
            pass
        self._load_scene()

    @property
    def scene_view_version(self):
        return SCENE_VIEW_VERSION

    @property
    def theme_source(self):
        return str(self._theme_source)

    @property
    def layout_dirty(self):
        return bool(self._layout_dirty)

    @property
    def graph_edit_mode(self):
        return bool(self._graph_edit_mode)

    @property
    def topology_dirty(self):
        return bool(self._editor_model.topology_dirty)

    @property
    def topology_status(self):
        report = self._editor_model.validation_report
        count = len(self._editor_model.connections)
        rendered = int(getattr(self, "_rendered_edge_count", len(self._edges)))
        unresolved = int(getattr(self, "_unresolved_edge_count", max(0, count - rendered)))
        suffix = " · {} connection{} · {} drawn".format(
            count, "" if count == 1 else "s", rendered)
        if unresolved:
            suffix += " · {} unresolved".format(unresolved)
        if report.state != DIAG_VALID:
            label = {
                DIAG_INVALID: "INVALID",
                DIAG_INCOMPLETE: "INCOMPLETE",
                DIAG_MODEL_UNBOUND: "MODEL-UNBOUND",
            }.get(report.state, str(report.state).upper())
            return "draft {} · {}{}".format(label, report.summary(), suffix)
        state = "draft topology ready" if self._editor_model.topology_dirty else "runtime topology mirrored"
        return state + suffix

    @property
    def layout_path(self):
        return str(self._layout_path)

    @property
    def graph_path(self):
        return str(self._graph_path)

    @property
    def draft_source_path(self):
        return str(self._draft_source_path)

    @property
    def graph_status(self):
        return str(self._graph_status)

    @property
    def graph_matches_runtime(self):
        return bool(self._graph_match and (self._legacy_equivalence or not self._legacy_mapping_path))

    @property
    def legacy_mapping_path(self):
        return str(self._legacy_mapping_path)

    @property
    def legacy_mapping_status(self):
        return str(self._legacy_status)

    @property
    def legacy_import_pending(self):
        return bool(self._legacy_preview_graph is not None and not self._graph.has_legacy_linear_import())

    def _set_layout_dirty(self, dirty):
        dirty = bool(dirty)
        if dirty != self._layout_dirty:
            self._layout_dirty = dirty
            self.layoutDirtyChanged.emit(dirty)

    def _resource(self):
        return resource_path(True)

    def _load_scene(self):
        if QtSvg is None or not hasattr(QtSvg, "QGraphicsSvgItem"):
            return
        self._scene.clear()
        self._semantic_items = {}
        self._ports = {}
        self._edges = []
        # Do not use QGraphicsItemGroup as the scene root.  ItemGroup has
        # compound-selection/event semantics even when child-event handling is
        # disabled, which proved provider-dependent on Ubuntu/PyQt.  A plain
        # invisible rect is only a transform parent (for right-hand mirroring)
        # and leaves hit-testing entirely to its children.
        self._root_item = QtWidgets.QGraphicsRectItem()
        self._root_item.setPen(QtGui.QPen(QtCore.Qt.NoPen))
        self._root_item.setBrush(QtGui.QBrush(QtCore.Qt.NoBrush))
        self._root_item.setAcceptedMouseButtons(QtCore.Qt.NoButton)
        self._root_item.setAcceptHoverEvents(False)
        self._scene.addItem(self._root_item)

        source_path = self._resource()
        self._source_path = source_path
        # Use the fully authored SVG for semantic element rendering.  D141
        # computes authored port positions directly from XML transform chains
        # and no longer depends on synthetic QtSvg-addressable anchors.
        # geometry lookup.  Individual QGraphicsSvgItems render their semantic
        # <use> instance directly; the background remains scaffold-only.
        source_bytes = layout_svg_bytes(source_path, {}, xray=True)
        scaffold_bytes = scene_scaffold_svg_bytes(source_path, xray=self._xray)
        if not source_bytes or not scaffold_bytes:
            return
        self._source_renderer = QtSvg.QSvgRenderer(QtCore.QByteArray(source_bytes), self)
        background_renderer = QtSvg.QSvgRenderer(QtCore.QByteArray(scaffold_bytes), self)
        self._background_renderer = background_renderer
        self._background_item = QtSvg.QGraphicsSvgItem()
        self._background_item.setSharedRenderer(background_renderer)
        self._background_item.setZValue(-100.0)
        self._background_item.setAcceptedMouseButtons(QtCore.Qt.NoButton)
        self._background_item.setAcceptHoverEvents(False)
        self._background_item.setParentItem(self._root_item)

        try:
            vb = background_renderer.viewBoxF()
        except Exception:
            vb = QtCore.QRectF(background_renderer.viewBox())
        self._scene.setSceneRect(vb)
        self._root_item.setRect(vb)
        if self._mirror:
            cx = vb.center().x()
            self._root_item.setTransform(QtGui.QTransform(-1.0, 0.0, 0.0, 1.0, 2.0 * cx, 0.0))

        catalog = svg_semantic_instance_port_catalog(source_bytes)
        for instance_id, info in sorted(catalog.items()):
            prototype_id = str(info.get("prototype", "") or "")
            if not prototype_id or not self._source_renderer.elementExists(prototype_id):
                continue
            editable = instance_id in LAYOUT_EDITABLE_IDS
            authored_affine = semantic_instance_affine(source_path, instance_id)
            item = _SemanticSvgItem(
                self, instance_id, prototype_id, self._source_renderer,
                authored_affine=authored_affine, editable=editable
            )
            item.setParentItem(self._root_item)
            if self._is_sensor_id(instance_id):
                item.setZValue(30.0)
            elif instance_id.startswith("fusion_"):
                item.setZValue(25.0)
            else:
                item.setZValue(20.0)
            item.set_layout_editable(self._layout_mode and self._layout_available)
            self._semantic_items[instance_id] = item

            # Static sensors/DoFs inherit their authored prototype ports.
            # Fusion nodes use the authored in/out handles only as *position
            # references*; D138 instantiates the actual persistent ports as
            # native child items after the runtime/editor interface is known.
            if instance_id.startswith("fusion_"):
                self._capture_fusion_anchor_positions(item, info)
            else:
                self._install_ports(item, info)

            transform = self._layout_overrides.get(instance_id, {})
            item._initialising = True
            try:
                item.setPos(float(transform.get("dx", 0.0)), float(transform.get("dy", 0.0)))
                item.setRotation(float(transform.get("rotation_deg", transform.get("rotation", 0.0))))
            finally:
                item._initialising = False

        self._sync_unplaced_sensor_items()
        self._apply_published_sensor_visibility()
        self._apply_fusion_visibility()
        self._rebuild_editor_model()
        self._fit_scene()

    def _source_semantic_port_geometry(self, instance_id, role):
        """Return authored port centre + direction point in source coordinates."""
        if self._source_renderer is None:
            return None
        source = getattr(self, "_source_path", None) or self._resource()
        spec = semantic_port_source_spec(source, str(instance_id), str(role))
        if not spec:
            return None
        primitive_id, affine = spec
        try:
            if not self._source_renderer.elementExists(str(primitive_id)):
                return None
            base_rect = self._source_renderer.boundsOnElement(str(primitive_id))
            base = base_rect.center()
            # Authored primitive direction is upward.  Transform a short unit
            # vector with the same affine so rotation becomes available to both
            # the glyph and noodle tangent.
            tip = QtCore.QPointF(base.x(), base.y() - 1.0)
            matrix = _qtransform_from_affine(affine)
            return matrix.map(base), matrix.map(tip)
        except Exception:
            return None

    def _source_semantic_port_point(self, instance_id, role):
        geometry = self._source_semantic_port_geometry(instance_id, role)
        return geometry[0] if geometry else None

    def _is_sensor_id(self, instance_id):
        instance_id = str(instance_id or "")
        if instance_id in self._published_sensor_ids or instance_id in self._unplaced_sensor_ids:
            return True
        return instance_id in SENSOR_TO_SVG_ID and bool(SENSOR_TO_SVG_ID.get(instance_id))

    def set_published_sensors(self, sensor_names):
        """Set the live glove sensor inventory used by the mapping scene.

        This changes visibility/availability only.  It never mutates the YAML
        graph merely because a signal appears or disappears.  Re-applying the
        same inventory is deliberately a no-op: callers use this setter while
        acquiring the shared dialog, and rebuilding an unchanged editor model
        would discard an in-memory DraftGraph weight/topology edit.
        """
        names = []
        for raw in sensor_names or []:
            name = str(raw or "")
            if name and name not in names:
                names.append(name)
        if names == self._published_sensor_ids:
            return
        self._published_sensor_ids = names
        self._sync_unplaced_sensor_items()
        self._apply_published_sensor_visibility()
        self._rebuild_editor_model()

    def _sync_unplaced_sensor_items(self):
        if self._root_item is None:
            return
        wanted = []
        for sensor_id in self._published_sensor_ids:
            authored = bool(SENSOR_TO_SVG_ID.get(sensor_id, ""))
            if not authored and sensor_id not in wanted:
                wanted.append(sensor_id)
        for sensor_id in list(self._unplaced_sensor_ids):
            if sensor_id in wanted:
                continue
            item = self._semantic_items.pop(sensor_id, None)
            if item is not None:
                self._clear_item_ports(item)
                if item.scene() is not None:
                    self._scene.removeItem(item)
            self._unplaced_sensor_ids.discard(sensor_id)
        if not wanted:
            return
        rect = self._scene.sceneRect()
        x = rect.right() - 18.0
        y0 = rect.top() + 22.0
        for index, sensor_id in enumerate(wanted):
            item = self._semantic_items.get(sensor_id)
            if item is None:
                item = _UnplacedSensorItem(self, sensor_id)
                item.setParentItem(self._root_item)
                item.setZValue(30.0)
                item.setPos(QtCore.QPointF(x, y0 + index * 22.0))
                port = _PortItem(self, sensor_id, "out", "out", DIR_OUTPUT, item,
                                 label=sensor_id, semantic="out")
                port.setPos(QtCore.QPointF(item._rect.right(), item._rect.center().y()))
                port.setVisible(self._ports_visible or self._graph_edit_mode)
                item.ports["out"] = port
                self._ports[(sensor_id, "out")] = port
                self._semantic_items[sensor_id] = item
                self._unplaced_sensor_ids.add(sensor_id)

    def _apply_published_sensor_visibility(self):
        if not self._published_sensor_ids:
            return
        visible = set(self._published_sensor_ids)
        for instance_id, item in self._semantic_items.items():
            if instance_id in self._unplaced_sensor_ids:
                item.setVisible(instance_id in visible)
            elif instance_id in SENSOR_TO_SVG_ID and SENSOR_TO_SVG_ID.get(instance_id):
                item.setVisible(instance_id in visible)

    @staticmethod
    def _static_port_direction(instance_id, role):
        if str(instance_id).startswith("vdof_"):
            return DIR_INPUT
        return DIR_OUTPUT

    def _install_ports(self, item, info):
        for role, visual_port_id in sorted((info.get("ports", {}) or {}).items()):
            geometry = self._source_semantic_port_geometry(item.instance_id, str(role))
            if geometry is None:
                continue
            root_point, root_tip = geometry
            try:
                local_point = item.mapFromItem(self._root_item, root_point)
                local_tip = item.mapFromItem(self._root_item, root_tip)
            except Exception:
                continue
            direction = self._static_port_direction(item.instance_id, role)
            dx = local_tip.x() - local_point.x()
            dy = local_tip.y() - local_point.y()
            orientation = math.degrees(math.atan2(dy, dx)) if abs(dx) + abs(dy) > 1.0e-12 else None
            port = _PortItem(
                self, item.instance_id, str(role), str(role), direction, item,
                label=str(role), semantic=str(role), orientation_deg=orientation,
            )
            port.setPos(local_point)
            port.setVisible(self._ports_visible or self._graph_edit_mode)
            item.ports[str(role)] = port
            self._ports[(item.instance_id, str(role))] = port

    def _capture_fusion_anchor_positions(self, item, info):
        anchors = {}
        for role, visual_port_id in (info.get("ports", {}) or {}).items():
            root_point = self._source_semantic_port_point(item.instance_id, str(role))
            if root_point is None:
                continue
            try:
                anchors[str(role)] = item.mapFromItem(self._root_item, root_point)
            except Exception:
                pass
        item._fusion_anchor_in = anchors.get("in")
        item._fusion_anchor_out = anchors.get("out")
        if self._fusion_anchor_offsets is None and item._fusion_anchor_in is not None and item._fusion_anchor_out is not None:
            center = item.boundingRect().center()
            self._fusion_anchor_offsets = (
                (item._fusion_anchor_in.x() - center.x(), item._fusion_anchor_in.y() - center.y()),
                (item._fusion_anchor_out.x() - center.x(), item._fusion_anchor_out.y() - center.y()),
            )

    @staticmethod
    def _fan_positions(anchor, count, spacing=8.0):
        if anchor is None:
            return []
        count = int(count)
        if count <= 0:
            return []
        centre = (count - 1) / 2.0
        return [QtCore.QPointF(anchor.x(), anchor.y() + (idx - centre) * spacing)
                for idx in range(count)]

    def _clear_item_ports(self, item):
        for port in list(getattr(item, "ports", {}).values()):
            self._ports.pop((item.instance_id, port.port_id), None)
            if port.scene() is not None:
                self._scene.removeItem(port)
        item.ports = {}

    def _install_fusion_ports(self, item, node):
        self._clear_item_ports(item)
        inputs = [p for p in node.ports.values() if p.direction == DIR_INPUT]
        outputs = [p for p in node.ports.values() if p.direction == DIR_OUTPUT]
        anchor_in = getattr(item, "_fusion_anchor_in", None)
        anchor_out = getattr(item, "_fusion_anchor_out", None)
        if anchor_in is None:
            r = item.boundingRect(); anchor_in = QtCore.QPointF(r.left(), r.center().y())
        if anchor_out is None:
            r = item.boundingRect(); anchor_out = QtCore.QPointF(r.right(), r.center().y())
        for port_spec, point in zip(inputs, self._fan_positions(anchor_in, len(inputs))):
            port = _PortItem(self, node.id, port_spec.id, port_spec.semantic or port_spec.id,
                             DIR_INPUT, item, label=port_spec.label, semantic=port_spec.semantic)
            port.setPos(point); port.setVisible(self._ports_visible or self._graph_edit_mode)
            item.ports[port_spec.id] = port
            self._ports[(node.id, port_spec.id)] = port
        for port_spec, point in zip(outputs, self._fan_positions(anchor_out, len(outputs))):
            port = _PortItem(self, node.id, port_spec.id, port_spec.semantic or port_spec.id,
                             DIR_OUTPUT, item, label=port_spec.label, semantic=port_spec.semantic)
            port.setPos(point); port.setVisible(self._ports_visible or self._graph_edit_mode)
            item.ports[port_spec.id] = port
            self._ports[(node.id, port_spec.id)] = port

    def _fusion_enabled(self, fusion_id):
        if fusion_id == "fusion_finger_abduction":
            return self._abduction_fusion_visible
        if fusion_id == "fusion_thumb_cmc":
            return self._thumb_fusion_visible
        return True

    def _apply_fusion_visibility(self):
        for fusion_id in ("fusion_finger_abduction", "fusion_thumb_cmc"):
            item = self._semantic_items.get(fusion_id)
            if item is not None:
                node = self._editor_model.nodes.get(fusion_id)
                present = bool(node is not None and node.role == ROLE_FUSION)
                # A deleted standard fusion may be re-created while the running
                # descriptor is still absent.  Keep it visible during topology
                # editing so the user can wire the new draft before activation.
                item.setVisible(bool(present and (self._graph_edit_mode or self._fusion_enabled(fusion_id))))

    @staticmethod
    def _known_fusion_interface(fusion_type):
        data = _FUSION_PORT_LIBRARY.get(str(fusion_type or ""))
        if not data:
            return (), ()
        n_in = _FUSION_INPUT_COUNTS[str(fusion_type)]
        return tuple(data[:n_in]), tuple(data[n_in:])

    @staticmethod
    def _fusion_output_endpoint(semantic, advertised=""):
        semantic = str(semantic or "").lower()
        advertised = str(advertised or "").lower()
        key = semantic or advertised
        finger_map = {
            "index_mcp_abd": ("vdof_index_MCP", "in_abd"),
            "middle_mcp_abd": ("vdof_middle_MCP", "in_abd"),
            "ring_mcp_abd": ("vdof_ring_MCP", "in_abd"),
            "little_mcp_abd": ("vdof_little_MCP", "in_abd"),
        }
        if key in finger_map:
            return finger_map[key]
        if key in ("cmc_flex", "thumb_cmc_flex"):
            return "vdof_thumb_CMC", "in_flex"
        if key in ("cmc_abd", "thumb_cmc_abd"):
            return "vdof_thumb_CMC", "in_abd"
        if key in ("cmc_rot", "thumb_cmc_rot"):
            return "vdof_thumb_CMC", "in_rot"
        return None, None

    @staticmethod
    def _safe_port_id(prefix, semantic, index):
        text = "".join(ch if ch.isalnum() or ch == "_" else "_" for ch in str(semantic or ""))
        return "{}_{}".format(prefix, text or str(index + 1))

    def _model_projection_recipients(self):
        """Return semantic DoF endpoints consumed by the current hand model.

        The projection remains model/profile state, not MappingGraph editor
        state.  Reading it from the active graph YAML lets the draft validator
        distinguish a semantically useful but currently undisplayable DoF from
        a structurally invalid connection.
        """
        if yaml is None or not self._graph_path or not os.path.isfile(self._graph_path):
            return []
        try:
            with open(self._graph_path, "r", encoding="utf-8") as handle:
                data = yaml.safe_load(handle) or {}
            outputs = ((data.get("model_projection", {}) or {}).get("outputs", {}) or {})
            result = []
            for spec in outputs.values():
                source = (spec or {}).get("from", {}) or {}
                node = str(source.get("node", "") or "")
                port = str(source.get("port", "") or "")
                if node and port:
                    endpoint = Endpoint(node, port)
                    if endpoint not in result:
                        result.append(endpoint)
            return result
        except Exception:
            return []

    def _yaml_direct_weights(self):
        """Return direct-edge coefficients keyed by semantic endpoints.

        The historical MappingGraph helper predates editable weights, so the
        editor reads this one scalar directly from the authoritative YAML while
        keeping all topology identity in the existing graph model.
        """
        result = {}
        if yaml is None or not self._graph_path or not os.path.isfile(self._graph_path):
            return result
        try:
            with open(self._graph_path, "r", encoding="utf-8") as handle:
                data = yaml.safe_load(handle) or {}
            nodes = data.get("nodes", {}) or {}
            for raw in data.get("edges", []) or []:
                src = (raw or {}).get("from", {}) or {}; dst = (raw or {}).get("to", {}) or {}
                source = str(src.get("node", "") or ""); target = str(dst.get("node", "") or "")
                target_port = str(dst.get("port", "") or "in")
                if (nodes.get(source, {}).get("role") == ROLE_SENSOR and nodes.get(target, {}).get("role") == ROLE_VDOF):
                    result[(source, target, target_port)] = float((raw or {}).get("weight", 1.0))
        except Exception:
            return {}
        return result

    def _rebuild_editor_model(self):
        """Mirror the current persistent graph into the editor model.

        Schema 3 is already the full persistent editor representation and must
        therefore round-trip directly.  Schema 1/2 retain the established
        compatibility reconstruction from runtime descriptors and legacy map.
        """
        if yaml is not None and self._graph_path and os.path.isfile(self._graph_path):
            with open(self._graph_path, "r", encoding="utf-8") as handle:
                persistent = yaml.safe_load(handle) or {}
            if int(persistent.get("schema_version", 0)) == 3:
                model = MappingGraphEditorModel.from_schema3(persistent)
                published = self._published_sensor_ids or [
                    sid for sid, svg_id in SENSOR_TO_SVG_ID.items() if svg_id
                ]
                model.set_published_sensors([SensorInventoryItem(name) for name in published])
                recipients = self._model_projection_recipients()
                model.set_model_recipients(recipients, required=recipients)
                model.mark_clean()
                self._editor_model = model
                self._editor_source_edge_count = len(persistent.get("edges", []) or [])
                self._editor_baseline_connection_count = len(model.connections)
                self._sync_editor_scene_from_model()
                return

        model = MappingGraphEditorModel()
        published = self._published_sensor_ids or [
            sid for sid, svg_id in SENSOR_TO_SVG_ID.items() if svg_id
        ]
        model.set_published_sensors([SensorInventoryItem(name) for name in published])

        for item_id in sorted(self._semantic_items):
            if item_id.startswith("vdof_"):
                model.ensure_vdof(item_id, item_id[5:])

        recipients = self._model_projection_recipients()
        model.set_model_recipients(recipients, required=recipients)

        # First establish typed fusion interfaces from runtime descriptors.
        for fusion_id, descriptor in sorted(self._fusion_descriptors.items()):
            if fusion_id not in self._semantic_items and not str(fusion_id).startswith("fusion_"):
                continue
            try:
                node = model.add_fusion_node(str(fusion_id), str(fusion_id))
            except GraphEditError:
                node = model.nodes[str(fusion_id)]
            fusion_type = str(descriptor.get("type", "") or "")
            inputs, outputs = self._known_fusion_interface(fusion_type)
            if inputs or outputs:
                model.set_fusion_implementation(fusion_id, fusion_type, active=True)
                for idx, (semantic, label) in enumerate(inputs):
                    model.add_port(fusion_id, DIR_INPUT, label=label, semantic=semantic,
                                   port_id=self._safe_port_id("in", semantic, idx))
                for idx, (semantic, label) in enumerate(outputs):
                    model.add_port(fusion_id, DIR_OUTPUT, label=label, semantic=semantic,
                                   port_id=self._safe_port_id("out", semantic, idx))
            else:
                # Unknown implementations are representable but deliberately
                # remain draft; no computational semantics are invented.
                for idx, advertised in enumerate(descriptor.get("inputs", []) or []):
                    model.add_port(fusion_id, DIR_INPUT, label=str(advertised),
                                   port_id="in_{}".format(idx + 1))
                for idx, advertised in enumerate(descriptor.get("outputs", []) or []):
                    model.add_port(fusion_id, DIR_OUTPUT, label=str(advertised),
                                   port_id="out_{}".format(idx + 1))

        # Seed fusion noodles from the descriptor endpoint lists.  Port order is
        # used only to associate the current runtime endpoints with the already
        # typed semantic interface; live evaluation itself never depends on it.
        for fusion_id, descriptor in sorted(self._fusion_descriptors.items()):
            node = model.nodes.get(str(fusion_id))
            if node is None or node.role != ROLE_FUSION:
                continue
            in_ports = [p for p in node.ports.values() if p.direction == DIR_INPUT]
            out_ports = [p for p in node.ports.values() if p.direction == DIR_OUTPUT]
            for idx, sensor_id in enumerate(descriptor.get("inputs", []) or []):
                if idx >= len(in_ports) or str(sensor_id) not in model.visible_sensor_ids():
                    continue
                try:
                    model.connect(str(sensor_id), fusion_id, second_port=in_ports[idx].id)
                except GraphEditError:
                    pass
            advertised_outputs = list(descriptor.get("outputs", []) or [])
            for idx, port in enumerate(out_ports):
                # Registered ports describe the possible implementation
                # interface.  Only outputs actually advertised by the running
                # descriptor are wired in the mirrored topology; extra ports
                # remain visibly unconnected rather than inventing a noodle.
                if idx >= len(advertised_outputs):
                    continue
                advertised = advertised_outputs[idx]
                vdof_id, vdof_port = self._fusion_output_endpoint(port.semantic, advertised)
                if vdof_id not in model.nodes:
                    continue
                try:
                    model.connect(fusion_id, vdof_id, first_port=port.id, second_port=vdof_port)
                except GraphEditError:
                    pass

        # Direct mappings still come from the authoritative YAML/legacy import.
        display_graph = self._legacy_preview_graph if self._legacy_preview_graph is not None else self._graph
        yaml_weights = self._yaml_direct_weights()
        for edge in getattr(display_graph, "edges", []) or []:
            if getattr(edge, "fusion_id", ""):
                continue
            source = str(getattr(edge, "source", "") or "")
            target = str(getattr(edge, "target", "") or "")
            if source not in model.visible_sensor_ids() or target not in model.nodes:
                continue
            target_port = str(getattr(edge, "target_port", "") or "in")
            try:
                model.connect(source, target, second_port=target_port,
                              weight=yaml_weights.get((source, target, target_port),
                                                      float(getattr(edge, "weight", 1.0) or 1.0)))
            except GraphEditError:
                pass

        model.mark_clean()
        self._editor_model = model
        self._editor_source_edge_count = self._active_schema3_edge_count()
        self._editor_baseline_connection_count = len(model.connections)
        self._sync_editor_scene_from_model()

    def _sync_editor_scene_from_model(self):
        # Remove dynamic draft glyphs no longer represented by the model.
        for fusion_id in list(self._dynamic_fusion_ids):
            if fusion_id not in self._editor_model.nodes:
                item = self._semantic_items.pop(fusion_id, None)
                if item is not None:
                    self._clear_item_ports(item)
                    if item.scene() is not None:
                        self._scene.removeItem(item)
                self._dynamic_fusion_ids.discard(fusion_id)

        # The two authored fusion glyphs are part of the SVG artwork, so they
        # cannot be removed from _semantic_items like dynamic draft glyphs.
        # When their logical node is deleted, remove their instantiated ports
        # and hide the glyph; a later Revert/Open can restore it cleanly.
        for fusion_id in ("fusion_finger_abduction", "fusion_thumb_cmc"):
            if fusion_id not in self._editor_model.nodes:
                item = self._semantic_items.get(fusion_id)
                if item is not None:
                    self._clear_item_ports(item)

        for fusion_id, node in self._editor_model.nodes.items():
            if node.role != ROLE_FUSION:
                continue
            item = self._semantic_items.get(fusion_id)
            if item is None:
                item = self._create_dynamic_fusion_item(fusion_id)
            if item is not None:
                self._install_fusion_ports(item, node)
        self._apply_fusion_visibility()
        self._rebuild_edges()
        self.topologyDirtyChanged.emit(bool(self._editor_model.topology_dirty))
        self.topologyStatusChanged.emit(self.topology_status)
        self.mappingMatrixChanged.emit()

    def _default_dynamic_fusion_position(self):
        """Place new draft fusion nodes in a predictable visible staging area.

        Prefer the same x-column used by unplaced sensors, but keep fusion
        blocks low near the wrist/bottom of the scene so they do not obscure
        the articulated hand.  The position is only a creation default; any
        stored schema-3 node layout remains authoritative afterwards.
        """
        rect = self._scene.sceneRect()
        bottom_scene = QtCore.QPointF(rect.right() - 24.0, rect.bottom() - 30.0)
        bottom_parent = self._root_item.mapFromScene(bottom_scene)
        x = bottom_parent.x()
        unplaced = [self._semantic_items.get(sensor_id)
                    for sensor_id in sorted(self._unplaced_sensor_ids)]
        unplaced = [item for item in unplaced if item is not None]
        if unplaced:
            x = unplaced[0].pos().x()
        # Stack additional ad-hoc fusion nodes upward so each remains visible.
        y = bottom_parent.y() - 24.0 * len(self._dynamic_fusion_ids)
        return QtCore.QPointF(x, y)

    def _create_dynamic_fusion_item(self, fusion_id):
        if self._source_renderer is None or self._root_item is None:
            return None
        item = _DynamicFusionSvgItem(
            self, fusion_id, self._source_renderer, anchor_offsets=self._fusion_anchor_offsets
        )
        item.setParentItem(self._root_item)
        item.setZValue(25.0)
        # Restore graph-local layout when a saved/opened schema-3 map provides
        # one; otherwise stage a newly created node beside the unplaced-sensor
        # column near the wrist instead of scene centre/off-frame.
        layout = self._editor_model.layout.get(str(fusion_id))
        item._initialising = True
        try:
            if layout is not None:
                item.setPos(QtCore.QPointF(float(layout.x), float(layout.y)))
                item.setRotation(float(layout.rotation))
            else:
                # _DynamicFusionSvgItem renders the authored SVG prototype in
                # its native element coordinates.  Those coordinates are not
                # centred around the QGraphicsItem origin, so placing the item
                # origin at the desired staging point can put the visible glyph
                # far outside the scene.  Stage by the *visible glyph centre*
                # instead.  Saved schema-3 layout coordinates remain untouched.
                staging_center = self._default_dynamic_fusion_position()
                item.setPos(staging_center - item.boundingRect().center())
        finally:
            item._initialising = False
        item.set_layout_editable(self._graph_edit_mode)
        self._semantic_items[fusion_id] = item
        self._dynamic_fusion_ids.add(fusion_id)
        return item

    def _editor_node_role(self, node_id):
        node = self._editor_model.nodes.get(str(node_id))
        if node is not None:
            return node.role
        if str(node_id) in self._editor_model.visible_sensor_ids():
            return ROLE_SENSOR
        return ""

    def _refresh_graph_comparison(self):
        try:
            self._graph_match, fusion_status = self._graph.runtime_match(self._runtime_graph)
        except Exception as exc:
            self._graph_match = False
            fusion_status = "fusion comparison failed: {}".format(exc)
        if self._legacy_mapping_path:
            linear_status = self._legacy_status
            self._graph_status = fusion_status + " · " + linear_status
        else:
            self._graph_status = fusion_status

    def set_fusion_descriptors(self, descriptors):
        incoming = dict(descriptors or {})
        if incoming == self._fusion_descriptors:
            return
        self._fusion_descriptors = incoming
        try:
            self._runtime_graph = MappingGraph.from_fusion_descriptors(self._fusion_descriptors)
        except Exception as exc:
            self._runtime_graph = MappingGraph()
            self._graph_match = False
            self._graph_status = "runtime graph invalid: {}".format(exc)
            self._rebuild_editor_model()
            return
        if self._legacy_mapping_path:
            # Refresh comparison without rebuilding twice; the editor mirror is
            # reconstructed once from the final graph/descriptor state below.
            self.set_legacy_mapping_path(self._legacy_mapping_path, self._legacy_mapping_transposed)
        else:
            self._refresh_graph_comparison()
            self._rebuild_editor_model()

    def set_legacy_mapping_path(self, path, transposed=False):
        candidate = os.path.abspath(os.path.expanduser(str(path))) if path else ""
        candidate_transposed = bool(transposed)
        if (candidate == self._legacy_mapping_path and
                candidate_transposed == self._legacy_mapping_transposed):
            return
        self._legacy_mapping_path = candidate
        self._legacy_mapping_transposed = candidate_transposed
        self._legacy_map = None
        self._legacy_preview_graph = None
        self._legacy_equivalence = False
        if not self._legacy_mapping_path:
            self._legacy_status = "legacy map unavailable"
            self._refresh_graph_comparison(); self._rebuild_editor_model(); return
        try:
            legacy = parse_legacy_linear_map(self._legacy_mapping_path, transposed=self._legacy_mapping_transposed)
            preview = import_legacy_linear_map(self._graph, legacy)
            equivalent, status = compare_legacy_linear_equivalence(preview, legacy)
            self._legacy_map = legacy
            self._legacy_preview_graph = preview if equivalent else None
            self._legacy_equivalence = bool(equivalent)
            if self._graph.has_legacy_linear_import():
                current_eq, current_status = compare_legacy_linear_equivalence(self._graph, legacy)
                self._legacy_equivalence = bool(current_eq)
                self._legacy_status = current_status + (" · graph migrated" if current_eq else "")
            else:
                self._legacy_status = status + (" · import pending" if equivalent else "")
        except Exception as exc:
            self._legacy_status = "legacy map check failed: {}".format(exc)
        self._refresh_graph_comparison()
        self._rebuild_editor_model()

    def commit_legacy_import(self):
        if self._legacy_preview_graph is None or not self._legacy_equivalence:
            raise ValueError("no equivalence-gated legacy map preview is available")
        save_graph_profile(self._legacy_preview_graph, self._graph_path, backup=True)
        self._graph = load_graph_profile(self._graph_path)
        self._legacy_preview_graph = None
        if self._legacy_map is not None:
            equivalent, status = compare_legacy_linear_equivalence(self._graph, self._legacy_map)
            self._legacy_equivalence = bool(equivalent)
            self._legacy_status = status + (" · graph migrated" if equivalent else "")
        self._refresh_graph_comparison(); self._rebuild_editor_model()
        return self._graph_path

    def set_graph_path(self, path, reload=True):
        candidate = os.path.abspath(os.path.expanduser(str(path or default_graph_path())))
        graph = load_graph_profile(candidate) if reload else self._graph
        if reload:
            self._graph = graph
        self._graph_path = candidate
        if self._legacy_mapping_path:
            self.set_legacy_mapping_path(self._legacy_mapping_path, self._legacy_mapping_transposed)
        else:
            self._refresh_graph_comparison()
            self._rebuild_editor_model()

    def reload_graph(self):
        self.set_graph_path(self._graph_path, reload=True)

    def _resolve_connection_port(self, endpoint, expected_direction):
        """Resolve one logical endpoint to a visible scene port.

        Schema-2/legacy direct edges may still use the generic port name
        ``in`` while the SVG exposes a more precise ``in_flex`` role.  D139
        keeps this as a *visual-only* compatibility rule; the MappingGraph is
        not mutated.  Fusion persistent ports always require their exact IDs.
        """
        node_id = str(endpoint.node)
        port_id = str(endpoint.port)
        exact = self._ports.get((node_id, port_id))
        if exact is not None:
            return exact

        # Persistent fusion interfaces are semantically strict.  If an exact
        # fusion port cannot be found, report it as unresolved rather than
        # silently drawing to another port.
        if self._editor_node_role(node_id) == ROLE_FUSION:
            return None

        item = self._semantic_items.get(node_id)
        if item is None:
            return None
        ports = list(getattr(item, "ports", {}).values())
        candidates = [p for p in ports if p.direction == expected_direction]
        if len(candidates) == 1:
            return candidates[0]

        # The historical direct mapping has no explicit port role.  For a
        # multi-DoF anatomical node, its direct flexion mapping belongs to the
        # flexion input; abduction/rotation are expressed explicitly elsewhere.
        if expected_direction == DIR_INPUT and port_id in ("", "in"):
            preferred = getattr(item, "ports", {}).get("in_flex")
            if preferred is not None:
                return preferred
        if expected_direction == DIR_OUTPUT and port_id in ("", "out"):
            preferred = getattr(item, "ports", {}).get("out")
            if preferred is not None:
                return preferred
        return None

    def _diagnostic_port_for_endpoint(self, endpoint):
        endpoint = Endpoint(str(endpoint.node), str(endpoint.port))
        port = self._ports.get((endpoint.node, endpoint.port))
        if port is not None:
            return port
        role = self._editor_node_role(endpoint.node)
        if role == ROLE_SENSOR:
            return self._resolve_connection_port(endpoint, DIR_OUTPUT)
        if role == ROLE_VDOF:
            return self._resolve_connection_port(endpoint, DIR_INPUT)
        return None

    def _apply_validation_diagnostics(self):
        """Paint one validator result consistently onto noodles and ports."""
        report = self._editor_model.validation_report
        for port in self._ports.values():
            port.set_diagnostic()
        edge_by_id = dict((edge.connection_id, edge) for edge in self._edges
                          if getattr(edge, "connection_id", ""))
        for edge in self._edges:
            edge.set_diagnostic()

        for diag in report.diagnostics:
            for connection_id in diag.connection_ids:
                edge = edge_by_id.get(str(connection_id))
                if edge is not None:
                    edge.set_diagnostic(diag.state, diag.code, diag.message)
            for endpoint in diag.endpoints:
                port = self._diagnostic_port_for_endpoint(endpoint)
                if port is not None:
                    # If several diagnostics touch one port, keep the most
                    # severe state.  The model's dominant lookup already uses
                    # INVALID > INCOMPLETE > MODEL_UNBOUND.
                    dominant = report.dominant_for_endpoint(endpoint.node, endpoint.port)
                    if dominant is not None:
                        port.set_diagnostic(dominant.state, dominant.code, dominant.message)
        return report

    def _flash_invalid_ports(self, ports, message=""):
        flashed = False
        for port in ports or []:
            if isinstance(port, _PortItem):
                port.flash_invalid(message)
                flashed = True
        return flashed

    def _rebuild_edges(self):
        for edge_item in self._edges:
            if edge_item.scene() is not None:
                self._scene.removeItem(edge_item)
        self._edges = []
        self._rendered_edge_count = 0
        self._unresolved_edge_count = 0
        if self._root_item is None:
            return
        for connection in self._editor_model.connections.values():
            if ((self._editor_node_role(connection.source.node) == ROLE_FUSION and
                 not self._fusion_enabled(connection.source.node)) or
                (self._editor_node_role(connection.target.node) == ROLE_FUSION and
                 not self._fusion_enabled(connection.target.node))):
                # Hidden fusion overlays intentionally hide their attached
                # noodles; they are not counted as unresolved geometry.
                continue
            source = self._resolve_connection_port(connection.source, DIR_OUTPUT)
            target = self._resolve_connection_port(connection.target, DIR_INPUT)
            if source is None or target is None:
                self._unresolved_edge_count += 1
                continue
            source_role = self._editor_node_role(connection.source.node)
            target_role = self._editor_node_role(connection.target.node)
            noodle = _NoodleItem(source, target, self._root_item,
                                 connection_id=connection.id, owner_view=self,
                                 weight=connection.weight,
                                 weight_editable=(source_role == ROLE_SENSOR and target_role == ROLE_VDOF))
            noodle.set_edit_mode(self._graph_edit_mode)
            noodle.set_show_weight(self._weights_visible)
            self._edges.append(noodle)
        self._rendered_edge_count = len(self._edges)
        self._apply_validation_diagnostics()
        # Rebuilds replace QGraphics items.  Re-select by semantic direct-edge
        # identity so table/QGraphics activation survives a weight edit.
        if self._active_mapping_edge_key is not None:
            self.activate_direct_mapping_edge(*self._active_mapping_edge_key)
        elif self._active_connection_id:
            self.activate_connection(self._active_connection_id)

    def _mapping_edge_payload(self, noodle):
        if noodle is None:
            return None
        key = noodle.mapping_edge_key() if hasattr(noodle, "mapping_edge_key") else None
        if key is None:
            return None
        return {
            "connection_id": str(noodle.connection_id),
            "source": key[0],
            "target_node": key[1],
            "target_port": key[2],
            "weight": float(noodle.weight),
        }

    def activate_connection(self, connection_id):
        """Select exactly one graph edge and mirror direct-edge identity to the table.

        Weight badges are child QGraphicsItems and therefore do not receive Qt's
        automatic single-selection behaviour.  Keeping exclusivity here prevents
        several noodles from remaining visually/semantically active after badge
        clicks and gives the table/QGraphics views one active edge identity.
        """
        connection_id = str(connection_id or "")
        selected = None
        self._connection_selection_guard = True
        try:
            for edge in self._edges:
                should_select = bool(connection_id and edge.connection_id == connection_id)
                if edge.isSelected() != should_select:
                    edge.setSelected(should_select)
                if should_select:
                    selected = edge
        finally:
            self._connection_selection_guard = False
        self._active_connection_id = selected.connection_id if selected is not None else ""
        payload = self._mapping_edge_payload(selected)
        self._active_mapping_edge_key = (
            payload["source"], payload["target_node"], payload["target_port"]
        ) if payload is not None else None
        self.elementActivated.emit(selected._description() if selected is not None else None)
        self.mappingEdgeActivated.emit(payload)
        return selected is not None

    def activate_direct_mapping_edge(self, source, target_node, target_port):
        key = (str(source), str(target_node), str(target_port))
        for edge in self._edges:
            if edge.mapping_edge_key() == key:
                return self.activate_connection(edge.connection_id)
        self.activate_connection("")
        return False

    def _update_noodles(self):
        for edge in self._edges:
            edge.update_path()

    def set_abduction_fusion_visible(self, visible):
        self._abduction_fusion_visible = bool(visible)
        self._apply_fusion_visibility(); self._rebuild_edges()
        self.topologyStatusChanged.emit(self.topology_status)

    def set_thumb_fusion_visible(self, visible):
        self._thumb_fusion_visible = bool(visible)
        self._apply_fusion_visibility(); self._rebuild_edges()
        self.topologyStatusChanged.emit(self.topology_status)

    def set_ports_visible(self, visible):
        self._ports_visible = bool(visible)
        for port in self._ports.values():
            port.setVisible(self._ports_visible or self._graph_edit_mode)

    def set_weights_visible(self, visible):
        self._weights_visible = bool(visible)
        for edge in self._edges:
            if hasattr(edge, "set_show_weight"):
                edge.set_show_weight(self._weights_visible)

    def set_graph_edit_available(self, available):
        self._graph_edit_available = bool(available)
        if not self._graph_edit_available:
            self.set_graph_edit_mode(False)

    def set_graph_edit_mode(self, enabled):
        enabled = bool(enabled) and self._graph_edit_available
        if enabled == self._graph_edit_mode:
            return
        self._graph_edit_mode = enabled
        if enabled and self._layout_mode:
            self.set_layout_mode(False)
        for item in self._semantic_items.values():
            if isinstance(item, _DynamicFusionSvgItem):
                item.set_layout_editable(enabled)
        for port in self._ports.values():
            port.setVisible(self._ports_visible or enabled)
        for edge in self._edges:
            edge.set_edit_mode(enabled)
        if not enabled:
            self._cancel_noodle_drag()
        self.topologyStatusChanged.emit(self.topology_status)

    def revert_topology_draft(self):
        self._cancel_noodle_drag()
        # Revert means return to the active MappingGraph, including after an
        # older map has been opened as a non-authoritative editor draft.
        self._draft_source_path = ""
        self._draft_source_data = None
        self._rebuild_editor_model()

    def _attempt_editor_edit(self, action, callback, flash_ports=()):
        """Run one atomic DraftGraph edit and mirror only accepted candidates."""
        result = self._editor_model.attempt_edit(callback)
        if not result.accepted:
            message = result.error or result.report.summary()
            self._flash_invalid_ports(flash_ports, message)
            self.topologyStatusChanged.emit("{} refused · {}".format(action, message))
            return result
        self._sync_editor_scene_from_model()
        return result

    def mapping_targets(self):
        """Semantic DoF axes available as matrix columns in canonical scene order."""
        recipients = self._editor_model.model_recipients
        required = self._editor_model.required_recipients
        result = []
        for node_id, item in self._semantic_items.items():
            if self._editor_node_role(node_id) != ROLE_VDOF:
                continue
            for port_id, port in getattr(item, "ports", {}).items():
                if getattr(port, "direction", "") != DIR_INPUT:
                    continue
                ep = Endpoint(str(node_id), str(port_id))
                axis = str(port_id).replace("in_", "")
                base = str(node_id).replace("vdof_", "").replace("_", " ")
                result.append({
                    "node": str(node_id), "port": str(port_id),
                    "label": "{} {}".format(base, axis),
                    "model_bound": (not recipients or ep in recipients),
                    "required": ep in required,
                })
        return result

    def mapping_matrix_snapshot(self):
        direct = {}
        fusion = {}
        for edge in self._editor_model.connections.values():
            source_role = self._editor_node_role(edge.source.node)
            target_role = self._editor_node_role(edge.target.node)
            key = (str(edge.source.node), str(edge.target.node), str(edge.target.port))
            if source_role == ROLE_SENSOR and target_role == ROLE_VDOF:
                direct[key] = {"id": edge.id, "weight": float(edge.weight)}
            elif source_role == ROLE_FUSION and target_role == ROLE_VDOF:
                node = self._editor_model.nodes.get(edge.source.node)
                semantic = ""
                if node is not None and edge.source.port in node.ports:
                    semantic = str(node.ports[edge.source.port].semantic or node.ports[edge.source.port].label or "")
                entry = {"id": edge.id, "fusion_id": str(edge.source.node), "port": str(edge.source.port)}
                semantic_key = semantic.lower()
                fusion[(semantic_key, str(edge.target.node), str(edge.target.port))] = entry
                if semantic_key.startswith("cmc_"):
                    fusion[("thumb_" + semantic_key, str(edge.target.node), str(edge.target.port))] = entry
        report = self._editor_model.validation_report
        targets = self.mapping_targets()
        for target in targets:
            diag = report.dominant_for_endpoint(target["node"], target["port"])
            if diag is not None:
                target["diagnostic_state"] = diag.state
                target["diagnostic_code"] = diag.code
                target["diagnostic_message"] = diag.message
            else:
                target["diagnostic_state"] = DIAG_VALID
                target["diagnostic_code"] = ""
                target["diagnostic_message"] = ""
        for key, entry in direct.items():
            diag = report.dominant_for_connection(entry["id"])
            entry["diagnostic_state"] = diag.state if diag is not None else DIAG_VALID
            entry["diagnostic_message"] = diag.message if diag is not None else ""
        return {
            "targets": targets, "direct": direct, "fusion": fusion,
            "dirty": bool(self._editor_model.topology_dirty or self._draft_source_path),
            "state": report.state, "summary": report.summary(),
            "semantic_commit_ready": report.semantic_commit_ready,
            "current_model_ready": report.current_model_ready,
        }

    def set_direct_mapping_weight(self, sensor_id, vdof_id, port_id, weight):
        if not self._graph_edit_available:
            raise GraphEditError("graph editing is not available")
        result = self._attempt_editor_edit(
            "mapping weight",
            lambda model: model.set_direct_weight(str(sensor_id), str(vdof_id), str(port_id), weight))
        if not result.accepted:
            raise GraphEditError(result.error or result.report.summary())
        return result

    def edit_connection_weight(self, connection_id):
        edge = self._editor_model.connections.get(str(connection_id))
        if edge is None:
            return
        if not (self._editor_node_role(edge.source.node) == ROLE_SENSOR and
                self._editor_node_role(edge.target.node) == ROLE_VDOF):
            return
        dialog = QtWidgets.QInputDialog(self)
        dialog.setWindowTitle("Direct mapping weight")
        dialog.setLabelText("{} → {}.{}".format(edge.source.node, edge.target.node, edge.target.port))
        dialog.setInputMode(QtWidgets.QInputDialog.DoubleInput)
        dialog.setDoubleRange(-1000.0, 1000.0)
        dialog.setDoubleDecimals(2)
        dialog.setDoubleStep(0.1)
        dialog.setDoubleValue(float(edge.weight))
        if dialog.exec_() == QtWidgets.QDialog.Accepted:
            self.set_direct_mapping_weight(edge.source.node, edge.target.node, edge.target.port, dialog.doubleValue())

    @staticmethod
    def _plain_yaml_value(value):
        """Convert OrderedDict/dataclass persistence output to safe_dump data."""
        if isinstance(value, dict):
            return {str(k): HandGraphSceneView._plain_yaml_value(v) for k, v in value.items()}
        if isinstance(value, (list, tuple)):
            return [HandGraphSceneView._plain_yaml_value(v) for v in value]
        return value

    def _read_graph_yaml(self, path):
        if yaml is None:
            raise GraphEditError("PyYAML is unavailable")
        candidate = os.path.abspath(os.path.expanduser(str(path or "")))
        if not candidate or not os.path.isfile(candidate):
            raise GraphEditError("MappingGraph YAML is unavailable: {}".format(candidate or path))
        with open(candidate, "r", encoding="utf-8") as handle:
            data = yaml.safe_load(handle) or {}
        if not isinstance(data, dict):
            raise GraphEditError("MappingGraph YAML does not contain a mapping")
        MappingGraph.from_dict(data)
        return self._plain_yaml_value(data)

    def _editor_source_data(self):
        if self._draft_source_data is not None:
            return copy.deepcopy(self._draft_source_data)
        return self._read_graph_yaml(self._graph_path)

    def _active_schema3_edge_count(self):
        try:
            data = self._editor_source_data()
            if int(data.get("schema_version", 0)) != 3:
                return None
            return len(data.get("edges", []) or [])
        except Exception:
            return None

    def _schema3_ghost_payload(self, source_data):
        return self._plain_yaml_value(schema3_ghost_payload(
            self._editor_model, source_data, self._fusion_descriptors))

    def draft_graph_payload(self):
        """Build a non-destructive schema-3 ghost from the current editor source."""
        return self._schema3_ghost_payload(self._editor_source_data())

    def load_draft_graph(self, path):
        """Open a schema-2/3 MappingGraph as editor state without activating it."""
        candidate = os.path.abspath(os.path.expanduser(str(path)))
        data = self._read_graph_yaml(candidate)
        schema = int(data.get("schema_version", 0))

        if schema == 3:
            model = MappingGraphEditorModel.from_schema3(data)
            published = self._published_sensor_ids or [
                sid for sid, svg_id in SENSOR_TO_SVG_ID.items() if svg_id
            ]
            model.set_published_sensors([SensorInventoryItem(name) for name in published])
            # MODEL-UNBOUND is a statement about the *currently running hand
            # model*, not about what the opened file claims it can project.
            # Preserve the opened model_projection in _draft_source_data for a
            # possible activation, but validate its semantic graph against the
            # current active model recipients.
            recipients = self._model_projection_recipients()
            model.set_model_recipients(recipients, required=recipients)
            model.mark_clean()
            source_edge_count = len(data.get("edges", []) or [])
            baseline_count = len(model.connections)
        else:
            # Schema-2 uses the established migration mirror.  Build it against
            # the candidate without changing the persistent/runtime authority.
            old_path, old_graph = self._graph_path, self._graph
            old_draft_path, old_draft_data = self._draft_source_path, self._draft_source_data
            old_model = self._editor_model
            old_source_count = self._editor_source_edge_count
            old_baseline_count = self._editor_baseline_connection_count
            try:
                self._draft_source_path = ""
                self._draft_source_data = None
                self._graph_path = candidate
                self._graph = MappingGraph.from_dict(data)
                self._rebuild_editor_model()
                model = self._editor_model
                source_edge_count = self._editor_source_edge_count
                baseline_count = self._editor_baseline_connection_count
            except Exception:
                self._editor_model = old_model
                self._editor_source_edge_count = old_source_count
                self._editor_baseline_connection_count = old_baseline_count
                self._sync_editor_scene_from_model()
                raise
            finally:
                self._graph_path, self._graph = old_path, old_graph
                self._draft_source_path, self._draft_source_data = old_draft_path, old_draft_data

        # Commit the opened file to editor state only after it has parsed and
        # produced a complete candidate model.  Active authority is untouched.
        self._draft_source_path = candidate
        self._draft_source_data = copy.deepcopy(data)
        self._editor_model = model
        self._editor_source_edge_count = source_edge_count
        self._editor_baseline_connection_count = baseline_count
        self._sync_editor_scene_from_model()
        return candidate

    def activate_draft_graph(self):
        """Atomically promote the validated semantic draft to active authority."""
        report = self._editor_model.validate()
        if not report.semantic_commit_ready:
            raise GraphEditError("activation refused: {}".format(report.summary()))
        payload = self.draft_graph_payload()
        saved, backup = save_graph_payload(payload, self._graph_path, backup=True)
        self._graph = load_graph_profile(saved)
        self._draft_source_path = ""
        self._draft_source_data = None
        self._rebuild_editor_model()
        return saved, backup

    def runtime_preview_payload(self):
        """Return a current-hand executable copy of the full semantic draft."""
        return current_model_preview_payload(self.draft_graph_payload())

    def save_draft_graph(self, path):
        # Never persist from a partial editor mirror.  User edits may change the
        # connection count afterwards; this check concerns only the clean source
        # snapshot from which the current DraftGraph was created.
        if (self._editor_source_edge_count is not None and
                self._editor_baseline_connection_count is not None and
                self._editor_source_edge_count != self._editor_baseline_connection_count):
            raise GraphEditError(
                "draft save refused: editor mirror is incomplete (%d of %d active graph edges)" %
                (self._editor_baseline_connection_count, self._editor_source_edge_count))
        payload = self.draft_graph_payload()
        candidate = os.path.abspath(os.path.expanduser(str(path)))
        active = os.path.abspath(os.path.expanduser(str(self._graph_path))) if self._graph_path else ""
        if active and candidate == active:
            raise GraphEditError(
                "draft save refused: choose a separate ghost/draft filename; "
                "persistent activation is intentionally separate from draft persistence")
        parent = os.path.dirname(candidate)
        if parent:
            os.makedirs(parent, exist_ok=True)
        with open(candidate, "w", encoding="utf-8") as handle:
            yaml.safe_dump(payload, handle, default_flow_style=False, sort_keys=False)
        return candidate

    def fusion_creation_options(self):
        """Return the registered fusion presets that can be inserted safely."""
        return [dict(entry) for entry in _FUSION_CREATE_LIBRARY]

    def add_registered_fusion_node(self, fusion_type):
        """Insert one typed fusion block without inventing any connections.

        Registered C++ kernels define the executable mathematics.  This GUI
        helper merely creates a DraftGraph node with the matching typed ports.
        When the conventional authored node ID is free it is reused so the
        standard SVG placement returns after a node was deleted.
        """
        if not self._graph_edit_mode:
            raise GraphEditError("topology edit mode is not active")
        fusion_type = str(fusion_type or "")
        spec = next((entry for entry in _FUSION_CREATE_LIBRARY
                     if entry["type"] == fusion_type), None)
        inputs, outputs = self._known_fusion_interface(fusion_type)
        if spec is None or not (inputs or outputs):
            raise GraphEditError("unknown registered fusion type: {}".format(fusion_type))

        def _create(model):
            preferred = str(spec.get("preferred_id", "") or "")
            node_id = preferred if preferred and preferred not in model.nodes else ""
            node = model.add_fusion_node(node_id=node_id, label=spec.get("node_label", "Fusion"))
            model.set_fusion_implementation(node.id, fusion_type, active=True)
            for idx, (semantic, label) in enumerate(inputs):
                model.add_port(
                    node.id, DIR_INPUT, label=label, semantic=semantic,
                    port_id=self._safe_port_id("in", semantic, idx))
            for idx, (semantic, label) in enumerate(outputs):
                model.add_port(
                    node.id, DIR_OUTPUT, label=label, semantic=semantic,
                    port_id=self._safe_port_id("out", semantic, idx))
            return node

        result = self._attempt_editor_edit("add registered fusion", _create)
        if not result.accepted:
            raise GraphEditError(result.error or "fusion node rejected")
        node = result.value
        item = self._semantic_items.get(node.id)
        if item is not None:
            item.setSelected(True)
        self.fusionNodeChanged.emit(node.id)
        self.topologyStatusChanged.emit(
            "fusion inserted · {} · connect ports, then Validate".format(fusion_type))
        return node.id

    def add_draft_fusion_node(self):
        if not self._graph_edit_mode:
            raise GraphEditError("topology edit mode is not active")
        result = self._attempt_editor_edit(
            "add fusion", lambda model: model.add_fusion_node(label="Draft fusion"))
        if not result.accepted:
            raise GraphEditError(result.error or "fusion node rejected")
        node = result.value
        item = self._semantic_items.get(node.id)
        if item is not None:
            item.setSelected(True)
        self.fusionNodeChanged.emit(node.id)
        return node.id

    def remove_fusion_node(self, fusion_id, disconnect=False):
        fusion_id = str(fusion_id)
        result = self._attempt_editor_edit(
            "remove fusion",
            lambda model: model.remove_fusion_node(fusion_id, disconnect=bool(disconnect)))
        if not result.accepted:
            raise GraphEditError(result.error or result.report.summary())
        return True

    def request_remove_fusion_node(self, fusion_id):
        """Remove one fusion node as a reversible DraftGraph edit.

        Registered/active nodes and connected nodes require an explicit user
        confirmation because removal also disconnects all attached noodles.
        The persistent active map is untouched until Validate -> Activate.
        """
        fusion_id = str(fusion_id)
        node = self._editor_model.nodes.get(fusion_id)
        if node is None or node.role != ROLE_FUSION:
            return False
        attached = [c for c in self._editor_model.connections.values()
                    if c.source.node == fusion_id or c.target.node == fusion_id]
        needs_confirmation = bool(attached or node.status != "draft")
        if needs_confirmation:
            details = [
                "Remove fusion node '{}' from the current draft?".format(fusion_id),
                "",
            ]
            if attached:
                details.append("This also disconnects {} attached mapping edge{}.".format(
                    len(attached), "" if len(attached) == 1 else "s"))
            if node.status != "draft":
                details.append("The node currently has an active registered implementation.")
            details.extend([
                "",
                "The active posture_mapping.yaml is not changed until Validate -> Activate.",
                "Revert draft or Open map... can restore the node before activation.",
            ])
            answer = QtWidgets.QMessageBox.question(
                self, "Remove fusion node", "\n".join(details),
                QtWidgets.QMessageBox.Yes | QtWidgets.QMessageBox.Cancel,
                QtWidgets.QMessageBox.Cancel)
            if answer != QtWidgets.QMessageBox.Yes:
                return False
        try:
            self.remove_fusion_node(fusion_id, disconnect=True)
        except GraphEditError as exc:
            self.topologyStatusChanged.emit("remove rejected · {}".format(exc))
            return False
        self.topologyStatusChanged.emit("fusion removed from draft · {}".format(fusion_id))
        return True

    def fusion_node_snapshot(self, fusion_id):
        node = self._editor_model.nodes.get(str(fusion_id))
        if node is None or node.role != ROLE_FUSION:
            return None
        ports = []
        for port in node.ports.values():
            ports.append({
                "id": port.id,
                "direction": port.direction,
                "label": port.label,
                "semantic": port.semantic,
                "signal_kind": port.signal_kind,
                "unit": port.unit,
                "connected": self._editor_model.port_connected(node.id, port.id),
            })
        descriptor = dict(self._fusion_descriptors.get(str(fusion_id), {}) or {})
        return {
            "id": node.id,
            "label": node.label,
            "status": node.status,
            "implementation": node.implementation,
            "ports": ports,
            "descriptor": descriptor,
        }

    def rename_fusion_port(self, fusion_id, port_id, label):
        self._editor_model.rename_port(str(fusion_id), str(port_id), str(label))
        self._sync_editor_scene_from_model()

    def delete_fusion_port(self, fusion_id, port_id):
        fusion_id, port_id = str(fusion_id), str(port_id)
        port_item = self._ports.get((fusion_id, port_id))
        result = self._attempt_editor_edit(
            "delete port", lambda model: model.delete_port(fusion_id, port_id),
            flash_ports=[port_item] if port_item is not None else [])
        if not result.accepted:
            raise GraphEditError(result.error or result.report.summary())

    def _cancel_noodle_drag(self):
        if self._draft_noodle is not None and self._draft_noodle.scene() is not None:
            self._scene.removeItem(self._draft_noodle)
        self._draft_noodle = None
        self._drag_source_port = None

    def _begin_noodle_drag(self, port, scene_pos):
        self._cancel_noodle_drag()
        self._drag_source_port = port
        self._draft_noodle = _DraftNoodleItem(port, self._root_item)
        self._draft_noodle.update_to(scene_pos)

    def _update_noodle_drag(self, scene_pos):
        if self._draft_noodle is not None:
            self._draft_noodle.update_to(scene_pos)

    def _drop_target_at(self, scene_pos):
        # Prefer an explicit port.  Fusion body drops are considered only when
        # no child port is under the pointer.
        for candidate in self._scene.items(scene_pos):
            if isinstance(candidate, _PortItem):
                return candidate, None
        for candidate in self._scene.items(scene_pos):
            if isinstance(candidate, (_SemanticSvgItem, _DynamicFusionSvgItem)):
                node_id = str(getattr(candidate, "instance_id", ""))
                if self._editor_node_role(node_id) == ROLE_FUSION:
                    return None, node_id
        return None, None

    def _finish_noodle_drag(self, scene_pos):
        source = self._drag_source_port
        target_port, target_fusion = self._drop_target_at(scene_pos)
        self._cancel_noodle_drag()
        if source is None:
            return
        if target_port is not None:
            result = self._attempt_editor_edit(
                "connection",
                lambda model: model.connect(
                    source.node_id, target_port.node_id,
                    first_port=source.port_id, second_port=target_port.port_id),
                flash_ports=[source, target_port])
            return
        if not target_fusion:
            return
        node = self._editor_model.nodes.get(target_fusion)
        if node is None or node.role != ROLE_FUSION:
            return
        if node.status != "draft":
            source.flash_invalid("active fusion nodes require an explicit semantic port")
            self.topologyStatusChanged.emit(
                "connection refused · active fusion nodes require an explicit semantic port")
            return
        self._attempt_editor_edit(
            "connection",
            lambda model: model.connect(
                source.node_id, target_fusion, first_port=source.port_id, second_port=""),
            flash_ports=[source])

    def _show_port_context_menu(self, port, screen_pos):
        menu = QtWidgets.QMenu(self)
        inspect_action = menu.addAction("Open fusion interface…")
        delete_action = menu.addAction("Delete unconnected port")
        node = self._editor_model.nodes.get(port.node_id)
        delete_action.setEnabled(bool(node and node.status == "draft" and
                                      not self._editor_model.port_connected(port.node_id, port.port_id)))
        chosen = menu.exec_(screen_pos)
        if chosen == inspect_action:
            self.fusionNodeChanged.emit(port.node_id)
        elif chosen == delete_action:
            try:
                self.delete_fusion_port(port.node_id, port.port_id)
            except GraphEditError as exc:
                self.topologyStatusChanged.emit("delete rejected · {}".format(exc))

    def _show_fusion_context_menu(self, fusion_id, screen_pos):
        menu = QtWidgets.QMenu(self)
        inspect_action = menu.addAction("Open fusion interface…")
        remove_action = menu.addAction("Remove fusion node…")
        node = self._editor_model.nodes.get(fusion_id)
        remove_action.setEnabled(bool(node and node.role == ROLE_FUSION))
        chosen = menu.exec_(screen_pos)
        if chosen == inspect_action:
            self.fusionNodeChanged.emit(fusion_id)
        elif chosen == remove_action:
            self.request_remove_fusion_node(fusion_id)

    def _dynamic_fusion_transform_changed(self, item):
        try:
            self._editor_model.set_layout(item.instance_id, item.pos().x(), item.pos().y(), item.rotation())
        except GraphEditError:
            pass
        self._update_noodles()

    def set_xray(self, enabled):
        enabled = bool(enabled)
        if enabled == self._xray:
            return
        self._xray = enabled
        # Rebuilding only the large editor is cheap and preserves the semantic
        # graph/layout profile.  No runtime posture path is involved.
        selected = self._layout_selected_id
        self._load_scene()
        if selected:
            self.set_layout_selected(selected)

    def set_selected_sensor(self, sensor):
        sensor = str(sensor or "")
        self._selected_sensor = sensor or None
        item = self._semantic_items.get(sensor)
        if item is not None:
            item.setSelected(True)

    def set_hovered_sensor(self, sensor):
        previous = self._hovered_sensor
        self._hovered_sensor = str(sensor or "") or None
        if previous and previous in self._semantic_items:
            item = self._semantic_items.get(previous)
            if hasattr(item, "set_hovered_visual"):
                item.set_hovered_visual(False)
        if self._hovered_sensor and self._hovered_sensor in self._semantic_items:
            item = self._semantic_items.get(self._hovered_sensor)
            if hasattr(item, "set_hovered_visual"):
                item.set_hovered_visual(True)

    def set_layout_available(self, available):
        self._layout_available = bool(available)
        if not self._layout_available:
            self.set_layout_mode(False)
        else:
            for item in self._semantic_items.values():
                item.set_layout_editable(self._layout_mode and self._layout_available)

    def set_layout_mode(self, enabled):
        self._layout_mode = bool(enabled) and self._layout_available
        if self._layout_mode and self._graph_edit_mode:
            self.set_graph_edit_mode(False)
        for item in self._semantic_items.values():
            if isinstance(item, _DynamicFusionSvgItem):
                item.set_layout_editable(self._graph_edit_mode)
            else:
                item.set_layout_editable(self._layout_mode)
        self.setDragMode(QtWidgets.QGraphicsView.NoDrag)

    def _scene_item_selected(self, element_id):
        if self._active_connection_id:
            self.activate_connection("")
        for other_id, other in self._semantic_items.items():
            if other_id != element_id and other.isSelected():
                other.setSelected(False)
        self._layout_selected_id = str(element_id)
        self.layoutSelectionChanged.emit(self._layout_selected_id)
        self.elementActivated.emit(self._layout_selected_id)
        dx, dy, rot = self.layout_transform(self._layout_selected_id)
        self.layoutTransformChanged.emit(self._layout_selected_id, dx, dy, rot)

    def set_layout_selected(self, element_id):
        element_id = str(element_id or "")
        item = self._semantic_items.get(element_id)
        if item is not None:
            item.setSelected(True)
            self._scene_item_selected(element_id)
        else:
            self._layout_selected_id = None
            self.layoutSelectionChanged.emit(None)

    def layout_transform(self, element_id=None):
        element_id = str(element_id or self._layout_selected_id or "")
        values = self._layout_overrides.get(element_id, {})
        return (
            float(values.get("dx", 0.0)),
            float(values.get("dy", 0.0)),
            float(values.get("rotation", 0.0)),
        )

    def _scene_item_transform_changed(self, item):
        if not self._layout_mode or not item.editable:
            self._update_noodles()
            return
        dx, dy = float(item.pos().x()), float(item.pos().y())
        rotation = float(item.rotation())
        if abs(dx) < 1.0e-9 and abs(dy) < 1.0e-9 and abs(rotation) < 1.0e-9:
            self._layout_overrides.pop(item.instance_id, None)
        else:
            self._layout_overrides[item.instance_id] = {
                "dx": dx, "dy": dy, "rotation": rotation,
            }
        self._set_layout_dirty(self._layout_overrides != self._layout_saved_overrides)
        self.layoutTransformChanged.emit(item.instance_id, dx, dy, rotation)
        self._update_noodles()

    def set_layout_transform(self, element_id, dx, dy, rotation=None, immediate=False):
        item = self._semantic_items.get(str(element_id))
        if item is None or not item.editable:
            return
        item._initialising = True
        try:
            item.setPos(float(dx), float(dy))
            if rotation is not None:
                item.setRotation(float(rotation))
        finally:
            item._initialising = False
        self._scene_item_transform_changed(item)

    def set_layout_offset(self, element_id, dx, dy, immediate=False):
        _, _, rotation = self.layout_transform(element_id)
        self.set_layout_transform(element_id, dx, dy, rotation, immediate=immediate)

    def set_layout_path(self, path, reload=True):
        self._layout_path = os.path.abspath(os.path.expanduser(str(path or default_layout_path())))
        if reload:
            self._layout_overrides = load_layout_profile(self._layout_path)
            self._layout_saved_overrides = dict((k, dict(v)) for k, v in self._layout_overrides.items())
            self._set_layout_dirty(False)
            self._apply_layout_overrides()

    def _apply_layout_overrides(self):
        for instance_id, item in self._semantic_items.items():
            values = self._layout_overrides.get(instance_id, {})
            item._initialising = True
            try:
                item.setPos(float(values.get("dx", 0.0)), float(values.get("dy", 0.0)))
                item.setRotation(float(values.get("rotation_deg", values.get("rotation", 0.0))))
            finally:
                item._initialising = False
        self._update_noodles()
        if self._layout_selected_id:
            dx, dy, rot = self.layout_transform(self._layout_selected_id)
            self.layoutTransformChanged.emit(self._layout_selected_id, dx, dy, rot)

    def save_layout(self):
        path = save_layout_profile(self._layout_overrides, self._layout_path)
        self._layout_saved_overrides = dict((k, dict(v)) for k, v in self._layout_overrides.items())
        self._set_layout_dirty(False)
        return path

    def export_layout(self, path):
        return save_layout_profile(self._layout_overrides, path)

    def reset_layout(self):
        self._layout_overrides = {}
        self._set_layout_dirty(self._layout_overrides != self._layout_saved_overrides)
        self._apply_layout_overrides()

    def revert_layout(self):
        self._layout_overrides = load_layout_profile(self._layout_path)
        self._layout_saved_overrides = dict((k, dict(v)) for k, v in self._layout_overrides.items())
        self._set_layout_dirty(False)
        self._apply_layout_overrides()

    def reload_layout(self):
        self.revert_layout()

    def _fit_scene(self):
        if self._scene.sceneRect().isNull() or self.viewport().width() <= 1 or self.viewport().height() <= 1:
            return
        self.resetTransform()
        self.fitInView(self._scene.sceneRect(), QtCore.Qt.KeepAspectRatio)
        self._fit_scale = max(abs(float(self.transform().m11())), 1.0e-9)

    def fit_scene(self):
        """Return to a whole-scene view and re-enable resize auto-fit."""
        self._auto_fit_view = True
        self._fit_scene()

    def _zoom_at(self, viewport_pos, factor):
        try:
            factor = float(factor)
        except Exception:
            return
        if factor <= 0.0:
            return
        current = max(abs(float(self.transform().m11())), 1.0e-9)
        reference = max(float(getattr(self, "_fit_scale", current)), 1.0e-9)
        minimum = reference * 0.35
        maximum = reference * 8.0
        target = min(max(current * factor, minimum), maximum)
        applied = target / current
        if abs(applied - 1.0) < 1.0e-6:
            return
        before = self.mapToScene(viewport_pos)
        self.scale(applied, applied)
        after = self.mapToScene(viewport_pos)
        delta = after - before
        self.translate(delta.x(), delta.y())
        self._auto_fit_view = False

    def _pan_by_viewport_delta(self, delta):
        """Pan the view from a high-resolution touchpad scroll delta."""
        try:
            dx, dy = float(delta.x()), float(delta.y())
        except Exception:
            return False
        if abs(dx) < 1.0e-9 and abs(dy) < 1.0e-9:
            return False
        centre_v = self.viewport().rect().center()
        centre_scene = self.mapToScene(centre_v)
        shifted_scene = self.mapToScene(centre_v - QtCore.QPoint(int(round(dx)), int(round(dy))))
        self.centerOn(centre_scene + (shifted_scene - centre_scene))
        self._auto_fit_view = False
        return True

    def wheelEvent(self, event):  # noqa: N802
        # High-resolution touchpads commonly provide pixelDelta for two-finger
        # scrolling.  Treat that as panning; retain discrete mouse-wheel zoom.
        pixel = event.pixelDelta() if hasattr(event, "pixelDelta") else QtCore.QPoint()
        if pixel is not None and not pixel.isNull() and self._pan_by_viewport_delta(pixel):
            event.accept()
            return
        delta = event.angleDelta().y() if hasattr(event, "angleDelta") else 0
        if delta:
            self._zoom_at(event.pos(), pow(1.15, float(delta) / 120.0))
            event.accept()
            return
        super(HandGraphSceneView, self).wheelEvent(event)

    def _gesture_event(self, event):
        if not hasattr(QtCore.Qt, "PinchGesture"):
            return False
        gesture = event.gesture(QtCore.Qt.PinchGesture)
        if gesture is None:
            return False
        try:
            last = float(gesture.lastScaleFactor())
            current = float(gesture.scaleFactor())
            factor = current / last if last > 1.0e-9 else current
        except Exception:
            factor = 1.0
        self._zoom_at(self.viewport().rect().center(), factor)
        event.accept()
        return True

    def event(self, event):
        if event.type() == QtCore.QEvent.Gesture and self._gesture_event(event):
            return True
        return super(HandGraphSceneView, self).event(event)

    def resizeEvent(self, event):  # noqa: N802
        super(HandGraphSceneView, self).resizeEvent(event)
        if getattr(self, "_auto_fit_view", True):
            self._fit_scene()

    def _semantic_item_from_graphics_item(self, item):
        current = item
        while current is not None:
            if isinstance(current, (_SemanticSvgItem, _DynamicFusionSvgItem, _UnplacedSensorItem)):
                return current
            current = current.parentItem()
        return None

    def _hit_items(self, viewport_pos):
        try:
            return list(self.items(viewport_pos))
        except Exception:
            return []

    def mousePressEvent(self, event):  # noqa: N802
        if event.button() == QtCore.Qt.MiddleButton:
            self._middle_pan_last_pos = QtCore.QPoint(event.pos())
            self.viewport().setCursor(QtCore.Qt.ClosedHandCursor)
            self._auto_fit_view = False
            event.accept()
            return
        if event.button() == QtCore.Qt.LeftButton:
            hit_items = self._hit_items(event.pos())
            scene_pos = self.mapToScene(event.pos())

            # Topology mode: start a noodle directly at view level as a robust
            # fallback for Qt providers that do not deliver child-item mouse
            # events through an SVG-heavy scene hierarchy.
            if self._graph_edit_mode:
                port = next((x for x in hit_items if isinstance(x, _PortItem)), None)
                if port is not None:
                    self._begin_noodle_drag(port, scene_pos)
                    event.accept()
                    return

            semantic = None
            for candidate in hit_items:
                semantic = self._semantic_item_from_graphics_item(candidate)
                if semantic is not None:
                    break
            if semantic is not None:
                semantic.setSelected(True)
                self._scene_item_selected(semantic.instance_id)
                if self._is_sensor_id(semantic.instance_id):
                    self.sensorClicked.emit(semantic.instance_id)

                # Manual layout drag uses parent coordinates so right-hand
                # mirroring does not invert the mouse delta unexpectedly.
                if self._layout_mode and getattr(semantic, 'editable', False):
                    parent = semantic.parentItem()
                    press_parent = parent.mapFromScene(scene_pos) if parent is not None else scene_pos
                    self._mouse_layout_item = semantic
                    self._mouse_layout_press_parent = QtCore.QPointF(press_parent)
                    self._mouse_layout_start_pos = QtCore.QPointF(semantic.pos())
                    self.viewport().setCursor(QtCore.Qt.ClosedHandCursor)
                    event.accept()
                    return

                # Selection itself is meaningful even outside Layout mode and
                # must reach the calibration table/fusion inspector.
                event.accept()
                return
        super(HandGraphSceneView, self).mousePressEvent(event)

    def mouseMoveEvent(self, event):  # noqa: N802
        if self._middle_pan_last_pos is not None:
            previous = self.mapToScene(self._middle_pan_last_pos)
            current = self.mapToScene(event.pos())
            centre = self.mapToScene(self.viewport().rect().center())
            self.centerOn(centre + (previous - current))
            self._middle_pan_last_pos = QtCore.QPoint(event.pos())
            event.accept()
            return
        scene_pos = self.mapToScene(event.pos())
        if self._mouse_layout_item is not None:
            parent = self._mouse_layout_item.parentItem()
            current_parent = parent.mapFromScene(scene_pos) if parent is not None else scene_pos
            delta = current_parent - self._mouse_layout_press_parent
            self._mouse_layout_item.setPos(self._mouse_layout_start_pos + delta)
            event.accept()
            return
        if self._graph_edit_mode and self._drag_source_port is not None:
            self._update_noodle_drag(scene_pos)
            event.accept()
            return
        super(HandGraphSceneView, self).mouseMoveEvent(event)

    def mouseReleaseEvent(self, event):  # noqa: N802
        if event.button() == QtCore.Qt.MiddleButton and self._middle_pan_last_pos is not None:
            self._middle_pan_last_pos = None
            self.viewport().unsetCursor()
            event.accept()
            return
        if event.button() == QtCore.Qt.LeftButton:
            if self._mouse_layout_item is not None:
                self._mouse_layout_item = None
                self._mouse_layout_press_parent = None
                self._mouse_layout_start_pos = None
                self.viewport().unsetCursor()
                event.accept()
                return
            if self._graph_edit_mode and self._drag_source_port is not None:
                self._finish_noodle_drag(self.mapToScene(event.pos()))
                event.accept()
                return
        super(HandGraphSceneView, self).mouseReleaseEvent(event)

    def keyPressEvent(self, event):  # noqa: N802
        if self._graph_edit_mode:
            if event.key() == QtCore.Qt.Key_Escape:
                self._cancel_noodle_drag(); event.accept(); return
            if event.key() in (QtCore.Qt.Key_Delete, QtCore.Qt.Key_Backspace):
                connection_ids = [item.connection_id for item in self._scene.selectedItems()
                                  if isinstance(item, _NoodleItem) and item.connection_id]
                if connection_ids:
                    def disconnect_selected(model):
                        removed = []
                        for connection_id in connection_ids:
                            removed.append(model.disconnect(connection_id))
                        return removed
                    self._attempt_editor_edit("disconnect", disconnect_selected)
                    event.accept(); return
                # Fusion deletion is a reversible DraftGraph operation.  Active
                # or connected nodes require confirmation and atomically remove
                # their attached noodles; the persistent map changes only on
                # Validate -> Activate.
                fusion_ids = []
                for item in self._scene.selectedItems():
                    if not isinstance(item, (_DynamicFusionSvgItem, _SemanticSvgItem)):
                        continue
                    node = self._editor_model.nodes.get(getattr(item, "instance_id", ""))
                    if node is not None and node.role == ROLE_FUSION:
                        fusion_ids.append(item.instance_id)
                if fusion_ids:
                    removed = False
                    for fusion_id in fusion_ids:
                        removed = self.request_remove_fusion_node(fusion_id) or removed
                    if removed:
                        event.accept(); return
        if self._layout_mode and self._layout_selected_id in self._semantic_items:
            item = self._semantic_items[self._layout_selected_id]
            if item.editable and event.key() in (
                QtCore.Qt.Key_Left, QtCore.Qt.Key_Right, QtCore.Qt.Key_Up, QtCore.Qt.Key_Down
            ):
                step = 5.0 if (event.modifiers() & QtCore.Qt.ShiftModifier) else 0.5
                dx = dy = 0.0
                if event.key() == QtCore.Qt.Key_Left:
                    dx = step if self._mirror else -step
                elif event.key() == QtCore.Qt.Key_Right:
                    dx = -step if self._mirror else step
                elif event.key() == QtCore.Qt.Key_Up:
                    dy = -step
                elif event.key() == QtCore.Qt.Key_Down:
                    dy = step
                item.setPos(item.pos() + QtCore.QPointF(dx, dy))
                event.accept(); return
        super(HandGraphSceneView, self).keyPressEvent(event)

    def mouseDoubleClickEvent(self, event):  # noqa: N802
        if event.button() == QtCore.Qt.LeftButton:
            for candidate in self._hit_items(event.pos()):
                semantic = self._semantic_item_from_graphics_item(candidate)
                if semantic is None:
                    continue
                if str(getattr(semantic, 'instance_id', '')).startswith('fusion_'):
                    semantic.setSelected(True)
                    self._scene_item_selected(semantic.instance_id)
                    self.fusionNodeChanged.emit(semantic.instance_id)
                    event.accept()
                    return
        self.doubleClicked.emit()
        super(HandGraphSceneView, self).mouseDoubleClickEvent(event)
