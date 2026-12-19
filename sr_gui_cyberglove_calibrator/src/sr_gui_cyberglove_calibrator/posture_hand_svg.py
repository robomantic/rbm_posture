#!/usr/bin/env python3
# -*- coding: utf-8 -*-
#
# Copyright 2026 Gereon Buescher
# Copyright 2026 Robomantic
#
# This program is free software: you can redistribute it and/or modify it
# under the terms of the GNU General Public License as published by the Free
# Software Foundation version 2 of the License.
#
# This program is distributed in the hope that it will be useful, but WITHOUT
# ANY WARRANTY; without even the implied warranty of MERCHANTABILITY or
# FITNESS FOR A PARTICULAR PURPOSE. See the GNU General Public License for
# more details.
#
# You should have received a copy of the GNU General Public License along
# with this program. If not, see <https://www.gnu.org/licenses/old-licenses/gpl-2.0.html>.
#
# SPDX-License-Identifier: GPL-2.0-only

"""Qt viewer for the RBM posture sensor-map SVG (Delta-1.8)."""
from __future__ import annotations

import os
import traceback
from typing import Dict, List, Optional, Tuple

from python_qt_binding import QtCore, QtGui, QtWidgets
try:
    from python_qt_binding import QtSvg
except Exception:  # pragma: no cover
    QtSvg = None
try:
    Signal = QtCore.Signal
except AttributeError:  # PyQt5 fallback
    Signal = QtCore.pyqtSignal

from sr_gui_cyberglove_calibrator.posture_scene_view import HandGraphSceneView

from sr_gui_cyberglove_calibrator.posture_svg_geometry import (
    SENSOR_TO_SVG_ID,
    SENSOR_TO_SVG_LABEL,
    LAYOUT_EDITABLE_IDS,
    default_layout_path,
    layout_svg_bytes,
    prepared_svg_bytes,
    preview_svg_bytes,
    load_layout_profile,
    save_layout_profile,
    _interaction_svg_bytes,
    _label_interaction_svg_bytes,
    _overlay_svg_bytes,
    anatomical_labels,
    resource_path,
    svg_label_index,
    semantic_port_id,
    semantic_port_ids,
    svg_semantic_instance_port_catalog,
)
from sr_gui_cyberglove_calibrator.posture_ui_theme import load_ui_theme, theme_value

class HandSvgWidget(QtWidgets.QWidget):
    """Aspect-locked hand SVG with spline/path-based interaction."""

    sensorClicked = Signal(object)
    sensorHovered = Signal(object)
    elementHovered = Signal(object)
    doubleClicked = Signal()
    layoutDirtyChanged = Signal(bool)
    layoutSelectionChanged = Signal(object)
    layoutTransformChanged = Signal(object, float, float, float)

    SELECT_COLOUR = "#d414ff"
    HOVER_COLOUR = "#00a7d8"

    def __init__(self, parent=None, mirror: bool = False, xray: bool = False):
        super(HandSvgWidget, self).__init__(parent)
        self._theme, self._theme_source = load_ui_theme()
        self.SELECT_COLOUR = str(theme_value(self._theme, "sensor", "active_colour", self.SELECT_COLOUR))
        self.HOVER_COLOUR = str(theme_value(self._theme, "sensor", "hover_colour", self.HOVER_COLOUR))
        self._mirror = bool(mirror)
        self._xray = bool(xray)
        self._published_sensor_ids = None
        self._selected_sensor: Optional[str] = None
        self._hovered_sensor: Optional[str] = None
        self._renderer = None
        self._interaction_renderer = None
        self._interaction_colours: Dict[Tuple[int, int, int], str] = {}
        self._anatomical_renderer = None
        self._anatomical_colours: Dict[Tuple[int, int, int], str] = {}
        self._hit_image = None
        self._anatomical_hit_image = None
        self._layout_hit_image = None
        self._hit_image_size = QtCore.QSize()
        self._sensor_ids: Dict[str, str] = {}
        self._anatomical: Dict[str, str] = {}
        self._highlight_renderers: Dict[Tuple[str, str], object] = {}
        self._last_render_rect = QtCore.QRectF()
        self._abduction_fusion_visible = False
        self._thumb_fusion_visible = False
        self._ports_visible = False
        self._semantic_port_ids = tuple()
        self._semantic_port_catalog = {}
        self._layout_path = default_layout_path()
        self._layout_overrides = load_layout_profile(self._layout_path)
        self._layout_saved_overrides = dict((k, dict(v)) for k, v in self._layout_overrides.items())
        self._layout_mode = False
        self._layout_available = False
        self._layout_dirty = False
        self._layout_selected_id: Optional[str] = None
        self._layout_drag_id: Optional[str] = None
        self._layout_drag_start_svg: Optional[QtCore.QPointF] = None
        self._layout_drag_start_offset = (0.0, 0.0)
        self._layout_renderer = None
        self._layout_colours: Dict[Tuple[int, int, int], str] = {}
        self._layout_hit_image = None
        self._layout_base_centers = {}
        self._svg_bytes = None
        self._layout_refresh_timer = QtCore.QTimer(self)
        self._layout_refresh_timer.setSingleShot(True)
        self._layout_refresh_timer.setInterval(28)
        self._layout_refresh_timer.timeout.connect(self._load_svg)
        self.setMouseTracking(True)
        self.setFocusPolicy(QtCore.Qt.StrongFocus)
        self.setMinimumSize(42, 54)
        self.setSizePolicy(QtWidgets.QSizePolicy.Preferred, QtWidgets.QSizePolicy.Expanding)
        self._load_svg()

    @property
    def available(self) -> bool:
        return self._renderer is not None

    def set_mirror(self, mirror: bool) -> None:
        mirror = bool(mirror)
        if mirror != self._mirror:
            self._mirror = mirror
            self._invalidate_hit_mask()
            self.update()

    def set_xray(self, xray: bool) -> None:
        xray = bool(xray)
        if xray != self._xray:
            self._xray = xray
            self._load_svg()

    def set_published_sensors(self, sensor_names) -> None:
        names = []
        for raw in sensor_names or []:
            name = str(raw or "")
            if name and name not in names:
                names.append(name)
        if names != (self._published_sensor_ids or []):
            self._published_sensor_ids = names
            self._load_svg()

    def set_selected_sensor(self, sensor: Optional[str]) -> None:
        sensor = str(sensor) if sensor else None
        if sensor != self._selected_sensor:
            self._selected_sensor = sensor
            self.update()

    def set_hovered_sensor(self, sensor: Optional[str]) -> None:
        sensor = str(sensor) if sensor else None
        if sensor != self._hovered_sensor:
            self._hovered_sensor = sensor
            self.update()

    def set_abduction_fusion_visible(self, visible: bool) -> None:
        visible = bool(visible)
        if visible != self._abduction_fusion_visible:
            self._abduction_fusion_visible = visible
            self.update()

    def set_thumb_fusion_visible(self, visible: bool) -> None:
        visible = bool(visible)
        if visible != self._thumb_fusion_visible:
            self._thumb_fusion_visible = visible
            self.update()

    def set_ports_visible(self, visible: bool) -> None:
        visible = bool(visible)
        if visible != self._ports_visible:
            self._ports_visible = visible
            self.update()

    @property
    def layout_dirty(self) -> bool:
        return bool(self._layout_dirty)

    @property
    def layout_path(self) -> str:
        return str(self._layout_path)

    def set_layout_path(self, path: str) -> None:
        self.view.set_layout_path(path, reload=True)
        self.layout_path_edit.setText(self.view.layout_path)
        self._on_layout_selection(self.view._layout_selected_id)

    def set_layout_available(self, available: bool) -> None:
        self._layout_available = bool(available)
        if not self._layout_available and self._layout_mode:
            self.set_layout_mode(False)

    def set_layout_mode(self, enabled: bool) -> None:
        enabled = bool(enabled) and self._layout_available
        if enabled == self._layout_mode:
            return
        self._layout_mode = enabled
        self._layout_drag_id = None
        self._layout_drag_start_svg = None
        self.setCursor(QtCore.Qt.ArrowCursor)
        self.update()

    def set_layout_selected(self, element_id: Optional[str]) -> None:
        element_id = str(element_id) if element_id else None
        if element_id not in LAYOUT_EDITABLE_IDS:
            element_id = None
        if element_id != self._layout_selected_id:
            self._layout_selected_id = element_id
            self.layoutSelectionChanged.emit(element_id)
            self.update()
        if element_id:
            dx, dy, rotation = self.layout_transform(element_id)
            self.layoutTransformChanged.emit(element_id, dx, dy, rotation)

    def layout_transform(self, element_id: Optional[str] = None):
        element_id = str(element_id or self._layout_selected_id or "")
        values = self._layout_overrides.get(element_id, {})
        return (
            float(values.get("dx", 0.0)),
            float(values.get("dy", 0.0)),
            float(values.get("rotation_deg", values.get("rotation", 0.0))),
        )

    def layout_offset(self, element_id: Optional[str] = None):
        dx, dy, _ = self.layout_transform(element_id)
        return dx, dy

    def set_layout_transform(self, element_id: str, dx: float, dy: float,
                             rotation_deg: Optional[float] = None,
                             immediate: bool = False) -> None:
        element_id = str(element_id)
        if element_id not in LAYOUT_EDITABLE_IDS:
            return
        old_dx, old_dy, old_rotation = self.layout_transform(element_id)
        dx, dy = float(dx), float(dy)
        rotation = old_rotation if rotation_deg is None else float(rotation_deg)
        rotation = ((rotation + 180.0) % 360.0) - 180.0
        if abs(dx) < 1.0e-10 and abs(dy) < 1.0e-10 and abs(rotation) < 1.0e-10:
            self._layout_overrides.pop(element_id, None)
        else:
            self._layout_overrides[element_id] = {
                "dx": dx, "dy": dy, "rotation_deg": rotation,
            }
        self._set_layout_dirty(self._layout_overrides != self._layout_saved_overrides)
        self.layoutTransformChanged.emit(element_id, dx, dy, rotation)
        if immediate:
            self._load_svg()
        elif not self._layout_refresh_timer.isActive():
            self._layout_refresh_timer.start()

    def set_layout_offset(self, element_id: str, dx: float, dy: float, immediate: bool = False) -> None:
        self.set_layout_transform(element_id, dx, dy, None, immediate=immediate)

    def _set_layout_dirty(self, dirty: bool) -> None:
        dirty = bool(dirty)
        if dirty != self._layout_dirty:
            self._layout_dirty = dirty
            self.layoutDirtyChanged.emit(dirty)

    def set_layout_path(self, path: str, reload: bool = True) -> None:
        path = os.path.abspath(os.path.expanduser(str(path or default_layout_path())))
        if path == self._layout_path and not reload:
            return
        self._layout_path = path
        if reload:
            self._layout_overrides = load_layout_profile(self._layout_path)
            self._layout_saved_overrides = dict((k, dict(v)) for k, v in self._layout_overrides.items())
            self._set_layout_dirty(False)
            self._load_svg()
            if self._layout_selected_id:
                dx, dy, rotation = self.layout_transform(self._layout_selected_id)
                self.layoutTransformChanged.emit(self._layout_selected_id, dx, dy, rotation)

    def save_layout(self) -> str:
        path = save_layout_profile(self._layout_overrides, self._layout_path)
        self._layout_saved_overrides = dict((k, dict(v)) for k, v in self._layout_overrides.items())
        self._set_layout_dirty(False)
        return path

    def export_layout(self, path: str) -> str:
        return save_layout_profile(self._layout_overrides, path)

    def reset_layout(self) -> None:
        self._layout_overrides = {}
        self._set_layout_dirty(self._layout_overrides != self._layout_saved_overrides)
        self._load_svg()
        if self._layout_selected_id:
            self.layoutTransformChanged.emit(self._layout_selected_id, 0.0, 0.0, 0.0)

    def revert_layout(self) -> None:
        self._layout_overrides = load_layout_profile(self._layout_path)
        self._layout_saved_overrides = dict((k, dict(v)) for k, v in self._layout_overrides.items())
        self._set_layout_dirty(False)
        self._load_svg()
        if self._layout_selected_id:
            dx, dy, rotation = self.layout_transform(self._layout_selected_id)
            self.layoutTransformChanged.emit(self._layout_selected_id, dx, dy, rotation)

    def reload_layout(self) -> None:
        self.revert_layout()

    def sizeHint(self):  # noqa: N802
        return QtCore.QSize(72, 92)

    def _invalidate_hit_mask(self) -> None:
        self._hit_image = None
        self._anatomical_hit_image = None
        self._hit_image_size = QtCore.QSize()

    def _base_layout_centres(self, path: str):
        """Return prototype-local centres for editable semantic instances.

        Layout rotation is applied in each ``<use>`` instance's local coordinate
        system.  Therefore the correct pivot is the referenced prototype centre,
        not the instance's document/global centre.  Loading a prepared baseline
        SVG also avoids QtSvg warnings from raw forward port references.
        """
        centres = {}
        if QtSvg is None or not os.path.isfile(path):
            return centres
        data = prepared_svg_bytes(path, xray=self._xray)
        if not data:
            return centres
        try:
            renderer = QtSvg.QSvgRenderer(QtCore.QByteArray(data))
        except Exception:
            return centres
        catalog = svg_semantic_instance_port_catalog(data)
        for element_id in LAYOUT_EDITABLE_IDS:
            try:
                info = catalog.get(element_id, {})
                prototype_id = str(info.get("prototype", "") or "")
                query_id = prototype_id if prototype_id and renderer.elementExists(prototype_id) else element_id
                if not renderer.elementExists(query_id):
                    continue
                centre = renderer.boundsOnElement(query_id).center()
                centres[element_id] = (float(centre.x()), float(centre.y()))
            except Exception:
                continue
        return centres

    def _load_svg(self) -> None:
        self._renderer = None
        self._interaction_renderer = None
        self._interaction_colours = {}
        self._anatomical_renderer = None
        self._anatomical_colours = {}
        self._layout_renderer = None
        self._layout_colours = {}
        self._sensor_ids = {}
        self._anatomical = {}
        self._highlight_renderers = {}
        self._invalidate_hit_mask()
        path = resource_path(self._xray)
        if QtSvg is None or not os.path.isfile(path):
            self.setToolTip("Qt SVG support or hand-map SVG unavailable")
            self.update()
            return
        self._layout_base_centers = self._base_layout_centres(path)
        self._svg_bytes = preview_svg_bytes(
            path, self._layout_overrides, published_sensors=self._published_sensor_ids,
            xray=self._xray, centers=self._layout_base_centers
        )
        if not self._svg_bytes:
            self.setToolTip("Hand-map SVG could not be prepared")
            self.update()
            return
        self._semantic_port_catalog = svg_semantic_instance_port_catalog(self._svg_bytes)
        self._semantic_port_ids = semantic_port_ids(self._svg_bytes)
        try:
            self._renderer = QtSvg.QSvgRenderer(QtCore.QByteArray(self._svg_bytes), self)
        except TypeError:
            self._renderer = QtSvg.QSvgRenderer(QtCore.QByteArray(self._svg_bytes))
        labels = svg_label_index(self._svg_bytes)
        self._sensor_ids = {}
        for sensor, element_id in SENSOR_TO_SVG_ID.items():
            if not element_id:
                continue
            try:
                if self._renderer.elementExists(element_id):
                    self._sensor_ids[sensor] = element_id
                    continue
            except Exception:
                pass
            legacy_label = SENSOR_TO_SVG_LABEL.get(sensor, "")
            if legacy_label and legacy_label in labels:
                self._sensor_ids[sensor] = labels[legacy_label]
        self._anatomical = anatomical_labels(self._svg_bytes)
        mask_bytes, self._interaction_colours = _interaction_svg_bytes(self._svg_bytes, self._sensor_ids)
        if mask_bytes:
            try:
                self._interaction_renderer = QtSvg.QSvgRenderer(QtCore.QByteArray(mask_bytes), self)
            except TypeError:
                self._interaction_renderer = QtSvg.QSvgRenderer(QtCore.QByteArray(mask_bytes))
        anatomical_bytes, self._anatomical_colours = _label_interaction_svg_bytes(self._svg_bytes, self._anatomical)
        if anatomical_bytes:
            try:
                self._anatomical_renderer = QtSvg.QSvgRenderer(QtCore.QByteArray(anatomical_bytes), self)
            except TypeError:
                self._anatomical_renderer = QtSvg.QSvgRenderer(QtCore.QByteArray(anatomical_bytes))
        layout_bytes, self._layout_colours = _interaction_svg_bytes(
            self._svg_bytes, dict((element_id, element_id) for element_id in LAYOUT_EDITABLE_IDS)
        )
        if layout_bytes:
            try:
                self._layout_renderer = QtSvg.QSvgRenderer(QtCore.QByteArray(layout_bytes), self)
            except TypeError:
                self._layout_renderer = QtSvg.QSvgRenderer(QtCore.QByteArray(layout_bytes))
        self.setToolTip(
            "Hand sensor map. Click a sensor to focus its calibration row; "
            "double-click to toggle the large view."
        )
        self.update()

    def _viewbox(self) -> QtCore.QRectF:
        if self._renderer is None:
            return QtCore.QRectF(0, 0, 1, 1)
        try:
            vb = self._renderer.viewBoxF()
        except Exception:
            vb = QtCore.QRectF(self._renderer.viewBox())
        if vb.width() <= 0 or vb.height() <= 0:
            return QtCore.QRectF(0, 0, 1, 1)
        return vb

    def _fit_rect(self) -> QtCore.QRectF:
        vb = self._viewbox()
        bounds = QtCore.QRectF(self.rect()).adjusted(1, 1, -1, -1)
        if bounds.width() <= 0 or bounds.height() <= 0:
            return bounds
        scale = min(bounds.width() / vb.width(), bounds.height() / vb.height())
        w, h = vb.width() * scale, vb.height() * scale
        return QtCore.QRectF(
            bounds.x() + (bounds.width() - w) / 2.0,
            bounds.y() + (bounds.height() - h) / 2.0,
            w,
            h,
        )

    def _svg_to_widget_point(self, x: float, y: float) -> QtCore.QPointF:
        vb = self._viewbox()
        target = self._last_render_rect if not self._last_render_rect.isNull() else self._fit_rect()
        px = target.x() + (float(x) - vb.x()) / max(1e-9, vb.width()) * target.width()
        py = target.y() + (float(y) - vb.y()) / max(1e-9, vb.height()) * target.height()
        if self._mirror:
            px = target.right() - (px - target.left())
        return QtCore.QPointF(px, py)

    def _widget_to_svg_point(self, point: QtCore.QPointF) -> QtCore.QPointF:
        vb = self._viewbox()
        target = self._last_render_rect if not self._last_render_rect.isNull() else self._fit_rect()
        x = float(point.x())
        if self._mirror:
            x = target.right() - (x - target.left())
        sx = vb.width() / max(1e-9, target.width())
        sy = vb.height() / max(1e-9, target.height())
        return QtCore.QPointF(
            vb.x() + (x - target.x()) * sx,
            vb.y() + (point.y() - target.y()) * sy,
        )

    def _render_with_mirror(self, renderer, painter, target: QtCore.QRectF) -> None:
        painter.save()
        if self._mirror:
            painter.translate(target.center().x() * 2.0, 0.0)
            painter.scale(-1.0, 1.0)
        renderer.render(painter, target)
        painter.restore()

    def _ensure_hit_mask(self) -> None:
        if self._interaction_renderer is None or self.width() <= 0 or self.height() <= 0:
            return
        size = self.size()
        if self._hit_image is not None and self._hit_image_size == size:
            return
        image = QtGui.QImage(size, QtGui.QImage.Format_ARGB32_Premultiplied)
        image.fill(QtCore.Qt.transparent)
        painter = QtGui.QPainter(image)
        painter.setRenderHint(QtGui.QPainter.Antialiasing, True)
        target = self._fit_rect()
        self._render_with_mirror(self._interaction_renderer, painter, target)
        painter.end()
        self._hit_image = image

        if self._anatomical_renderer is not None:
            anatomical = QtGui.QImage(size, QtGui.QImage.Format_ARGB32_Premultiplied)
            anatomical.fill(QtCore.Qt.transparent)
            ap = QtGui.QPainter(anatomical)
            ap.setRenderHint(QtGui.QPainter.Antialiasing, True)
            self._render_with_mirror(self._anatomical_renderer, ap, target)
            ap.end()
            self._anatomical_hit_image = anatomical
        else:
            self._anatomical_hit_image = None
        if self._layout_renderer is not None:
            layout = QtGui.QImage(size, QtGui.QImage.Format_ARGB32_Premultiplied)
            layout.fill(QtCore.Qt.transparent)
            lp = QtGui.QPainter(layout)
            lp.setRenderHint(QtGui.QPainter.Antialiasing, True)
            self._render_with_mirror(self._layout_renderer, lp, target)
            lp.end()
            self._layout_hit_image = layout
        else:
            self._layout_hit_image = None
        self._hit_image_size = QtCore.QSize(size)

    def _mask_value_at(self, image, colour_map, point: QtCore.QPointF):
        if image is None:
            return None
        x, y = int(round(point.x())), int(round(point.y()))
        if x < 0 or y < 0 or x >= image.width() or y >= image.height():
            return None
        colour = image.pixelColor(x, y)
        if colour.alpha() < 20:
            return None
        rgb = (colour.red(), colour.green(), colour.blue())
        if rgb in colour_map:
            return colour_map[rgb]
        # Anti-aliased edge: accept only a nearby generated mask colour.
        best = None
        best_dist = float("inf")
        for key, value in colour_map.items():
            dist = sum((float(a)-float(b))**2 for a, b in zip(rgb, key))
            if dist < best_dist:
                best_dist, best = dist, value
        return best if best_dist <= 2500.0 else None

    def _sensor_at(self, point: QtCore.QPointF) -> Optional[str]:
        self._ensure_hit_mask()
        return self._mask_value_at(self._hit_image, self._interaction_colours, point)

    def _anatomical_at(self, point: QtCore.QPointF) -> Optional[str]:
        self._ensure_hit_mask()
        return self._mask_value_at(self._anatomical_hit_image, self._anatomical_colours, point)

    def _layout_at(self, point: QtCore.QPointF) -> Optional[str]:
        self._ensure_hit_mask()
        return self._mask_value_at(self._layout_hit_image, self._layout_colours, point)

    def _highlight_renderer(self, sensor: str, colour: str):
        key = (sensor, colour)
        if key in self._highlight_renderers:
            return self._highlight_renderers[key]
        element_id = self._sensor_ids.get(sensor)
        if not element_id or QtSvg is None:
            return None
        data = _overlay_svg_bytes(self._svg_bytes or resource_path(self._xray), element_id, colour)
        if not data:
            return None
        try:
            renderer = QtSvg.QSvgRenderer(QtCore.QByteArray(data), self)
        except TypeError:
            renderer = QtSvg.QSvgRenderer(QtCore.QByteArray(data))
        self._highlight_renderers[key] = renderer
        return renderer

    def _element_highlight_renderer(self, element_id: str, colour: str):
        key = ("element:" + str(element_id), colour)
        if key in self._highlight_renderers:
            return self._highlight_renderers[key]
        if not element_id or QtSvg is None:
            return None
        data = _overlay_svg_bytes(self._svg_bytes or resource_path(self._xray), element_id, colour)
        if not data:
            return None
        try:
            renderer = QtSvg.QSvgRenderer(QtCore.QByteArray(data), self)
        except TypeError:
            renderer = QtSvg.QSvgRenderer(QtCore.QByteArray(data))
        self._highlight_renderers[key] = renderer
        return renderer

    def _element_center_svg(self, element_id: str) -> Optional[QtCore.QPointF]:
        if self._renderer is None or not element_id:
            return None
        try:
            if not self._renderer.elementExists(element_id):
                return None
            bounds = self._renderer.boundsOnElement(element_id)
            centre = bounds.center()
            try:
                matrix = self._renderer.matrixForElement(element_id)
                centre = matrix.map(centre)
            except Exception:
                pass
            return QtCore.QPointF(centre)
        except Exception:
            return None

    def _port_center_svg(self, instance_id: str, role: str) -> Optional[QtCore.QPointF]:
        return self._element_center_svg(semantic_port_id(instance_id, role))

    def _draw_connection(self, painter, start_svg, end_svg, colour=None) -> None:
        if start_svg is None or end_svg is None:
            return
        start = self._svg_to_widget_point(start_svg.x(), start_svg.y())
        end = self._svg_to_widget_point(end_svg.x(), end_svg.y())
        colour = colour or QtGui.QColor(0, 125, 135, 150)
        painter.save()
        painter.setRenderHint(QtGui.QPainter.Antialiasing, True)
        painter.setPen(QtGui.QPen(colour, 1.25))
        path = QtGui.QPainterPath(start)
        dx = (end.x() - start.x()) * 0.45
        c1 = QtCore.QPointF(start.x() + dx, start.y())
        c2 = QtCore.QPointF(end.x() - dx, end.y())
        path.cubicTo(c1, c2, end)
        painter.drawPath(path)
        painter.restore()

    def _semantic_port_widget_points(self):
        result = []
        for port_id in self._semantic_port_ids:
            centre = self._element_center_svg(port_id)
            if centre is None:
                continue
            result.append((port_id, self._svg_to_widget_point(centre.x(), centre.y())))
        return result

    def _draw_semantic_ports(self, painter) -> None:
        if not self._ports_visible:
            return
        painter.save()
        painter.setRenderHint(QtGui.QPainter.Antialiasing, True)
        for port_id, point in self._semantic_port_widget_points():
            is_output = port_id.endswith("__out")
            fill = QtGui.QColor(190, 70, 45, 225) if is_output else QtGui.QColor(40, 100, 195, 225)
            painter.setPen(QtGui.QPen(QtGui.QColor(20, 20, 20, 220), 0.8))
            painter.setBrush(fill)
            painter.drawEllipse(point, 3.6, 3.6)
        painter.restore()

    def _port_at(self, point: QtCore.QPointF) -> Optional[str]:
        if not self._ports_visible:
            return None
        best = None; best_dist = 9.0 * 9.0
        for port_id, candidate in self._semantic_port_widget_points():
            dx = candidate.x() - point.x(); dy = candidate.y() - point.y()
            dist = dx * dx + dy * dy
            if dist <= best_dist:
                best = port_id; best_dist = dist
        return best

    def _draw_abduction_fusion_overlay(self, painter) -> None:
        if not self._abduction_fusion_visible:
            return
        line_colour = QtGui.QColor(0, 120, 125, 155)
        fusion_in = self._port_center_svg("fusion_finger_abduction", "in")
        fusion_out = self._port_center_svg("fusion_finger_abduction", "out")
        for sensor_id in ("G_MiddleIndexAb", "G_RingMiddleAb", "G_PinkieRingAb"):
            self._draw_connection(
                painter, self._port_center_svg(sensor_id, "out"), fusion_in, line_colour)
        for vdof_id in ("vdof_index_MCP", "vdof_middle_MCP", "vdof_ring_MCP", "vdof_little_MCP"):
            self._draw_connection(
                painter, fusion_out, self._port_center_svg(vdof_id, "in_abd"), line_colour)

    def _draw_thumb_fusion_overlay(self, painter) -> None:
        if not self._thumb_fusion_visible:
            return
        line_colour = QtGui.QColor(0, 145, 155, 165)
        fusion_in = self._port_center_svg("fusion_thumb_cmc", "in")
        fusion_out = self._port_center_svg("fusion_thumb_cmc", "out")
        for sensor_id in ("G_ThumbRotate", "G_ThumbAb"):
            self._draw_connection(
                painter, self._port_center_svg(sensor_id, "out"), fusion_in, line_colour)
        for role in ("in_flex", "in_abd", "in_rot"):
            self._draw_connection(
                painter, fusion_out, self._port_center_svg("vdof_thumb_CMC", role), line_colour)

    def paintEvent(self, event):  # noqa: N802
        painter = QtGui.QPainter(self)
        painter.setRenderHint(QtGui.QPainter.Antialiasing, True)
        if self._renderer is None:
            painter.setPen(self.palette().color(QtGui.QPalette.Mid))
            painter.drawText(self.rect(), int(QtCore.Qt.AlignCenter), "hand map\nunavailable")
            return
        target = self._fit_rect()
        if target != self._last_render_rect:
            self._last_render_rect = target
            self._invalidate_hit_mask()

        # Exact original supplied SVG first.
        self._render_with_mirror(self._renderer, painter, target)
        # Compact view is sensor/highlight-only.  Topology/noodles belong to the
        # large QGraphics scene; optional sensor ports may still be inspected.
        self._draw_semantic_ports(painter)

        # Existing path geometry again in highlight colour, with ancestor transforms.
        if self._selected_sensor:
            renderer = self._highlight_renderer(self._selected_sensor, self.SELECT_COLOUR)
            if renderer is not None:
                self._render_with_mirror(renderer, painter, target)
        if self._hovered_sensor and self._hovered_sensor != self._selected_sensor:
            renderer = self._highlight_renderer(self._hovered_sensor, self.HOVER_COLOUR)
            if renderer is not None:
                self._render_with_mirror(renderer, painter, target)
        if self._layout_mode and self._layout_selected_id:
            renderer = self._element_highlight_renderer(self._layout_selected_id, "#00d6c9")
            if renderer is not None:
                self._render_with_mirror(renderer, painter, target)

    def resizeEvent(self, event):  # noqa: N802
        self._invalidate_hit_mask()
        super(HandSvgWidget, self).resizeEvent(event)

    def mouseMoveEvent(self, event):  # noqa: N802
        point = QtCore.QPointF(event.pos())
        if self._layout_mode:
            port_id = self._port_at(point)
            candidate = self._layout_at(point)
            self.setCursor(QtCore.Qt.CrossCursor if port_id else (QtCore.Qt.SizeAllCursor if candidate else QtCore.Qt.ArrowCursor))
            if self._layout_drag_id and self._layout_drag_start_svg is not None:
                current = self._widget_to_svg_point(point)
                dx = self._layout_drag_start_offset[0] + current.x() - self._layout_drag_start_svg.x()
                dy = self._layout_drag_start_offset[1] + current.y() - self._layout_drag_start_svg.y()
                self.set_layout_offset(self._layout_drag_id, dx, dy, immediate=False)
                event.accept()
                return
            hover_value = port_id or candidate
            self.elementHovered.emit(hover_value)
            if port_id:
                self.setToolTip(port_id + " · semantic port")
            else:
                self.setToolTip((candidate + " · layout") if candidate else "Layout mode · drag a sensor/fusion node")
            super(HandSvgWidget, self).mouseMoveEvent(event)
            return
        port_id = self._port_at(point)
        if port_id:
            self.elementHovered.emit(port_id)
            self.setToolTip(port_id + " · semantic port")
            super(HandSvgWidget, self).mouseMoveEvent(event)
            return
        sensor = self._sensor_at(point)
        if sensor != self._hovered_sensor:
            self._hovered_sensor = sensor
            self.sensorHovered.emit(sensor)
            self.update()
        if sensor:
            label = sensor
        else:
            label = self._anatomical_at(point)
        self.elementHovered.emit(label)
        self.setToolTip(label or "Hand sensor map")
        super(HandSvgWidget, self).mouseMoveEvent(event)

    def leaveEvent(self, event):  # noqa: N802
        if self._hovered_sensor is not None:
            self._hovered_sensor = None
            self.sensorHovered.emit(None)
            self.update()
        self.elementHovered.emit(None)
        super(HandSvgWidget, self).leaveEvent(event)

    def mousePressEvent(self, event):  # noqa: N802
        if event.button() == QtCore.Qt.LeftButton and self._layout_mode:
            element_id = self._layout_at(QtCore.QPointF(event.pos()))
            if element_id:
                self.set_layout_selected(element_id)
                self._layout_drag_id = element_id
                self._layout_drag_start_svg = self._widget_to_svg_point(QtCore.QPointF(event.pos()))
                self._layout_drag_start_offset = self.layout_offset(element_id)
                self.setFocus(QtCore.Qt.MouseFocusReason)
                event.accept()
                return
        if event.button() == QtCore.Qt.LeftButton:
            sensor = self._sensor_at(QtCore.QPointF(event.pos()))
            if sensor:
                self.sensorClicked.emit(sensor)
                event.accept()
                return
        super(HandSvgWidget, self).mousePressEvent(event)

    def mouseReleaseEvent(self, event):  # noqa: N802
        if event.button() == QtCore.Qt.LeftButton and self._layout_drag_id:
            self._layout_drag_id = None
            self._layout_drag_start_svg = None
            if self._layout_refresh_timer.isActive():
                self._layout_refresh_timer.stop()
            self._load_svg()
            event.accept()
            return
        super(HandSvgWidget, self).mouseReleaseEvent(event)

    def keyPressEvent(self, event):  # noqa: N802
        if self._layout_mode and self._layout_selected_id:
            step = 5.0 if (event.modifiers() & QtCore.Qt.ShiftModifier) else 0.5
            dx, dy = self.layout_offset(self._layout_selected_id)
            key = event.key()
            if key == QtCore.Qt.Key_Left:
                dx += step if self._mirror else -step
            elif key == QtCore.Qt.Key_Right:
                dx -= step if self._mirror else step
            elif key == QtCore.Qt.Key_Up:
                dy -= step
            elif key == QtCore.Qt.Key_Down:
                dy += step
            else:
                super(HandSvgWidget, self).keyPressEvent(event)
                return
            self.set_layout_offset(self._layout_selected_id, dx, dy, immediate=True)
            event.accept()
            return
        super(HandSvgWidget, self).keyPressEvent(event)

    def mouseDoubleClickEvent(self, event):  # noqa: N802
        if self._layout_mode:
            event.accept()
            return
        if event.button() == QtCore.Qt.LeftButton:
            self.doubleClicked.emit()
            event.accept()
            return
        super(HandSvgWidget, self).mouseDoubleClickEvent(event)


class _FusionInterfaceDialog(QtWidgets.QDialog):
    """Expert-facing fusion interface and registered-program inspector.

    D139 keeps computational fusion implementations in the audited C++
    registry.  The Program tab exposes the assigned static block and its
    runtime parameters without creating a second editable implementation.
    """

    _PROGRAM_INFO = {
        "relative_abduction_v1": (
            "Historical relative-abduction reconstruction",
            "Three relative inter-finger abduction signals are reconstructed "
            "into four MCP abduction DoFs. Static algebra only; no mass, damping or state."
        ),
        "elastic_chain_v1": (
            "Static elastic-chain abduction reconstruction",
            "Three relative inter-finger abduction signals define a four-finger chain. "
            "Equal restoring springs select the neutral chain translation, then anatomical "
            "limits clamp the result. The spring interpretation is static/kinematic only; "
            "no mass, damping or state is simulated."
        ),
        "neutral_rotation_v1": (
            "Static neutral thumb-base reconstruction",
            "Static mapping: CMC flexion = thumb rotation, CMC abduction = thumb "
            "abduction, and CMC rotation = 0. No dynamic state is used."
        ),
        "opposition_coupling_v1": (
            "Static thumb opposition coupling",
            "Static mapping: CMC flexion = thumb rotation and CMC abduction = thumb "
            "abduction. CMC rotation is the limited linear combination "
            "k_flex·rotation + k_abd·abduction using the parameters below."
        ),
    }

    def __init__(self, scene_view, fusion_id, parent=None):
        # Independent modeless top-level window: it may stay open while the
        # map and calibration table remain interactive.
        super(_FusionInterfaceDialog, self).__init__(None)
        self.setWindowFlags(self.windowFlags() | QtCore.Qt.Window)
        self.setAttribute(QtCore.Qt.WA_DeleteOnClose, True)
        self.setWindowModality(QtCore.Qt.NonModal)
        self._view = scene_view
        self._fusion_id = str(fusion_id)
        self.setWindowTitle("Fusion interface · {}".format(self._fusion_id))
        self.resize(590, 390)

        outer = QtWidgets.QVBoxLayout(self)
        self.summary = QtWidgets.QLabel()
        self.summary.setWordWrap(True)
        outer.addWidget(self.summary)

        self.tabs = QtWidgets.QTabWidget()
        outer.addWidget(self.tabs, 1)

        # ---- Interface tab -------------------------------------------------
        interface_page = QtWidgets.QWidget()
        interface_layout = QtWidgets.QVBoxLayout(interface_page)
        interface_layout.setContentsMargins(6, 6, 6, 6)
        self.table = QtWidgets.QTableWidget(0, 5)
        self.table.setHorizontalHeaderLabels(["Direction", "Label", "Semantic role", "Connected", "Port ID"])
        self.table.setSelectionBehavior(QtWidgets.QAbstractItemView.SelectRows)
        self.table.setSelectionMode(QtWidgets.QAbstractItemView.SingleSelection)
        self.table.horizontalHeader().setStretchLastSection(True)
        interface_layout.addWidget(self.table, 1)
        interface_buttons = QtWidgets.QHBoxLayout()
        self.rename_button = QtWidgets.QPushButton("Rename label…")
        self.delete_button = QtWidgets.QPushButton("Delete unconnected port")
        interface_buttons.addWidget(self.rename_button)
        interface_buttons.addWidget(self.delete_button)
        interface_buttons.addStretch(1)
        interface_layout.addLayout(interface_buttons)
        self.tabs.addTab(interface_page, "Interface")

        # ---- Program tab ---------------------------------------------------
        program_page = QtWidgets.QWidget()
        program_layout = QtWidgets.QVBoxLayout(program_page)
        program_layout.setContentsMargins(8, 8, 8, 8)
        self.program_title = QtWidgets.QLabel()
        title_font = self.program_title.font(); title_font.setBold(True)
        self.program_title.setFont(title_font)
        program_layout.addWidget(self.program_title)
        self.program_description = QtWidgets.QLabel()
        self.program_description.setWordWrap(True)
        self.program_description.setTextInteractionFlags(QtCore.Qt.TextSelectableByMouse)
        program_layout.addWidget(self.program_description)
        self.program_table = QtWidgets.QTableWidget(0, 2)
        self.program_table.setHorizontalHeaderLabels(["Parameter", "Value"])
        self.program_table.verticalHeader().setVisible(False)
        self.program_table.setSelectionMode(QtWidgets.QAbstractItemView.NoSelection)
        self.program_table.setEditTriggers(QtWidgets.QAbstractItemView.NoEditTriggers)
        self.program_table.horizontalHeader().setStretchLastSection(True)
        program_layout.addWidget(self.program_table, 1)
        self.program_note = QtWidgets.QLabel(
            "Program inspection is read-only here. Fusion execution remains the audited "
            "registered static C++ block; arbitrary scripts are not enabled.")
        self.program_note.setWordWrap(True)
        palette = self.program_note.palette()
        palette.setColor(QtGui.QPalette.WindowText, palette.color(QtGui.QPalette.Mid))
        self.program_note.setPalette(palette)
        program_layout.addWidget(self.program_note)
        self.tabs.addTab(program_page, "Program")

        # ---- Window controls ----------------------------------------------
        buttons = QtWidgets.QHBoxLayout()
        self.remove_node_button = QtWidgets.QPushButton("Remove fusion node…")
        buttons.addWidget(self.remove_node_button)
        buttons.addStretch(1)
        self.refresh_button = QtWidgets.QPushButton("Refresh")
        close_button = QtWidgets.QPushButton("Close")
        buttons.addWidget(self.refresh_button)
        buttons.addWidget(close_button)
        outer.addLayout(buttons)

        self.rename_button.clicked.connect(self._rename_selected)
        self.delete_button.clicked.connect(self._delete_selected)
        self.remove_node_button.clicked.connect(self._remove_node)
        self.refresh_button.clicked.connect(self.refresh)
        close_button.clicked.connect(self.close)
        self.table.itemSelectionChanged.connect(self._refresh_actions)
        self.refresh()

    def _snapshot(self):
        if hasattr(self._view, "fusion_node_snapshot"):
            return self._view.fusion_node_snapshot(self._fusion_id)
        return None

    @staticmethod
    def _display_value(value):
        if isinstance(value, bool):
            return "true" if value else "false"
        if isinstance(value, (list, tuple)):
            return ", ".join(str(x) for x in value)
        if value is None:
            return "—"
        return str(value)

    def _refresh_program(self, snapshot):
        self.program_table.setRowCount(0)
        implementation = str(snapshot.get("implementation", "") or "")
        descriptor = dict(snapshot.get("descriptor", {}) or {})
        if not implementation:
            self.program_title.setText("Unconfigured static fusion")
            self.program_description.setText(
                "This draft node has topology/interface state but no computational evaluator assigned. "
                "It may be laid out and wired as a draft, but a connected unconfigured node cannot become authoritative.")
        else:
            title, description = self._PROGRAM_INFO.get(
                implementation,
                (implementation, "Registered static fusion implementation; no GUI-specific description is available."))
            self.program_title.setText("{}  [{}]".format(title, implementation))
            self.program_description.setText(description)

        rows = []
        rows.append(("implementation", implementation or "unconfigured"))
        rows.append(("status", snapshot.get("status", "draft")))
        # Runtime descriptors are intentionally shown verbatim enough to make
        # the currently executing configuration inspectable.  Topology lists
        # are useful context but remain separate from the port table.
        for key in ("inputs", "outputs"):
            if key in descriptor:
                rows.append((key, descriptor.get(key)))
        for key in sorted(descriptor):
            if key in ("type", "inputs", "outputs", "topic"):
                continue
            rows.append((key, descriptor.get(key)))
        if descriptor.get("topic"):
            rows.append(("runtime topic", descriptor.get("topic")))

        for key, value in rows:
            row = self.program_table.rowCount(); self.program_table.insertRow(row)
            self.program_table.setItem(row, 0, QtWidgets.QTableWidgetItem(str(key)))
            self.program_table.setItem(row, 1, QtWidgets.QTableWidgetItem(self._display_value(value)))
        self.program_table.resizeColumnsToContents()
        self.program_table.horizontalHeader().setStretchLastSection(True)

    def refresh(self):
        snapshot = self._snapshot()
        self.table.setRowCount(0)
        if not snapshot:
            self.summary.setText("Fusion node is no longer present in the draft.")
            self.rename_button.setEnabled(False); self.delete_button.setEnabled(False)
            self.remove_node_button.setEnabled(False)
            self._refresh_program({"status": "removed", "implementation": "", "ports": []})
            return
        implementation = snapshot.get("implementation") or "unconfigured"
        self.summary.setText("{} · {} · {}".format(
            snapshot.get("id", self._fusion_id), snapshot.get("status", "draft"), implementation))
        for port in snapshot.get("ports", []):
            row = self.table.rowCount(); self.table.insertRow(row)
            values = [port.get("direction", ""), port.get("label", ""),
                      port.get("semantic", "") or "—",
                      "yes" if port.get("connected") else "no", port.get("id", "")]
            for col, value in enumerate(values):
                item = QtWidgets.QTableWidgetItem(str(value))
                item.setFlags(item.flags() & ~QtCore.Qt.ItemIsEditable)
                self.table.setItem(row, col, item)
        self.table.resizeColumnsToContents()
        self.remove_node_button.setEnabled(bool(getattr(self._view, "graph_edit_mode", False)))
        self.remove_node_button.setToolTip(
            "Remove this node from the editable draft. The active map changes only after Validate -> Activate."
            if self.remove_node_button.isEnabled() else
            "Enable mapping edit mode to remove a fusion node.")
        self._refresh_actions()
        self._refresh_program(snapshot)

    def _selected_port(self):
        rows = self.table.selectionModel().selectedRows() if self.table.selectionModel() else []
        if not rows:
            return None
        row = rows[0].row()
        snapshot = self._snapshot() or {}
        ports = snapshot.get("ports", [])
        return ports[row] if 0 <= row < len(ports) else None

    def _refresh_actions(self):
        port = self._selected_port()
        snapshot = self._snapshot() or {}
        self.rename_button.setEnabled(bool(port))
        # A registered active implementation owns its interface.  Explicit
        # deletion is available only on draft nodes and only after unsnap.
        self.delete_button.setEnabled(bool(port and not port.get("connected") and
                                           snapshot.get("status") == "draft"))

    def _rename_selected(self):
        port = self._selected_port()
        if not port:
            return
        label, ok = QtWidgets.QInputDialog.getText(
            self, "Fusion port label", "Display/hover label:",
            QtWidgets.QLineEdit.Normal, str(port.get("label", "")))
        if not ok:
            return
        try:
            self._view.rename_fusion_port(self._fusion_id, port.get("id", ""), str(label))
        except Exception as exc:
            QtWidgets.QMessageBox.warning(self, "Rename rejected", str(exc))
        self.refresh()

    def _remove_node(self):
        if not hasattr(self._view, "request_remove_fusion_node"):
            return
        if self._view.request_remove_fusion_node(self._fusion_id):
            self.close()
        else:
            self.refresh()

    def _delete_selected(self):
        port = self._selected_port()
        if not port:
            return
        try:
            self._view.delete_fusion_port(self._fusion_id, port.get("id", ""))
        except Exception as exc:
            QtWidgets.QMessageBox.warning(self, "Delete rejected", str(exc))
        self.refresh()


class _DiagnosticDetailsPanel(QtWidgets.QPlainTextEdit):
    """Hidden, wrapped diagnostics pane that never widens the map window."""
    def __init__(self, parent=None):
        super(_DiagnosticDetailsPanel, self).__init__(parent)
        self.setReadOnly(True)
        self.setLineWrapMode(QtWidgets.QPlainTextEdit.WidgetWidth)
        self.setMinimumWidth(0)
        self.setMaximumHeight(96)
        self.setSizePolicy(QtWidgets.QSizePolicy.Ignored, QtWidgets.QSizePolicy.Fixed)
        self.setVisible(False)

    def setText(self, text):
        self.setPlainText(str(text or ""))


class HandMapDialog(QtWidgets.QDialog):
    """Large detachable hand map for precise inspection/selection."""

    sensorClicked = Signal(object)
    sensorHovered = Signal(object)
    xrayChanged = Signal(bool)
    layoutSaved = Signal(str)
    layoutPathChanged = Signal(str)
    mapHidden = Signal()

    def __init__(self, parent=None, mirror: bool = False, xray: bool = False, layout_path: Optional[str] = None):
        super(HandMapDialog, self).__init__(parent)
        self._force_close_requested = False
        self._task_editor_available = True
        self.setWindowTitle("RBM Posture Sensor Map")
        self.resize(560, 720)
        layout = QtWidgets.QVBoxLayout(self)
        layout.setContentsMargins(7, 7, 7, 7)
        layout.setSpacing(4)

        # D145: keep viewing controls global while Layout/Topology become
        # mutually exclusive task tabs.  The hidden checkboxes remain only as
        # compact state controllers for the mature enable/refresh logic.
        self.layout_box = QtWidgets.QCheckBox("Layout", self)
        self.layout_box.setToolTip("Developer layout mode: move sensor/fusion instances only; logical mapping is unchanged")
        self.layout_box.setVisible(False)
        self.layout_box.setEnabled(False)
        self.topology_box = QtWidgets.QCheckBox("Topology", self)
        self.topology_box.setToolTip("Expert DraftGraph mode: edits are validated atomically; active YAML/runtime remains unchanged until commit")
        self.topology_box.setVisible(False)
        self.topology_box.setEnabled(False)

        global_tools = QtWidgets.QHBoxLayout()
        global_tools.setContentsMargins(0, 0, 0, 0)
        global_tools.setSpacing(6)
        self.xray_box = QtWidgets.QCheckBox("X-ray")
        self.xray_box.setChecked(bool(xray))
        self.xray_box.setToolTip("Toggle X-ray hand background")
        global_tools.addWidget(self.xray_box)
        self.ports_box = QtWidgets.QCheckBox("Ports")
        self.ports_box.setToolTip("Show semantic connection ports; labels appear on hover")
        global_tools.addWidget(self.ports_box)
        self.weights_box = QtWidgets.QCheckBox("Weights")
        self.weights_box.setToolTip("Show all direct linear edge weights; selected edges always show their weight")
        global_tools.addWidget(self.weights_box)
        self.fit_view_button = QtWidgets.QPushButton("Fit screen")
        self.fit_view_button.setToolTip("Fit the complete hand/map scene into the current window")
        # Do not let QDialog promote this view helper to a blue default action.
        self.fit_view_button.setAutoDefault(False)
        self.fit_view_button.setDefault(False)
        global_tools.addWidget(self.fit_view_button)
        global_tools.addStretch(1)
        self.topology_status_label = QtWidgets.QLabel("VALID")
        self.topology_status_label.setMinimumWidth(92)
        self.topology_status_label.setAlignment(QtCore.Qt.AlignRight | QtCore.Qt.AlignVCenter)
        self.topology_status_label.setToolTip("DraftGraph validation state")
        global_tools.addWidget(self.topology_status_label, 0)
        self.diagnostic_details_toggle = QtWidgets.QToolButton()
        self.diagnostic_details_toggle.setText("⚠")
        self.diagnostic_details_toggle.setCheckable(True)
        self.diagnostic_details_toggle.setToolTip("Show/hide DraftGraph validation details")
        self.diagnostic_details_toggle.setVisible(False)
        global_tools.addWidget(self.diagnostic_details_toggle, 0)
        layout.addLayout(global_tools)

        self.editor_tabs = QtWidgets.QTabBar()
        self.editor_tabs.setExpanding(False)
        self.editor_tabs.setUsesScrollButtons(False)
        self.editor_tabs.addTab("Layout")
        self.editor_tabs.addTab("Topology")
        self.editor_tabs.setTabToolTip(0, "Edit visual sensor/fusion placement; logical mapping is unchanged")
        self.editor_tabs.setTabToolTip(1, "Edit mapping topology, noodles, weights and fusion-node interfaces")
        # Topology is the safer/default kinematic editor: selecting bodies does
        # not move them unless Layout is explicitly chosen.
        self.editor_tabs.setCurrentIndex(1)
        layout.addWidget(self.editor_tabs)

        self.editor_stack = QtWidgets.QStackedWidget()

        # Layout task page -------------------------------------------------
        layout_page = QtWidgets.QWidget()
        layout_page_box = QtWidgets.QVBoxLayout(layout_page)
        layout_page_box.setContentsMargins(0, 0, 0, 0)
        layout_page_box.setSpacing(3)
        layout_transform_row = QtWidgets.QHBoxLayout()
        layout_transform_row.setContentsMargins(0, 0, 0, 0)
        layout_transform_row.setSpacing(4)
        active_caption = QtWidgets.QLabel("Active:")
        quiet_palette = active_caption.palette()
        quiet_palette.setColor(QtGui.QPalette.WindowText, quiet_palette.color(QtGui.QPalette.Mid))
        active_caption.setPalette(quiet_palette)
        layout_transform_row.addWidget(active_caption)
        self.layout_selected = QtWidgets.QLabel("—")
        self.layout_selected.setMinimumWidth(116)
        self.layout_selected.setToolTip("Selected SVG semantic id")
        self.layout_selected.setPalette(quiet_palette)
        layout_transform_row.addWidget(self.layout_selected)
        self.layout_x = QtWidgets.QDoubleSpinBox(); self.layout_x.setRange(-1000.0,1000.0); self.layout_x.setDecimals(1); self.layout_x.setSingleStep(0.5); self.layout_x.setPrefix("dx "); self.layout_x.setMaximumWidth(88)
        self.layout_y = QtWidgets.QDoubleSpinBox(); self.layout_y.setRange(-1000.0,1000.0); self.layout_y.setDecimals(1); self.layout_y.setSingleStep(0.5); self.layout_y.setPrefix("dy "); self.layout_y.setMaximumWidth(88)
        self.layout_rotation = QtWidgets.QDoubleSpinBox(); self.layout_rotation.setRange(-180.0,180.0); self.layout_rotation.setDecimals(1); self.layout_rotation.setSingleStep(1.0); self.layout_rotation.setSuffix("°"); self.layout_rotation.setPrefix("rot "); self.layout_rotation.setMaximumWidth(92)
        layout_transform_row.addWidget(self.layout_x)
        layout_transform_row.addWidget(self.layout_y)
        layout_transform_row.addWidget(self.layout_rotation)
        layout_transform_row.addStretch(1)
        layout_page_box.addLayout(layout_transform_row)

        path_tools = QtWidgets.QHBoxLayout()
        path_tools.setContentsMargins(0, 0, 0, 0)
        path_tools.setSpacing(3)
        self.layout_path_label = QtWidgets.QLabel("Layout:")
        self.layout_path_label.setPalette(quiet_palette)
        self.layout_path_edit = QtWidgets.QLineEdit()
        self.layout_path_edit.setReadOnly(True)
        self.layout_path_edit.setFrame(False)
        self.layout_path_edit.setToolTip("Active SVG layout profile")
        path_palette = self.layout_path_edit.palette()
        path_palette.setColor(QtGui.QPalette.Text, path_palette.color(QtGui.QPalette.Mid))
        path_palette.setColor(QtGui.QPalette.Base, QtCore.Qt.transparent)
        self.layout_path_edit.setPalette(path_palette)
        self.layout_path_edit.setStyleSheet("QLineEdit { background: transparent; border: 0px; padding: 0px; }")
        path_tools.addWidget(self.layout_path_label)
        path_tools.addWidget(self.layout_path_edit, 1)
        self.layout_reset = QtWidgets.QPushButton("Reset")
        self.layout_load = QtWidgets.QPushButton("Load…")
        self.layout_save = QtWidgets.QPushButton("Save active")
        self.layout_export = QtWidgets.QPushButton("Export…")
        self.layout_revert = QtWidgets.QPushButton("Revert")
        self.layout_reset.setToolTip("Set all visual layout offsets/rotations to the SVG baseline (unsaved)")
        self.layout_load.setToolTip("Load a layout profile and make it the active path")
        self.layout_save.setToolTip("Save the current visual layout to the active path")
        self.layout_export.setToolTip("Export a copy without changing the active path")
        self.layout_revert.setToolTip("Discard unsaved layout changes and reload the active path")
        for button in (self.layout_reset,self.layout_load,self.layout_save,self.layout_export,self.layout_revert):
            path_tools.addWidget(button)
        layout_page_box.addLayout(path_tools)
        self.editor_stack.addWidget(layout_page)

        # Topology task page -----------------------------------------------
        topology_page = QtWidgets.QWidget()
        topology_page_box = QtWidgets.QVBoxLayout(topology_page)
        topology_page_box.setContentsMargins(0, 0, 0, 0)
        topology_page_box.setSpacing(3)
        topology_tools = QtWidgets.QHBoxLayout()
        topology_tools.setContentsMargins(0, 0, 0, 0)
        topology_tools.setSpacing(3)
        self.add_fusion_button = QtWidgets.QPushButton("+ Fusion")
        self.add_fusion_button.setToolTip(
            "Insert a registered fusion primitive (typed ports) or an unconfigured draft node")
        self.add_fusion_button.setEnabled(False)
        topology_tools.addWidget(self.add_fusion_button)
        topology_hint = QtWidgets.QLabel("Drag between ports to connect · select noodle/weight to edit")
        topology_hint_palette = topology_hint.palette()
        topology_hint_palette.setColor(QtGui.QPalette.WindowText, topology_hint_palette.color(QtGui.QPalette.Mid))
        topology_hint.setPalette(topology_hint_palette)
        topology_tools.addWidget(topology_hint)
        topology_tools.addStretch(1)
        topology_page_box.addLayout(topology_tools)

        # Retained as a compatibility controller but intentionally not exposed:
        # persistent graph revert/validate/save belongs to the main Kinematic
        # Mapping tab, not to this spatial editor window.
        self.topology_revert = QtWidgets.QPushButton("Revert draft", topology_page)
        self.topology_revert.setToolTip("Discard in-memory topology changes and mirror the active runtime/YAML again")
        self.topology_revert.setVisible(False)
        self.topology_revert.setEnabled(False)

        self._fusion_descriptors = {}
        self._fusion_windows = {}
        self.fusion_box = QtWidgets.QGroupBox("Fusion inspector")
        fusion_layout = QtWidgets.QHBoxLayout(self.fusion_box)
        fusion_layout.setContentsMargins(6, 3, 6, 3)
        self.fusion_info = QtWidgets.QLabel("Select a fusion node")
        self.fusion_info.setTextInteractionFlags(QtCore.Qt.TextSelectableByMouse)
        self.fusion_info.setWordWrap(True)
        fusion_layout.addWidget(self.fusion_info, 1)
        self.fusion_interface_button = QtWidgets.QPushButton("Interface…")
        self.fusion_interface_button.setToolTip("Open the selected fusion node port/interface window")
        fusion_layout.addWidget(self.fusion_interface_button)
        self.fusion_box.setVisible(False)
        topology_page_box.addWidget(self.fusion_box)
        self.editor_stack.addWidget(topology_page)
        self.editor_stack.setCurrentIndex(self.editor_tabs.currentIndex())
        layout.addWidget(self.editor_stack)

        # Mapping-graph persistence is deliberately owned by the main
        # Kinematic Mapping tab.  Keep these hidden compatibility controls so
        # the established loader/status plumbing remains available internally.
        self.scene_status = QtWidgets.QLabel("Scene: initialising", self)
        self.scene_status.setVisible(False)
        self.graph_path_edit = QtWidgets.QLineEdit(self)
        self.graph_path_edit.setReadOnly(True)
        self.graph_path_edit.setVisible(False)
        self.graph_path_edit.setToolTip("Versioned semantic mapping graph; persistence is handled in the main Kinematic Mapping tab")
        self.graph_load = QtWidgets.QPushButton("Load graph…", self)
        self.graph_import = QtWidgets.QPushButton("Import .map", self)
        self.graph_reload = QtWidgets.QPushButton("Reload", self)
        for hidden_graph_control in (self.graph_load, self.graph_import, self.graph_reload):
            hidden_graph_control.setVisible(False)
        self.graph_import.setToolTip("Legacy compatibility import; normal graph persistence lives in the main Kinematic Mapping tab")
        # D128: construct the Graphics View without this dialog as QObject parent
        # first.  If provider-specific QtSvg construction fails, no half-built
        # child widget can leak over the toolbar before the mature SVG fallback
        # is installed.
        try:
            scene_view = HandGraphSceneView(None, mirror=mirror, xray=xray)
            scene_view.setParent(self)
            self.view = scene_view
            self._scene_mode = "QGraphics/YAML"
        except Exception as exc:
            traceback.print_exc()
            self.view = HandSvgWidget(self, mirror=mirror, xray=xray)
            self._scene_mode = "SVG fallback"
            self._scene_error = str(exc)
        status_colour = str(theme_value(getattr(self.view, "_theme", {}),
                                        "diagnostic", "status_text_colour", "#111111ff"))
        if status_colour.startswith("#") and len(status_colour) == 9:
            status_colour = status_colour[:7]
        self.topology_status_label.setStyleSheet("QLabel { color: %s; }" % status_colour)
        if layout_path:
            self.view.set_layout_path(layout_path, reload=True)
        self.layout_path_edit.setText(self.view.layout_path)
        if hasattr(self.view, "graph_path"):
            self.graph_path_edit.setText(self.view.graph_path)
            self.graph_load.clicked.connect(self._load_graph)
            self.graph_import.clicked.connect(self._import_legacy_map)
            self.graph_reload.clicked.connect(self._reload_graph)
        else:
            self.graph_path_edit.setText("—")
            self.graph_load.setEnabled(False)
            self.graph_import.setEnabled(False)
            self.graph_reload.setEnabled(False)
        self._refresh_graph_status()
        self.view.setMinimumSize(360, 500)
        layout.addWidget(self.view, 1)
        self._layout_spin_guard = False
        self._hover_text = None
        self._active_text = None
        interaction_row = QtWidgets.QHBoxLayout()
        interaction_row.setContentsMargins(0, 0, 0, 0)
        interaction_row.setSpacing(12)
        self.active_label = QtWidgets.QLabel("Active: -")
        self.active_label.setAlignment(QtCore.Qt.AlignLeft | QtCore.Qt.AlignVCenter)
        self.active_label.setToolTip("Activated semantic object or connection")
        self.interaction_separator = QtWidgets.QLabel("|")
        self.interaction_separator.setAlignment(QtCore.Qt.AlignCenter)
        self.hover_label = QtWidgets.QLabel("Hover: -")
        self.hover_label.setAlignment(QtCore.Qt.AlignLeft | QtCore.Qt.AlignVCenter)
        self.hover_label.setToolTip("Hovered semantic object or connection")
        # Keep the interaction strip at one stable line height.  This prevents
        # transient hover text from making the dialog jump vertically.
        line_height = max(self.active_label.fontMetrics().height(),
                          self.hover_label.fontMetrics().height()) + 4
        for interaction_widget in (self.active_label, self.interaction_separator, self.hover_label):
            interaction_widget.setFixedHeight(line_height)
            interaction_widget.setSizePolicy(QtWidgets.QSizePolicy.Preferred, QtWidgets.QSizePolicy.Fixed)
        separator_palette = self.interaction_separator.palette()
        separator_palette.setColor(QtGui.QPalette.WindowText, separator_palette.color(QtGui.QPalette.Mid))
        self.interaction_separator.setPalette(separator_palette)
        interaction_row.addWidget(self.active_label, 0)
        interaction_row.addWidget(self.interaction_separator, 0)
        interaction_row.addWidget(self.hover_label, 0)
        interaction_row.addStretch(1)
        layout.addLayout(interaction_row)
        self.activity_label = _DiagnosticDetailsPanel(self)
        self.activity_label.setToolTip("DraftGraph activity/validation details")
        details_bg = str(theme_value(getattr(self.view, "_theme", {}),
                                     "diagnostic", "details_background", "#f4f4f4ff"))
        if details_bg.startswith("#") and len(details_bg) == 9:
            details_bg = details_bg[:7]
        self.activity_label.setStyleSheet("QPlainTextEdit { background: %s; }" % details_bg)
        layout.addWidget(self.activity_label)
        self.diagnostic_details_toggle.toggled.connect(self.activity_label.setVisible)
        self.xray_box.toggled.connect(self.view.set_xray)
        self.xray_box.toggled.connect(self.xrayChanged.emit)
        self.view.sensorClicked.connect(self.sensorClicked.emit)
        self.view.sensorHovered.connect(self.sensorHovered.emit)
        self.view.elementHovered.connect(self._set_hover_label)
        if hasattr(self.view, "elementActivated"):
            self.view.elementActivated.connect(self._set_active_label)
        self.editor_tabs.currentChanged.connect(self._editor_tab_changed)
        self.layout_box.toggled.connect(self._toggle_layout_mode)
        self.layout_box.toggled.connect(self._refresh_layout_controls)
        self.topology_box.toggled.connect(self._toggle_topology_mode)
        self.add_fusion_button.clicked.connect(self._add_draft_fusion)
        self.topology_revert.clicked.connect(self._revert_topology_draft)
        self.ports_box.toggled.connect(self.view.set_ports_visible)
        if hasattr(self.view, "set_weights_visible"):
            self.weights_box.toggled.connect(self.view.set_weights_visible)
        else:
            self.weights_box.setEnabled(False)
        if hasattr(self.view, "fit_scene"):
            self.fit_view_button.clicked.connect(self.view.fit_scene)
        else:
            self.fit_view_button.setEnabled(False)
        self.layout_x.valueChanged.connect(self._layout_spin_changed)
        self.layout_y.valueChanged.connect(self._layout_spin_changed)
        self.layout_rotation.valueChanged.connect(self._layout_spin_changed)
        self.layout_reset.clicked.connect(self._reset_layout)
        self.layout_load.clicked.connect(self._load_layout)
        self.layout_save.clicked.connect(self._save_layout)
        self.layout_export.clicked.connect(self._export_layout)
        self.layout_revert.clicked.connect(self._revert_layout)
        self.view.layoutSelectionChanged.connect(self._on_layout_selection)
        self.view.layoutTransformChanged.connect(self._on_layout_transform)
        self.view.layoutDirtyChanged.connect(self._on_layout_dirty)
        if hasattr(self.view, "topologyDirtyChanged"):
            self.view.topologyDirtyChanged.connect(self._on_topology_dirty)
            self.view.topologyStatusChanged.connect(self._on_topology_status)
            self.view.fusionNodeChanged.connect(self._open_fusion_interface)
            self.fusion_interface_button.clicked.connect(
                lambda: self._open_fusion_interface(self.view._layout_selected_id))
        else:
            self.topology_box.setEnabled(False)
            self.add_fusion_button.setEnabled(False)
            self.topology_revert.setEnabled(False)
            self.fusion_interface_button.setEnabled(False)
        self._topology_status = "runtime topology mirrored"
        self.editor_stack.setCurrentIndex(self.editor_tabs.currentIndex())
        self._refresh_layout_controls()
        self._refresh_topology_controls()

    def closeEvent(self, event):  # noqa: N802
        # Normal close/Esc hides the mapping surface instead of destroying it.
        # Fusion-interface windows are top-level and may remain open; they keep
        # using this scene/model as their backing context.  Plugin shutdown uses
        # force_close() to tear down both deterministically.
        if not self._force_close_requested:
            self.hide()
            self.mapHidden.emit()
            event.ignore()
            return
        for dialog in list(self._fusion_windows.values()):
            try:
                dialog.close()
            except RuntimeError:
                pass
        self._fusion_windows.clear()
        super(HandMapDialog, self).closeEvent(event)

    def force_close(self) -> None:
        self._force_close_requested = True
        try:
            self.close()
        finally:
            self._force_close_requested = False

    def set_published_sensors(self, sensor_names) -> None:
        if hasattr(self.view, "set_published_sensors"):
            self.view.set_published_sensors(sensor_names)

    def _editor_tab_changed(self, index: int) -> None:
        """Switch the visible editor task without creating a second scene/model."""
        index = 0 if int(index) <= 0 else 1
        self.editor_stack.setCurrentIndex(index)
        if not self._task_editor_available:
            self.layout_box.blockSignals(True); self.layout_box.setChecked(False); self.layout_box.blockSignals(False)
            self.topology_box.blockSignals(True); self.topology_box.setChecked(False); self.topology_box.blockSignals(False)
            self.view.set_layout_mode(False)
            if hasattr(self.view, "set_graph_edit_mode"):
                self.view.set_graph_edit_mode(False)
            self._refresh_layout_controls(); self._refresh_topology_controls()
            return
        layout_mode = index == 0
        topology_mode = index == 1
        self.layout_box.blockSignals(True); self.layout_box.setChecked(layout_mode); self.layout_box.blockSignals(False)
        self.topology_box.blockSignals(True); self.topology_box.setChecked(topology_mode); self.topology_box.blockSignals(False)
        self.view.set_layout_mode(layout_mode)
        if hasattr(self.view, "set_graph_edit_mode"):
            self.view.set_graph_edit_mode(topology_mode)
        self._refresh_layout_controls(); self._refresh_topology_controls()

    def _toggle_layout_mode(self, enabled: bool) -> None:
        enabled = bool(enabled and self.layout_box.isEnabled())
        if enabled and self.editor_tabs.currentIndex() != 0:
            self.editor_tabs.setCurrentIndex(0)
            return
        self.view.set_layout_mode(enabled)
        if enabled and hasattr(self.view, "set_graph_edit_mode"):
            self.view.set_graph_edit_mode(False)
        self._refresh_layout_controls(); self._refresh_topology_controls()

    def _toggle_topology_mode(self, enabled: bool) -> None:
        enabled = bool(enabled and self.topology_box.isEnabled())
        if enabled and self.editor_tabs.currentIndex() != 1:
            self.editor_tabs.setCurrentIndex(1)
            return
        if hasattr(self.view, "set_graph_edit_mode"):
            self.view.set_graph_edit_mode(enabled)
        if enabled:
            self.view.set_layout_mode(False)
        self._refresh_layout_controls(); self._refresh_topology_controls()

    def _refresh_topology_controls(self, unused=None) -> None:
        active = bool(self.topology_box.isEnabled() and self.topology_box.isChecked())
        dirty = bool(getattr(self.view, "topology_dirty", False))
        self.add_fusion_button.setEnabled(active)
        self.topology_revert.setEnabled(dirty)

    def _on_topology_dirty(self, dirty: bool) -> None:
        self._refresh_topology_controls()
        self._update_window_title()

    def _on_topology_status(self, status) -> None:
        self._topology_status = str(status or "")
        text = self._topology_status or "runtime topology mirrored"
        upper = text.upper()
        if "INVALID" in upper or "REFUSED" in upper:
            short = "INVALID"
        elif "MODEL-UNBOUND" in upper:
            short = "MODEL-UNBOUND"
        elif "INCOMPLETE" in upper:
            short = "INCOMPLETE"
        elif "DRAFT" in upper:
            short = "DRAFT"
        else:
            short = "VALID"
        self.topology_status_label.setText(short)
        self.topology_status_label.setToolTip(text)
        self.activity_label.setText(text)
        self.activity_label.setToolTip(text)
        needs_attention = short in ("INVALID", "INCOMPLETE", "MODEL-UNBOUND")
        self.diagnostic_details_toggle.setVisible(needs_attention)
        if not needs_attention:
            self.diagnostic_details_toggle.setChecked(False)
            self.activity_label.setVisible(False)
        self._refresh_graph_status()

    def _add_draft_fusion(self) -> None:
        """Offer existing registered fusion kernels before a blank draft block."""
        try:
            menu = QtWidgets.QMenu(self)
            options = (self.view.fusion_creation_options()
                       if hasattr(self.view, "fusion_creation_options") else [])
            for spec in options:
                action = menu.addAction(str(spec.get("label", spec.get("type", "Fusion"))))
                action.setData(str(spec.get("type", "") or ""))
                action.setToolTip("Registered implementation: {}".format(spec.get("type", "")))
            if options:
                menu.addSeparator()
            blank = menu.addAction("Unconfigured draft fusion")
            blank.setData("")
            origin = self.add_fusion_button.mapToGlobal(
                QtCore.QPoint(0, self.add_fusion_button.height()))
            selected = menu.exec_(origin)
            if selected is None:
                return
            fusion_type = str(selected.data() or "")
            # Both creation functions emit fusionNodeChanged, which is already
            # connected to _open_fusion_interface(); never open it twice here.
            if fusion_type and hasattr(self.view, "add_registered_fusion_node"):
                self.view.add_registered_fusion_node(fusion_type)
            else:
                self.view.add_draft_fusion_node()
        except Exception as exc:
            QtWidgets.QMessageBox.warning(self, "Fusion node creation failed", str(exc))

    def _revert_topology_draft(self) -> None:
        if not hasattr(self.view, "revert_topology_draft"):
            return
        if getattr(self.view, "topology_dirty", False):
            answer = QtWidgets.QMessageBox.question(
                self, "Revert topology draft", "Discard the in-memory topology changes?",
                QtWidgets.QMessageBox.Discard | QtWidgets.QMessageBox.Cancel,
                QtWidgets.QMessageBox.Cancel)
            if answer != QtWidgets.QMessageBox.Discard:
                return
        self.view.revert_topology_draft()
        self._refresh_topology_controls()

    def _open_fusion_interface(self, fusion_id) -> None:
        fusion_id = str(fusion_id or "")
        if not fusion_id.startswith("fusion_") or not hasattr(self.view, "fusion_node_snapshot"):
            return
        if not self.view.fusion_node_snapshot(fusion_id):
            return
        existing = self._fusion_windows.get(fusion_id)
        if existing is not None:
            try:
                existing.refresh()
                existing.show(); existing.raise_(); existing.activateWindow()
                return
            except RuntimeError:
                self._fusion_windows.pop(fusion_id, None)
        dialog = _FusionInterfaceDialog(self.view, fusion_id, None)
        self._fusion_windows[fusion_id] = dialog
        dialog.destroyed.connect(lambda unused=None, fid=fusion_id: self._fusion_windows.pop(fid, None))
        dialog.show(); dialog.raise_(); dialog.activateWindow()
        self._refresh_fusion_inspector()

    def set_fusion_descriptors(self, descriptors) -> None:
        self._fusion_descriptors = dict(descriptors or {})
        if hasattr(self.view, "set_fusion_descriptors"):
            self.view.set_fusion_descriptors(self._fusion_descriptors)
        self._refresh_fusion_inspector()
        self._refresh_graph_status()

    def _refresh_graph_status(self) -> None:
        if hasattr(self.view, "graph_status"):
            match = bool(getattr(self.view, "graph_matches_runtime", False))
            pending = bool(getattr(self.view, "legacy_import_pending", False))
            suffix = "PASS" if match else "CHECK"
            if pending and match:
                suffix = "PASS · import pending"
            self.scene_status.setText("Scene: {} · {}".format(self._scene_mode, suffix))
            status = str(getattr(self.view, "graph_status", ""))
            legacy = str(getattr(self.view, "legacy_mapping_status", ""))
            tooltip = status if not legacy or legacy in status else status + "\n" + legacy
            self.scene_status.setToolTip(tooltip)
            self.graph_path_edit.setToolTip(tooltip + "\nActive YAML graph profile")
            self.graph_import.setEnabled(bool(pending))
        else:
            self.scene_status.setText("Scene: {}".format(self._scene_mode))
            self.scene_status.setToolTip(getattr(self, "_scene_error", "Graphics View unavailable"))
            self.graph_import.setEnabled(False)

    def set_legacy_mapping_path(self, path: str, transposed: bool = False) -> None:
        if hasattr(self.view, "set_legacy_mapping_path"):
            self.view.set_legacy_mapping_path(path, transposed=transposed)
        self._refresh_graph_status()

    def _import_legacy_map(self) -> None:
        if not hasattr(self.view, "commit_legacy_import"):
            return
        answer = QtWidgets.QMessageBox.question(
            self, "Import legacy mapping",
            "Persist the numerically equivalent direct mapping into the active YAML graph?\n\n"
            "This editor action does not switch the running remapper authority. A timestamped YAML backup is created first.",
            QtWidgets.QMessageBox.Yes | QtWidgets.QMessageBox.No, QtWidgets.QMessageBox.No,
        )
        if answer != QtWidgets.QMessageBox.Yes:
            return
        try:
            path = self.view.commit_legacy_import()
            self.graph_path_edit.setText(path)
            self._refresh_graph_status()
        except Exception as exc:
            QtWidgets.QMessageBox.warning(self, "Legacy mapping import failed", str(exc))

    def _load_graph(self) -> None:
        start = self.graph_path_edit.text() or os.path.expanduser("~/.ros/rbm_posture")
        path, _ = QtWidgets.QFileDialog.getOpenFileName(
            self, "Load posture mapping graph", start, "YAML (*.yaml *.yml);;All files (*)"
        )
        if not path:
            return
        try:
            self.view.set_graph_path(path, reload=True)
            self.graph_path_edit.setText(self.view.graph_path)
            self._refresh_graph_status()
        except Exception as exc:
            QtWidgets.QMessageBox.warning(self, "Invalid mapping graph", str(exc))

    def _reload_graph(self) -> None:
        try:
            self.view.reload_graph()
            self.graph_path_edit.setText(self.view.graph_path)
            self._refresh_graph_status()
        except Exception as exc:
            QtWidgets.QMessageBox.warning(self, "Invalid mapping graph", str(exc))

    def _refresh_fusion_inspector(self) -> None:
        element_id = str(self.view._layout_selected_id or "")
        snapshot = self.view.fusion_node_snapshot(element_id) if hasattr(self.view, "fusion_node_snapshot") else None
        descriptor = self._fusion_descriptors.get(element_id)
        if not snapshot and not descriptor:
            self.fusion_box.setVisible(False)
            self.fusion_info.setText("Select a fusion node")
            return
        if snapshot:
            parts = [str(snapshot.get("implementation") or "unconfigured"),
                     str(snapshot.get("status", "draft")),
                     "{} ports".format(len(snapshot.get("ports", [])))]
            self.fusion_info.setText(" · ".join(parts))
            self.fusion_info.setToolTip("Port names are shown on hover or in Interface…")
        else:
            parts = [str(descriptor.get("type", "unknown"))]
            inputs = descriptor.get("inputs", []); outputs = descriptor.get("outputs", [])
            if inputs or outputs:
                parts.append("{}→{}".format(len(inputs), len(outputs)))
            self.fusion_info.setText(" · ".join(parts))
        self.fusion_interface_button.setEnabled(bool(snapshot) and bool(self._task_editor_available))
        self.fusion_box.setVisible(True)

    def set_layout_path(self, path: str) -> None:
        self.view.set_layout_path(path, reload=True)
        self.layout_path_edit.setText(self.view.layout_path)
        self._on_layout_selection(self.view._layout_selected_id)

    def set_task_editor_available(self, available: bool) -> None:
        """Gate mutation tasks while keeping the map fully useful for inspection."""
        available = bool(available)
        self._task_editor_available = available
        self.set_layout_available(available)
        # Outside the Kinematic expert task this window is intentionally a pure
        # inspection surface.  Hide, rather than grey, the editor tabs/pages so
        # a novice is not invited to controls that cannot currently act.
        self.editor_tabs.setVisible(available)
        self.editor_stack.setVisible(available)
        # X-ray, ports, weights and view navigation are inspection aids and stay
        # available in Calibration/HW tasks.
        self.ports_box.setEnabled(True)
        self.weights_box.setEnabled(hasattr(self.view, "set_weights_visible"))
        self.fit_view_button.setEnabled(hasattr(self.view, "fit_scene"))
        # Hidden legacy graph controls remain internal compatibility plumbing.
        self.graph_load.setEnabled(available)
        self.graph_reload.setEnabled(available)
        if not available:
            self.graph_import.setEnabled(False)
        else:
            self._refresh_graph_status()
        self._refresh_fusion_inspector()

    def set_layout_available(self, available: bool) -> None:
        available = bool(available)
        graph_edit_supported = hasattr(self.view, "set_graph_edit_available")
        self.layout_box.setEnabled(available)
        self.topology_box.setEnabled(available and graph_edit_supported)
        self.editor_tabs.setTabEnabled(0, available)
        self.editor_tabs.setTabEnabled(1, available and graph_edit_supported)
        self.view.set_layout_available(available)
        if graph_edit_supported:
            self.view.set_graph_edit_available(available)
        if not available:
            self.layout_box.blockSignals(True); self.layout_box.setChecked(False); self.layout_box.blockSignals(False)
            self.topology_box.blockSignals(True); self.topology_box.setChecked(False); self.topology_box.blockSignals(False)
            self.view.set_layout_mode(False)
            if hasattr(self.view, "set_graph_edit_mode"):
                self.view.set_graph_edit_mode(False)
        else:
            self._editor_tab_changed(self.editor_tabs.currentIndex())
        self._refresh_layout_controls(); self._refresh_topology_controls()

    def _refresh_layout_controls(self, unused=None) -> None:
        active = bool(self.layout_box.isChecked() and self.layout_box.isEnabled())
        selected = bool(self.view._layout_selected_id)
        self.layout_selected.setEnabled(active)
        self.layout_x.setEnabled(active and selected)
        self.layout_y.setEnabled(active and selected)
        self.layout_rotation.setEnabled(active and selected)
        self.layout_reset.setEnabled(active)
        self.layout_load.setEnabled(active)
        self.layout_save.setEnabled(active and self.view.layout_dirty)
        self.layout_export.setEnabled(active)
        self.layout_revert.setEnabled(active and self.view.layout_dirty)

    def _on_layout_selection(self, element_id) -> None:
        self.layout_selected.setText(str(element_id) if element_id else "—")
        if element_id:
            dx, dy, rotation = self.view.layout_transform(str(element_id))
            self._on_layout_transform(str(element_id), dx, dy, rotation)
        self._refresh_fusion_inspector()
        self._refresh_layout_controls()

    def _on_layout_transform(self, element_id, dx: float, dy: float, rotation: float) -> None:
        if str(element_id or "") != str(self.view._layout_selected_id or ""):
            return
        self._layout_spin_guard = True
        try:
            self.layout_x.setValue(float(dx))
            self.layout_y.setValue(float(dy))
            self.layout_rotation.setValue(float(rotation))
        finally:
            self._layout_spin_guard = False

    def _layout_spin_changed(self, unused=None) -> None:
        if self._layout_spin_guard or not self.view._layout_selected_id:
            return
        self.view.set_layout_transform(
            self.view._layout_selected_id,
            self.layout_x.value(), self.layout_y.value(), self.layout_rotation.value(),
            immediate=True,
        )

    def _update_window_title(self) -> None:
        flags = []
        if self.view.layout_dirty:
            flags.append("layout")
        if bool(getattr(self.view, "topology_dirty", False)):
            flags.append("topology draft")
        suffix = " * " + ", ".join(flags) if flags else ""
        self.setWindowTitle("RBM Posture Sensor Map" + suffix)

    def _on_layout_dirty(self, dirty: bool) -> None:
        self._refresh_layout_controls()
        self._update_window_title()

    def _confirm_discard_unsaved(self) -> bool:
        if not self.view.layout_dirty:
            return True
        result = QtWidgets.QMessageBox.question(
            self, "Unsaved hand layout",
            "Discard the current unsaved layout changes?",
            QtWidgets.QMessageBox.Discard | QtWidgets.QMessageBox.Cancel,
            QtWidgets.QMessageBox.Cancel,
        )
        return result == QtWidgets.QMessageBox.Discard

    def _reset_layout(self) -> None:
        self.view.reset_layout()
        self._on_layout_selection(self.view._layout_selected_id)
        self.activity_label.setText("Layout reset to SVG baseline (unsaved)")
        self._refresh_layout_controls()

    def _load_layout(self) -> None:
        if not self._confirm_discard_unsaved():
            return
        start = self.view.layout_path if self.view.layout_path else os.path.expanduser("~")
        path, _ = QtWidgets.QFileDialog.getOpenFileName(
            self, "Load SVG layout profile", start,
            "RBM layout JSON (*.json);;All files (*)",
        )
        if not path:
            return
        self.view.set_layout_path(path, reload=True)
        self.layout_path_edit.setText(self.view.layout_path)
        self.layoutPathChanged.emit(self.view.layout_path)
        self._on_layout_selection(self.view._layout_selected_id)
        self.activity_label.setText("Loaded layout: {}".format(self.view.layout_path))
        self._refresh_layout_controls()

    def _save_layout(self) -> None:
        path = self.view.save_layout()
        self.layout_path_edit.setText(path)
        self.layoutPathChanged.emit(path)
        self.layoutSaved.emit(str(path))
        self.activity_label.setText("Saved layout: {}".format(path))
        self._refresh_layout_controls()

    def _export_layout(self) -> None:
        start = os.path.dirname(self.view.layout_path) if self.view.layout_path else os.path.expanduser("~")
        path, _ = QtWidgets.QFileDialog.getSaveFileName(
            self, "Export SVG layout profile", os.path.join(start, "hand_layout.json"),
            "RBM layout JSON (*.json);;All files (*)",
        )
        if not path:
            return
        try:
            exported = self.view.export_layout(path)
            self.activity_label.setText("Exported layout: {}".format(exported))
        except Exception as exc:
            QtWidgets.QMessageBox.critical(self, "Layout export failed", str(exc))

    def _revert_layout(self) -> None:
        self.view.revert_layout()
        self._on_layout_selection(self.view._layout_selected_id)
        self.activity_label.setText("Reverted unsaved layout changes")
        self._refresh_layout_controls()

    def closeEvent(self, event):  # noqa: N802
        if bool(getattr(self.view, "topology_dirty", False)):
            result = QtWidgets.QMessageBox.question(
                self, "Unsaved topology draft",
                "Discard the in-memory topology draft?\n\nD138 intentionally does not write topology edits to the active YAML yet.",
                QtWidgets.QMessageBox.Discard | QtWidgets.QMessageBox.Cancel,
                QtWidgets.QMessageBox.Cancel)
            if result != QtWidgets.QMessageBox.Discard:
                event.ignore(); return
            self.view.revert_topology_draft()
        if self.view.layout_dirty:
            result = QtWidgets.QMessageBox.question(
                self, "Unsaved hand layout",
                "Save the SVG layout offsets before closing?",
                QtWidgets.QMessageBox.Save | QtWidgets.QMessageBox.Discard | QtWidgets.QMessageBox.Cancel,
                QtWidgets.QMessageBox.Save,
            )
            if result == QtWidgets.QMessageBox.Cancel:
                event.ignore(); return
            if result == QtWidgets.QMessageBox.Save:
                try:
                    self._save_layout()
                except Exception as exc:
                    QtWidgets.QMessageBox.critical(self, "Layout save failed", str(exc))
                    event.ignore(); return
            else:
                self.view.revert_layout()
        super(HandMapDialog, self).closeEvent(event)

    @staticmethod
    def _set_interaction_text(label, prefix, value, colour) -> None:
        colour = str(colour or "#111111ff")
        if colour.startswith("#") and len(colour) == 9:
            colour = colour[:7]
        palette = label.palette()
        palette.setColor(QtGui.QPalette.WindowText, QtGui.QColor(colour))
        label.setPalette(palette)
        label.setText("{}: {}".format(prefix, value) if value else "{}: -".format(prefix))

    def _refresh_interaction_label(self) -> None:
        theme = getattr(self.view, "_theme", {})
        # Active and hover are deliberately shown simultaneously.  The active
        # object stays first in the stronger blue; transient hover sits beside
        # it in the lighter blue instead of hiding the selection.
        self._set_interaction_text(
            self.active_label, "Active", self._active_text,
            theme_value(theme, "sensor", "active_colour", "#287fb8"))
        self._set_interaction_text(
            self.hover_label, "Hover", self._hover_text,
            theme_value(theme, "sensor", "hover_colour", "#78c7e8"))

    def _set_hover_label(self, label) -> None:
        self._hover_text = str(label) if label else None
        self._refresh_interaction_label()

    def _set_active_label(self, label) -> None:
        self._active_text = str(label) if label else None
        self._refresh_interaction_label()

    def set_selected_sensor(self, sensor: Optional[str]) -> None:
        self.view.set_selected_sensor(sensor)

    def set_hovered_sensor(self, sensor: Optional[str]) -> None:
        self.view.set_hovered_sensor(sensor)
        self._set_hover_label(sensor)

    def set_xray(self, xray: bool) -> None:
        self.xray_box.blockSignals(True)
        self.xray_box.setChecked(bool(xray))
        self.xray_box.blockSignals(False)
        self.view.set_xray(bool(xray))

    def set_abduction_fusion_visible(self, visible: bool) -> None:
        self.view.set_abduction_fusion_visible(bool(visible))

    def set_thumb_fusion_visible(self, visible: bool) -> None:
        self.view.set_thumb_fusion_visible(bool(visible))
