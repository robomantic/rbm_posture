#!/usr/bin/env python3
# -*- coding: utf-8 -*-
#
# Copyright 2011 Shadow Robot Company Ltd.
# Copyright 2026 Gereon Buescher
# Copyright 2026 Robomantic
#
# This file was substantially modified in 2026 by Gereon Buescher and Robomantic.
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

"""RBM posture calibration GUI — Delta-1 prototype.

Drop-in replacement for the historical gesture-based Cyberglove calibrator.
The rqt plugin class name is intentionally unchanged so existing RViz launch
code continues to work without modification.

Design goals for Delta-1:
  * discover live bend sensors from /<ns>/raw/joint_states (no 16/18/22 list),
  * show raw 12-bit ADC and calibrated angle together,
  * edit ROM endpoints plus ordered interior |1..|n PWL calibration nodes,
  * optionally expand / slowly contract raw anchors during free hand motion,
  * push work-in-progress calibration through the existing ROS param +
    reload_calibration service so RViz provides live feedback,
  * never overwrite the active .cal file without timestamped backup,
    XML re-parse validation, atomic replacement, and an audit log,
  * preserve disabled, non-live, or unsupported legacy multi-point calibrations unchanged.

No new third-party GUI/runtime library is introduced. The module uses only the
ROS Noetic / rqt / python_qt_binding stack already used by this package and the
Python standard library.

"""

from __future__ import annotations

import copy
import math
import os
import re
import subprocess
import threading
import sys
import time
from collections import OrderedDict

try:
    import yaml
except ImportError:
    yaml = None
from typing import Dict, List, Optional

import rospy
import rospkg
import rosservice
from qt_gui.plugin import Plugin
from python_qt_binding import QtCore, QtGui, QtWidgets
from sensor_msgs.msg import JointState
from std_srvs.srv import Trigger

from sr_gui_cyberglove_calibrator.posture_channel_mapping import (
    LEGACY_CANONICAL_ORDER_16,
    ChannelMappingError,
    load_mapping_file,
    safe_write_mapping,
    swap_assignment,
    validate_mapping,
)

from sr_gui_cyberglove_calibrator.posture_hand_svg import HandMapDialog, HandSvgWidget, resource_path, default_layout_path
from sr_gui_cyberglove_calibrator.posture_scene_view import SCENE_VIEW_VERSION
from sr_gui_cyberglove_calibrator.posture_svg_geometry import LAYOUT_SCHEMA_VERSION
from sr_gui_cyberglove_calibrator.posture_ui_theme import (
    THEME_MODULE_VERSION, THEME_SCHEMA_VERSION, load_ui_theme, theme_value,
)

from sr_gui_cyberglove_calibrator.posture_calibration_core import (
    ADC_MAX,
    ADC_MIN,
    AutoRangeConfig,
    CalibrationError,
    SensorCalibrationState,
    calibration_from_ros_param,
    calibration_to_ros_param,
    clone_calibration,
    merge_live_states,
    parse_calibration_xml,
    is_calibration_backup_path,
    recovery_path_for_backup,
    safe_write_calibration,
    validate_calibration_map,
)

try:
    Signal = QtCore.Signal
except AttributeError:  # PyQt5 fallback
    Signal = QtCore.pyqtSignal


# ---------------------------------------------------------------------------
# Delta-1 version / tunables
# ---------------------------------------------------------------------------
PLUGIN_VERSION = "0.1.20-delta1.25"
SOURCE_RAW_TOPIC_SUFFIX = "raw/joint_states"
RAW_TOPIC_SUFFIX = "raw/joint_states_canonical"
CALIBRATED_TOPIC_SUFFIX = "calibrated/joint_states"
DERIVED_TOPIC_SUFFIX = "derived/joint_states"
CALIBRATION_PARAM_SUFFIX = "cyberglove/calibration"
RELOAD_SERVICE_SUFFIX = "/reload_calibration"
CHANNEL_CANONICALIZER_NODE = "posture_channel_canonicalizer"
CHANNEL_RELOAD_SERVICE_SUFFIX = "/reload_mapping"

UI_TICK_MS = 50
DEFAULT_APPLY_HZ = 2.0
DEFAULT_PERSISTENCE_MS = 150
DEFAULT_NARROW_RATE_ADC_S = 1.0
DEFAULT_MIN_SPAN_ADC = 1e-6

_UI_THEME, _UI_THEME_SOURCE = load_ui_theme()

def _theme_qcolor(section, key, fallback):
    colour = QtGui.QColor(str(theme_value(_UI_THEME, section, key, fallback)))
    return colour if colour.isValid() else QtGui.QColor(fallback)

# Stable UI colours.  These deliberately do not reuse the native Qt selection
# colour: calibration flags must remain visually distinct from row selection.
FLAG_BLUE = QtGui.QColor(25, 92, 150)
INVERT_RED = QtGui.QColor(125, 55, 55)
SELECT_BORDER = QtGui.QColor(0, 35, 70)
ROW_BASE = _theme_qcolor("table", "row_base_colour", "#ffffff")
ROW_ALT = _theme_qcolor("table", "row_alt_colour", "#f4f4f4")
ROW_HOVER = _theme_qcolor("table", "row_hover_colour", "#d8edf8")
ROW_SELECTED = _theme_qcolor("table", "row_active_colour", "#b2d7ee")

# Debug / operation keys. These are deliberately centralized so later versions
# can expose them in help text or remap them without touching widget code.
KEY_TOGGLE_CALIB = "Space"
KEY_PREVIOUS_SENSOR = "Up"
KEY_NEXT_SENSOR = "Down"
KEY_TOGGLE_SENSOR_AUTO = "Return"
KEY_SAVE_ACTIVE = "Ctrl+S"
KEY_RESET_SESSION = "Ctrl+R"
KEY_TOGGLE_DEBUG = "F12"
KEY_ADD_NODE = "+"
KEY_REMOVE_NODE = "Delete"
KEY_REMOVE_NODE_ALT = "-"
KEY_INVERT_SENSOR = "I"
KEY_NUDGE_NODE_LEFT = "Left"
KEY_NUDGE_NODE_RIGHT = "Right"


# ---------------------------------------------------------------------------
# Small utilities
# ---------------------------------------------------------------------------
def _normalize_namespace(ns: str) -> str:
    ns = ns or "/"
    if not ns.startswith("/"):
        ns = "/" + ns
    if not ns.endswith("/"):
        ns += "/"
    return ns


def _topic(ns: str, suffix: str) -> str:
    return _normalize_namespace(ns) + suffix.lstrip("/")


def _monospace_font(base: QtGui.QFont) -> QtGui.QFont:
    font = QtGui.QFont(base)
    font.setStyleHint(QtGui.QFont.Monospace)
    try:
        font.setFamily("Monospace")
    except Exception:
        pass
    return font


def _clear_layout(layout: QtWidgets.QLayout) -> None:
    while layout.count():
        item = layout.takeAt(0)
        widget = item.widget()
        child_layout = item.layout()
        if widget is not None:
            widget.deleteLater()
        elif child_layout is not None:
            _clear_layout(child_layout)


class _GuiSignals(QtCore.QObject):
    inventory_changed = Signal(object)
    derived_inventory_changed = Signal()
    metadata_changed = Signal()


class SensorIdentityComboBox(QtWidgets.QComboBox):
    """Channel identity selector with non-destructive SVG hover preview.

    Merely moving through the popup must never change the live mapping.  It only
    emits the candidate identity so the linked SVG can highlight where that
    sensor belongs.  The current assignment is emitted when the popup opens,
    allowing the selected sensor and the hovered replacement to use two colours.
    """

    sensorHovered = Signal(object)
    popupOpened = Signal(object)

    def __init__(self, parent=None):
        super(SensorIdentityComboBox, self).__init__(parent)
        view = self.view()
        view.setMouseTracking(True)
        view.entered.connect(self._on_popup_entered)
        view.viewport().installEventFilter(self)

    def showPopup(self):  # noqa: N802
        self.popupOpened.emit(self.currentText())
        super(SensorIdentityComboBox, self).showPopup()

    def hidePopup(self):  # noqa: N802
        self.sensorHovered.emit(None)
        super(SensorIdentityComboBox, self).hidePopup()

    def _on_popup_entered(self, index) -> None:
        if index is not None and index.isValid():
            self.sensorHovered.emit(self.itemText(index.row()))

    def eventFilter(self, obj, event):  # noqa: N802
        if obj is self.view().viewport() and event.type() == QtCore.QEvent.Leave:
            self.sensorHovered.emit(None)
        return super(SensorIdentityComboBox, self).eventFilter(obj, event)


# ---------------------------------------------------------------------------
# Bar widget
# ---------------------------------------------------------------------------
class ElidedLabel(QtWidgets.QLabel):
    """QLabel that elides long text instead of forcing the window wider."""

    def __init__(self, text="", parent=None):
        super(ElidedLabel, self).__init__(text, parent)
        self._full_text = str(text)
        self.setSizePolicy(QtWidgets.QSizePolicy.Ignored, QtWidgets.QSizePolicy.Preferred)
        self.setMinimumWidth(40)

    def setFullText(self, text: str) -> None:
        value = str(text or "")
        if value == self._full_text:
            return
        self._full_text = value
        self.setToolTip(self._full_text)
        self.update()

    def paintEvent(self, event):  # noqa: N802
        painter = QtGui.QPainter(self)
        metrics = QtGui.QFontMetrics(self.font())
        text = metrics.elidedText(self._full_text, QtCore.Qt.ElideMiddle, max(1, self.width() - 4))
        # WindowText is used deliberately: status/header labels customise that
        # role (amber/red/blue/quiet grey) without affecting editable text.
        painter.setPen(self.palette().color(QtGui.QPalette.WindowText))
        painter.drawText(self.rect().adjusted(2, 0, -2, 0), int(QtCore.Qt.AlignVCenter | QtCore.Qt.AlignLeft), text)


class SelectablePathLine(QtWidgets.QLineEdit):
    """Read-only, selectable path/status field that never forces window width."""

    def __init__(self, text="", parent=None):
        super(SelectablePathLine, self).__init__(parent)
        self.setReadOnly(True)
        self.setFrame(False)
        self.setText(str(text or ""))
        self.setMinimumWidth(40)
        self.setSizePolicy(QtWidgets.QSizePolicy.Ignored, QtWidgets.QSizePolicy.Fixed)
        palette = self.palette()
        palette.setColor(QtGui.QPalette.Text, palette.color(QtGui.QPalette.Mid))
        palette.setColor(QtGui.QPalette.Base, QtCore.Qt.transparent)
        self.setPalette(palette)
        self.setStyleSheet("QLineEdit { background: transparent; border: 0px; padding: 0px; }")

    def setFullText(self, text: str) -> None:
        value = str(text or "")
        # Do not reset the cursor/selection on every periodic GUI refresh;
        # users must be able to select and copy a long path reliably.
        if self.text() != value:
            self.setText(value)
            self.setCursorPosition(0)
        self.setToolTip(value)


class MappingBar(QtWidgets.QWidget):
    """Compact live mapping bar with stable calibration-node identities.

    The raw bar always represents the physical 0..4095 ADC domain. Anatomical
    node identities are independent of electrical polarity: ``<`` is ROM-,
    ``>`` is ROM+, and interior references are ``|1``, ``|2`` ... in anatomical
    angle order. A tiny ``i`` marks an electrically inverted characteristic.
    """

    RAW = "raw"
    ANGLE = "angle"
    anchorMoved = Signal(int, float)  # retained for source compatibility
    nodeMoved = Signal(object, float)
    nodeSelected = Signal(object)
    invertRequested = Signal()

    def __init__(self, mode: str, parent=None):
        super(MappingBar, self).__init__(parent)
        self.mode = mode
        self.current: Optional[float] = None
        self.nodes = []
        self.range_a: float = 0.0
        self.range_b: float = 90.0
        self._drag_role: Optional[str] = None
        self._selected_role: Optional[str] = None
        self._inverted = False
        self._inversion_editable = False
        self._suppress_inversion_indicator = False
        self._display_mirrored = False
        self._show_labels = False
        self.setMinimumWidth(190)
        self.setMinimumHeight(23 if mode == self.RAW else 22)
        self.setMaximumHeight(25 if mode == self.RAW else 24)
        self.setSizePolicy(QtWidgets.QSizePolicy.Expanding, QtWidgets.QSizePolicy.Fixed)
        self.setCursor(QtCore.Qt.PointingHandCursor)
        if mode == self.RAW:
            # Keep the compact active bar itself tooltip-free.  Persistent cell
            # tooltips obscure the much smaller interactive flags/nodes in this
            # dense table; the complete explanation belongs in Help / keys.
            self.setToolTip("")
        else:
            self.setToolTip(
                "Calibrated angle. Select/drag interior nodes 1…n to refine intermediate mapping. "
                "Orange extension means the current value lies outside the ROM angles."
            )

    def set_selected_role(self, role: Optional[str]) -> None:
        role = None if role is None else str(role)
        if role == self._selected_role:
            return
        self._selected_role = role
        self.update()

    def set_show_labels(self, visible: bool) -> None:
        visible = bool(visible)
        if visible == self._show_labels:
            return
        self._show_labels = visible
        self.update()

    def set_display_mirrored(self, mirrored: bool) -> None:
        """Mirror only the raw-bar display coordinate; calibration values stay unchanged."""
        mirrored = bool(mirrored and self.mode == self.RAW)
        if mirrored == self._display_mirrored:
            return
        self._display_mirrored = mirrored
        self.update()

    def set_inversion_indicator_suppressed(self, suppressed: bool) -> None:
        suppressed = bool(suppressed)
        if suppressed == self._suppress_inversion_indicator:
            return
        self._suppress_inversion_indicator = suppressed
        self.update()

    def set_polarity(self, inverted: bool, inversion_editable: bool = False) -> None:
        inverted = bool(inverted)
        inversion_editable = bool(inversion_editable)
        if inverted == self._inverted and inversion_editable == self._inversion_editable:
            return
        self._inverted = inverted
        self._inversion_editable = inversion_editable
        self.update()

    def set_raw(self, current: Optional[float], anchor_a: float, anchor_b: float) -> None:
        self.set_raw_nodes(current, [("rom_min", anchor_a), ("rom_max", anchor_b)])

    def set_raw_nodes(self, current: Optional[float], nodes) -> None:
        current = None if current is None else float(current)
        nodes = [(str(role), float(value)) for role, value in nodes]
        if current == self.current and nodes == self.nodes:
            return
        self.current = current
        self.nodes = nodes
        self.update()

    def set_angle(self, current: Optional[float], angle_a: float, angle_b: float) -> None:
        self.set_angle_nodes(current, [("rom_min", angle_a), ("rom_max", angle_b)])

    def set_angle_nodes(self, current: Optional[float], nodes) -> None:
        current = None if current is None else float(current)
        nodes = [(str(role), float(value)) for role, value in nodes]
        values = dict(nodes)
        range_a = float(values.get("rom_min", 0.0))
        range_b = float(values.get("rom_max", 90.0))
        if current == self.current and nodes == self.nodes and range_a == self.range_a and range_b == self.range_b:
            return
        self.current = current
        self.nodes = nodes
        self.range_a = range_a
        self.range_b = range_b
        self.update()

    @staticmethod
    def _clamp(value: float, low: float, high: float) -> float:
        return max(low, min(high, value))

    @staticmethod
    def _role_label(role: str) -> str:
        role = str(role)
        if role == "rom_min":
            return "<"
        if role == "rom_max":
            return ">"
        if role.startswith("interior_"):
            return role.split("_", 1)[1]
        return ""

    @staticmethod
    def _is_interior(role: str) -> bool:
        return str(role).startswith("interior_")

    def _raw_geometry(self):
        left = 7.0
        right = max(left + 20.0, float(self.width()) - 5.0)
        return left, right

    def _x_raw(self, value: float) -> float:
        left, right = self._raw_geometry()
        fraction = (float(value) - ADC_MIN) / (ADC_MAX - ADC_MIN)
        if self._display_mirrored:
            fraction = 1.0 - fraction
        return left + self._clamp(fraction, 0.0, 1.0) * (right - left)

    def _raw_from_x(self, x: float) -> float:
        left, right = self._raw_geometry()
        f = self._clamp((float(x) - left) / max(1.0, right - left), 0.0, 1.0)
        if self._display_mirrored:
            f = 1.0 - f
        return round(ADC_MIN + f * (ADC_MAX - ADC_MIN))

    def _angle_geometry(self, painter=None):
        lo = min(self.range_a, self.range_b)
        hi = max(self.range_a, self.range_b)
        span = max(1e-9, hi - lo)
        fm = QtGui.QFontMetrics(self.font() if painter is None else painter.font())
        left_text = "{:g}°".format(lo)
        right_text = "{:g}°".format(hi)
        left = float(fm.horizontalAdvance(left_text) + 7)
        right = max(left + 30.0, float(self.width()) - float(fm.horizontalAdvance(right_text) + 7))
        return lo, hi, span, left, right, left_text, right_text, fm

    def _x_angle(self, value: float) -> float:
        lo, hi, span, left, right, _, _, _ = self._angle_geometry()
        return left + ((float(value) - lo) / span) * (right - left)

    def _angle_from_x(self, x: float) -> float:
        lo, hi, span, left, right, _, _, _ = self._angle_geometry()
        f = self._clamp((float(x) - left) / max(1.0, right - left), 0.0, 1.0)
        return lo + f * span

    def _hit_nodes(self):
        if self.mode == self.RAW:
            return [(role, self._x_raw(value)) for role, value in self.nodes]
        return [(role, self._x_angle(value)) for role, value in self.nodes if self._is_interior(role)]

    def _invert_rect(self):
        return QtCore.QRectF(0.0, 0.0, 13.0, 11.0)

    def mousePressEvent(self, event):  # noqa: N802
        if self.mode == self.RAW and self._inversion_editable and self._invert_rect().contains(event.pos()):
            self.invertRequested.emit()
            event.accept()
            return
        candidates = self._hit_nodes()
        if not candidates:
            return super(MappingBar, self).mousePressEvent(event)
        x = float(event.pos().x())
        role, node_x = min(candidates, key=lambda item: abs(x - item[1]))
        if abs(x - node_x) <= 14.0:
            self._selected_role = role
            self.nodeSelected.emit(role)
            self._drag_role = role
            self.grabMouse()
            value = self._raw_from_x(x) if self.mode == self.RAW else self._angle_from_x(x)
            self.nodeMoved.emit(role, value)
        else:
            self._drag_role = None
        event.accept()

    def mouseMoveEvent(self, event):  # noqa: N802
        if self._drag_role is not None:
            x = float(event.pos().x())
            value = self._raw_from_x(x) if self.mode == self.RAW else self._angle_from_x(x)
            self.nodeMoved.emit(self._drag_role, value)
            event.accept()
            return
        super(MappingBar, self).mouseMoveEvent(event)

    def mouseReleaseEvent(self, event):  # noqa: N802
        self._drag_role = None
        try:
            self.releaseMouse()
        except Exception:
            pass
        event.accept()

    @staticmethod
    def _draw_interior_diamond(painter, x: float, y: float, selected: bool = False, colour=None) -> None:
        painter.setBrush(FLAG_BLUE if colour is None else colour)
        painter.setPen(QtCore.Qt.NoPen)
        diamond = QtGui.QPolygonF([
            QtCore.QPointF(x, y - 5), QtCore.QPointF(x + 5, y),
            QtCore.QPointF(x, y + 5), QtCore.QPointF(x - 5, y),
        ])
        painter.drawPolygon(diamond)
        if selected:
            pen = QtGui.QPen(SELECT_BORDER, 2.2)
            painter.setPen(pen); painter.setBrush(QtCore.Qt.NoBrush); painter.drawPolygon(diamond)

    def _draw_node_label(self, painter, role: str, x: float, y: float) -> None:
        font = QtGui.QFont(painter.font())
        font.setPointSizeF(max(6.0, font.pointSizeF() - 1.5))
        painter.save(); painter.setFont(font)
        fm = QtGui.QFontMetrics(font)
        label = self._role_label(role)
        painter.setPen(self.palette().color(QtGui.QPalette.Text))
        painter.drawText(int(x - fm.horizontalAdvance(label) / 2.0), int(y), label)
        painter.restore()

    def paintEvent(self, event):  # noqa: N802
        painter = QtGui.QPainter(self)
        painter.setRenderHint(QtGui.QPainter.Antialiasing, True)
        palette = self.palette()
        width = float(self.width())
        height = float(self.height())
        y = height * 0.66
        pen_base = QtGui.QPen(palette.color(QtGui.QPalette.Mid), 1)
        warning = QtGui.QColor(220, 120, 0)
        flag_colour = FLAG_BLUE if self.isEnabled() else palette.color(QtGui.QPalette.Disabled, QtGui.QPalette.Text)

        if self.mode == self.RAW:
            if (self._inverted or self._inversion_editable) and not self._suppress_inversion_indicator:
                colour = INVERT_RED if self._inverted else palette.color(QtGui.QPalette.Mid)
                font = QtGui.QFont(painter.font()); font.setBold(self._inverted); font.setPointSizeF(max(6.0, font.pointSizeF() - 1.0))
                painter.save(); painter.setFont(font); painter.setPen(colour); painter.drawText(self._invert_rect(), QtCore.Qt.AlignCenter, "i"); painter.restore()
            left, right = self._raw_geometry()
            painter.setPen(pen_base); painter.drawLine(int(left), int(y), int(right), int(y))
            for role, value in self.nodes:
                x = self._x_raw(value)
                selected = bool(self.isEnabled() and role == self._selected_role)
                if self._is_interior(role):
                    self._draw_interior_diamond(painter, x, y, selected, flag_colour)
                else:
                    painter.setBrush(flag_colour); painter.setPen(QtCore.Qt.NoPen)
                    if role == "rom_min":
                        tri = QtGui.QPolygonF([QtCore.QPointF(x - 4, y - 7), QtCore.QPointF(x + 4, y - 7), QtCore.QPointF(x, y - 1)])
                    else:
                        tri = QtGui.QPolygonF([QtCore.QPointF(x - 4, y + 7), QtCore.QPointF(x + 4, y + 7), QtCore.QPointF(x, y + 1)])
                    painter.drawPolygon(tri)
                    if selected:
                        painter.setPen(QtGui.QPen(SELECT_BORDER, 2.0)); painter.setBrush(QtCore.Qt.NoBrush); painter.drawPolygon(tri)
                if self._show_labels:
                    self._draw_node_label(painter, role, x, 8.0)
            if self.current is not None and math.isfinite(float(self.current)):
                x = self._x_raw(self.current)
                painter.setBrush(palette.color(QtGui.QPalette.Text)); painter.setPen(QtCore.Qt.NoPen)
                painter.drawEllipse(QtCore.QPointF(x, y), 3.5, 3.5)
            return

        lo, hi, span, left, right, left_text, right_text, fm = self._angle_geometry(painter)
        painter.setPen(pen_base); painter.drawLine(int(left), int(y), int(right), int(y))
        painter.drawLine(int(left), int(y - 4), int(left), int(y + 4)); painter.drawLine(int(right), int(y - 4), int(right), int(y + 4))
        for role, value in self.nodes:
            x = self._x_angle(value)
            if self._is_interior(role):
                self._draw_interior_diamond(painter, x, y, bool(self.isEnabled() and role == self._selected_role), flag_colour)
            if self._show_labels:
                self._draw_node_label(painter, role, x, 8.0)

        if self.current is not None and math.isfinite(float(self.current)):
            value = float(self.current)
            x = left + ((value - lo) / span) * (right - left)
            x_clamped = self._clamp(x, 3.0, width - 3.0)
            if value < lo:
                painter.setPen(QtGui.QPen(warning, 2)); painter.drawLine(int(x_clamped), int(y), int(left), int(y)); painter.setBrush(warning)
            elif value > hi:
                painter.setPen(QtGui.QPen(warning, 2)); painter.drawLine(int(right), int(y), int(x_clamped), int(y)); painter.setBrush(warning)
            else:
                painter.setBrush(palette.color(QtGui.QPalette.Text))
            painter.setPen(QtCore.Qt.NoPen); painter.drawEllipse(QtCore.QPointF(x_clamped, y), 3.5, 3.5)

        painter.setPen(palette.color(QtGui.QPalette.Text))
        painter.drawText(0, int(y + 4), left_text)
        painter.drawText(int(width - fm.horizontalAdvance(right_text)), int(y + 4), right_text)


class RowCellWidget(QtWidgets.QWidget):
    """Cell host that paints row colour without styling native child controls.

    Qt style sheets applied to a parent propagate into combo/spin/button children
    on Ubuntu themes.  Painting the host background directly keeps platform
    controls native while making hover/selection/zebra feedback unambiguous.
    """
    def __init__(self, parent=None):
        super(RowCellWidget, self).__init__(parent)
        self._row_colour = ROW_BASE
        self.setAutoFillBackground(False)

    def set_row_colour(self, colour) -> None:
        self._row_colour = QtGui.QColor(colour)
        self.update()

    def paintEvent(self, event):  # noqa: N802
        painter = QtGui.QPainter(self)
        painter.fillRect(self.rect(), self._row_colour)
        painter.end()
        super(RowCellWidget, self).paintEvent(event)


class MappingWeightCell(QtWidgets.QLineEdit):
    """One compact editable coefficient in the Kinematic mapping matrix."""
    def __init__(self, source_id, target_node, target_port, callback, parent=None):
        super(MappingWeightCell, self).__init__(parent)
        self.source_id = str(source_id)
        self.target_node = str(target_node)
        self.target_port = str(target_port)
        self._callback = callback
        self._updating = False
        self.setAlignment(QtCore.Qt.AlignCenter)
        self.setPlaceholderText("—")
        self.setMaximumWidth(72)
        self.setToolTip("Direct linear coefficient. Clear the cell to remove this edge.")
        self.editingFinished.connect(self._commit_text)

    def set_mapping_value(self, value, diagnostic_state="", diagnostic_message=""):
        self._updating = True
        try:
            self.setText("" if value is None else "{:g}".format(float(value)))
            self.setToolTip((diagnostic_message + "\n" if diagnostic_message else "") +
                            "Direct linear coefficient. Clear the cell to remove this edge.")
            state = str(diagnostic_state or "").lower()
            if state == "invalid":
                colour = str(theme_value(_UI_THEME, "diagnostic", "invalid_colour", "#e53935ff"))
                self.setStyleSheet("QLineEdit { background: %s; }" % colour[:7])
            elif state == "incomplete":
                colour = str(theme_value(_UI_THEME, "diagnostic", "incomplete_colour", "#f0a000ff"))
                self.setStyleSheet("QLineEdit { background: %s; }" % colour[:7])
            elif state == "model_unbound":
                colour = str(theme_value(_UI_THEME, "diagnostic", "model_unbound_colour", "#6e86a6ff"))
                self.setStyleSheet("QLineEdit { background: %s; }" % colour[:7])
            else:
                self.setStyleSheet("")
        finally:
            self._updating = False

    def _commit_text(self):
        if self._updating:
            return
        text = self.text().strip()
        if not text or text in ("—", "-"):
            value = None
        else:
            try:
                value = float(text.replace(",", "."))
            except ValueError:
                self.setStyleSheet("QLineEdit { background: #e53935; color: white; }")
                self.setToolTip("Weight must be numeric, or clear the cell to remove the edge.")
                return
            if not math.isfinite(value):
                self.setStyleSheet("QLineEdit { background: #e53935; color: white; }")
                self.setToolTip("Weight must be finite.")
                return
        if callable(self._callback):
            self._callback(self.source_id, self.target_node, self.target_port, value, self)


class SensorRow(QtCore.QObject):
    """Controller for one *real QTableWidget row*.

    The physical ADC channel is the row identity.  Each column owns one compact
    widget, so Qt's table geometry (not a parallel pseudo-grid) controls alignment,
    resizing, hiding and alternating row backgrounds.  Calibration state remains
    attached to the assigned named sensor; a safe channel-map swap therefore moves
    the corresponding state to the other physical-channel row on rebuild.
    """
    changed = Signal(object)  # row enable/Auto controls changed
    calibrationChanged = Signal(object)  # calibration geometry changed
    selected = Signal(object)
    hovered = Signal(object)
    mappingRequested = Signal(int, object)
    mappingPopupOpened = Signal(int, object)
    mappingCandidateHovered = Signal(object)
    fusionRequested = Signal(object)
    resetRequested = Signal(object)

    CHANNEL_W = 48
    # Keep the physical-sensor column compact. Fusion access belongs to the
    # derived/fusion rows, not beside the real sensor identity.
    SENSOR_W = 158
    CALIBRATION_W = 205
    CURRENT_W = 80
    EXACT_W = 202
    AUTO_W = 104
    ROW_H = 49

    def __init__(self, channel: int, state: SensorCalibrationState, baseline_points,
                 canonical_order, mapping_available: bool = False,
                 remap_unlocked: bool = False, parent=None):
        super(SensorRow, self).__init__(parent)
        self.channel = int(channel)
        self.state = state
        self.baseline_points = copy.deepcopy(list(baseline_points))
        self._canonical_order = list(canonical_order)
        self._mapping_available = bool(mapping_available)
        self._remap_unlocked = bool(remap_unlocked)
        self._block_ui = False
        self._selected = False
        self._editable_pwl = state.supports_delta1_editing
        self._sensor_master = True
        self._auto_master = True
        self._svg_hovered = False
        self._table_hovered = False
        self._alternate = False
        self._source_label = "—"
        self._table = None
        self._table_row = -1
        self._selected_node_role = "interior_1" if state.interior_count else None
        self._selected_node_axis = MappingBar.RAW
        self._inversion_editable = False
        self._suppress_inversion_indicator = False
        # D118 display-only polarity state must exist before the first
        # sync_editors_from_state()/sync_bars() call in this constructor.
        self._display_mirrored = False

        self.use_box = QtWidgets.QCheckBox(str(self.channel))
        self.use_box.setChecked(bool(state.enabled))
        self.use_box.setToolTip(
            "Include this channel's assigned sensor in calibration/editing. "
            "The channel remains present in the legacy 16-slot processing chain."
        )
        self.use_cell = self._center_cell(self.use_box, left=True)

        self.sensor_combo = SensorIdentityComboBox()
        self.sensor_combo.addItems(self._canonical_order)
        idx = self.sensor_combo.findText(state.name)
        if idx >= 0:
            self.sensor_combo.setCurrentIndex(idx)
        self.sensor_combo.setToolTip(
            "Physical channel → sensor identity. Remapping is locked by default; "
            "unlock it in the Sensor header. Existing identities are swapped safely."
        )
        self.sensor_combo.setStyleSheet(
            "QComboBox:disabled { color: palette(text); background: palette(base); }"
        )
        self.sensor_label = QtWidgets.QLabel(state.name)
        self.sensor_label.setToolTip(self.sensor_combo.toolTip())
        self.sensor_stack = QtWidgets.QStackedWidget()
        self.sensor_stack.addWidget(self.sensor_label)
        self.sensor_stack.addWidget(self.sensor_combo)
        self.sensor_cell = RowCellWidget()
        sl = QtWidgets.QHBoxLayout(self.sensor_cell)
        sl.setContentsMargins(2, 1, 2, 1); sl.setSpacing(2)
        sl.addWidget(self.sensor_stack, 1)
        # Compact clickable fusion references. They keep the dense table readable
        # while providing a direct route from sensor -> fusion editor.
        self.fusion_links_widget = QtWidgets.QWidget()
        self.fusion_links_layout = QtWidgets.QHBoxLayout(self.fusion_links_widget)
        self.fusion_links_layout.setContentsMargins(0, 0, 0, 0)
        self.fusion_links_layout.setSpacing(1)
        self.fusion_links_widget.setVisible(False)
        self._fusion_links = ()
        sl.addWidget(self.fusion_links_widget, 0)

        self.bars_widget = RowCellWidget()
        bars = QtWidgets.QVBoxLayout(self.bars_widget)
        bars.setContentsMargins(2, 0, 2, 0); bars.setSpacing(0)
        self.raw_bar = MappingBar(MappingBar.RAW)
        self.angle_bar = MappingBar(MappingBar.ANGLE)
        bars.addWidget(self.raw_bar); bars.addWidget(self.angle_bar)

        self.current_widget = RowCellWidget()
        current = QtWidgets.QVBoxLayout(self.current_widget)
        current.setContentsMargins(1, 0, 1, 0); current.setSpacing(0)
        self.raw_current = QtWidgets.QLabel("—")
        self.angle_current = QtWidgets.QLabel("—")
        for label in (self.raw_current, self.angle_current):
            label.setAlignment(QtCore.Qt.AlignRight | QtCore.Qt.AlignVCenter)
            label.setFont(_monospace_font(label.font()))
        self.raw_current.setToolTip("Current raw 12-bit ADC value")
        self.angle_current.setToolTip("Current calibrated angle")
        current.addWidget(self.raw_current); current.addWidget(self.angle_current)

        self.exact_widget = RowCellWidget()
        exact = QtWidgets.QGridLayout(self.exact_widget)
        exact.setContentsMargins(1, 0, 1, 0); exact.setSpacing(2)
        self.raw_a = self._raw_spin("ROM− raw ADC (minimum anatomical angle)")
        self.raw_mid = self._raw_spin("Selected interior-node raw ADC")
        self.raw_b = self._raw_spin("ROM+ raw ADC (maximum anatomical angle)")
        self.angle_a = self._angle_spin("ROM− calibrated angle")
        self.angle_mid = self._angle_spin("Selected interior-node calibrated angle")
        self.angle_b = self._angle_spin("ROM+ calibrated angle")
        exact.addWidget(self.raw_a, 0, 0); exact.addWidget(self.raw_mid, 0, 1); exact.addWidget(self.raw_b, 0, 2)
        exact.addWidget(self.angle_a, 1, 0); exact.addWidget(self.angle_mid, 1, 1); exact.addWidget(self.angle_b, 1, 2)

        self.auto_box = QtWidgets.QCheckBox()
        self.auto_box.setChecked(bool(state.auto_enabled and self._editable_pwl))
        self.auto_box.setToolTip("Include this sensor in free-motion automatic ROM adaptation; interior nodes remain fixed")
        self.add_mid_button = QtWidgets.QToolButton()
        self.add_mid_button.setText("+")
        self.add_mid_button.setToolTip("Add interior node: first at current ADC, then in the widest free interval")
        self.add_mid_button.setFixedWidth(20)
        self.remove_mid_button = QtWidgets.QToolButton()
        self.remove_mid_button.setText("−")
        self.remove_mid_button.setToolTip("Remove the selected interior calibration node")
        self.remove_mid_button.setFixedWidth(20)
        self.reset_button = QtWidgets.QToolButton()
        self.reset_button.setText("↺")
        self.reset_button.setToolTip("Restore this sensor to the session reference calibration")
        self.reset_button.setFixedWidth(24)
        self.auto_widget = RowCellWidget()
        auto = QtWidgets.QHBoxLayout(self.auto_widget)
        auto.setContentsMargins(1, 0, 1, 0); auto.setSpacing(2)
        auto.addStretch(1); auto.addWidget(self.auto_box); auto.addWidget(self.add_mid_button); auto.addWidget(self.remove_mid_button); auto.addWidget(self.reset_button); auto.addStretch(1)

        self._cell_widgets = [
            self.use_cell, self.sensor_cell, self.bars_widget,
            self.current_widget, self.exact_widget, self.auto_widget,
        ]
        # Do not use a transparent stylesheet on these containers. Qt style
        # sheets propagate to child controls and caused Ubuntu/Qt to render
        # combo boxes, spin boxes and tool buttons as black rectangles. Row
        # colours are applied through QPalette instead.
        # RowCellWidget paints zebra/hover/selected background itself; native
        # child controls keep their Ubuntu/Qt appearance.

        self._wire_signals()
        self.sync_editors_from_state()
        self._update_enabled_state()
        self.set_remap_enabled(self._remap_unlocked)
        if not self._editable_pwl:
            self.auto_box.setChecked(False)
            self.auto_box.setEnabled(False)
            self.use_box.setToolTip(
                "This legacy calibration cannot be mapped safely to ordered ROM/interior roles and is preserved read-only."
            )

    @staticmethod
    def _center_cell(widget, left=False):
        host = RowCellWidget()
        lay = QtWidgets.QHBoxLayout(host)
        lay.setContentsMargins(2, 0, 2, 0); lay.setSpacing(0)
        if not left:
            lay.addStretch(1)
        lay.addWidget(widget)
        lay.addStretch(1)
        return host

    def install_into_table(self, table: QtWidgets.QTableWidget, row_index: int) -> None:
        self._table = table
        self._table_row = int(row_index)
        for col, widget in enumerate(self._cell_widgets):
            item = QtWidgets.QTableWidgetItem()
            item.setFlags(QtCore.Qt.ItemIsSelectable | QtCore.Qt.ItemIsEnabled)
            table.setItem(row_index, col, item)
            table.setCellWidget(row_index, col, widget)
        table.setRowHeight(row_index, self.ROW_H)
        # Cell widgets are parented to the table now; it is safe to apply the
        # compact/enabled visibility state without creating top-level windows.
        self._update_enabled_state()
        self._update_row_background()

    def _raw_spin(self, tooltip: str) -> QtWidgets.QDoubleSpinBox:
        box = QtWidgets.QDoubleSpinBox()
        box.setRange(ADC_MIN, ADC_MAX); box.setDecimals(0); box.setSingleStep(10.0)
        box.setKeyboardTracking(False); box.setLocale(QtCore.QLocale.c())
        box.setMinimumWidth(58); box.setMaximumWidth(68); box.setFixedHeight(21); box.setToolTip(tooltip)
        return box

    def _angle_spin(self, tooltip: str) -> QtWidgets.QDoubleSpinBox:
        box = QtWidgets.QDoubleSpinBox()
        box.setRange(-360.0, 360.0); box.setDecimals(1); box.setSingleStep(1.0)
        box.setKeyboardTracking(False); box.setLocale(QtCore.QLocale.c()); box.setSuffix("°")
        box.setMinimumWidth(58); box.setMaximumWidth(68); box.setFixedHeight(21); box.setToolTip(tooltip)
        return box

    def _wire_signals(self) -> None:
        self.use_box.toggled.connect(self._on_use_toggled)
        self.auto_box.toggled.connect(self._on_auto_toggled)
        for box in (self.raw_a, self.raw_mid, self.raw_b, self.angle_a, self.angle_mid, self.angle_b):
            box.valueChanged.connect(self._on_editor_changed)
        self.raw_bar.nodeMoved.connect(self._on_raw_node_dragged)
        self.angle_bar.nodeMoved.connect(self._on_angle_node_dragged)
        self.raw_bar.nodeSelected.connect(lambda role: self._on_node_selected(role, MappingBar.RAW))
        self.angle_bar.nodeSelected.connect(lambda role: self._on_node_selected(role, MappingBar.ANGLE))
        self.raw_bar.invertRequested.connect(self.invert_calibration)
        self.add_mid_button.clicked.connect(self.add_mid)
        self.remove_mid_button.clicked.connect(self.remove_mid)
        self.reset_button.clicked.connect(lambda: self.resetRequested.emit(self.state.name))
        self.sensor_combo.currentTextChanged.connect(lambda sensor: self.mappingRequested.emit(self.channel, sensor))
        self.sensor_combo.popupOpened.connect(lambda sensor: self.mappingPopupOpened.emit(self.channel, sensor))
        self.sensor_combo.sensorHovered.connect(self.mappingCandidateHovered.emit)
        for widget in (self.use_box, self.sensor_label, self.sensor_combo, self.sensor_cell,
                       self.fusion_links_widget, self.raw_bar, self.angle_bar, self.bars_widget, self.current_widget,
                       self.raw_current, self.angle_current, self.exact_widget, self.raw_a,
                       self.raw_mid, self.raw_b, self.angle_a, self.angle_mid, self.angle_b,
                       self.auto_widget, self.auto_box, self.add_mid_button, self.remove_mid_button,
                       self.reset_button):
            widget.installEventFilter(self)

    def eventFilter(self, obj, event):  # noqa: N802
        if event.type() == QtCore.QEvent.MouseButtonPress:
            self.selected.emit(self.state.name)
        elif event.type() == QtCore.QEvent.Enter:
            self.hovered.emit(self.state.name)
        return super(SensorRow, self).eventFilter(obj, event)

    def setFocus(self, reason=QtCore.Qt.OtherFocusReason) -> None:  # noqa: N802
        # Focus only. Scrolling is source-aware in the parent controller: SVG
        # clicks and keyboard navigation scroll deliberately, ordinary table
        # clicks/flag drags/reset presses do not jump the viewport.
        if self._table is not None:
            self._table.setFocus(reason)

    def set_source_label(self, label: str) -> None:
        value = str(label or "—")
        if value == self._source_label:
            return
        self._source_label = value
        self.use_box.setToolTip(
            "ADC channel {} · driver label: {}\nInclude this channel's assigned sensor in calibration/editing.".format(
                self.channel, self._source_label
            )
        )
        self.sensor_combo.setToolTip(
            "Driver label: {}\nPhysical channel → sensor identity. Unlock Remap in the header to edit.".format(
                self._source_label
            )
        )

    def set_fusion_links(self, links) -> None:
        normalized = tuple((str(fid), str(label)) for fid, label in (links or []))
        if normalized == self._fusion_links:
            return
        self._fusion_links = normalized
        while self.fusion_links_layout.count():
            item = self.fusion_links_layout.takeAt(0)
            widget = item.widget()
            if widget is not None:
                widget.deleteLater()
        for fusion_id, label in normalized:
            button = QtWidgets.QToolButton()
            button.setAutoRaise(True)
            button.setText("〈{}〉".format(label))
            button.setToolTip("Open/select fusion node {}".format(fusion_id))
            button.setCursor(QtCore.Qt.PointingHandCursor)
            button.setStyleSheet("QToolButton { padding: 0px 1px; margin: 0px; font-size: 9px; }")
            button.clicked.connect(lambda checked=False, fid=fusion_id: self.fusionRequested.emit(fid))
            button.installEventFilter(self)
            self.fusion_links_layout.addWidget(button)
        visible = bool(normalized)
        self.fusion_links_widget.setVisible(visible)
        if visible:
            self.fusion_links_widget.setSizePolicy(QtWidgets.QSizePolicy.Minimum, QtWidgets.QSizePolicy.Preferred)
            self.fusion_links_widget.adjustSize()
            self.sensor_cell.updateGeometry()
            # Keep the token visible instead of allowing the sensor-name cell to
            # clip it.  The table remains user-resizable and horizontally
            # scrollable, so this does not steal calibration-bar space silently.
            if self._table is not None and self._table.columnWidth(1) < self.SENSOR_W:
                self._table.setColumnWidth(1, self.SENSOR_W)

    def set_remap_enabled(self, enabled: bool) -> None:
        enabled = bool(enabled)
        active = bool(self._mapping_available and enabled and self._sensor_master and self.state.enabled)
        desired_widget = self.sensor_combo if active else self.sensor_label
        if (self._remap_unlocked == enabled and
                self.sensor_combo.isEnabled() == active and
                self.sensor_stack.currentWidget() is desired_widget and
                self.sensor_label.text() == self.state.name):
            return
        self._remap_unlocked = enabled
        self.sensor_combo.setEnabled(active)
        self.sensor_label.setText(self.state.name)
        self.sensor_stack.setCurrentWidget(desired_widget)

    def set_mapping_available(self, available: bool) -> None:
        available = bool(available)
        if available == self._mapping_available:
            return
        self._mapping_available = available
        self.set_remap_enabled(self._remap_unlocked)

    def set_column_visibility(self, calibration: bool, current: bool, exact: bool) -> None:
        # Column visibility is owned by QTableWidget in Delta-1.12.  Keeping this
        # compatibility method avoids coupling the row controller to the view.
        return None

    def set_alternate(self, alternate: bool) -> None:
        self._alternate = bool(alternate)
        self._update_row_background()

    def set_svg_hovered(self, hovered: bool) -> None:
        self._svg_hovered = bool(hovered)
        self._update_row_background()

    def set_table_hovered(self, hovered: bool) -> None:
        self._table_hovered = bool(hovered)
        self._update_row_background()

    def set_selected(self, selected: bool) -> None:
        self._selected = bool(selected)
        # Keep the dense table quiet: semantic flag labels and the selection
        # outline belong only to the active row.  Each row may remember its
        # selected interior node for the exact editor, but inactive rows render
        # all diamonds with the same light visual weight as the ROM triangles.
        active_role = self._selected_node_role if self._selected else None
        self.raw_bar.set_selected_role(active_role)
        self.angle_bar.set_selected_role(active_role)
        self.raw_bar.set_show_labels(self._selected)
        self.angle_bar.set_show_labels(False)
        self._update_row_background()

    def _update_row_background(self) -> None:
        if self._table is None or self._table_row < 0:
            return
        if self._selected:
            colour = ROW_SELECTED
        elif self._svg_hovered or self._table_hovered:
            colour = ROW_HOVER
        elif self._alternate:
            colour = ROW_ALT
        else:
            colour = ROW_BASE

        brush = QtGui.QBrush(colour)
        for col, widget in enumerate(self._cell_widgets):
            item = self._table.item(self._table_row, col)
            if item is not None:
                item.setBackground(brush)
            # Cell widgets cover the item's paint area, therefore give only the
            # container a row-colour palette. Native child controls keep their
            # platform style and remain clearly visible.
            if hasattr(widget, "set_row_colour"):
                widget.set_row_colour(colour)
            else:
                palette = widget.palette()
                palette.setColor(QtGui.QPalette.Window, colour)
                widget.setPalette(palette)
                widget.setAutoFillBackground(True)

    def set_master_states(self, sensor_master: bool, auto_master: bool) -> None:
        self._sensor_master = bool(sensor_master); self._auto_master = bool(auto_master)
        self._update_enabled_state()

    def _display_inverted(self) -> bool:
        # ``ii`` mirrors only the visual raw axis.  The tiny row i therefore
        # describes polarity relative to the *current display direction*, while
        # the underlying calibration and articulation remain untouched.
        return bool(self.state.is_inverted) ^ bool(self._display_mirrored)

    def set_inversion_editable(self, enabled: bool) -> None:
        self._inversion_editable = bool(enabled)
        self.raw_bar.set_polarity(self._display_inverted(), self._inversion_editable)

    def set_global_inversion_suppressed(self, suppressed: bool) -> None:
        self._suppress_inversion_indicator = bool(suppressed)
        self.raw_bar.set_inversion_indicator_suppressed(self._suppress_inversion_indicator)

    def set_display_mirrored(self, mirrored: bool) -> None:
        self._display_mirrored = bool(mirrored)
        self.raw_bar.set_display_mirrored(self._display_mirrored)
        self.raw_bar.set_polarity(self._display_inverted(), self._inversion_editable)

    def _on_use_toggled(self, checked: bool) -> None:
        if self._block_ui: return
        self.state.enabled = bool(checked); self._update_enabled_state(); self.changed.emit(self.state.name)

    def _on_auto_toggled(self, checked: bool) -> None:
        if self._block_ui:
            return
        self.state.auto_enabled = bool(checked and self._editable_pwl)
        self.changed.emit(self.state.name)

    def _row_calibration_dirty(self) -> bool:
        return bool(self._editable_pwl and self.state.to_points() != self.baseline_points)

    def _refresh_row_revert_state(self) -> None:
        sensor_active = bool(self._sensor_master and self.state.enabled and self._editable_pwl)
        self.reset_button.setEnabled(bool(sensor_active and self._row_calibration_dirty()))

    def _update_enabled_state(self) -> None:
        sensor_active = bool(self._sensor_master and self.state.enabled and self._editable_pwl)
        self.raw_bar.setEnabled(sensor_active); self.angle_bar.setEnabled(sensor_active)
        self.exact_widget.setEnabled(sensor_active); self.current_widget.setEnabled(sensor_active)
        # Event-driven only: no 20 Hz polling for row revert availability.
        self._refresh_row_revert_state()
        self.auto_box.setEnabled(bool(sensor_active and self._auto_master))
        self.add_mid_button.setEnabled(bool(sensor_active))
        self.remove_mid_button.setEnabled(bool(sensor_active and self.state.interior_count))
        self.use_box.setEnabled(bool(self._sensor_master))
        self.raw_bar.set_polarity(self._display_inverted(), self._inversion_editable and sensor_active)
        self.set_remap_enabled(self._remap_unlocked)
        self.sync_cell_visibility()

    def sync_cell_visibility(self) -> None:
        """Respect both compact-row state and table-owned column visibility.

        A row may hide its heavy editor cells when the sensor is disabled, but
        it must never re-show a cell that QTableWidget has hidden as a column.
        In particular, selecting a calibration flag must not resurrect the
        Exact Min/Max spin boxes over the bar cell.
        """
        if self._table is None or self._table_row < 0:
            return
        compact = not bool(self.state.enabled)
        for col, widget in ((2, self.bars_widget), (3, self.current_widget),
                            (4, self.exact_widget), (5, self.auto_widget)):
            widget.setVisible(bool(not compact and not self._table.isColumnHidden(col)))
        self._table.setRowHeight(self._table_row, 20 if compact else self.ROW_H)

    def _show_node_error(self, text: str) -> None:
        QtWidgets.QMessageBox.information(
            self._table,
            "Calibration node",
            str(text),
        )

    def add_mid(self) -> bool:
        """Add an interior node while preserving the current PWL at insertion."""
        if not (self._sensor_master and self.state.enabled and self._editable_pwl):
            return False
        first = self.state.interior_count == 0
        if first:
            if self.state.raw_current is None:
                self._show_node_error("No current ADC value is available for this sensor yet.")
                return False
            if not self.state._strictly_between(self.state.raw_current, self.state.raw_a, self.state.raw_b, epsilon=0.5):
                self._show_node_error(
                    "The first interior node must lie strictly between the minimum and maximum ROM anchors. Move the hand inside its calibrated ROM and try again."
                )
                return False
            result = QtWidgets.QMessageBox.question(
                self._table,
                "Add interior calibration node",
                "Adding the first interior node converts this sensor from the legacy two-point characteristic to N-point PWL.\n\n"
                "Inside ROM, the new interior node initially lies exactly on the existing mapping. Outside ROM, the accepted "
                "N-point calibration clamps to the outer ROM angles instead of using legacy extrapolation.\n\n"
                "Continue?",
                QtWidgets.QMessageBox.Yes | QtWidgets.QMessageBox.No,
                QtWidgets.QMessageBox.No,
            )
            if result != QtWidgets.QMessageBox.Yes:
                return False
        try:
            role, _point = self.state.add_interior()
        except CalibrationError as exc:
            self._show_node_error(str(exc))
            return False
        self._selected_node_role = role
        self.sync_editors_from_state()
        self.calibrationChanged.emit(self.state.name)
        return True

    def remove_mid(self) -> bool:
        """Remove the selected interior node; endpoints are never deleted."""
        if not (self._sensor_master and self.state.enabled and self._editable_pwl):
            return False
        role = self._selected_node_role
        if role is None and self.state.interior_count == 1:
            role = "interior_1"
        try:
            if not self.state.remove_interior(role):
                return False
        except CalibrationError as exc:
            self._show_node_error(str(exc))
            return False
        if self.state.interior_count:
            # Keep selection near the removed position after the display indices
            # compact. This is predictable for repeated Delete/− operations.
            try:
                old_index = int(str(role).split("_", 1)[1]) if role else 1
            except Exception:
                old_index = 1
            new_index = min(max(1, old_index), self.state.interior_count)
            self._selected_node_role = "interior_{}".format(new_index)
        else:
            self._selected_node_role = None
        self.sync_editors_from_state()
        self.calibrationChanged.emit(self.state.name)
        return True

    def _on_raw_node_dragged(self, role, value: float) -> None:
        if not (self._sensor_master and self.state.enabled and self._editable_pwl):
            return
        self._selected_node_role = str(role)
        self._selected_node_axis = MappingBar.RAW
        try:
            self.state.set_raw_for_role(str(role), float(value))
        except CalibrationError:
            return
        self.sync_editors_from_state()
        self.calibrationChanged.emit(self.state.name)

    def _on_angle_node_dragged(self, role, value: float) -> None:
        if not (self._sensor_master and self.state.enabled and self._editable_pwl):
            return
        role = str(role)
        self._selected_node_axis = MappingBar.ANGLE
        if not role.startswith("interior_"):
            return
        self._selected_node_role = role
        try:
            self.state.set_angle_for_role(role, float(value))
        except CalibrationError:
            return
        self.sync_editors_from_state()
        self.calibrationChanged.emit(self.state.name)

    def _on_node_selected(self, role, axis=MappingBar.RAW) -> None:
        self._selected_node_role = str(role)
        self._selected_node_axis = str(axis)
        self.sync_editors_from_state()

    def nudge_selected_node(self, direction: int) -> bool:
        """Nudge the selected flag by one Expert-editor step.

        Left/right never bypass the existing monotonic/crossing guards. If the
        requested step would cross a neighbour the move is simply refused.
        """
        if not (self._sensor_master and self.state.enabled and self._editable_pwl):
            return False
        role = self._selected_node_role
        if not role:
            return False
        step_sign = -1.0 if int(direction) < 0 else 1.0
        try:
            if self._selected_node_axis == MappingBar.ANGLE and str(role).startswith("interior_"):
                points = dict(self.state.angle_nodes())
                if role not in points:
                    return False
                self.state.set_angle_for_role(role, points[role] + step_sign * self.angle_mid.singleStep())
            else:
                points = dict(self.state.raw_nodes())
                if role not in points:
                    return False
                self.state.set_raw_for_role(role, points[role] + step_sign * self.raw_mid.singleStep())
        except CalibrationError:
            return False
        self.sync_editors_from_state()
        self.calibrationChanged.emit(self.state.name)
        return True

    def invert_calibration(self) -> bool:
        if not (self._sensor_master and self.state.enabled and self._editable_pwl and self._inversion_editable):
            return False
        try:
            self.state.invert_raw()
        except CalibrationError as exc:
            self._show_node_error(str(exc))
            return False
        self.sync_editors_from_state()
        self.calibrationChanged.emit(self.state.name)
        return True

    def _set_editor_warning(self, warned: bool) -> None:
        style = "QDoubleSpinBox { border: 1px solid #d08000; }" if warned else ""
        for box in (self.raw_a, self.raw_mid, self.raw_b, self.angle_a, self.angle_mid, self.angle_b):
            if box.isVisible() or box in (self.raw_a, self.raw_b, self.angle_a, self.angle_b):
                box.setStyleSheet(style)

    def _on_editor_changed(self, unused_value=None) -> None:
        if self._block_ui or not self._editable_pwl:
            return
        points = self.state.to_points()
        points[0] = (self.raw_a.value(), self.angle_a.value())
        points[-1] = (self.raw_b.value(), self.angle_b.value())
        role = self._selected_node_role
        if role is not None and role.startswith("interior_"):
            try:
                index = int(role.split("_", 1)[1])
            except Exception:
                index = -1
            if 1 <= index <= self.state.interior_count:
                points[index] = (self.raw_mid.value(), self.angle_mid.value())
        try:
            self.state.set_calibration_points(points)
        except CalibrationError:
            self._set_editor_warning(True)
            return
        self._set_editor_warning(False)
        self.sync_bars()
        self._refresh_row_revert_state()
        self.calibrationChanged.emit(self.state.name)

    def _reset_row(self) -> None:
        if not self._editable_pwl:
            return
        self.resetRequested.emit(self.state.name)

    def sync_editors_from_state(self) -> None:
        if not self._editable_pwl:
            return
        valid_roles = ["interior_{}".format(i + 1) for i in range(self.state.interior_count)]
        if self.state.interior_count:
            if self._selected_node_role is None:
                self._selected_node_role = valid_roles[0]
            elif self._selected_node_role.startswith("interior_") and self._selected_node_role not in valid_roles:
                self._selected_node_role = valid_roles[0]
        elif self._selected_node_role and self._selected_node_role.startswith("interior_"):
            self._selected_node_role = None
        selected_interior = self._selected_node_role in valid_roles
        self._block_ui = True
        try:
            self.raw_a.setValue(self.state.raw_a); self.raw_b.setValue(self.state.raw_b)
            self.angle_a.setValue(self.state.angle_a); self.angle_b.setValue(self.state.angle_b)
            self.raw_mid.setVisible(selected_interior); self.angle_mid.setVisible(selected_interior)
            if selected_interior:
                index = int(self._selected_node_role.split("_", 1)[1]) - 1
                point = self.state.interior_points[index]
                label = MappingBar._role_label(self._selected_node_role)
                self.raw_mid.setToolTip("{} raw ADC (selected interior calibration node)".format(label))
                self.angle_mid.setToolTip("{} calibrated angle (selected interior calibration node)".format(label))
                self.raw_mid.setValue(point[0]); self.angle_mid.setValue(point[1])
            self.use_box.setChecked(bool(self.state.enabled)); self.auto_box.setChecked(bool(self.state.auto_enabled))
        finally:
            self._block_ui = False
        self._set_editor_warning(False)
        self._update_enabled_state()
        self.sync_bars()

    def sync_bars(self) -> None:
        if not self._editable_pwl:
            return
        active_role = self._selected_node_role if self._selected else None
        self.raw_bar.set_selected_role(active_role)
        self.angle_bar.set_selected_role(active_role)
        self.raw_bar.set_show_labels(self._selected)
        self.angle_bar.set_show_labels(False)
        self.raw_bar.set_inversion_indicator_suppressed(self._suppress_inversion_indicator)
        self.raw_bar.set_polarity(self._display_inverted(), self._inversion_editable and self._sensor_master and self.state.enabled)
        self.raw_bar.set_display_mirrored(self._display_mirrored)
        self.raw_bar.set_raw_nodes(self.state.raw_current, self.state.raw_nodes())
        angle = self.state.angle_current
        if angle is None and self.state.raw_current is not None:
            try:
                angle = self.state.local_angle()
            except CalibrationError:
                angle = None
        self.angle_bar.set_angle_nodes(angle, self.state.angle_nodes())

    def refresh_live(self, raw: Optional[float], calibrated: Optional[float]) -> None:
        previous_raw = self.state.raw_current
        previous_angle = self.state.angle_current
        self.state.raw_current = raw; self.state.angle_current = calibrated
        raw_text = "—" if raw is None else "{:.0f}".format(float(raw))
        if self.raw_current.text() != raw_text:
            self.raw_current.setText(raw_text)
        angle = calibrated
        if angle is None and raw is not None:
            try: angle = self.state.local_angle(raw)
            except CalibrationError: angle = None
        angle_text = "—" if angle is None else "{:.1f}°".format(float(angle))
        if self.angle_current.text() != angle_text:
            self.angle_current.setText(angle_text)
        if previous_raw != raw or previous_angle != calibrated:
            self.sync_bars()

class DerivedAngleBar(QtWidgets.QWidget):
    """Read-only bar for one semantic fusion output."""
    def __init__(self, limit_deg: float = 40.0, parent=None):
        super(DerivedAngleBar, self).__init__(parent)
        self.limit_deg = max(1.0, abs(float(limit_deg)))
        self.value = None
        self.setMinimumWidth(190); self.setFixedHeight(23)
        self.setToolTip("Read-only semantic fusion output (degrees)")

    def set_value(self, value):
        self.value = None if value is None else float(value)
        self.update()

    def paintEvent(self, event):  # noqa: N802
        painter = QtGui.QPainter(self); painter.setRenderHint(QtGui.QPainter.Antialiasing, True)
        palette = self.palette(); y = self.height() * 0.62; left = 8.0; right = max(left + 20.0, self.width() - 8.0)
        painter.setPen(QtGui.QPen(palette.color(QtGui.QPalette.Mid), 1)); painter.drawLine(int(left), int(y), int(right), int(y))
        centre = (left + right) / 2.0; painter.drawLine(int(centre), int(y - 4), int(centre), int(y + 4))
        if self.value is not None and math.isfinite(self.value):
            f = max(-1.0, min(1.0, self.value / self.limit_deg))
            x = centre + f * (right - left) / 2.0
            painter.setBrush(QtGui.QColor(0, 135, 145)); painter.setPen(QtCore.Qt.NoPen); painter.drawEllipse(QtCore.QPointF(x, y), 4.0, 4.0)
        painter.setPen(palette.color(QtGui.QPalette.Mid))
        fm = QtGui.QFontMetrics(painter.font()); a = "−{:g}°".format(self.limit_deg); b = "+{:g}°".format(self.limit_deg)
        painter.drawText(0, int(y + 5), a); painter.drawText(int(self.width() - fm.horizontalAdvance(b)), int(y + 5), b)


class DerivedSignalRow(object):
    """Read-only table row for a semantic output of a fusion node.

    Fusion access deliberately lives on the derived row itself: this keeps the
    physical Sensor column compact and makes the table hierarchy read naturally
    as physical sensors above, reconstructed/fusion quantities below.
    """
    ROW_H = 30
    def __init__(self, name: str, limit_deg: float = 40.0,
                 fusion_id: str = "", fusion_label: str = "",
                 fusion_callback=None):
        self.name = str(name); self._table = None; self._table_row = -1
        self._fusion_id = str(fusion_id or "")
        self._fusion_label = str(fusion_label or "")
        self._fusion_callback = fusion_callback
        self.channel_cell = RowCellWidget(); l = QtWidgets.QHBoxLayout(self.channel_cell); l.setContentsMargins(3,0,3,0)
        tag = QtWidgets.QLabel("ƒ"); tag.setAlignment(QtCore.Qt.AlignCenter); tag.setToolTip("Derived signal from fusion node"); l.addWidget(tag)
        self.sensor_cell = RowCellWidget(); l = QtWidgets.QHBoxLayout(self.sensor_cell); l.setContentsMargins(3,0,3,0)
        label = QtWidgets.QLabel(self.name); label.setToolTip("Derived/fusion output"); l.addWidget(label)
        self.bar_cell = RowCellWidget(); l = QtWidgets.QHBoxLayout(self.bar_cell); l.setContentsMargins(2,0,2,0)
        self.bar = DerivedAngleBar(limit_deg); l.addWidget(self.bar)
        self.current_cell = RowCellWidget(); l = QtWidgets.QHBoxLayout(self.current_cell); l.setContentsMargins(2,0,2,0)
        self.current = QtWidgets.QLabel("—"); self.current.setAlignment(QtCore.Qt.AlignRight | QtCore.Qt.AlignVCenter); l.addWidget(self.current)
        self.exact_cell = RowCellWidget(); l = QtWidgets.QHBoxLayout(self.exact_cell); l.setContentsMargins(2,0,2,0)
        e = QtWidgets.QLabel("derived"); e.setAlignment(QtCore.Qt.AlignCenter); e.setToolTip("Computed by a fusion node; not independently calibrated"); l.addWidget(e)
        self.auto_cell = RowCellWidget(); l = QtWidgets.QHBoxLayout(self.auto_cell); l.setContentsMargins(2,0,2,0); l.setSpacing(2)
        self.fusion_button = QtWidgets.QToolButton()
        self.fusion_button.setAutoRaise(True)
        self.fusion_button.setCursor(QtCore.Qt.PointingHandCursor)
        l.addStretch(1); l.addWidget(self.fusion_button); l.addStretch(1)
        self._cells=[self.channel_cell,self.sensor_cell,self.bar_cell,self.current_cell,self.exact_cell,self.auto_cell]
        self._refresh_fusion_button()
        self.fusion_button.clicked.connect(self._request_fusion)

    def _refresh_fusion_button(self) -> None:
        if self._fusion_id:
            # Mathematical angle brackets are compact (unlike the historical
            # full-width CJK brackets); the row identity + tooltip carries the
            # concrete fusion name, so the button can stay icon-sized.
            self.fusion_button.setText("⟨ƒ⟩")
            self.fusion_button.setToolTip("Open fusion interface {} ({})".format(
                self._fusion_id, self._fusion_label or "fusion"))
            self.fusion_button.setEnabled(True)
            self.fusion_button.setVisible(True)
        else:
            self.fusion_button.setText("fusion")
            self.fusion_button.setToolTip("Fusion source is not currently identified")
            self.fusion_button.setEnabled(False)
            self.fusion_button.setVisible(True)

    def set_fusion_link(self, fusion_id: str, fusion_label: str = "", callback=None) -> None:
        self._fusion_id = str(fusion_id or "")
        self._fusion_label = str(fusion_label or "")
        if callback is not None:
            self._fusion_callback = callback
        self._refresh_fusion_button()

    def _request_fusion(self) -> None:
        if self._fusion_id and callable(self._fusion_callback):
            self._fusion_callback(self._fusion_id)

    def install_into_table(self, table, row_index: int) -> None:
        self._table=table; self._table_row=int(row_index)
        # Continue the table's absolute even/odd rhythm through derived rows
        # instead of restarting the stripe pattern at the fusion section.
        colour = QtGui.QColor(224,242,242) if (int(row_index) % 2 == 0) else QtGui.QColor(232,247,247)
        brush=QtGui.QBrush(colour)
        for col, widget in enumerate(self._cells):
            item=QtWidgets.QTableWidgetItem(); item.setFlags(QtCore.Qt.ItemIsEnabled); item.setBackground(brush)
            table.setItem(row_index,col,item); table.setCellWidget(row_index,col,widget); widget.set_row_colour(colour)
        table.setRowHeight(row_index,self.ROW_H)

    def refresh_live(self, value) -> None:
        self.bar.set_value(value)
        self.current.setText("—" if value is None else "{:.1f}°".format(float(value)))


class PostureCalibrationWidget(QtWidgets.QWidget):
    """Top-level posture calibration widget."""
    def save_settings(self, settings):
        return None

    def restore_settings(self, settings):
        return None


class RqtTitleBarPlaceholder(QtWidgets.QWidget):
    """Zero-height standalone-rqt title bar with the DockWidget settings API.

    qt_gui's DockWidget persists settings on its *title bar widget*.  Delta-1.4
    replaced that title bar with a plain QWidget to hide the duplicate heading,
    which caused the shutdown AttributeError seen on the user's machine.
    """
    def __init__(self, parent=None):
        super(RqtTitleBarPlaceholder, self).__init__(parent)
        self.setFixedHeight(0)

    def save_settings(self, settings):
        return None

    def restore_settings(self, settings):
        return None

# ---------------------------------------------------------------------------
# Main rqt plugin (class name intentionally unchanged)
# ---------------------------------------------------------------------------
class SrGuiCybergloveCalibrator(Plugin):
    """Data-driven free-motion posture calibrator for RBM gloves."""

    name = "RBM Posture Calibration"

    def __init__(self, context):
        super(SrGuiCybergloveCalibrator, self).__init__(context)
        self.setObjectName("RBM Posture Calibration")

        self.ns = _normalize_namespace(rospy.get_namespace())
        self.source_raw_topic = _topic(self.ns, SOURCE_RAW_TOPIC_SUFFIX)
        self.raw_topic = _topic(self.ns, RAW_TOPIC_SUFFIX)
        self.calibrated_topic = _topic(self.ns, CALIBRATED_TOPIC_SUFFIX)
        self.derived_topic = _topic(self.ns, DERIVED_TOPIC_SUFFIX)
        self._lock = threading.RLock()
        self._source_raw_values: List[float] = []
        self._source_raw_names: List[str] = []
        self._raw_values: Dict[str, float] = {}
        self._calibrated_values: Dict[str, float] = {}
        self._derived_values: Dict[str, float] = {}
        self._derived_names: List[str] = []
        self._derived_rows: Dict[str, DerivedSignalRow] = {}
        self._inventory: List[str] = []
        self._states: "OrderedDict[str, SensorCalibrationState]" = OrderedDict()
        self._rows: Dict[str, SensorRow] = {}
        self._selected_name: Optional[str] = None
        self._dirty = False
        self._session_modified = False
        self._shutdown = False
        self._last_apply_monotonic = 0.0
        self._last_apply_message = "not applied yet"
        self._pending_calibration_apply = False
        self._reload_retry_not_before = 0.0
        self._reload_retry_interval_s = 2.0
        self._last_tick_monotonic = time.monotonic()
        self._calibration_running = False
        self._working_base_calibration = None
        self._session_reference_calibration = None
        self._loaded_session_source = ""
        self._standalone_rqt = ("-s" in sys.argv and any("sr_gui_cyberglove_calibrator" in str(a) for a in sys.argv))
        self._tactile_count: Optional[int] = None
        self._imu_present: Optional[bool] = None
        self._serial_number = "—"
        self._product_number = "—"
        self._hand_map_dialog = None
        self._svg_hover_name = None
        self._expert_window_size = None
        self._column_resize_guard = False
        self._global_display_mirrored = False
        self._kinematic_mapping_enabled = False
        self._task_mode = 0  # 0 calibration, 1 kinematic mapping, 2 HW mapping
        self._kinematic_tab_dirty = False
        self._kinematic_tab_state = "unknown"
        self._kinematic_targets = []
        self._kinematic_cells = {}
        # D144a: each task remembers its own base-column visibility.  The
        # physical QTableWidget remains shared; only the view preference differs.
        self._task_column_states = {
            0: (True, True, True, True),       # Calibration
            1: (False, False, False, False),   # Kinematic Mapping
            2: (False, True, False, False),    # HW Ch. Mapping
        }
        self._column_state_guard = False
        self._kinematic_refresh_guard = False
        self._kinematic_matrix_hover = (-1, -1)
        self._kinematic_matrix_active = (-1, -1)
        self._mapping_preview_requested = False
        self._mapping_preview_last_lease_refresh = 0.0
        self._mapping_preview_generation = 0
        self._mapping_preview_last_status = ""
        self._mapping_preview_reload_pending = False

        # Delta-1.12 channel->sensor canonicalisation state. The mapping is a
        # complete permutation: every physical input channel is assigned exactly
        # one physical sensor identity, then the canonicalizer republishes those
        # values in the legacy matrix order.
        self._canonicalizer_node = _topic(self.ns, CHANNEL_CANONICALIZER_NODE).rstrip("/")
        self.mapping_reload_service_name = self._canonicalizer_node + CHANNEL_RELOAD_SERVICE_SUFFIX
        self.mapping_param = self._canonicalizer_node + "/channel_to_sensor"
        self.canonical_order_param = self._canonicalizer_node + "/canonical_order"
        self.mapping_file_param = self._canonicalizer_node + "/mapping_file"
        self._canonical_order: List[str] = list(LEGACY_CANONICAL_ORDER_16)
        self._channel_map: List[str] = list(LEGACY_CANONICAL_ORDER_16)
        self._baseline_channel_map: List[str] = list(self._channel_map)
        self.channel_mapping_file: str = ""
        self._mapping_dirty = False
        self._loaded_mapping_source = ""
        self._mapping_available = False
        self._mapping_last_message = "canonicalizer not discovered"
        self._mapping_reload_proxy = None
        self._mapping_combo_block = False
        self._last_mapping_discovery_monotonic = 0.0
        self._last_fusion_discovery_monotonic = 0.0
        self.remapper_runtime_base = _topic(self.ns, "cyberglove_human_remapper").rstrip("/")
        self.mapping_graph_param = self.remapper_runtime_base + "/mapping_graph"
        self.mapping_graph_authority_param = self.remapper_runtime_base + "/mapping_graph_authority_enabled"
        self.mapping_graph_operator_param = self.remapper_runtime_base + "/mapping_graph_operator_authorized"
        self.mapping_graph_operator_lease_param = self.remapper_runtime_base + "/mapping_graph_operator_lease_until_wall"
        self.mapping_graph_reload_generation_param = self.remapper_runtime_base + "/mapping_graph_reload_generation"
        self.mapping_graph_control_base = self.remapper_runtime_base + "/mapping_graph_control"
        self.fusion_descriptor_base = _topic(
            self.ns, "cyberglove_human_remapper/fusion_nodes/finger_abduction"
        ).rstrip("/")
        self.thumb_fusion_descriptor_base = _topic(
            self.ns, "cyberglove_human_remapper/fusion_nodes/thumb_cmc"
        ).rstrip("/")

        self._signals = _GuiSignals()
        self._signals.inventory_changed.connect(self._rebuild_rows)
        self._signals.derived_inventory_changed.connect(self._sync_derived_rows)
        self._signals.metadata_changed.connect(self._refresh_header)

        self.reload_service_name = self._discover_reload_service()
        self.calibration_param = self._discover_calibration_param()
        self.calibration_file = self._discover_calibration_file()
        self._reload_proxy = (
            rospy.ServiceProxy(self.reload_service_name, Trigger)
            if self.reload_service_name
            else None
        )
        self._discover_channel_mapping_runtime()

        self._baseline_calibration = self._load_current_calibration()
        self._calibration_order = self._load_preferred_order()
        self._session_start_calibration = clone_calibration(self._baseline_calibration)
        self._working_base_calibration = clone_calibration(self._baseline_calibration)
        self._session_reference_calibration = clone_calibration(self._baseline_calibration)

        self._settings = QtCore.QSettings("Robomantic", "PostureCalibratorDelta1")
        self._make_widget(context)
        self._widget.installEventFilter(self)
        self._make_shortcuts()
        # D118 table-fix: discover semantic fusion outputs from the runtime
        # descriptor without rebuilding the physical sensor rows.  The topic
        # callback remains authoritative for live values.
        QtCore.QTimer.singleShot(100, self._discover_fusion_outputs)

        self._source_raw_sub = rospy.Subscriber(
            self.source_raw_topic, JointState, self._source_raw_callback, queue_size=1
        )
        self._raw_sub = rospy.Subscriber(
            self.raw_topic, JointState, self._raw_callback, queue_size=1
        )
        self._cal_sub = rospy.Subscriber(
            self.calibrated_topic, JointState, self._calibrated_callback, queue_size=1
        )
        self._derived_sub = rospy.Subscriber(
            self.derived_topic, JointState, self._derived_callback, queue_size=1
        )
        self._tactile_sub = self._try_subscribe_tactile()

        self._timer = QtCore.QTimer(self._widget)
        self._timer.setInterval(UI_TICK_MS)
        self._timer.timeout.connect(self._tick)
        self._timer.start()

        # Device metadata discovery can involve service introspection. Run after
        # the GUI is shown so startup stays responsive.
        QtCore.QTimer.singleShot(50, self._discover_device_metadata)
        self._refresh_header()

    # ----- ROS discovery -------------------------------------------------
    def _discover_reload_service(self) -> Optional[str]:
        try:
            services = rosservice.get_service_list(namespace=self.ns)
        except Exception as exc:
            rospy.logwarn("Delta-1: cannot list services: %s", exc)
            return None
        candidates = [s for s in services if s.endswith(RELOAD_SERVICE_SUFFIX)]
        if not candidates:
            return None
        for service in candidates:
            if "glove_bend_sensor_calib" in service:
                return service
        return sorted(candidates)[0]

    def _discover_calibration_param(self) -> str:
        preferred = _topic(self.ns, CALIBRATION_PARAM_SUFFIX)
        if rospy.has_param(preferred):
            return preferred
        if rospy.has_param("/cyberglove/calibration"):
            return "/cyberglove/calibration"
        return preferred

    def _discover_calibration_file(self) -> str:
        candidates = []
        if self.reload_service_name:
            node_path = self.reload_service_name[: -len(RELOAD_SERVICE_SUFFIX)]
            candidates.append(node_path + "/path_to_calibration")
        candidates.extend([
            _topic(self.ns, "cyberglove/path_to_calibration"),
            "/cyberglove/path_to_calibration",
        ])
        for param in candidates:
            try:
                if rospy.has_param(param):
                    value = rospy.get_param(param)
                    if value:
                        return os.path.abspath(os.path.expanduser(str(value)))
            except Exception:
                pass
        return ""

    def _discover_channel_mapping_runtime(self) -> None:
        """Discover Delta-1.12 canonicalizer params/service without blocking startup."""
        try:
            if rospy.has_param(self.canonical_order_param):
                canonical = list(rospy.get_param(self.canonical_order_param))
            else:
                canonical = list(LEGACY_CANONICAL_ORDER_16)
            if rospy.has_param(self.mapping_param):
                mapping = list(rospy.get_param(self.mapping_param))
            else:
                mapping = list(canonical)
            validate_mapping(canonical, mapping, require_complete=True)
            self._canonical_order = canonical
            self._channel_map = mapping
            self._baseline_channel_map = list(mapping)
            if rospy.has_param(self.mapping_file_param):
                value = rospy.get_param(self.mapping_file_param)
                if value:
                    self.channel_mapping_file = os.path.abspath(os.path.expanduser(str(value)))
            services = rosservice.get_service_list(namespace=self.ns)
            self._mapping_available = self.mapping_reload_service_name in services
            if self._mapping_available:
                self._mapping_reload_proxy = rospy.ServiceProxy(
                    self.mapping_reload_service_name, Trigger
                )
                self._mapping_last_message = "mapping ready"
            else:
                self._mapping_last_message = "canonicalizer service not found"
        except Exception as exc:
            self._mapping_available = False
            self._mapping_last_message = "mapping discovery failed: {}".format(exc)
            rospy.logwarn("Delta-1.12 channel mapping unavailable: %s", exc)

    def _apply_channel_mapping(self, mapping: List[str], reason: str = "live") -> bool:
        """Apply a complete channel permutation to the canonicalizer live."""
        try:
            validate_mapping(self._canonical_order, mapping, require_complete=True)
            if not self._mapping_available or self._mapping_reload_proxy is None:
                self._mapping_last_message = "blocked: canonicalizer service missing"
                return False
            rospy.set_param(self.canonical_order_param, list(self._canonical_order))
            rospy.set_param(self.mapping_param, list(mapping))
            response = self._mapping_reload_proxy()
            if hasattr(response, "success") and not response.success:
                self._mapping_last_message = "reload rejected: {}".format(
                    getattr(response, "message", "unknown reason")
                )
                return False
            self._channel_map = list(mapping)
            self._mapping_last_message = "{} mapping applied".format(reason)
            return True
        except Exception as exc:
            self._mapping_last_message = "mapping apply failed: {}".format(exc)
            rospy.logerr("Delta-1.12 mapping apply failed: %s", exc)
            return False

    def _load_current_calibration(self) -> OrderedDict:
        try:
            if rospy.has_param(self.calibration_param):
                return calibration_from_ros_param(rospy.get_param(self.calibration_param))
        except Exception as exc:
            rospy.logwarn("Delta-1: cannot read calibration parameter %s: %s", self.calibration_param, exc)
        if self.calibration_file and os.path.isfile(self.calibration_file):
            try:
                return parse_calibration_xml(self.calibration_file)
            except CalibrationError as exc:
                rospy.logerr("Delta-1: %s", exc)
        return OrderedDict()

    def _load_preferred_order(self) -> List[str]:
        if self.calibration_file and os.path.isfile(self.calibration_file):
            try:
                return list(parse_calibration_xml(self.calibration_file).keys())
            except CalibrationError:
                pass
        return list(self._baseline_calibration.keys())

    def _try_subscribe_tactile(self):
        try:
            from tactile_msgs.msg import TactileState

            return rospy.Subscriber(
                _topic(self.ns, "TactileGlove"),
                TactileState,
                self._tactile_callback,
                queue_size=1,
            )
        except Exception:
            return None

    def _discover_device_metadata(self) -> None:
        # Serial number from the existing serial protocol service, if available.
        try:
            services = rosservice.get_service_list(namespace=self.ns)
            serial_services = [s for s in services if s.endswith("get_serialnumber")]
            if serial_services:
                from agni_serial_protocol.srv import GetSerialNumber

                proxy = rospy.ServiceProxy(sorted(serial_services)[0], GetSerialNumber)
                response = proxy()
                self._serial_number = str(response.serial_number) or "—"
        except Exception as exc:
            rospy.logdebug("Delta-1: serial number discovery unavailable: %s", exc)

        # If the serial service returns a firmware/build descriptor rather than
        # the device SN, recover the SN from the per-device calibration path.
        if not re.match(r"^\d{4}-\d{4}$", self._serial_number or ""):
            match = re.search(r"/config/([^/]+)/posture/", self.calibration_file or "")
            if match:
                self._serial_number = match.group(1)

        # Product number from the serial-number config folder. Avoid PyYAML here
        # so this GUI introduces no additional dependency beyond the existing stack.
        if self._serial_number != "—":
            try:
                root = rospkg.RosPack().get_path("rbm_launchfiles")
                settings = os.path.join(root, "config", self._serial_number, "settings.yaml")
                if os.path.isfile(settings):
                    with open(settings, "r", encoding="utf-8") as handle:
                        for line in handle:
                            match = re.match(r"^\s*pn\s*:\s*([^#]+)", line)
                            if match:
                                self._product_number = match.group(1).strip().strip('"\'')
                                break
            except Exception as exc:
                rospy.logdebug("Delta-1: product number discovery unavailable: %s", exc)

        try:
            published = rospy.get_published_topics(self.ns)
            self._imu_present = any(
                name.endswith("/BNO08X") or msg_type == "sensor_msgs/Imu"
                for name, msg_type in published
            )
        except Exception:
            self._imu_present = None

        self._signals.metadata_changed.emit()

    # ----- GUI construction ----------------------------------------------
    @staticmethod
    def _make_compact_button(text: str, tooltip: str, callback) -> QtWidgets.QToolButton:
        button = QtWidgets.QToolButton()
        button.setText(text)
        button.setToolTip(tooltip)
        button.setFixedWidth(23)
        button.setFixedHeight(20)
        button.setStyleSheet("QToolButton { padding: 0px 1px; margin: 0px; }")
        button.clicked.connect(callback)
        return button

    def _make_widget(self, context) -> None:
        self._widget = PostureCalibrationWidget()
        self._widget.setObjectName("RBMPostureCalibration")
        self._widget.setWindowTitle("RBM Posture Calibration")
        try:
            posture_icon = QtGui.QIcon(resource_path(False))
            self._widget.setWindowIcon(posture_icon)
            app = QtWidgets.QApplication.instance()
            if app is not None:
                app.setWindowIcon(posture_icon)
        except Exception:
            pass
        self._widget.setMinimumWidth(330)
        if context is not None:
            context.add_widget(self._widget)
        if self._standalone_rqt:
            QtCore.QTimer.singleShot(0, self._hide_standalone_dock_titlebar)
            QtCore.QTimer.singleShot(150, self._hide_standalone_dock_titlebar)

        outer = QtWidgets.QVBoxLayout(self._widget)
        self._outer_layout = outer
        outer.setContentsMargins(5, 3, 5, 0)
        outer.setSpacing(1)

        # Compact top area: three left-aligned functional rows share one line
        # block with the always-visible hand map at the upper right.
        top_band = QtWidgets.QHBoxLayout()
        top_band.setContentsMargins(0, 0, 0, 0); top_band.setSpacing(4)
        top_left = QtWidgets.QWidget(); tl = QtWidgets.QVBoxLayout(top_left)
        tl.setContentsMargins(0, 0, 0, 0); tl.setSpacing(3)

        self.header_details = ElidedLabel()
        font = QtGui.QFont(self.header_details.font()); font.setBold(True); self.header_details.setFont(font)
        self.header_details.setAlignment(QtCore.Qt.AlignLeft | QtCore.Qt.AlignTop)
        tl.addWidget(self.header_details, 0, QtCore.Qt.AlignTop)

        # D144 task modes are a presentation switch over one shared table and
        # one shared mapping scene.  Do not instantiate independent tab pages:
        # calibration, kinematic mapping and HW mapping must keep the same row,
        # selection and graph state underneath.
        tab_line = QtWidgets.QHBoxLayout(); tab_line.setContentsMargins(0,0,0,0); tab_line.setSpacing(0)
        self.task_tabs = QtWidgets.QTabBar()
        self.task_tabs.setObjectName("PostureTaskTabs")
        self.task_tabs.setExpanding(False)
        self.task_tabs.setDrawBase(True)
        self.task_tabs.setSizePolicy(QtWidgets.QSizePolicy.Expanding, QtWidgets.QSizePolicy.Fixed)
        self.task_tabs.addTab("Calibration")
        self.task_tabs.addTab("Kinematic Mapping")
        self.task_tabs.addTab("HW Ch. Mapping")
        self.task_tabs.setTabToolTip(0, "Routine raw ADC → calibrated angle setup for the current wearer/glove.")
        self.task_tabs.setTabToolTip(1, "Edit and validate sensor → semantic hand-DoF mapping, weights, fusion and topology.")
        self.task_tabs.setTabToolTip(2, "Assign physical hardware channels to named glove sensors; normally needed only for glove build/repair.")
        self.task_tabs.currentChanged.connect(self._set_task_mode)
        # Let the native QTabBar span the complete left band.  Qt then draws
        # its own folder baseline/shadow consistently, as in the enlarged map.
        tab_line.addWidget(self.task_tabs, 1)
        tl.addLayout(tab_line)

        self.calibration_storage = QtWidgets.QWidget()
        file_line = QtWidgets.QHBoxLayout(self.calibration_storage); file_line.setContentsMargins(0,0,0,0); file_line.setSpacing(1)
        active_label = QtWidgets.QLabel("Active:")
        active_palette = active_label.palette(); active_palette.setColor(QtGui.QPalette.WindowText, active_palette.color(QtGui.QPalette.Mid)); active_label.setPalette(active_palette)
        file_line.addWidget(active_label)
        self.path_label = SelectablePathLine(self.calibration_file or "active calibration path unknown"); file_line.addWidget(self.path_label, 1)
        self.reset_button = QtWidgets.QPushButton("Reset"); self.reset_button.setMinimumWidth(52); self.reset_button.clicked.connect(self._reset_session)
        self.reset_button.setToolTip("Discard unsaved calibration edits and restore the current session reference.")
        self.load_button = QtWidgets.QPushButton("Load…"); self.load_button.setMinimumWidth(58); self.load_button.clicked.connect(self._load_session_calibration)
        self.load_button.setToolTip("Load a bend-calibration file into the current session and apply it live.")
        self.save_button = QtWidgets.QPushButton("Save active"); self.save_button.setMinimumWidth(88); self.save_button.clicked.connect(self._save_active)
        self.save_button.setToolTip("Safely save the current calibration to the active file, keep a backup, and reload it live.")
        self.export_button = QtWidgets.QPushButton("Export…"); self.export_button.setMinimumWidth(74); self.export_button.clicked.connect(self._export_copy)
        self.export_button.setToolTip("Write a calibration copy without changing the active calibration path.")
        for b in (self.reset_button,self.load_button,self.save_button,self.export_button): file_line.addWidget(b)

        self.calibration_controls = QtWidgets.QWidget()
        control_line = QtWidgets.QHBoxLayout(self.calibration_controls); control_line.setContentsMargins(0,0,0,0); control_line.setSpacing(3)
        self.run_button = QtWidgets.QPushButton("Start Calib"); self.run_button.setObjectName("StartCalibButton"); self.run_button.setCheckable(True); self.run_button.setMinimumWidth(92)
        run_palette = self.run_button.palette(); run_palette.setColor(QtGui.QPalette.Button, ROW_HOVER); self.run_button.setPalette(run_palette)
        self.run_button.setToolTip("Start/freeze free-motion calibration (Space)"); self.run_button.toggled.connect(self._set_calibration_running); control_line.addWidget(self.run_button)
        control_line.addSpacing(5)
        auto_block = QtWidgets.QWidget(); auto_layout = QtWidgets.QHBoxLayout(auto_block); auto_layout.setContentsMargins(0,0,0,0); auto_layout.setSpacing(2)
        self.narrow_enabled = QtWidgets.QCheckBox("Auto-narrow"); self.narrow_enabled.setChecked(True); self.narrow_enabled.toggled.connect(self._refresh_hierarchy_ui)
        self.narrow_enabled.setToolTip("During calibration, slowly contract each Auto-enabled sensor's outer raw-ADC range toward observed motion; new excursions can still expand it.")
        self.narrow_rate = QtWidgets.QDoubleSpinBox(); self.narrow_rate.setRange(0.0,500.0); self.narrow_rate.setDecimals(0); self.narrow_rate.setSingleStep(1.0); self.narrow_rate.setValue(30.0); self.narrow_rate.setSuffix(" ADC/s"); self.narrow_rate.setMaximumWidth(92); self.narrow_rate.setLocale(QtCore.QLocale.c())
        self.narrow_rate.setToolTip("Maximum Auto-narrow contraction speed of each outer raw-ADC limit, in ADC counts per second.")
        self.collapse_button = QtWidgets.QPushButton("Collapse"); self.collapse_button.clicked.connect(self._collapse_auto_rows)
        self.collapse_button.setToolTip("For Auto-enabled two-point sensors, collapse the raw range around the current value to seed a new calibration; sensors with interior nodes are left unchanged.")
        auto_layout.addWidget(self.narrow_enabled); auto_layout.addWidget(self.narrow_rate); auto_layout.addWidget(self.collapse_button)
        control_line.addWidget(auto_block); control_line.addStretch(1)
        tl.addWidget(self.calibration_controls, 0, QtCore.Qt.AlignTop)
        tl.addStretch(1)
        top_band.addWidget(top_left, 1, QtCore.Qt.AlignTop)

        # Hand map is ~25% larger than Delta-1.6 and its tools overlay its wrist
        # region, consuming no additional vertical row.
        # The source SVG is 350×500, so 88×118 keeps the same height-limited
        # render scale as the former 108×118 box while trimming unused side air.
        map_compact = QtWidgets.QWidget(); map_compact.setFixedSize(88, 118)
        map_grid = QtWidgets.QGridLayout(map_compact); map_grid.setContentsMargins(0,0,0,0); map_grid.setSpacing(0)
        mirror = self.ns.strip("/").lower() == "right"
        # Keep X-ray state as a shared controller for the compact/large views,
        # but do not expose a redundant disabled checkbox in the tiny map.
        # The large editor owns the visible X-ray control.
        self.hand_xray_box = QtWidgets.QCheckBox("X-ray", map_compact)
        self.hand_xray_box.setChecked(str(self._settings.value("handmap/xray", "true")).lower() in ("1", "true"))
        self.hand_xray_box.setVisible(False)
        self._hand_layout_path = os.path.abspath(os.path.expanduser(str(self._settings.value("handmap/layout_path", default_layout_path()))))
        self.hand_map_small = HandSvgWidget(map_compact, mirror=mirror, xray=self.hand_xray_box.isChecked()); self.hand_map_small.set_layout_path(self._hand_layout_path, reload=True); self.hand_map_small.set_published_sensors(list(self._channel_map)); self.hand_map_small.setMinimumSize(88,118); self.hand_map_small.setMaximumSize(88,118)
        map_grid.addWidget(self.hand_map_small,0,0)
        map_tools = QtWidgets.QWidget(map_compact); mt=QtWidgets.QHBoxLayout(map_tools); mt.setContentsMargins(1,0,1,1); mt.setSpacing(1); mt.addStretch(1)
        self.hand_map_open=QtWidgets.QToolButton(); self.hand_map_open.setAutoRaise(True); self.hand_map_open.setFixedSize(20, 20); self.hand_map_open.setIconSize(QtCore.QSize(14, 14)); mt.addWidget(self.hand_map_open)
        self._set_hand_map_open_visual(False)
        # Keep only the small expand glyph; the former translucent wrist bar
        # covered useful SVG content without carrying additional information.
        map_tools.setStyleSheet("background: transparent;")
        map_grid.addWidget(map_tools,0,0,alignment=QtCore.Qt.AlignBottom)
        top_band.addWidget(map_compact, 0, QtCore.Qt.AlignTop | QtCore.Qt.AlignRight)
        outer.addLayout(top_band)

        self.hand_xray_box.toggled.connect(self._set_hand_map_xray)
        self.hand_map_open.clicked.connect(self._open_hand_map_dialog)
        self.hand_map_small.doubleClicked.connect(self._open_hand_map_dialog)
        self.hand_map_small.sensorClicked.connect(lambda name: self._select_sensor(name, scroll=True))
        self.hand_map_small.sensorHovered.connect(self._on_svg_sensor_hovered)

        # One shared table serves all task modes. Expert gates advanced controls
        # and mapping tasks, but routine Calibration remains available.
        self.expert_container = QtWidgets.QWidget()
        expert = QtWidgets.QVBoxLayout(self.expert_container); expert.setContentsMargins(0,0,0,0); expert.setSpacing(2)

        # Compact mode-control row.  It lives in the same top band as the tiny
        # hand map instead of consuming a separate labelled/boxed table row.
        self.proto_group = QtWidgets.QWidget()
        pl = QtWidgets.QHBoxLayout(self.proto_group); pl.setContentsMargins(0,0,0,0); pl.setSpacing(4)
        self.persistence_label = QtWidgets.QLabel("Persistence")
        self.live_apply_label = QtWidgets.QLabel("Live apply")
        self.persistence_ms=QtWidgets.QSpinBox(); self.persistence_ms.setRange(0,1000); self.persistence_ms.setValue(DEFAULT_PERSISTENCE_MS); self.persistence_ms.setSuffix(" ms")
        self.apply_hz=QtWidgets.QDoubleSpinBox(); self.apply_hz.setRange(0.2,10.0); self.apply_hz.setDecimals(1); self.apply_hz.setValue(DEFAULT_APPLY_HZ); self.apply_hz.setSuffix(" Hz"); self.apply_hz.setLocale(QtCore.QLocale.c())
        pl.addWidget(self.persistence_label); pl.addWidget(self.persistence_ms); pl.addWidget(self.live_apply_label); pl.addWidget(self.apply_hz)
        self.invert_unlock=QtWidgets.QCheckBox("Enable inverting"); self.invert_unlock.setChecked(False); self.invert_unlock.setToolTip("Unlock the tiny i polarity control on each raw bar. Inversion mirrors calibration ADC nodes; anatomical angles are unchanged."); self.invert_unlock.toggled.connect(self._refresh_hierarchy_ui); pl.addWidget(self.invert_unlock)
        self.columns_button=QtWidgets.QToolButton(); self.columns_button.setText("Columns…"); self.columns_button.setPopupMode(QtWidgets.QToolButton.InstantPopup)
        self.columns_button.setToolTip("Choose which table columns are visible in this task; each task remembers its own selection.")
        menu=QtWidgets.QMenu(self.columns_button)
        self.col_calibration_action=menu.addAction("Calibration bars"); self.col_calibration_action.setCheckable(True); self.col_calibration_action.setChecked(True)
        self.col_current_action=menu.addAction("Current values"); self.col_current_action.setCheckable(True); self.col_current_action.setChecked(True)
        self.col_exact_action=menu.addAction("Exact min/max"); self.col_exact_action.setCheckable(True); self.col_exact_action.setChecked(True)
        self.col_auto_action=menu.addAction("Auto / fusion controls"); self.col_auto_action.setCheckable(True); self.col_auto_action.setChecked(True)
        for action in (self.col_calibration_action,self.col_current_action,self.col_exact_action,self.col_auto_action): action.toggled.connect(self._on_task_column_toggled)
        self.columns_button.setMenu(menu); pl.addWidget(self.columns_button); pl.addStretch(1)
        tl.addWidget(self.proto_group, 0, QtCore.Qt.AlignTop)

        # One real QTableWidget owns header + data geometry.  This prevents
        # live-value width changes from shifting the bar column and guarantees
        # that column hiding collapses all of its space.
        self.calibration_table = QtWidgets.QTableWidget(1, 6)
        self.calibration_table.setObjectName("PostureCalibrationTable")
        self.calibration_table.horizontalHeader().setVisible(False)
        self.calibration_table.verticalHeader().setVisible(False)
        self.calibration_table.setShowGrid(True)
        self.calibration_table.setAlternatingRowColors(True)
        # Row highlighting is painted explicitly by SensorRow. Native table
        # selection used the same blue as calibration flags and also interfered
        # with raw-anchor drag gestures.
        self.calibration_table.setSelectionMode(QtWidgets.QAbstractItemView.NoSelection)
        self.calibration_table.setMouseTracking(True)
        self.calibration_table.setEditTriggers(QtWidgets.QAbstractItemView.NoEditTriggers)
        self.calibration_table.setSizeAdjustPolicy(QtWidgets.QAbstractScrollArea.AdjustIgnored)
        self.calibration_table.setHorizontalScrollMode(QtWidgets.QAbstractItemView.ScrollPerPixel)
        self.calibration_table.setVerticalScrollMode(QtWidgets.QAbstractItemView.ScrollPerPixel)
        self.calibration_table.setMinimumHeight(180)
        self.calibration_table.setStyleSheet(
            "QTableWidget#PostureCalibrationTable { gridline-color: palette(mid); }"
            "QTableWidget#PostureCalibrationTable::item { padding: 0px; }"
        )
        hh = self.calibration_table.horizontalHeader()
        # All sections are user-resizable, but each has a semantic minimum.
        # If the window becomes narrower, a horizontal scrollbar is preferable
        # to cropping/overlapping the calibration bars.
        for col in range(6):
            hh.setSectionResizeMode(col, QtWidgets.QHeaderView.Interactive)
        self._column_min_widths = {
            0: SensorRow.CHANNEL_W,
            1: SensorRow.SENSOR_W,
            2: SensorRow.CALIBRATION_W,
            3: SensorRow.CURRENT_W,
            4: SensorRow.EXACT_W,
            5: SensorRow.AUTO_W,
        }
        for col, width in self._column_min_widths.items():
            try:
                saved = int(self._settings.value("table/column_{}".format(col), width))
            except Exception:
                saved = width
            self.calibration_table.setColumnWidth(col, max(width, saved))
        hh.sectionResized.connect(self._on_table_section_resized)
        self.calibration_table.setRowHeight(0, 48)
        self.calibration_table.cellEntered.connect(self._on_table_cell_entered)
        self.calibration_table.cellClicked.connect(self._on_table_cell_clicked)
        self.calibration_table.cellDoubleClicked.connect(self._on_kinematic_cell_double_clicked)
        self.calibration_table.itemChanged.connect(self._on_kinematic_table_item_changed)
        self._calibration_viewport = self.calibration_table.viewport()
        self._calibration_viewport.installEventFilter(self)

        def _header_host():
            w=QtWidgets.QWidget(); w.setAutoFillBackground(False)
            return w

        ch_head=_header_host(); chl=QtWidgets.QVBoxLayout(ch_head); chl.setContentsMargins(3,1,3,1); chl.setSpacing(0)
        self.bend_enable=QtWidgets.QCheckBox("Ch."); self.bend_enable.setChecked(True); self.bend_enable.toggled.connect(self._refresh_hierarchy_ui); chl.addWidget(self.bend_enable,alignment=QtCore.Qt.AlignLeft)
        ch_buttons=QtWidgets.QHBoxLayout(); ch_buttons.setContentsMargins(0,0,0,0); ch_buttons.setSpacing(1)
        self.sensor_all=self._make_compact_button("∀", "Enable all channels", lambda: self._set_all_sensors(True)); ch_buttons.addWidget(self.sensor_all)
        self.sensor_none=self._make_compact_button("∄", "Disable all channels", lambda: self._set_all_sensors(False)); ch_buttons.addWidget(self.sensor_none); chl.addLayout(ch_buttons)
        self.calibration_table.setCellWidget(0,0,ch_head)

        sensor_head=_header_host(); sl=QtWidgets.QVBoxLayout(sensor_head); sl.setContentsMargins(3,1,3,1); sl.setSpacing(0)
        sensor_label=QtWidgets.QLabel("Sensor"); sensor_label.setAlignment(QtCore.Qt.AlignLeft | QtCore.Qt.AlignVCenter); sl.addWidget(sensor_label)
        sl.addStretch(1)
        self.calibration_table.setCellWidget(0,1,sensor_head)

        def secondary_header(text, tooltip=""):
            label=QtWidgets.QLabel(text); label.setAlignment(QtCore.Qt.AlignCenter)
            palette=label.palette(); palette.setColor(QtGui.QPalette.WindowText,palette.color(QtGui.QPalette.Mid)); label.setPalette(palette)
            if tooltip: label.setToolTip(tooltip)
            return label
        calibration_head=_header_host(); chg=QtWidgets.QGridLayout(calibration_head); chg.setContentsMargins(1,0,1,0); chg.setSpacing(0)
        self.calibration_header=secondary_header("Raw ADC 0 ─── 4095\nAngle min ─── max")
        chg.addWidget(self.calibration_header,0,0)
        self.global_invert_button=QtWidgets.QToolButton(); self.global_invert_button.setText("ii"); self.global_invert_button.setFixedSize(18,16); self.global_invert_button.setAutoRaise(True); self.global_invert_button.setCheckable(True); self.global_invert_button.setEnabled(False); self.global_invert_button.setToolTip("Display-only double inversion. Enabled only by Expert › Enable inverting."); self.global_invert_button.toggled.connect(self._toggle_global_display_mirror); chg.addWidget(self.global_invert_button,0,0,alignment=QtCore.Qt.AlignLeft|QtCore.Qt.AlignTop)
        self.current_header=secondary_header("Current\nraw / angle")
        self.exact_header=secondary_header("<min     inter     max>\nmin°     inter°     max°", "Middle editor follows the selected interior calibration node")
        self.calibration_table.setCellWidget(0,2,calibration_head)
        self.calibration_table.setCellWidget(0,3,self.current_header)
        self.calibration_table.setCellWidget(0,4,self.exact_header)

        auto_head=_header_host(); ah=QtWidgets.QVBoxLayout(auto_head); ah.setContentsMargins(2,1,2,1); ah.setSpacing(0)
        self.global_auto=QtWidgets.QCheckBox("Auto"); self.global_auto.setChecked(True); self.global_auto.toggled.connect(self._refresh_hierarchy_ui); ah.addWidget(self.global_auto,alignment=QtCore.Qt.AlignHCenter)
        ab=QtWidgets.QHBoxLayout(); ab.setContentsMargins(0,0,0,0); ab.setSpacing(1)
        self.auto_all_button=self._make_compact_button("∀", "Enable Auto for all enabled channels", lambda: self._set_all_auto(True)); ab.addWidget(self.auto_all_button)
        self.auto_none_button=self._make_compact_button("∄", "Disable Auto for all channels", lambda: self._set_all_auto(False)); ab.addWidget(self.auto_none_button); ah.addLayout(ab)
        self.calibration_table.setCellWidget(0,5,auto_head)

        for col in range(6):
            item=QtWidgets.QTableWidgetItem(); item.setFlags(QtCore.Qt.ItemIsEnabled); self.calibration_table.setItem(0,col,item)
            item.setBackground(self.calibration_table.palette().color(QtGui.QPalette.AlternateBase))
        expert.addWidget(self.calibration_table,1)

        # Mapping persistence is intentionally below the table and remains
        # locked during normal calibration.  The table shows plain sensor names
        # until Remap is explicitly enabled.
        self.mapping_controls = QtWidgets.QWidget()
        self.mapping_controls.setSizePolicy(QtWidgets.QSizePolicy.Expanding, QtWidgets.QSizePolicy.Fixed)
        mapping_line=QtWidgets.QHBoxLayout(self.mapping_controls); mapping_line.setContentsMargins(0,0,0,0); mapping_line.setSpacing(2)
        self.mapping_status=SelectablePathLine(); mapping_line.addWidget(self.mapping_status,1)
        self.remap_unlock=QtWidgets.QCheckBox("HW channel remap"); self.remap_unlock.setChecked(False); self.remap_unlock.setToolTip("Internal task-mode controller for physical hardware channel → sensor identity remapping."); self.remap_unlock.toggled.connect(self._set_remap_unlocked); self.remap_unlock.setVisible(False); mapping_line.addWidget(self.remap_unlock)
        self.mapping_load_button=QtWidgets.QPushButton("Load map…"); self.mapping_load_button.clicked.connect(self._load_channel_mapping); mapping_line.addWidget(self.mapping_load_button)
        self.mapping_load_button.setToolTip("Load a physical hardware-channel → sensor-identity mapping file.")
        self.mapping_revert_button=QtWidgets.QPushButton("Revert mapping"); self.mapping_revert_button.clicked.connect(self._revert_channel_mapping); mapping_line.addWidget(self.mapping_revert_button)
        self.mapping_revert_button.setToolTip("Discard unsaved hardware-channel mapping edits and restore the loaded baseline.")
        self.mapping_save_button=QtWidgets.QPushButton("Save mapping"); self.mapping_save_button.clicked.connect(self._save_channel_mapping); mapping_line.addWidget(self.mapping_save_button)
        self.mapping_save_button.setToolTip("Save the current hardware-channel → sensor-identity mapping.")
        # A vertical splitter separates the table from the lower information
        # area. The handle sits directly below the table in Expert mode and
        # lets users trade table height for Help/Debug height without changing
        # any calibration geometry. Mapping persistence lives in the lower pane
        # but remains Expert-only.
        self.lower_container = QtWidgets.QWidget()
        self.lower_container.setSizePolicy(QtWidgets.QSizePolicy.Expanding, QtWidgets.QSizePolicy.Preferred)
        lower = QtWidgets.QVBoxLayout(self.lower_container)
        lower.setContentsMargins(0,0,0,0); lower.setSpacing(1)

        self.kinematic_controls = QtWidgets.QWidget()
        self.kinematic_controls.setSizePolicy(QtWidgets.QSizePolicy.Expanding, QtWidgets.QSizePolicy.Fixed)
        kine = QtWidgets.QHBoxLayout(self.kinematic_controls); kine.setContentsMargins(0,0,0,0); kine.setSpacing(2)
        self.kinematic_status = SelectablePathLine("runtime mapping mirrored")
        self.kinematic_status.setToolTip("DraftGraph validation status")
        kine.addWidget(self.kinematic_status, 1)
        self.kinematic_mapping_box = QtWidgets.QCheckBox("Kinematic mapping")
        self.kinematic_mapping_box.setToolTip("Internal task-mode controller for the sensor × semantic DoF DraftGraph view")
        self.kinematic_mapping_box.toggled.connect(self._set_kinematic_mapping_enabled)
        self.kinematic_mapping_box.setVisible(False)
        kine.addWidget(self.kinematic_mapping_box)
        self.kinematic_preview_box = QtWidgets.QCheckBox("Preview live")
        self.kinematic_preview_box.setEnabled(False)
        self.kinematic_preview_box.setToolTip(
            "Temporarily publish this validated DraftGraph through the MappingGraph runtime. "
            "A renewable lease automatically expires if this GUI stops; the D133 legacy fallback remains intact.")
        self.kinematic_preview_box.toggled.connect(self._set_mapping_preview_enabled)
        kine.addWidget(self.kinematic_preview_box)
        self.kinematic_open_button = QtWidgets.QPushButton("Open map…")
        self.kinematic_open_button.setToolTip("Open a MappingGraph YAML as a non-authoritative editor draft")
        self.kinematic_open_button.clicked.connect(self._open_kinematic_map)
        kine.addWidget(self.kinematic_open_button)
        self.kinematic_validate_button = QtWidgets.QPushButton("Validate")
        self.kinematic_validate_button.setToolTip("Validate the current DraftGraph and optionally activate it")
        self.kinematic_validate_button.clicked.connect(self._validate_kinematic_mapping)
        kine.addWidget(self.kinematic_validate_button)
        self.kinematic_save_draft_button = QtWidgets.QPushButton("Save draft…")
        self.kinematic_save_draft_button.setToolTip("Save the current DraftGraph without changing the active MappingGraph.")
        self.kinematic_save_draft_button.clicked.connect(self._save_kinematic_draft)
        kine.addWidget(self.kinematic_save_draft_button)
        self.kinematic_revert_button = QtWidgets.QPushButton("Revert draft")
        self.kinematic_revert_button.setToolTip("Discard DraftGraph edits and restore the currently active posture mapping.")
        self.kinematic_revert_button.clicked.connect(self._revert_kinematic_draft)
        kine.addWidget(self.kinematic_revert_button)
        # Storage/action rows occupy one stable vertical slot in every task.
        # This is deliberately a small stack only; the large table and graph
        # scene remain single shared instances outside it.
        self.mode_storage_stack = QtWidgets.QStackedWidget()
        self.mode_storage_stack.setSizePolicy(QtWidgets.QSizePolicy.Expanding, QtWidgets.QSizePolicy.Fixed)
        self.mode_storage_stack.addWidget(self.calibration_storage)   # 0
        self.mode_storage_stack.addWidget(self.kinematic_controls)    # 1
        self.mode_storage_stack.addWidget(self.mapping_controls)      # 2
        lower.addWidget(self.mode_storage_stack, 0, QtCore.Qt.AlignTop)

        self.bottom_controls = QtWidgets.QWidget()
        self.bottom_controls.setSizePolicy(QtWidgets.QSizePolicy.Expanding, QtWidgets.QSizePolicy.Fixed)
        bottom=QtWidgets.QHBoxLayout(self.bottom_controls); bottom.setContentsMargins(0,0,0,0); bottom.setSpacing(2)
        self.instructions_toggle=QtWidgets.QToolButton(); self.instructions_toggle.setText("Help / keys"); self.instructions_toggle.setCheckable(True); self.instructions_toggle.setToolTip("Show calibration help and keyboard shortcuts."); self.instructions_toggle.toggled.connect(self._toggle_instructions); bottom.addWidget(self.instructions_toggle)
        self.debug_toggle=QtWidgets.QToolButton(); self.debug_toggle.setText("Debug / architecture"); self.debug_toggle.setCheckable(True); self.debug_toggle.setToolTip("Show current ROS/calibration/mapping architecture and diagnostic state."); self.debug_toggle.toggled.connect(self._toggle_debug_panel); bottom.addWidget(self.debug_toggle)
        # Expert is an advanced-capability switch rather than part of the task
        # tab chrome.  Keeping it with Help/Debug makes normal calibration less
        # visually prominent while preserving one-click access when needed.
        self.expert_toggle = QtWidgets.QCheckBox("Expert")
        self.expert_toggle.setToolTip("Enable advanced Kinematic Mapping, HW Channel Mapping and expert calibration controls.")
        self.expert_toggle.setChecked(True)
        self.expert_toggle.toggled.connect(self._set_expert_visible)
        bottom.addSpacing(6); bottom.addWidget(self.expert_toggle); bottom.addStretch(1)
        lower.addWidget(self.bottom_controls, 0, QtCore.Qt.AlignTop)
        # Help and Debug share one scrollable information area.  Keeping both in
        # the same stacked pane avoids a growing QLabel pushing the lower GUI
        # beyond the available height as help text becomes more complete.
        self.lower_middle=QtWidgets.QStackedWidget(); self.lower_middle.setSizePolicy(QtWidgets.QSizePolicy.Expanding, QtWidgets.QSizePolicy.Expanding)
        self.instructions_panel=QtWidgets.QPlainTextEdit(); self.instructions_panel.setReadOnly(True); self.instructions_panel.setMinimumHeight(80); self.instructions_panel.setLineWrapMode(QtWidgets.QPlainTextEdit.WidgetWidth); self.instructions_panel.setSizePolicy(QtWidgets.QSizePolicy.Expanding, QtWidgets.QSizePolicy.Expanding)
        self.instructions_panel.setPlainText("Upper bar (Raw ADC): fixed physical range 0…4095. < and > are the anatomical ROM anchors; 1…n are interior calibration nodes. The dark-red i means polarity is inverted relative to the displayed raw-axis direction.\n\nLower bar: calibrated angle.\n\nKeys / editing: + adds the first interior node at live ADC, then further nodes in the widest free interval · Delete/− removes the selected interior node · ←/→ nudges the selected flag by one Expert-editor step · I toggles inversion only when Expert › Enable inverting is checked · Space Start/Freeze · ↑/↓ select sensor · Enter toggle Auto · Ctrl+S Save · Ctrl+R Reset · F12 Debug")
        self.debug_panel=QtWidgets.QPlainTextEdit(); self.debug_panel.setReadOnly(True); self.debug_panel.setMinimumHeight(80); self.debug_panel.setLineWrapMode(QtWidgets.QPlainTextEdit.WidgetWidth); self.debug_panel.setFont(_monospace_font(self.debug_panel.font())); self.debug_panel.setSizePolicy(QtWidgets.QSizePolicy.Expanding, QtWidgets.QSizePolicy.Expanding)
        self.lower_middle.addWidget(self.instructions_panel); self.lower_middle.addWidget(self.debug_panel); self.lower_middle.setCurrentWidget(self.instructions_panel); self.lower_middle.setVisible(False); lower.addWidget(self.lower_middle, 1)
        self.status_label=ElidedLabel(); self.status_label.setFixedHeight(self.status_label.fontMetrics().height()+1); lower.addWidget(self.status_label, 0, QtCore.Qt.AlignBottom)

        self.content_splitter = QtWidgets.QSplitter(QtCore.Qt.Vertical)
        self.content_splitter.setObjectName("PostureCalibrationVerticalSplitter")
        self.content_splitter.setChildrenCollapsible(False)
        self.content_splitter.setHandleWidth(6)
        self.content_splitter.addWidget(self.expert_container)
        self.content_splitter.addWidget(self.lower_container)
        self.content_splitter.setStretchFactor(0, 4)
        self.content_splitter.setStretchFactor(1, 1)
        self.content_splitter.setSizes([520, 110])
        self.content_splitter.splitterMoved.connect(self._remember_content_splitter_sizes)
        outer.addWidget(self.content_splitter, 1)

        self._set_expert_visible(True)
        self.task_tabs.setCurrentIndex(0)
        self._set_task_mode(0, force=True)
        self._restore_content_splitter_sizes()
        self._apply_column_visibility()
        self._refresh_hierarchy_ui()
        QtCore.QTimer.singleShot(0, self._fit_lower_pane_to_content)

    def _hide_standalone_dock_titlebar(self) -> None:
        """Hide rqt's duplicate dock heading in standalone -s mode."""
        if not self._standalone_rqt or self._widget is None:
            return
        parent = self._widget.parentWidget()
        while parent is not None:
            if isinstance(parent, QtWidgets.QDockWidget):
                try:
                    blank = RqtTitleBarPlaceholder(parent)
                    parent.setTitleBarWidget(blank)
                    self._dock_title_placeholder = blank
                except Exception:
                    pass
                return
            parent = parent.parentWidget()

    def _make_shortcuts(self) -> None:
        self._shortcuts = []
        bindings = [
            (KEY_TOGGLE_CALIB, self._toggle_calibration_running),
            (KEY_PREVIOUS_SENSOR, lambda: self._move_selection(-1)),
            (KEY_NEXT_SENSOR, lambda: self._move_selection(1)),
            (KEY_TOGGLE_SENSOR_AUTO, self._toggle_selected_auto),
            (KEY_ADD_NODE, self._add_mid_selected),
            (KEY_REMOVE_NODE, self._remove_mid_selected),
            (KEY_REMOVE_NODE_ALT, self._remove_mid_selected),
            (KEY_INVERT_SENSOR, self._invert_selected),
            (KEY_NUDGE_NODE_LEFT, lambda: self._nudge_selected_node(-1)),
            (KEY_NUDGE_NODE_RIGHT, lambda: self._nudge_selected_node(1)),
            (KEY_SAVE_ACTIVE, self._save_active),
            (KEY_RESET_SESSION, self._reset_session),
            (KEY_TOGGLE_DEBUG, self._toggle_debug_shortcut),
        ]
        for key, callback in bindings:
            shortcut = QtWidgets.QShortcut(QtGui.QKeySequence(key), self._widget)
            shortcut.setContext(QtCore.Qt.WidgetWithChildrenShortcut)
            shortcut.activated.connect(callback)
            self._shortcuts.append(shortcut)

    # ----- callbacks / inventory -----------------------------------------
    def _source_raw_callback(self, msg: JointState) -> None:
        with self._lock:
            self._source_raw_names = list(msg.name)
            self._source_raw_values = [float(x) for x in msg.position]

    def _raw_callback(self, msg: JointState) -> None:
        values = {name: float(msg.position[i]) for i, name in enumerate(msg.name) if i < len(msg.position)}
        names = list(msg.name)
        inventory_changed = False
        with self._lock:
            self._raw_values = values
            if names != self._inventory:
                self._inventory = names
                inventory_changed = True
        if inventory_changed:
            self._signals.inventory_changed.emit(names)

    def _calibrated_callback(self, msg: JointState) -> None:
        values = {name: float(msg.position[i]) for i, name in enumerate(msg.name) if i < len(msg.position)}
        with self._lock:
            self._calibrated_values = values

    def _derived_callback(self, msg: JointState) -> None:
        # JointState positions are radians by ROS convention; the calibration
        # table presents posture quantities in degrees.
        names = [str(x) for x in msg.name]
        values = {name: float(msg.position[i]) * 180.0 / math.pi for i, name in enumerate(names) if i < len(msg.position)}
        rebuild = False
        with self._lock:
            self._derived_values = values
            if names and names != self._derived_names:
                self._derived_names = names
                rebuild = True
        if rebuild:
            self._signals.derived_inventory_changed.emit()

    def _fusion_descriptor_snapshot(self):
        """Read fusion metadata only on explicit large-map inspection.

        These ROS parameter-server reads stay out of the high-frequency
        calibration/drag path.  D138 mirrors the interface into an in-memory
        topology draft; it does not write runtime authority or fusion maths.
        """
        result = {}
        specs = (
            ("fusion_finger_abduction", self.fusion_descriptor_base,
             ("type", "inputs", "outputs", "limit_deg", "legacy_mode", "topic")),
            ("fusion_thumb_cmc", self.thumb_fusion_descriptor_base,
             ("type", "inputs", "outputs", "rotation_flex_gain",
              "rotation_abd_gain", "rotation_limit_deg", "topic")),
        )
        for element_id, base, keys in specs:
            descriptor = {}
            for key in keys:
                try:
                    if rospy.has_param(base + "/" + key):
                        descriptor[key] = rospy.get_param(base + "/" + key)
                except Exception:
                    pass
            if descriptor:
                result[element_id] = descriptor
        return result

    def _legacy_mapping_snapshot(self):
        """Return the active historical .map path/transposition once per inspection.

        D129 keeps ROS parameter-server reads out of all live drag/update paths.
        The values are queried only when the large mapping editor is opened.
        """
        path = ""
        transposed = False
        try:
            path = str(rospy.get_param(self.remapper_runtime_base + "/cyberglove_mapping_path", "") or "")
            transposed = bool(rospy.get_param(self.remapper_runtime_base + "/transposed", False))
        except Exception:
            pass
        return path, transposed


    def _discover_fusion_outputs(self) -> None:
        """Discover declared semantic fusion outputs without touching sensor rows."""
        outputs = []
        for base in (self.fusion_descriptor_base, self.thumb_fusion_descriptor_base):
            try:
                declared = rospy.get_param(base + "/outputs", [])
            except Exception:
                declared = []
            outputs.extend(str(x) for x in declared if str(x))
        names = []
        for name in outputs:
            if name not in names:
                names.append(name)
        if not names:
            return
        changed = False
        with self._lock:
            if names != self._derived_names:
                self._derived_names = names
                changed = True
        if changed:
            self._signals.derived_inventory_changed.emit()
        self._refresh_fusion_row_links()

    def _tactile_callback(self, msg) -> None:
        try:
            count = sum(len(sensor.values) for sensor in msg.sensors)
        except Exception:
            return
        if count != self._tactile_count:
            self._tactile_count = count
            self._signals.metadata_changed.emit()

    def _rebuild_rows(self, names: List[str]) -> None:
        if self._shutdown or not hasattr(self, "calibration_table"):
            return
        old_states = self._states
        old_rows = self._rows
        self._rows = {}
        self._derived_rows = {}
        self._states = OrderedDict()
        # Remove the old cell widgets *before* installing replacements.  Keeping
        # Python-owned SensorRow QObjects alive while QTableWidget replaces their
        # cell widgets can promote those orphan widgets to top-level rqt windows.
        # Shrinking to the custom header row lets Qt destroy/reparent them cleanly.
        self.calibration_table.setUpdatesEnabled(False)
        try:
            if self.calibration_table.rowCount() > 1:
                self.calibration_table.setRowCount(1)
            for old_row in old_rows.values():
                try:
                    old_row.deleteLater()
                except Exception:
                    pass
        finally:
            self.calibration_table.setUpdatesEnabled(True)

        for name in names:
            if name in old_states:
                state = old_states[name]
            else:
                points = self._working_base_calibration.get(name, [])
                state = SensorCalibrationState.from_points(
                    name, points,
                    enabled=self._settings.value(self.ns + "enabled/" + name, bool(points), type=bool),
                    auto_enabled=self._settings.value(self.ns + "auto/" + name, True, type=bool),
                )
            self._states[name] = state

        ordered_sensors = list(self._channel_map) if self._channel_map else list(names)
        self.calibration_table.setUpdatesEnabled(False)
        try:
            self.calibration_table.clearSelection()
            derived_names = list(self._derived_names)
            self.calibration_table.setRowCount(1 + len(ordered_sensors) + len(derived_names))
            remap_unlocked = bool(getattr(self, "remap_unlock", None) and self.remap_unlock.isChecked())
            for channel, name in enumerate(ordered_sensors):
                if name not in self._states:
                    points = self._working_base_calibration.get(name, [])
                    self._states[name] = SensorCalibrationState.from_points(name, points, enabled=bool(points), auto_enabled=True)
                state = self._states[name]
                baseline_points = self._working_base_calibration.get(name, state.to_points())
                row = SensorRow(
                    channel, state, baseline_points, self._canonical_order,
                    mapping_available=self._mapping_available,
                    remap_unlocked=remap_unlocked, parent=self.calibration_table,
                )
                row.set_alternate(bool(channel % 2))
                row.set_master_states(bool(self.bend_enable.isChecked()), bool(self.global_auto.isChecked()))
                row.set_inversion_editable(bool(getattr(self, "invert_unlock", None) and self.invert_unlock.isChecked()))
                row.changed.connect(self._on_row_controls_changed)
                row.calibrationChanged.connect(self._on_calibration_changed)
                row.selected.connect(self._select_sensor)
                row.hovered.connect(self._on_sensor_row_hovered)
                row.mappingRequested.connect(self._on_channel_assignment_changed)
                row.mappingPopupOpened.connect(self._on_mapping_combo_opened)
                row.mappingCandidateHovered.connect(self._on_mapping_candidate_hovered)
                row.fusionRequested.connect(self._open_fusion_from_table)
                row.resetRequested.connect(self._reset_sensor_to_reference)
                if channel < len(self._source_raw_names):
                    row.set_source_label(self._source_raw_names[channel])
                self._rows[name] = row
                row.install_into_table(self.calibration_table, channel + 1)

            limit_deg = 40.0
            try:
                limit_deg = float(rospy.get_param(self.fusion_descriptor_base + "/limit_deg", 40.0))
            except Exception:
                pass
            base_row = 1 + len(ordered_sensors)
            fusion_links = self._derived_fusion_link_map()
            for offset, derived_name in enumerate(derived_names):
                fusion_id, fusion_label = fusion_links.get(str(derived_name), ("", ""))
                drow = DerivedSignalRow(
                    derived_name, limit_deg=limit_deg, fusion_id=fusion_id,
                    fusion_label=fusion_label, fusion_callback=self._open_fusion_from_table)
                drow.install_into_table(self.calibration_table, base_row + offset)
                self._derived_rows[derived_name] = drow
        finally:
            self.calibration_table.setUpdatesEnabled(True)

        self._apply_column_visibility()
        if self._kinematic_mapping_enabled:
            self._refresh_kinematic_mapping_matrix()
        if ordered_sensors:
            if self._selected_name not in self._rows:
                self._selected_name = ordered_sensors[0]
            self._select_sensor(self._selected_name)
        self._refresh_fusion_row_links()
        self._set_fusion_overlay_visible(bool(self._derived_names))
        self._refresh_hierarchy_ui(); self._refresh_header(); self._refresh_mapping_status(); self._refresh_debug()

    def _sync_derived_rows(self) -> None:
        """Append/replace derived rows without reconstructing physical sensor rows."""
        if self._shutdown or not hasattr(self, "calibration_table") or not self._rows:
            return
        ordered_sensors = list(self._channel_map) if self._channel_map else list(self._inventory)
        base_row = 1 + len(ordered_sensors)
        names = list(self._derived_names)
        self.calibration_table.setUpdatesEnabled(False)
        try:
            # Only remove the previous derived tail.  Physical sensor cell widgets
            # keep their existing table ownership and therefore never become
            # transient top-level windows.
            self.calibration_table.setRowCount(base_row)
            self._derived_rows = {}
            self.calibration_table.setRowCount(base_row + len(names))
            limit_deg = 40.0
            try:
                limit_deg = float(rospy.get_param(self.fusion_descriptor_base + "/limit_deg", 40.0))
            except Exception:
                pass
            fusion_links = self._derived_fusion_link_map()
            for offset, derived_name in enumerate(names):
                fusion_id, fusion_label = fusion_links.get(str(derived_name), ("", ""))
                drow = DerivedSignalRow(
                    derived_name, limit_deg=limit_deg, fusion_id=fusion_id,
                    fusion_label=fusion_label, fusion_callback=self._open_fusion_from_table)
                drow.install_into_table(self.calibration_table, base_row + offset)
                self._derived_rows[derived_name] = drow
        finally:
            self.calibration_table.setUpdatesEnabled(True)
        self._apply_column_visibility()
        if self._kinematic_mapping_enabled:
            self._refresh_kinematic_mapping_matrix()
        self._set_fusion_overlay_visible(bool(names))
        self._refresh_debug()

    def _on_calibration_changed(self, name: str) -> None:
        """Fast path for flag/node edits.

        Geometry drags can arrive at mouse-event rate.  They only need to mark
        the working calibration dirty; live apply remains throttled centrally by
        ``apply_hz`` in ``_tick``.  Do not refresh every row, write QSettings or
        query ROS diagnostics here.
        """
        if name in self._states:
            self._dirty = True
            self._session_modified = True

    def _on_row_controls_changed(self, name: str) -> None:
        """Slow path for enable/Auto hierarchy changes."""
        if name in self._states:
            state = self._states[name]
            self._settings.setValue(self.ns + "enabled/" + name, bool(state.enabled))
            self._settings.setValue(self.ns + "auto/" + name, bool(state.auto_enabled))
        self._dirty = True; self._session_modified = True
        # The changed row has already refreshed its own enabled/Auto state.
        # Re-applying master state to every row here caused a visible pause for
        # a single checkbox click.  Global master controls still call
        # _refresh_hierarchy_ui() explicitly.
        self._refresh_header()

    # ----- Delta-1.12 fused channel mapping --------------------------------
    def _rebuild_mapping_table(self) -> None:
        # Backward-compatible internal hook: the fused QTableWidget is the mapping table.
        if hasattr(self, "calibration_table"):
            self._rebuild_rows(list(self._inventory))
        if hasattr(self, "hand_map_small"):
            self.hand_map_small.set_published_sensors(list(self._channel_map))
        if self._hand_map_dialog is not None:
            self._hand_map_dialog.set_published_sensors(list(self._channel_map))

    def _refresh_mapping_live_cells(self) -> None:
        with self._lock:
            source_names = list(self._source_raw_names)
        for channel, sensor in enumerate(self._channel_map):
            row = self._rows.get(sensor)
            if row is not None:
                row.set_mapping_available(self._mapping_available)
                row.set_remap_enabled(bool(getattr(self, "remap_unlock", None) and self.remap_unlock.isChecked()))
                row.set_source_label(source_names[channel] if channel < len(source_names) else "—")

    def _set_remap_unlocked(self, unlocked: bool) -> None:
        for row in self._rows.values():
            row.set_remap_enabled(bool(unlocked))

    def _on_mapping_combo_opened(self, channel: int, sensor) -> None:
        if 0 <= int(channel) < len(self._channel_map):
            current = self._channel_map[int(channel)]
            if current in self._rows:
                self._select_sensor(current)

    def _on_mapping_candidate_hovered(self, sensor) -> None:
        candidate = str(sensor) if sensor else None
        if hasattr(self, "hand_map_small"):
            self.hand_map_small.set_hovered_sensor(candidate)
        if self._hand_map_dialog is not None:
            self._hand_map_dialog.set_hovered_sensor(candidate)
        self._on_svg_sensor_hovered(candidate)

    def _on_channel_assignment_changed(self, channel: int, sensor: str) -> None:
        if not (getattr(self, "remap_unlock", None) and self.remap_unlock.isChecked()):
            return
        old = list(self._channel_map)
        try:
            candidate = swap_assignment(old, channel, str(sensor))
            if candidate == old:
                return
            if not self._apply_channel_mapping(candidate, reason="live"):
                raise ChannelMappingError(self._mapping_last_message)
            self._mapping_dirty = candidate != self._baseline_channel_map
            self._refresh_header()
            self._rebuild_rows(list(self._inventory))
        except Exception as exc:
            self._channel_map = old
            self._mapping_last_message = "swap rejected: {}".format(exc)
            self._rebuild_rows(list(self._inventory))
            rospy.logwarn("Delta-1.12 channel swap rejected: %s", exc)

    def _load_channel_mapping(self) -> None:
        start = self.channel_mapping_file or (os.path.dirname(self.calibration_file) if self.calibration_file else os.path.expanduser("~"))
        path, _ = QtWidgets.QFileDialog.getOpenFileName(
            self._widget,
            "Load channel mapping into live session",
            start,
            "Channel mapping YAML (*.yaml *.yml);;All files (*)",
        )
        if not path:
            return
        try:
            canonical, mapping, metadata, existed = load_mapping_file(path, fallback_canonical=self._canonical_order)
            if not existed:
                raise ChannelMappingError("selected mapping file does not exist")
            if list(canonical) != list(self._canonical_order):
                raise ChannelMappingError(
                    "mapping canonical order does not match the running posture chain"
                )
            if not self._apply_channel_mapping(list(mapping), reason="loaded"):
                raise ChannelMappingError(self._mapping_last_message)
            self._channel_map = list(mapping)
            self._mapping_dirty = self._channel_map != self._baseline_channel_map
            self._loaded_mapping_source = os.path.abspath(os.path.expanduser(path))
            self._mapping_last_message = "mapping loaded into live session"
            self._rebuild_rows(list(self._inventory))
            self._refresh_mapping_status()
        except Exception as exc:
            rospy.logerr("Delta-1.12 channel mapping load failed: %s", exc)
            QtWidgets.QMessageBox.critical(self._widget, "Mapping load failed", str(exc))

    def _save_channel_mapping(self) -> None:
        if not self._mapping_available:
            QtWidgets.QMessageBox.warning(
                self._widget,
                "Channel canonicalizer unavailable",
                "The Delta-1.12 canonicalizer service is not running. Restart the glove suite with the supplied processing.launch before saving a channel map.",
            )
            return
        target = self.channel_mapping_file
        if not target and self.calibration_file:
            target = os.path.join(os.path.dirname(self.calibration_file), "channel_to_sensor.yaml")
        if not target:
            QtWidgets.QMessageBox.warning(
                self._widget,
                "Channel map path unknown",
                "No mapping_file was exposed by the canonicalizer and the calibration path is unknown. Mapping will not be written.",
            )
            return
        try:
            result = safe_write_mapping(
                target,
                self._canonical_order,
                self._channel_map,
                metadata={
                    "tool": "RBM Posture Calibrator Delta-1.15",
                    "version": PLUGIN_VERSION,
                    "namespace": self.ns,
                    "serial_number": self._serial_number,
                    "product_number": self._product_number,
                    "semantics": "physical ADC channel (zero-based) -> physical sensor identity -> legacy canonical order",
                },
            )
            self.channel_mapping_file = result.get("target") or target
            try:
                rospy.set_param(self.mapping_file_param, self.channel_mapping_file)
            except Exception:
                pass
            self._baseline_channel_map = list(self._channel_map)
            self._mapping_dirty = False
            self._mapping_last_message = "mapping saved"
            self._refresh_mapping_status()
            QtWidgets.QMessageBox.information(
                self._widget,
                "Channel mapping saved safely",
                "Active mapping:\n{}\n\nBackup:\n{}\n\nAudit log:\n{}".format(
                    result.get("target"),
                    result.get("backup") or "(no previous mapping file existed)",
                    result.get("history") or "—",
                ),
            )
        except Exception as exc:
            rospy.logerr("Delta-1.12 channel mapping save failed: %s", exc)
            QtWidgets.QMessageBox.critical(self._widget, "Mapping save failed", str(exc))

    def _revert_channel_mapping(self) -> None:
        candidate = list(self._baseline_channel_map)
        if self._apply_channel_mapping(candidate, reason="revert"):
            self._channel_map = candidate
            self._mapping_dirty = False
            self._rebuild_mapping_table()

    def _refresh_mapping_status(self) -> None:
        if not hasattr(self, "mapping_status"):
            return
        self._refresh_task_tab_labels()
        state = "UNSAVED" if self._mapping_dirty else "saved/baseline"
        availability = "live" if self._mapping_available else "canonicalizer unavailable"
        path = self.channel_mapping_file or "mapping file not created yet"
        loaded = (" · loaded " + os.path.basename(self._loaded_mapping_source)) if self._loaded_mapping_source else ""
        tooltip = "{} · {} · {}{}\n{}".format(state, availability, self._mapping_last_message, loaded, path)
        cache = (path, tooltip, bool(self._mapping_available), bool(self._mapping_dirty))
        if cache == getattr(self, "_mapping_status_ui_cache", None):
            return
        self._mapping_status_ui_cache = cache
        self.mapping_status.setFullText(path)
        self.mapping_status.setToolTip(tooltip)
        self.mapping_load_button.setEnabled(bool(self._mapping_available))
        self.mapping_save_button.setEnabled(bool(self._mapping_available))
        self.mapping_revert_button.setEnabled(bool(self._mapping_available and self._mapping_dirty))

    # ----- periodic processing -------------------------------------------
    def _auto_config(self) -> AutoRangeConfig:
        return AutoRangeConfig(
            persistence_s=float(self.persistence_ms.value()) / 1000.0,
            expansion_epsilon_adc=0.5,
            contraction_enabled=bool(self.narrow_enabled.isChecked()),
            contraction_rate_adc_s=float(self.narrow_rate.value()),
            min_span_adc=DEFAULT_MIN_SPAN_ADC,
        )

    def _tick(self) -> None:
        if self._shutdown:
            return
        now = time.monotonic()
        if (not self._mapping_available) and (now - self._last_mapping_discovery_monotonic) >= 2.0:
            self._last_mapping_discovery_monotonic = now
            was_available = self._mapping_available
            self._discover_channel_mapping_runtime()
            if self._mapping_available and not was_available:
                self._rebuild_mapping_table()
        if (not self._derived_names) and (now - self._last_fusion_discovery_monotonic) >= 2.0:
            self._last_fusion_discovery_monotonic = now
            self._discover_fusion_outputs()
        with self._lock:
            raw = dict(self._raw_values)
            calibrated = dict(self._calibrated_values)
            derived = dict(self._derived_values)

        self._refresh_mapping_live_cells()
        self._refresh_mapping_status()
        self._renew_mapping_preview_lease(now)

        global_auto = bool(self._calibration_running and self.bend_enable.isChecked() and self.global_auto.isChecked())
        config = self._auto_config()
        for name, row in self._rows.items():
            raw_value = raw.get(name)
            calibrated_value = calibrated.get(name)
            row.refresh_live(raw_value, calibrated_value)
            state = self._states[name]
            if global_auto and raw_value is not None:
                changed = state.update_auto(raw_value, now, config)
                if changed:
                    row.sync_editors_from_state()
                    self._dirty = True
                    self._session_modified = True

        for name, row in self._derived_rows.items():
            row.refresh_live(derived.get(name))

        apply_interval = 1.0 / max(0.2, float(self.apply_hz.value()))
        if (self._dirty or self._pending_calibration_apply) and (now - self._last_apply_monotonic) >= apply_interval:
            if (not self._pending_calibration_apply) or now >= self._reload_retry_not_before:
                self._apply_live_calibration()

        self._last_tick_monotonic = now
        self._refresh_status()

    def _on_table_cell_entered(self, row: int, column: int) -> None:
        if self._kinematic_mapping_enabled and int(column) >= 6:
            self._kinematic_matrix_hover = (int(row), int(column))
            self._refresh_kinematic_matrix_highlight()
        elif self._kinematic_mapping_enabled:
            self._kinematic_matrix_hover = (-1, -1)
            self._refresh_kinematic_matrix_highlight()
        if row <= 0:
            self._on_sensor_row_hovered(None)
            return
        channel = row - 1
        if 0 <= channel < len(self._channel_map):
            sensor = self._channel_map[channel]
            if sensor in self._rows:
                self._on_sensor_row_hovered(sensor)

    def _on_table_cell_clicked(self, row: int, column: int) -> None:
        if self._kinematic_mapping_enabled and int(column) >= 6:
            self._kinematic_matrix_active = (int(row), int(column))
            self._refresh_kinematic_matrix_highlight()
            item = self.calibration_table.item(int(row), int(column))
            dialog = self._hand_map_dialog
            view = getattr(dialog, "view", None) if dialog is not None else None
            if view is not None and hasattr(view, "activate_direct_mapping_edge"):
                if item is not None and item.data(QtCore.Qt.UserRole) == "kinematic_weight" and str(item.text() or "").strip():
                    view.activate_direct_mapping_edge(
                        str(item.data(QtCore.Qt.UserRole + 1) or ""),
                        str(item.data(QtCore.Qt.UserRole + 2) or ""),
                        str(item.data(QtCore.Qt.UserRole + 3) or ""))
                elif hasattr(view, "activate_connection"):
                    view.activate_connection("")
            return
        if row <= 0:
            return
        channel = row - 1
        if 0 <= channel < len(self._channel_map):
            sensor = self._channel_map[channel]
            if sensor in self._rows and sensor != self._selected_name:
                self._select_sensor(sensor)

    def _on_qgraph_mapping_edge_activated(self, payload) -> None:
        """Mirror one active direct QGraphics edge into the matrix intersection."""
        if not self._kinematic_mapping_enabled:
            return
        if not isinstance(payload, dict):
            self._kinematic_matrix_active = (-1, -1)
            self._refresh_kinematic_matrix_highlight()
            return
        source = str(payload.get("source", "") or "")
        target_node = str(payload.get("target_node", "") or "")
        target_port = str(payload.get("target_port", "") or "")
        ordered_sensors = list(self._channel_map) if self._channel_map else list(self._inventory)
        try:
            row = 1 + ordered_sensors.index(source)
        except ValueError:
            return
        col = -1
        for offset, target in enumerate(self._kinematic_targets):
            if (str(target.get("node", "")) == target_node and
                    str(target.get("port", "")) == target_port):
                col = 6 + offset
                break
        if col < 6:
            return
        self._kinematic_matrix_active = (row, col)
        blocker = QtCore.QSignalBlocker(self.calibration_table)
        try:
            self.calibration_table.setCurrentCell(row, col)
        finally:
            del blocker
        self._refresh_kinematic_matrix_highlight()

    # ----- ROS live calibration ------------------------------------------
    def _working_calibration(self) -> OrderedDict:
        return merge_live_states(self._working_base_calibration, self._states)

    def _rediscover_reload_service(self) -> bool:
        """Refresh the bend-calibration reload service/proxy after node restarts.

        ROS service proxies can become stale when the processing node is restarted.
        File loading must remain valid even while that service is temporarily absent.
        """
        discovered = self._discover_reload_service()
        if not discovered:
            self.reload_service_name = None
            self._reload_proxy = None
            return False
        if discovered != self.reload_service_name or self._reload_proxy is None:
            self.reload_service_name = discovered
            self._reload_proxy = rospy.ServiceProxy(discovered, Trigger)
        return True

    def _mark_reload_pending(self, message: str) -> None:
        self._pending_calibration_apply = True
        self._reload_retry_not_before = time.monotonic() + self._reload_retry_interval_s
        self._last_apply_message = message

    def _apply_calibration_map(self, calibration: OrderedDict, reason: str = "live") -> bool:
        errors = validate_calibration_map(calibration)
        if errors:
            self._pending_calibration_apply = False
            self._last_apply_message = "blocked: " + errors[0]
            rospy.logwarn("Delta-1 calibration blocked: %s", "; ".join(errors))
            return False
        try:
            # Always update the parameter first.  A temporarily unavailable reload
            # service must not invalidate a successfully parsed/loaded calibration.
            rospy.set_param(self.calibration_param, calibration_to_ros_param(calibration))
        except Exception as exc:
            self._pending_calibration_apply = False
            self._last_apply_message = "parameter update failed: {}".format(exc)
            rospy.logerr("Delta-1 parameter update failed: %s", exc)
            return False

        # A proxy may be stale after a processing-node restart.  Try the current
        # proxy once, rediscover once on failure, then leave the apply pending.
        last_exc = None
        for attempt in range(2):
            if self._reload_proxy is None and not self._rediscover_reload_service():
                break
            try:
                response = self._reload_proxy()
                if hasattr(response, "success") and not response.success:
                    self._pending_calibration_apply = False
                    self._last_apply_message = "reload service reported failure"
                    return False
                self._pending_calibration_apply = False
                self._reload_retry_not_before = 0.0
                self._last_apply_message = "{} applied".format(reason)
                return True
            except Exception as exc:
                last_exc = exc
                self._reload_proxy = None
                if attempt == 0:
                    self._rediscover_reload_service()

        detail = "reload service temporarily unavailable"
        if last_exc is not None:
            detail += ": {}".format(last_exc)
        self._mark_reload_pending("{}; live apply pending".format(reason))
        # Throttle the diagnostic: pending apply is a recoverable runtime state,
        # not a reason to flood the terminal every UI tick.
        try:
            rospy.logwarn_throttle(5.0, "Delta-1.12 %s", detail)
        except Exception:
            pass
        return False

    def _apply_live_calibration(self) -> None:
        now = time.monotonic()
        if self._pending_calibration_apply and now < self._reload_retry_not_before:
            return
        calibration = self._working_calibration()
        if self._apply_calibration_map(calibration, reason="live"):
            self._dirty = False
        self._last_apply_monotonic = now
        self._refresh_debug()

    # ----- selection / keyboard ------------------------------------------
    def _select_sensor(self, name: str, scroll: bool = False) -> None:
        """Select a sensor without surprising viewport jumps.

        ``scroll`` is deliberately source-aware: keyboard navigation and SVG
        clicks request centring; ordinary clicks inside the calibration table
        (including flag drags and reset buttons) only update the selection/highlight.
        """
        if name not in self._rows:
            return
        self._selected_name = name
        for joint_name, row in self._rows.items():
            row.set_selected(joint_name == name)
        if hasattr(self, "hand_map_small"):
            self.hand_map_small.set_selected_sensor(name)
        if self._hand_map_dialog is not None:
            self._hand_map_dialog.set_selected_sensor(name)
        if scroll:
            self._scroll_sensor_into_view(name)

    def _scroll_sensor_into_view(self, name: str) -> None:
        try:
            row = self._rows[name]
            if getattr(row, "_table", None) is not None and row._table_row >= 0:
                item = row._table.item(row._table_row, 0)
                if item is not None:
                    row._table.scrollToItem(item, QtWidgets.QAbstractItemView.PositionAtCenter)
        except Exception:
            pass

    def _on_sensor_row_hovered(self, name) -> None:
        previous = getattr(self, "_table_hover_name", None)
        if previous in self._rows:
            self._rows[previous].set_table_hovered(False)
        self._table_hover_name = str(name) if name else None
        if self._table_hover_name in self._rows:
            self._rows[self._table_hover_name].set_table_hovered(True)
        if hasattr(self, "hand_map_small"):
            self.hand_map_small.set_hovered_sensor(name)
        if self._hand_map_dialog is not None:
            self._hand_map_dialog.set_hovered_sensor(name)

    def _on_svg_sensor_hovered(self, name) -> None:
        previous = self._svg_hover_name
        if previous in self._rows:
            self._rows[previous].set_svg_hovered(False)
        self._svg_hover_name = str(name) if name else None
        if self._svg_hover_name in self._rows:
            self._rows[self._svg_hover_name].set_svg_hovered(True)

    def _set_hand_map_xray(self, enabled: bool) -> None:
        enabled = bool(enabled)
        self._settings.setValue("handmap/xray", enabled)
        if hasattr(self, "hand_xray_box") and self.hand_xray_box.isChecked() != enabled:
            self.hand_xray_box.blockSignals(True)
            self.hand_xray_box.setChecked(enabled)
            self.hand_xray_box.blockSignals(False)
        if hasattr(self, "hand_map_small"):
            self.hand_map_small.set_xray(enabled)
        if self._hand_map_dialog is not None:
            self._hand_map_dialog.set_xray(enabled)

    def _set_fusion_overlay_visible(self, visible: bool) -> None:
        names = set(self._derived_names)
        abduction_visible = bool(visible and any(name.endswith("_MCP_abd") for name in names))
        thumb_visible = bool(visible and any(name.startswith("thumb_CMC_") for name in names))
        if hasattr(self, "hand_map_small"):
            self.hand_map_small.set_abduction_fusion_visible(abduction_visible)
            self.hand_map_small.set_thumb_fusion_visible(thumb_visible)
        if self._hand_map_dialog is not None:
            self._hand_map_dialog.set_abduction_fusion_visible(abduction_visible)
            self._hand_map_dialog.set_thumb_fusion_visible(thumb_visible)

    @staticmethod
    def _fusion_short_label(fusion_id: str) -> str:
        fusion_id = str(fusion_id or "")
        if "thumb" in fusion_id:
            return "f_thumb"
        if "abduction" in fusion_id:
            return "f_abd"
        tail = fusion_id[len("fusion_"):] if fusion_id.startswith("fusion_") else fusion_id
        return "f_" + tail if tail else "fusion"

    def _derived_fusion_link_map(self):
        """Map published derived/fusion outputs to their owning fusion node."""
        result = {}
        descriptors = self._fusion_descriptor_snapshot()
        for fusion_id, descriptor in descriptors.items():
            label = self._fusion_short_label(fusion_id)
            for output_name in descriptor.get("outputs", []) or []:
                output_name = str(output_name or "")
                if output_name:
                    result[output_name] = (str(fusion_id), label)
        # Compatibility fallbacks for older runtime descriptors whose output
        # list was incomplete while the derived JointState already exposed the
        # semantic names.
        for name in self._derived_names:
            if name in result:
                continue
            if str(name).endswith("_MCP_abd") and "fusion_finger_abduction" in descriptors:
                result[str(name)] = ("fusion_finger_abduction", self._fusion_short_label("fusion_finger_abduction"))
            elif str(name).startswith("thumb_CMC_") and "fusion_thumb_cmc" in descriptors:
                result[str(name)] = ("fusion_thumb_cmc", self._fusion_short_label("fusion_thumb_cmc"))
        return result

    def _refresh_fusion_row_links(self) -> None:
        # Physical sensor rows remain plain sensor identities. Any D139-era
        # fusion tokens are explicitly cleared from them.
        for row in getattr(self, "_rows", {}).values():
            try:
                row.set_fusion_links([])
            except Exception:
                pass
        links = self._derived_fusion_link_map()
        for name, row in getattr(self, "_derived_rows", {}).items():
            fusion_id, label = links.get(str(name), ("", ""))
            row.set_fusion_link(fusion_id, label, self._open_fusion_from_table)

    def _ensure_hand_map_dialog(self):
        """Create/configure the shared mapping scene without forcing it visible."""
        if self._hand_map_dialog is None:
            mirror = self.ns.strip("/").lower() == "right"
            self._hand_map_dialog = HandMapDialog(
                self._widget, mirror=mirror, xray=bool(self.hand_xray_box.isChecked()),
                layout_path=getattr(self, "_hand_layout_path", default_layout_path()),
            )
            self._hand_map_dialog.sensorClicked.connect(lambda name: self._select_sensor(name, scroll=True))
            self._hand_map_dialog.sensorHovered.connect(self._on_svg_sensor_hovered)
            self._hand_map_dialog.xrayChanged.connect(self._set_hand_map_xray)
            self._hand_map_dialog.layoutSaved.connect(self._on_hand_layout_saved)
            self._hand_map_dialog.layoutPathChanged.connect(self._set_hand_layout_path)
            if hasattr(self._hand_map_dialog.view, "mappingMatrixChanged"):
                self._hand_map_dialog.view.mappingMatrixChanged.connect(self._refresh_kinematic_mapping_matrix)
            if hasattr(self._hand_map_dialog.view, "mappingEdgeActivated"):
                self._hand_map_dialog.view.mappingEdgeActivated.connect(self._on_qgraph_mapping_edge_activated)
            if hasattr(self._hand_map_dialog, "mapHidden"):
                self._hand_map_dialog.mapHidden.connect(self._on_hand_map_dialog_hidden)
            self._hand_map_dialog.finished.connect(self._on_hand_map_dialog_closed)
        dialog = self._hand_map_dialog
        edit_mapping = bool(self.expert_toggle.isChecked() and getattr(self, "_task_mode", 0) == 1)
        dialog.set_task_editor_available(edit_mapping)
        dialog.set_published_sensors(list(self._channel_map))
        dialog.set_selected_sensor(self._selected_name)
        names = set(self._derived_names)
        dialog.set_abduction_fusion_visible(any(name.endswith("_MCP_abd") for name in names))
        dialog.set_thumb_fusion_visible(any(name.startswith("thumb_CMC_") for name in names))
        dialog.set_fusion_descriptors(self._fusion_descriptor_snapshot())
        legacy_map_path, legacy_transposed = self._legacy_mapping_snapshot()
        dialog.set_legacy_mapping_path(legacy_map_path, legacy_transposed)
        return dialog

    def _open_fusion_from_table(self, fusion_id) -> None:
        """Open only the fusion interface from a derived/fusion table row."""
        fusion_id = str(fusion_id or "")
        if not fusion_id:
            return
        dialog = self._ensure_hand_map_dialog()
        if dialog is None:
            return
        try:
            dialog.view.set_layout_selected(fusion_id)
            dialog._open_fusion_interface(fusion_id)
        except Exception as exc:
            QtWidgets.QMessageBox.warning(self._widget, "Fusion node", str(exc))

    def _set_hand_map_open_visual(self, opened: bool) -> None:
        """Use the compact diagonal expand/restore glyph for the tiny hand map."""
        button = getattr(self, "hand_map_open", None)
        if button is None:
            return
        button.setIcon(QtGui.QIcon())
        button.setText("↙" if opened else "↗")
        button.setToolTip("Hide large hand/sensor map" if opened else "Open large hand/sensor map")

    def _open_hand_map_dialog(self) -> None:
        # Toggle the shared large map. Fusion interfaces are modeless top-level
        # windows and no longer require the map itself to be visible.
        dialog = self._ensure_hand_map_dialog()
        if dialog is None:
            return
        if dialog.isVisible():
            dialog.hide()
            self._on_hand_map_dialog_hidden()
            return
        dialog.show(); dialog.raise_(); dialog.activateWindow()
        self._set_hand_map_open_visual(True)

    def _on_hand_map_dialog_hidden(self) -> None:
        if hasattr(self, "hand_map_open"):
            self._set_hand_map_open_visual(False)

    def _set_hand_layout_path(self, path: str) -> None:
        path = os.path.abspath(os.path.expanduser(str(path or default_layout_path())))
        self._hand_layout_path = path
        self._settings.setValue("handmap/layout_path", path)
        if hasattr(self, "hand_map_small"):
            self.hand_map_small.set_layout_path(path, reload=True)

    def _on_hand_layout_saved(self, path: str) -> None:
        if hasattr(self, "hand_map_small"):
            self.hand_map_small.reload_layout()

    def _on_hand_map_dialog_closed(self, unused=None) -> None:
        self._hand_map_dialog = None
        self._on_hand_map_dialog_hidden()

    def _move_selection(self, delta: int) -> None:
        names = [name for name in self._channel_map if name in self._rows]
        if not names:
            return
        if self._selected_name not in names:
            index = 0
        else:
            index = names.index(self._selected_name)
        index = max(0, min(len(names) - 1, index + int(delta)))
        self._select_sensor(names[index], scroll=True)
        self._rows[names[index]].setFocus(QtCore.Qt.ShortcutFocusReason)

    def _toggle_selected_auto(self) -> None:
        if self._selected_name and self._selected_name in self._rows:
            box = self._rows[self._selected_name].auto_box
            if box.isEnabled():
                box.setChecked(not box.isChecked())

    @staticmethod
    def _node_shortcut_allowed() -> bool:
        focus = QtWidgets.QApplication.focusWidget()
        return not isinstance(
            focus,
            (QtWidgets.QAbstractSpinBox, QtWidgets.QLineEdit, QtWidgets.QTextEdit, QtWidgets.QPlainTextEdit),
        )

    def _add_mid_selected(self) -> None:
        if not self._node_shortcut_allowed():
            return
        if self._selected_name and self._selected_name in self._rows:
            self._rows[self._selected_name].add_mid()

    def _remove_mid_selected(self) -> None:
        if not self._node_shortcut_allowed():
            return
        if self._selected_name and self._selected_name in self._rows:
            self._rows[self._selected_name].remove_mid()

    def _invert_selected(self) -> None:
        if not self._node_shortcut_allowed():
            return
        if not bool(getattr(self, "invert_unlock", None) and self.invert_unlock.isChecked()):
            return
        if self._selected_name and self._selected_name in self._rows:
            self._rows[self._selected_name].invert_calibration()

    def _set_calibration_running(self, running: bool) -> None:
        running = bool(running)
        self._calibration_running = running
        # Update the visible action first: the button must always say what the
        # next press will do, even if a later tracker reset were to fail.
        self.run_button.setText("Freeze" if running else "Start Calib")
        self.run_button.setToolTip("Freeze calibration (Space)" if running else "Start free-motion calibration (Space)")
        self.run_button.setProperty("rbmCalibRunning", running)
        self.run_button.setStyleSheet("QPushButton:checked { font-weight: bold; background: palette(highlight); color: palette(highlighted-text); }")
        if running:
            for state in self._states.values():
                state.reset_auto_trackers()
        self._refresh_hierarchy_ui()
        self._refresh_status()

    def _toggle_calibration_running(self) -> None:
        self.run_button.setChecked(not self.run_button.isChecked())

    def _set_all_sensors(self, enabled: bool) -> None:
        for row in self._rows.values():
            if row.use_box.isEnabled():
                row.use_box.setChecked(bool(enabled))
        self._refresh_hierarchy_ui()

    def _set_all_auto(self, enabled: bool) -> None:
        for row in self._rows.values():
            if row.state.supports_delta1_editing:
                row.auto_box.setChecked(bool(enabled))
        self._refresh_hierarchy_ui()

    def _refresh_hierarchy_ui(self, unused=None) -> None:
        sensor_master = bool(getattr(self, "bend_enable", None) and self.bend_enable.isChecked())
        auto_master = bool(getattr(self, "global_auto", None) and self.global_auto.isChecked())
        inversion_editable = bool(getattr(self, "invert_unlock", None) and self.invert_unlock.isChecked())
        for row in self._rows.values():
            row.set_master_states(sensor_master, auto_master)
            row.set_inversion_editable(inversion_editable)
        self._refresh_global_inversion_ui(inversion_editable)
        if hasattr(self, "sensor_all"):
            self.sensor_all.setEnabled(sensor_master); self.sensor_none.setEnabled(sensor_master)
            self.auto_all_button.setEnabled(auto_master and sensor_master); self.auto_none_button.setEnabled(auto_master and sensor_master)
            self.collapse_button.setEnabled(sensor_master and auto_master)
            self.narrow_enabled.setEnabled(sensor_master and auto_master)
            self.narrow_rate.setEnabled(sensor_master and auto_master and self.narrow_enabled.isChecked())

    def _refresh_global_inversion_ui(self, inversion_editable: Optional[bool] = None) -> None:
        rows = [row for row in self._rows.values() if row._editable_pwl]
        if inversion_editable is None:
            inversion_editable = bool(getattr(self, "invert_unlock", None) and self.invert_unlock.isChecked())

        # D120: ``ii`` is display-only.  It mirrors the raw-axis presentation for
        # every row so a glove whose electrical polarity is predominantly
        # inverted can still be viewed in the intuitive anatomical direction.
        # Calibration nodes, ROS parameters and articulation are never changed.
        for row in rows:
            row.set_display_mirrored(self._global_display_mirrored)
            row.set_global_inversion_suppressed(not inversion_editable)

        if hasattr(self, "calibration_header"):
            if self._global_display_mirrored:
                self.calibration_header.setText("Raw ADC 4095 ─── 0\nAngle min ─── max")
            else:
                self.calibration_header.setText("Raw ADC 0 ─── 4095\nAngle min ─── max")

        button = getattr(self, "global_invert_button", None)
        if button is None:
            return
        button.setText("ii")
        button.setVisible(True)
        button.setEnabled(bool(inversion_editable and rows))
        button.setChecked(bool(self._global_display_mirrored))
        colour = "rgb({},{},{})".format(INVERT_RED.red(), INVERT_RED.green(), INVERT_RED.blue())
        button.setStyleSheet("QToolButton { border: 0px; padding: 0px; color: %s; font-weight: bold; }" % colour)
        button.setToolTip(
            "Display-only double inversion. Mirrors the raw ADC bars for every sensor without changing calibration or articulation. "
            "The tiny row i then marks sensors whose polarity is odd relative to the displayed direction."
        )

    def _toggle_global_display_mirror(self, checked: bool) -> None:
        if not (getattr(self, "invert_unlock", None) and self.invert_unlock.isChecked()):
            # Keep the previous display state if the Expert guard is locked.
            button = getattr(self, "global_invert_button", None)
            if button is not None:
                blocker = QtCore.QSignalBlocker(button)
                button.setChecked(bool(self._global_display_mirrored))
                del blocker
            return
        self._global_display_mirrored = bool(checked)
        self._refresh_global_inversion_ui(True)

    def _nudge_selected_node(self, direction: int) -> None:
        name = self._selected_name
        row = self._rows.get(name) if name else None
        if row is not None and row.nudge_selected_node(direction):
            self._dirty = True; self._session_modified = True
            self._apply_live_calibration()
            self._refresh_status()

    def _collapse_auto_rows(self) -> None:
        if not (self.bend_enable.isChecked() and self.global_auto.isChecked()):
            return
        changed = 0
        skipped_interior = 0
        with self._lock:
            live_raw = dict(self._raw_values)
        for name, row in self._rows.items():
            state = self._states[name]
            if name in live_raw:
                state.raw_current = live_raw[name]
            if not (state.enabled and state.auto_enabled):
                continue
            if state.interior_count:
                # Collapse must never silently delete intentional interior nodes.
                skipped_interior += 1
                continue
            if state.collapse_to_current(seed_span_adc=2.0):
                row.sync_editors_from_state(); changed += 1
        if changed:
            self._dirty = True; self._session_modified = True
            self._apply_live_calibration()
        if skipped_interior:
            self._last_apply_message = "collapsed {} Auto sensor(s); kept {} sensor(s) with interior nodes unchanged".format(changed, skipped_interior)
        elif changed:
            self._last_apply_message = "collapsed {} Auto sensor(s)".format(changed)
        if changed or skipped_interior:
            self._refresh_status()

    def _relayout_window(self, compact: bool = False, restore_expert: bool = False, preserve_width: bool = False) -> None:
        try:
            layout = self._widget.layout()
            if layout is not None:
                layout.invalidate(); layout.activate()
            if hasattr(self, "calibration_table"):
                self.calibration_table.doItemsLayout()
                self.calibration_table.updateGeometry()
                self.calibration_table.viewport().update()
                self._fit_calibration_column_to_viewport()
            self._widget.updateGeometry()
            hint = self._widget.sizeHint()
            current = self._widget.size()
            if restore_expert and self._expert_window_size is not None:
                target_w = max(current.width(), self._expert_window_size.width(), hint.width())
                target_h = max(self._expert_window_size.height(), hint.height())
                self._widget.resize(target_w, target_h)
            elif compact:
                target_w = current.width() if preserve_width else max(self._widget.minimumWidth(), min(current.width(), max(hint.width(), self._widget.minimumWidth())))
                self._widget.resize(target_w, max(self._widget.minimumHeight(), hint.height()))
            elif current.height() < hint.height():
                self._widget.resize(max(current.width(), hint.width()), hint.height())

            # In standalone rqt the QWidget lives inside a dock/main-window
            # hierarchy.  One explicit top-level reflow after show/hide keeps
            # the outer window in sync without any continuous resizing.
            if self._standalone_rqt:
                top = self._widget.window()
                if top is not None and top is not self._widget:
                    top_layout = top.layout()
                    if top_layout is not None:
                        top_layout.invalidate(); top_layout.activate()
                    top.updateGeometry()
                    if compact:
                        if preserve_width:
                            keep_w = top.width()
                            top.adjustSize()
                            top.resize(keep_w, top.height())
                        else:
                            top.adjustSize()
        except RuntimeError:
            return
        except Exception:
            pass

    def _remember_content_splitter_sizes(self, unused_pos=None, unused_index=None) -> None:
        splitter = getattr(self, "content_splitter", None)
        if splitter is None:
            return
        try:
            sizes = splitter.sizes()
            if len(sizes) >= 2 and all(int(x) >= 0 for x in sizes[:2]):
                self._settings.setValue("ui/content_splitter_sizes", "{},{}".format(int(sizes[0]), int(sizes[1])))
        except Exception:
            pass

    def _restore_content_splitter_sizes(self) -> None:
        splitter = getattr(self, "content_splitter", None)
        if splitter is None:
            return
        try:
            raw = str(self._settings.value("ui/content_splitter_sizes", ""))
            parts = [int(x.strip()) for x in raw.split(",") if x.strip()]
            if len(parts) >= 2 and sum(parts[:2]) > 0:
                splitter.setSizes(parts[:2])
        except Exception:
            pass

    def _fit_lower_pane_to_content(self) -> None:
        """Remove the old empty debug spring when Debug is closed."""
        if not hasattr(self, "lower_middle") or not hasattr(self, "content_splitter"):
            return
        if ((getattr(self, "debug_toggle", None) is not None and self.debug_toggle.isChecked()) or
                (getattr(self, "instructions_toggle", None) is not None and self.instructions_toggle.isChecked())):
            return
        self.lower_middle.setVisible(False)
        try:
            self.lower_container.setMinimumHeight(0)
            self.lower_container.setMaximumHeight(16777215)
            self.lower_container.updateGeometry()
            hint = max(1, int(self.lower_container.sizeHint().height()))
            # QSplitter stretch used to reintroduce a large empty spring here.
            # Pin the closed lower pane to its actual Help/status content height.
            self.lower_container.setMinimumHeight(hint)
            self.lower_container.setMaximumHeight(hint)
            sizes = self.content_splitter.sizes()
            total = sum(sizes) if sizes else int(self.content_splitter.height())
            if total > hint:
                self.content_splitter.setSizes([max(180, total - hint), hint])
        except Exception:
            pass
        self._schedule_relayout(compact=True, preserve_width=True)

    def _schedule_relayout(self, compact: bool = False, restore_expert: bool = False, preserve_width: bool = False) -> None:
        QtCore.QTimer.singleShot(0, lambda: self._relayout_window(compact=compact, restore_expert=restore_expert, preserve_width=preserve_width))
        QtCore.QTimer.singleShot(60, lambda: self._relayout_window(compact=compact, restore_expert=restore_expert, preserve_width=preserve_width))
        QtCore.QTimer.singleShot(140, lambda: self._relayout_window(compact=compact, restore_expert=restore_expert, preserve_width=preserve_width))

    def _refresh_task_tab_labels(self) -> None:
        tabs = getattr(self, "task_tabs", None)
        if tabs is None or tabs.count() < 3:
            return
        calibration_mark = "*" if self._session_modified else ("✓" if self.calibration_file else "!")
        if self._kinematic_tab_state == "unknown":
            kinematic_mark = ""
        elif self._kinematic_tab_dirty:
            kinematic_mark = "*"
        elif self._kinematic_tab_state in ("invalid", "incomplete"):
            kinematic_mark = "!"
        else:
            kinematic_mark = "✓"
        hardware_mark = "*" if self._mapping_dirty else ("✓" if self._mapping_available else "!")
        labels = (
            "Calibration {}".format(calibration_mark),
            "Kinematic Mapping{}".format(" " + kinematic_mark if kinematic_mark else ""),
            "HW Ch. Mapping {}".format(hardware_mark),
        )
        for index, text in enumerate(labels):
            if tabs.tabText(index) != text:
                tabs.setTabText(index, text)
        # Global Reset means “discard current calibration edits”; match the
        # other revert/reset controls by disabling it when there is nothing to
        # discard.
        if hasattr(self, "reset_button"):
            self.reset_button.setEnabled(bool(self._session_modified))

    def _set_task_mode(self, index: int, force: bool = False) -> None:
        index = max(0, min(2, int(index)))
        old_mode = int(getattr(self, "_task_mode", 0))
        if hasattr(self, "col_calibration_action"):
            self._capture_task_column_state(old_mode)
        expert = bool(getattr(self, "expert_toggle", None) and self.expert_toggle.isChecked())
        if index in (1, 2) and not expert:
            index = 0
            if hasattr(self, "task_tabs") and self.task_tabs.currentIndex() != 0:
                blocker = QtCore.QSignalBlocker(self.task_tabs)
                self.task_tabs.setCurrentIndex(0)
                del blocker
        if not force and index == getattr(self, "_task_mode", 0):
            self._refresh_task_tab_labels()
            return
        self._task_mode = index
        if hasattr(self, "col_calibration_action"):
            self._load_task_column_state(index)

        if hasattr(self, "calibration_controls"):
            self.calibration_controls.setVisible(index == 0)
        if hasattr(self, "proto_group"):
            # Columns are harmless view controls and remain available in every
            # task.  The calibration-only expert controls disappear elsewhere.
            self.proto_group.setVisible(True)
            calibration_expert = bool(index == 0 and expert)
            for widget in (getattr(self, "persistence_label", None), getattr(self, "persistence_ms", None),
                           getattr(self, "live_apply_label", None), getattr(self, "apply_hz", None),
                           getattr(self, "invert_unlock", None)):
                if widget is not None:
                    widget.setVisible(calibration_expert)
        if hasattr(self, "mode_storage_stack"):
            self.mode_storage_stack.setCurrentIndex(index)

        # The hidden legacy checkboxes remain the single controllers for the
        # already-tested state transitions.  Tabs merely drive them.
        if hasattr(self, "kinematic_mapping_box"):
            self.kinematic_mapping_box.setChecked(index == 1)
        if hasattr(self, "remap_unlock"):
            self.remap_unlock.setChecked(index == 2)

        dialog = self._hand_map_dialog
        if dialog is not None:
            edit_mapping = bool(index == 1 and expert)
            dialog.set_task_editor_available(edit_mapping)

        self._apply_column_visibility()
        self._refresh_task_tab_labels()
        self._schedule_relayout(compact=False, preserve_width=True)

    def _set_expert_visible(self, visible: bool) -> None:
        visible = bool(visible)
        # D144 changes Expert from a whole-table hide/show switch into a task
        # capability gate.  Routine calibration remains visible for novice
        # users; the advanced task tabs are simply unavailable.
        if hasattr(self, "expert_container"):
            self.expert_container.setVisible(True)
        if hasattr(self, "task_tabs"):
            self.task_tabs.setTabEnabled(1, visible)
            self.task_tabs.setTabEnabled(2, visible)
        if not visible and getattr(self, "_task_mode", 0) != 0:
            if hasattr(self, "task_tabs"):
                self.task_tabs.setCurrentIndex(0)
            else:
                self._set_task_mode(0, force=True)
        if hasattr(self, "proto_group"):
            self.proto_group.setVisible(True)
            calibration_expert = bool(visible and getattr(self, "_task_mode", 0) == 0)
            for widget in (getattr(self, "persistence_label", None), getattr(self, "persistence_ms", None),
                           getattr(self, "live_apply_label", None), getattr(self, "apply_hz", None),
                           getattr(self, "invert_unlock", None)):
                if widget is not None:
                    widget.setVisible(calibration_expert)
        if self._hand_map_dialog is not None:
            edit_mapping = bool(visible and getattr(self, "_task_mode", 0) == 1)
            self._hand_map_dialog.set_task_editor_available(edit_mapping)
        if visible:
            QtCore.QTimer.singleShot(0, self._restore_content_splitter_sizes)
        self._refresh_task_tab_labels()
        self._schedule_relayout(compact=False, restore_expert=visible)

    def _on_table_section_resized(self, index: int, old_size: int, new_size: int) -> None:
        if self._column_resize_guard or not hasattr(self, "calibration_table"):
            return
        if self.calibration_table.isColumnHidden(index):
            return
        minimum = int(getattr(self, "_column_min_widths", {}).get(index, 24))
        if new_size < minimum:
            self._column_resize_guard = True
            try:
                self.calibration_table.setColumnWidth(index, minimum)
            finally:
                self._column_resize_guard = False
            new_size = minimum
        try:
            self._settings.setValue("table/column_{}".format(index), int(new_size))
        except Exception:
            pass
        # Rebalance the elastic calibration-bar column after any user resize.
        QtCore.QTimer.singleShot(0, self._fit_calibration_column_to_viewport)

    def _fit_calibration_column_to_viewport(self) -> None:
        """Let the bar column absorb spare viewport width, never below its user/minimum width."""
        table = getattr(self, "calibration_table", None)
        if table is None or table.isColumnHidden(2) or getattr(self, "_kinematic_mapping_enabled", False):
            return
        viewport = table.viewport()
        available = max(0, int(viewport.width()))
        if available <= 0:
            return
        other = sum(table.columnWidth(col) for col in range(table.columnCount()) if col != 2 and not table.isColumnHidden(col))
        minimum = int(self._column_min_widths.get(2, SensorRow.CALIBRATION_W))
        try:
            user_base = int(self._settings.value("table/column_2", minimum))
        except Exception:
            user_base = minimum
        target = max(minimum, user_base, available - other)
        if table.columnWidth(2) != target:
            self._column_resize_guard = True
            try:
                table.setColumnWidth(2, target)
            finally:
                self._column_resize_guard = False

    def _column_actions(self):
        return (self.col_calibration_action, self.col_current_action, self.col_exact_action, self.col_auto_action)

    def _capture_task_column_state(self, mode=None) -> None:
        if self._column_state_guard or not hasattr(self, "col_calibration_action"):
            return
        mode = int(getattr(self, "_task_mode", 0) if mode is None else mode)
        self._task_column_states[mode] = tuple(bool(action.isChecked()) for action in self._column_actions())

    def _load_task_column_state(self, mode) -> None:
        if not hasattr(self, "col_calibration_action"):
            return
        values = tuple(self._task_column_states.get(int(mode), (True, True, True, True)))
        self._column_state_guard = True
        try:
            for action, value in zip(self._column_actions(), values):
                blocker = QtCore.QSignalBlocker(action)
                action.setChecked(bool(value))
                del blocker
        finally:
            self._column_state_guard = False

    def _on_task_column_toggled(self, unused=False) -> None:
        if not self._column_state_guard:
            self._capture_task_column_state()
        self._apply_column_visibility()

    def _apply_column_visibility(self, unused=None) -> None:
        table = getattr(self, "calibration_table", None)
        if table is None:
            return
        visible_map = {
            2: bool(getattr(self, "col_calibration_action", None) and self.col_calibration_action.isChecked()),
            3: bool(getattr(self, "col_current_action", None) and self.col_current_action.isChecked()),
            4: bool(getattr(self, "col_exact_action", None) and self.col_exact_action.isChecked()),
            5: bool(getattr(self, "col_auto_action", None) and self.col_auto_action.isChecked()),
        }
        if getattr(self, "_kinematic_mapping_enabled", False):
            for col in range(6, table.columnCount() if table is not None else 6):
                visible_map[col] = True
        else:
            for col in range(6, table.columnCount() if table is not None else 6):
                visible_map[col] = False
        if not hasattr(self, "_visible_column_widths"):
            self._visible_column_widths = {}
        self._column_resize_guard = True
        try:
            for col, visible in visible_map.items():
                minimum = int(self._column_min_widths.get(col, 24))
                if visible:
                    table.setColumnHidden(col, False)
                    saved = self._visible_column_widths.get(col)
                    if saved is None:
                        try:
                            saved = int(self._settings.value("table/column_{}".format(col), minimum))
                        except Exception:
                            saved = minimum
                    table.setColumnWidth(col, max(minimum, int(saved)))
                else:
                    if not table.isColumnHidden(col):
                        self._visible_column_widths[col] = max(minimum, int(table.columnWidth(col)))
                    # Hide first so the resize callback cannot re-impose the
                    # semantic minimum, then force width to zero as a Qt5/rqt
                    # compatibility measure for cell-widget columns.
                    table.setColumnHidden(col, True)
                    table.setColumnWidth(col, 0)
            table.doItemsLayout()
            table.updateGeometry()
            # Cell widgets that were explicitly hidden for compact rows must
            # also follow the newly applied column visibility.  This prevents
            # Exact editors from being resurrected by node selection and makes
            # a subsequently re-enabled column visible again.
            for row in getattr(self, "_rows", {}).values():
                row.sync_cell_visibility()
            table.viewport().update()
        finally:
            self._column_resize_guard = False
        self._fit_calibration_column_to_viewport()
        self._schedule_relayout(compact=False)

    def _set_kinematic_mapping_enabled(self, enabled: bool) -> None:
        enabled = bool(enabled)
        if enabled == self._kinematic_mapping_enabled:
            return
        self._kinematic_mapping_enabled = enabled
        if enabled:
            # Hand-map setup emits mappingMatrixChanged while published sensors
            # and descriptors are mirrored into the scene.  Guard that entire
            # initialisation boundary so the signal cannot recursively re-enter
            # _refresh_kinematic_mapping_matrix() before _ensure_hand_map_dialog()
            # has completed.  The queued refresh below runs once afterwards.
            self._kinematic_refresh_guard = True
            try:
                dialog = self._ensure_hand_map_dialog()
                dialog.set_task_editor_available(True)
            finally:
                self._kinematic_refresh_guard = False
            # Return control to Qt before building the matrix.  B1 created one
            # QWidget per cell, which could look like a hard freeze inside rqt.
            # B1a uses light QTableWidgetItems, but still schedules the refresh
            # so the checkbox repaints immediately on large maps.
            self.kinematic_status.setText("loading mapping…")
            self.kinematic_preview_box.setEnabled(True)
            self.calibration_table.setEditTriggers(
                QtWidgets.QAbstractItemView.DoubleClicked |
                QtWidgets.QAbstractItemView.SelectedClicked |
                QtWidgets.QAbstractItemView.EditKeyPressed)
            QtCore.QTimer.singleShot(0, self._refresh_kinematic_mapping_matrix)
        else:
            if self._mapping_preview_requested:
                self._stop_mapping_preview(restore_runtime_graph=True, quiet=True)
            self.kinematic_preview_box.setEnabled(False)
            if self._hand_map_dialog is not None:
                self._hand_map_dialog.set_task_editor_available(False)
            self.calibration_table.setEditTriggers(QtWidgets.QAbstractItemView.NoEditTriggers)
            self._clear_kinematic_mapping_columns()
        self._apply_column_visibility()

    @staticmethod
    def _kinematic_header_text(label: str) -> str:
        words = str(label).split()
        if len(words) >= 3:
            # Matrix header: anatomical group / joint axis / signal type.
            # Three short lines allow a considerably narrower DoF column while
            # remaining legible on a 1080p screen.
            return "{}\n{}\n{}".format(words[0].capitalize(), words[1], " ".join(words[2:]))
        return "\n".join(words) if words else ""

    def _clear_kinematic_mapping_columns(self) -> None:
        table = getattr(self, "calibration_table", None)
        if table is None:
            return
        self._kinematic_cells = {}
        self._kinematic_targets = []
        if table.columnCount() > 6:
            table.setColumnCount(6)

    def _set_kinematic_item_state(self, item, state="", message="") -> None:
        if item is None:
            return
        item.setToolTip(str(message or ""))
        state = str(state or "").lower()
        item.setData(QtCore.Qt.UserRole + 10, state)
        item.setData(QtCore.Qt.UserRole + 11, str(message or ""))
        if state == "invalid":
            colour = QtGui.QColor(str(theme_value(_UI_THEME, "diagnostic", "invalid_colour", "#e53935ff")))
            item.setBackground(colour)
            item.setForeground(QtGui.QColor("white"))
        elif state == "incomplete":
            colour = QtGui.QColor(str(theme_value(_UI_THEME, "diagnostic", "incomplete_colour", "#f0a000ff")))
            item.setBackground(colour)
            item.setForeground(self.calibration_table.palette().color(QtGui.QPalette.Text))
        elif state == "model_unbound":
            colour = QtGui.QColor(str(theme_value(_UI_THEME, "diagnostic", "model_unbound_colour", "#6e86a6ff")))
            item.setBackground(colour)
            item.setForeground(QtGui.QColor("white"))
        else:
            item.setBackground(QtGui.QBrush())
            item.setForeground(QtGui.QBrush())

    def _kinematic_cross_colour(self, active=False):
        key = "row_active_colour" if active else "row_hover_colour"
        default = "#b2d7ee" if active else "#d8edf8"
        colour = QtGui.QColor(str(theme_value(_UI_THEME, "table", key, default)))
        colour.setAlpha(150 if active else 105)
        return colour

    def _kinematic_matrix_base_brush(self, row):
        """Return the non-highlight background for one matrix row.

        The first six columns are painted by SensorRow/DerivedSignalRow.  Matrix
        cells must follow the same absolute row parity, otherwise the zebra
        pattern appears to jump at the calibration/mapping boundary or restart
        at the derived-signal section.
        """
        row = int(row)
        table = self.calibration_table
        if row <= 0:
            return QtGui.QBrush(table.palette().color(QtGui.QPalette.AlternateBase))
        physical_count = len(self._channel_map) if self._channel_map else len(self._inventory)
        if row <= physical_count:
            return QtGui.QBrush(ROW_ALT if ((row - 1) % 2) else ROW_BASE)
        # Derived rows keep their pale cyan identity while continuing the same
        # even/odd parity as the physical rows above them.
        base = QtGui.QColor(232, 247, 247)
        alternate = QtGui.QColor(224, 242, 242)
        return QtGui.QBrush(alternate if (row % 2 == 0) else base)

    def _refresh_kinematic_matrix_highlight(self) -> None:
        if not self._kinematic_mapping_enabled:
            return
        table = self.calibration_table
        hover_row, hover_col = self._kinematic_matrix_hover
        active_row, active_col = self._kinematic_matrix_active
        # QColor/QBrush changes on QTableWidgetItem emit itemChanged on Qt5.
        # Those are presentation-only changes and must never be interpreted as
        # semantic weight edits.  Blocking signals here breaks the B2 recursive
        # highlight -> itemChanged -> graph rebuild -> highlight cycle.
        blocker = QtCore.QSignalBlocker(table)
        try:
            for row in range(table.rowCount()):
                for col in range(6, table.columnCount()):
                    item = table.item(row, col)
                    if item is None:
                        continue
                    diag = str(item.data(QtCore.Qt.UserRole + 10) or "").lower()
                    if diag in ("invalid", "incomplete", "model_unbound"):
                        # Diagnostics dominate interaction colouring.
                        continue
                    active_cross = (row == active_row or col == active_col) and (active_row >= 0 and active_col >= 6)
                    hover_cross = (row == hover_row or col == hover_col) and (hover_row >= 0 and hover_col >= 6)
                    if row == active_row and col == active_col and active_row >= 0 and active_col >= 6:
                        colour = self._kinematic_cross_colour(True)
                        colour.setAlpha(225)
                        item.setBackground(colour)
                    elif active_cross:
                        item.setBackground(self._kinematic_cross_colour(True))
                    elif hover_cross:
                        item.setBackground(self._kinematic_cross_colour(False))
                    else:
                        item.setBackground(self._kinematic_matrix_base_brush(row))
        finally:
            del blocker

    def _refresh_kinematic_mapping_matrix(self) -> None:
        if not self._kinematic_mapping_enabled or self._kinematic_refresh_guard:
            return
        # Acquire the refresh guard before touching the hand-map dialog.
        # _ensure_hand_map_dialog() mirrors published sensors/descriptors into
        # QGraphics and those operations emit mappingMatrixChanged.  Without
        # this guard the signal recursively called this method until rqt aborted.
        self._kinematic_refresh_guard = True
        dialog = self._hand_map_dialog
        if dialog is None:
            dialog = self._ensure_hand_map_dialog()
        view = getattr(dialog, "view", None)
        if view is None or not hasattr(view, "mapping_matrix_snapshot"):
            self._kinematic_refresh_guard = False
            return
        try:
            snapshot = view.mapping_matrix_snapshot()
        except Exception as exc:
            self.kinematic_status.setText("mapping unavailable: {}".format(exc))
            self._kinematic_refresh_guard = False
            return
        table = self.calibration_table
        table.blockSignals(True)
        try:
            targets = list(snapshot.get("targets", []) or [])
            self._kinematic_targets = targets
            table.setColumnCount(6 + len(targets))
            hh = table.horizontalHeader()
            for offset, target in enumerate(targets):
                col = 6 + offset
                hh.setSectionResizeMode(col, QtWidgets.QHeaderView.Interactive)
                self._column_min_widths[col] = 52
                table.setColumnWidth(col, max(52, int(table.columnWidth(col) or 52)))
                host = QtWidgets.QWidget(); lay = QtWidgets.QVBoxLayout(host); lay.setContentsMargins(1,0,1,0)
                label = QtWidgets.QLabel(self._kinematic_header_text(target.get("label", "")))
                label.setAlignment(QtCore.Qt.AlignCenter)
                tip = "{}.{}".format(target.get("node", ""), target.get("port", ""))
                if not target.get("model_bound", True):
                    tip += "\nSemantic DoF is not projected by the current hand model."
                if target.get("diagnostic_message"):
                    tip += "\n" + str(target.get("diagnostic_message"))
                label.setToolTip(tip); lay.addWidget(label)
                table.setCellWidget(0, col, host)
                item = QtWidgets.QTableWidgetItem(); item.setFlags(QtCore.Qt.ItemIsEnabled); table.setItem(0, col, item)
                item.setBackground(table.palette().color(QtGui.QPalette.AlternateBase))
                table.setColumnHidden(col, False)

            direct = snapshot.get("direct", {}) or {}
            fusion = snapshot.get("fusion", {}) or {}
            self._kinematic_cells = {}
            ordered_sensors = list(self._channel_map) if self._channel_map else list(self._inventory)
            for row_offset, source in enumerate(ordered_sensors):
                row_index = 1 + row_offset
                for target_offset, target in enumerate(targets):
                    col = 6 + target_offset
                    key = (str(source), str(target.get("node", "")), str(target.get("port", "")))
                    entry = direct.get(key)
                    item = QtWidgets.QTableWidgetItem()
                    item.setTextAlignment(int(QtCore.Qt.AlignCenter))
                    item.setFlags(QtCore.Qt.ItemIsEnabled | QtCore.Qt.ItemIsSelectable | QtCore.Qt.ItemIsEditable)
                    item.setData(QtCore.Qt.UserRole, "kinematic_weight")
                    item.setData(QtCore.Qt.UserRole + 1, str(source))
                    item.setData(QtCore.Qt.UserRole + 2, str(target.get("node", "")))
                    item.setData(QtCore.Qt.UserRole + 3, str(target.get("port", "")))
                    if entry is None:
                        state = str(target.get("diagnostic_state", "")) if target.get("diagnostic_code") == "required_input_open" else ""
                        message = str(target.get("diagnostic_message", "")) if state else ""
                        item.setText("")
                        self._set_kinematic_item_state(item, state, message)
                    else:
                        item.setText("{:g}".format(float(entry.get("weight", 1.0))))
                        self._set_kinematic_item_state(item, entry.get("diagnostic_state", ""), entry.get("diagnostic_message", ""))
                    table.setCellWidget(row_index, col, None)
                    table.setItem(row_index, col, item)
                    self._kinematic_cells[key] = item

            base_row = 1 + len(ordered_sensors)
            derived_names = list(self._derived_names)
            for d_offset, derived_name in enumerate(derived_names):
                row_index = base_row + d_offset
                for target_offset, target in enumerate(targets):
                    col = 6 + target_offset
                    entry = fusion.get((str(derived_name).lower(), str(target.get("node", "")), str(target.get("port", ""))))
                    table.setCellWidget(row_index, col, None)
                    item = QtWidgets.QTableWidgetItem("ƒ" if entry else "—")
                    item.setTextAlignment(int(QtCore.Qt.AlignCenter))
                    item.setFlags(QtCore.Qt.ItemIsEnabled)
                    item.setToolTip("Fusion-owned semantic edge" if entry else "No fusion edge")
                    table.setItem(row_index, col, item)

            self._kinematic_tab_dirty = bool(snapshot.get("dirty", False))
            self._kinematic_tab_state = str(snapshot.get("state", "valid")).lower()
            self._refresh_task_tab_labels()
            state = str(snapshot.get("state", "valid")).upper().replace("_", "-")
            summary = str(snapshot.get("summary", "valid"))
            preview_hold = (self._mapping_preview_requested and
                            not bool(snapshot.get("semantic_commit_ready", False)))
            if preview_hold:
                # Keep the last validated preview snapshot alive while the user
                # performs a multi-step draft edit.  The incomplete DraftGraph
                # is never published; a later commit-ready state replaces the
                # preview atomically.  This preserves both runtime safety and
                # the user's in-memory work instead of reverting the editor.
                summary = summary + " · PREVIEW HOLD (last valid snapshot)"
            suffix = " · PREVIEW" if self._mapping_preview_requested and not preview_hold else ""
            self.kinematic_status.setText("{} · {}{}".format(state, summary, suffix))
            self.kinematic_status.setToolTip(summary)
            self.kinematic_revert_button.setEnabled(bool(snapshot.get("dirty", False)))
        finally:
            table.blockSignals(False)
            self._kinematic_refresh_guard = False
        self._apply_column_visibility()
        self._refresh_kinematic_matrix_highlight()
        if self._mapping_preview_requested and bool(snapshot.get("semantic_commit_ready", False)):
            self._schedule_mapping_preview_reload()

    def _on_kinematic_cell_double_clicked(self, row, column) -> None:
        if not self._kinematic_mapping_enabled or int(column) < 6:
            return
        item = self.calibration_table.item(int(row), int(column))
        if item is not None and item.data(QtCore.Qt.UserRole) == "kinematic_weight":
            self.calibration_table.editItem(item)

    def _on_kinematic_table_item_changed(self, item) -> None:
        if (not self._kinematic_mapping_enabled or self._kinematic_refresh_guard or item is None or
                item.data(QtCore.Qt.UserRole) != "kinematic_weight"):
            return
        source = str(item.data(QtCore.Qt.UserRole + 1) or "")
        target_node = str(item.data(QtCore.Qt.UserRole + 2) or "")
        target_port = str(item.data(QtCore.Qt.UserRole + 3) or "")
        text = str(item.text() or "").strip()
        if not text or text in ("—", "-"):
            value = None
        else:
            try:
                value = float(text.replace(",", "."))
            except ValueError:
                self._set_kinematic_item_state(item, "invalid", "Weight must be numeric, or clear the cell to remove the edge.")
                self.kinematic_status.setText("REFUSED · non-numeric weight")
                return
            if not math.isfinite(value):
                self._set_kinematic_item_state(item, "invalid", "Weight must be finite.")
                self.kinematic_status.setText("REFUSED · non-finite weight")
                return
        dialog = self._ensure_hand_map_dialog()
        try:
            dialog.view.set_direct_mapping_weight(source, target_node, target_port, value)
            if value is not None and hasattr(dialog.view, "activate_direct_mapping_edge"):
                dialog.view.activate_direct_mapping_edge(source, target_node, target_port)
            self.kinematic_status.setText("draft updated")
            QtCore.QTimer.singleShot(0, self._refresh_kinematic_mapping_matrix)
            self._schedule_mapping_preview_reload()
        except Exception as exc:
            self._set_kinematic_item_state(item, "invalid", str(exc))
            self.kinematic_status.setText("REFUSED · {}".format(exc))

    def _on_kinematic_weight_edited(self, source, target_node, target_port, value, cell=None) -> None:
        # Compatibility shim for older callers; the B1a matrix itself uses
        # QTableWidgetItem editing to avoid hundreds of embedded widgets.
        dialog = self._ensure_hand_map_dialog()
        try:
            dialog.view.set_direct_mapping_weight(source, target_node, target_port, value)
            if value is not None and hasattr(dialog.view, "activate_direct_mapping_edge"):
                dialog.view.activate_direct_mapping_edge(source, target_node, target_port)
            self.kinematic_status.setText("draft updated")
            QtCore.QTimer.singleShot(0, self._refresh_kinematic_mapping_matrix)
            self._schedule_mapping_preview_reload()
        except Exception as exc:
            if cell is not None and hasattr(cell, "setToolTip"):
                cell.setToolTip(str(exc))
            self.kinematic_status.setText("REFUSED · {}".format(exc))

    def _mapping_preview_payload(self):
        dialog = self._ensure_hand_map_dialog()
        snapshot = dialog.view.mapping_matrix_snapshot()
        if not bool(snapshot.get("semantic_commit_ready", False)):
            raise RuntimeError("DraftGraph is not semantically commit-ready: {}".format(
                snapshot.get("summary", "validation failed")))
        if hasattr(dialog.view, "runtime_preview_payload"):
            payload, omitted = dialog.view.runtime_preview_payload()
        else:
            payload, omitted = dialog.view.draft_graph_payload(), []
        snapshot = dict(snapshot)
        snapshot["preview_omitted_model_unbound_edges"] = list(omitted or [])
        return payload, snapshot

    def _next_mapping_preview_generation(self) -> int:
        try:
            current = int(rospy.get_param(self.mapping_graph_reload_generation_param, 0))
        except Exception:
            current = 0
        self._mapping_preview_generation = max(int(self._mapping_preview_generation), current) + 1
        return self._mapping_preview_generation

    def _publish_mapping_preview_payload(self, payload, operator_authorized=True) -> int:
        generation = self._next_mapping_preview_generation()
        lease_until = time.time() + 2.5 if operator_authorized else 0.0
        # Generation is written last: the C++ remapper treats its change as the
        # atomic request boundary and reads the already-complete graph payload.
        rospy.set_param(self.mapping_graph_param, payload)
        rospy.set_param(self.mapping_graph_operator_param, bool(operator_authorized))
        rospy.set_param(self.mapping_graph_operator_lease_param, float(lease_until))
        rospy.set_param(self.mapping_graph_reload_generation_param, int(generation))
        self._mapping_preview_last_lease_refresh = time.monotonic()
        return generation

    def _active_mapping_graph_payload(self):
        if yaml is None:
            raise RuntimeError("PyYAML is unavailable")
        dialog = self._ensure_hand_map_dialog()
        path = str(getattr(dialog.view, "graph_path", "") or "")
        if not path or not os.path.isfile(path):
            raise RuntimeError("active MappingGraph YAML is unavailable")
        with open(path, "r", encoding="utf-8") as handle:
            payload = yaml.safe_load(handle) or {}
        if not isinstance(payload, dict):
            raise RuntimeError("active MappingGraph YAML does not contain a mapping")
        return payload

    def _set_mapping_preview_checked(self, checked: bool) -> None:
        box = getattr(self, "kinematic_preview_box", None)
        if box is None:
            return
        blocker = QtCore.QSignalBlocker(box)
        box.setChecked(bool(checked))
        del blocker

    def _set_mapping_preview_enabled(self, enabled: bool) -> None:
        enabled = bool(enabled)
        if not enabled:
            self._stop_mapping_preview(restore_runtime_graph=True, quiet=True)
            return
        if not self._kinematic_mapping_enabled:
            self._set_mapping_preview_checked(False)
            return
        try:
            if not bool(rospy.get_param(self.mapping_graph_authority_param, False)):
                raise RuntimeError(
                    "MappingGraph authority is not armed in the running remapper. "
                    "Restart the glove suite with the D133 authority gate enabled before live preview.")
            payload, snapshot = self._mapping_preview_payload()
            generation = self._publish_mapping_preview_payload(payload, True)
            self._mapping_preview_requested = True
            self._mapping_preview_last_status = "requested generation {}".format(generation)
            omitted = len(snapshot.get("preview_omitted_model_unbound_edges", []) or [])
            suffix = " · {} model-unbound edge{} not projected".format(omitted, "" if omitted == 1 else "s") if omitted else ""
            self.kinematic_status.setText(
                "{} · PREVIEW requested{}".format(
                    str(snapshot.get("state", "valid")).upper().replace("_", "-"), suffix))
            QtCore.QTimer.singleShot(350, self._refresh_mapping_preview_feedback)
        except Exception as exc:
            self._mapping_preview_requested = False
            self._set_mapping_preview_checked(False)
            QtWidgets.QMessageBox.warning(self._widget, "Live mapping preview unavailable", str(exc))

    def _stop_mapping_preview(self, restore_runtime_graph=True, quiet=False) -> None:
        was_requested = bool(self._mapping_preview_requested)
        self._mapping_preview_requested = False
        self._mapping_preview_reload_pending = False
        self._set_mapping_preview_checked(False)
        try:
            if restore_runtime_graph:
                payload = self._active_mapping_graph_payload()
                self._publish_mapping_preview_payload(payload, False)
            else:
                rospy.set_param(self.mapping_graph_operator_param, False)
                rospy.set_param(self.mapping_graph_operator_lease_param, 0.0)
        except Exception as exc:
            if not quiet:
                QtWidgets.QMessageBox.warning(self._widget, "Could not stop live mapping preview", str(exc))
        if was_requested and not quiet:
            self.kinematic_status.setText("live preview stopped · active MappingGraph restored")

    def _schedule_mapping_preview_reload(self) -> None:
        if not self._mapping_preview_requested or self._mapping_preview_reload_pending:
            return
        self._mapping_preview_reload_pending = True
        QtCore.QTimer.singleShot(160, self._reload_mapping_preview_from_draft)

    def _reload_mapping_preview_from_draft(self) -> None:
        self._mapping_preview_reload_pending = False
        if not self._mapping_preview_requested:
            return
        try:
            payload, snapshot = self._mapping_preview_payload()
            self._publish_mapping_preview_payload(payload, True)
            omitted = len(snapshot.get("preview_omitted_model_unbound_edges", []) or [])
            suffix = " · {} model-unbound edge{} not projected".format(omitted, "" if omitted == 1 else "s") if omitted else ""
            self.kinematic_status.setText(
                "{} · PREVIEW{}".format(str(snapshot.get("state", "valid")).upper().replace("_", "-"), suffix))
        except Exception as exc:
            # Never keep an older preview authoritative while the GUI shows a
            # newer invalid/incomplete draft.
            self._stop_mapping_preview(restore_runtime_graph=True, quiet=True)
            self.kinematic_status.setText("PREVIEW stopped · {}".format(exc))

    def _renew_mapping_preview_lease(self, now_monotonic=None) -> None:
        if not self._mapping_preview_requested:
            return
        now_monotonic = time.monotonic() if now_monotonic is None else float(now_monotonic)
        if now_monotonic - self._mapping_preview_last_lease_refresh < 0.70:
            return
        try:
            rospy.set_param(self.mapping_graph_operator_param, True)
            rospy.set_param(self.mapping_graph_operator_lease_param, float(time.time() + 2.5))
            self._mapping_preview_last_lease_refresh = now_monotonic
            self._refresh_mapping_preview_feedback()
        except Exception as exc:
            self._mapping_preview_last_status = str(exc)

    def _refresh_mapping_preview_feedback(self) -> None:
        if not self._mapping_preview_requested:
            return
        try:
            effective = bool(rospy.get_param(
                self.mapping_graph_control_base + "/operator_authorized_effective", False))
            status = str(rospy.get_param(
                self.mapping_graph_control_base + "/reload_status", "unknown"))
            error = str(rospy.get_param(
                self.mapping_graph_control_base + "/reload_error", "") or "")
            loaded = int(rospy.get_param(
                self.mapping_graph_control_base + "/loaded_generation", -1))
            requested = int(rospy.get_param(self.mapping_graph_reload_generation_param, -1))
            self._mapping_preview_last_status = (
                "{} · generation {}/{} · effective {}".format(
                    status, loaded, requested, "yes" if effective else "no"))
            self.kinematic_preview_box.setToolTip(
                self._mapping_preview_last_status + (("\n" + error) if error else ""))
            if status == "REFUSED":
                self._stop_mapping_preview(restore_runtime_graph=True, quiet=True)
                self.kinematic_status.setText("PREVIEW refused · {}".format(error or "runtime rejected graph"))
        except Exception:
            pass

    def _open_kinematic_map(self) -> None:
        dialog = self._ensure_hand_map_dialog()
        start = os.path.expanduser("~/.ros/rbm_posture")
        path, _ = QtWidgets.QFileDialog.getOpenFileName(
            self._widget, "Open MappingGraph as draft", start,
            "MappingGraph (*.yaml *.yml *.yaml.bak-* *.yml.bak-*);;All files (*)")
        if not path:
            return
        snapshot = dialog.view.mapping_matrix_snapshot()
        if bool(snapshot.get("dirty", False)):
            answer = QtWidgets.QMessageBox.question(
                self._widget, "Replace current MappingGraph draft?",
                "Opening another map replaces the current editor draft.\n\n"
                "The active MappingGraph and runtime authority are not changed. Continue?",
                QtWidgets.QMessageBox.Yes | QtWidgets.QMessageBox.Cancel,
                QtWidgets.QMessageBox.Cancel)
            if answer != QtWidgets.QMessageBox.Yes:
                return
        if self._mapping_preview_requested:
            self._stop_mapping_preview(restore_runtime_graph=True, quiet=True)
        try:
            opened = dialog.view.load_draft_graph(path)
            self._refresh_kinematic_mapping_matrix()
            self.kinematic_status.setText("draft opened · {}".format(os.path.basename(opened)))
            self.kinematic_status.setToolTip(opened + "\nActive MappingGraph remains: " + str(dialog.view.graph_path))
        except Exception as exc:
            QtWidgets.QMessageBox.warning(self._widget, "Open MappingGraph failed", str(exc))

    def _validate_kinematic_mapping(self) -> None:
        dialog = self._ensure_hand_map_dialog()
        snapshot = dialog.view.mapping_matrix_snapshot()
        state = str(snapshot.get("state", "valid")).upper().replace("_", "-")
        summary = str(snapshot.get("summary", "valid"))
        self.kinematic_status.setText("{} · {}".format(state, summary))
        self.kinematic_status.setToolTip(summary)
        if not bool(snapshot.get("semantic_commit_ready", False)):
            QtWidgets.QMessageBox.warning(
                self._widget, "MappingGraph validation",
                "{}\n\nThis draft is not ready for activation.\n{}".format(state, summary))
            return

        box = QtWidgets.QMessageBox(self._widget)
        box.setWindowTitle("MappingGraph validation")
        box.setIcon(QtWidgets.QMessageBox.Warning if state == "MODEL-UNBOUND" else QtWidgets.QMessageBox.Information)
        text = "{} · {}".format(state, summary)
        if state == "MODEL-UNBOUND":
            text += ("\n\nThe semantic graph is valid, but at least one DoF has no recipient in "
                     "the current hand model. It will remain in posture_mapping.yaml and "
                     "be ignored by this model until a projection exists.")
        active = str(getattr(dialog.view, "graph_path", "") or os.path.expanduser("~/.ros/rbm_posture/posture_mapping.yaml"))
        text += ("\n\nActivate this DraftGraph as:\n{}\n\n"
                 "The current active file will receive a timestamped backup and the write is atomic.").format(active)
        box.setText(text)
        activate = box.addButton("Activate", QtWidgets.QMessageBox.AcceptRole)
        box.addButton("Keep as draft", QtWidgets.QMessageBox.RejectRole)
        box.exec_()
        if box.clickedButton() is not activate:
            return
        try:
            saved, backup = dialog.view.activate_draft_graph()
            # Apply the newly persisted authority immediately.  This is a normal
            # non-operator generation reload, not a preview lease.
            payload = self._active_mapping_graph_payload()
            generation = self._publish_mapping_preview_payload(payload, False)
            self._mapping_preview_requested = False
            self._set_mapping_preview_checked(False)
            self._refresh_kinematic_mapping_matrix()
            msg = "ACTIVE · {} · generation {}".format(saved, generation)
            if backup:
                msg += " · backup {}".format(os.path.basename(backup))
            self.kinematic_status.setText(msg)
            self.kinematic_status.setToolTip(msg)
        except Exception as exc:
            QtWidgets.QMessageBox.warning(self._widget, "MappingGraph activation failed", str(exc))

    def _save_kinematic_draft(self) -> None:
        dialog = self._ensure_hand_map_dialog()
        active = getattr(dialog.view, "graph_path", "") or os.path.expanduser("~/.ros/rbm_posture/posture_mapping.yaml")
        opened = str(getattr(dialog.view, "draft_source_path", "") or "")
        base = opened if opened and os.path.abspath(opened) != os.path.abspath(active) else active
        root, ext = os.path.splitext(base)
        suggested = base if root.endswith(".draft") else root + ".draft" + (ext or ".yaml")
        path, _ = QtWidgets.QFileDialog.getSaveFileName(self._widget, "Save MappingGraph draft", suggested, "YAML (*.yaml *.yml);;All files (*)")
        if not path:
            return
        try:
            saved = dialog.view.save_draft_graph(path)
            self.kinematic_status.setText("draft saved: {}".format(saved))
            self.kinematic_status.setToolTip(saved)
        except Exception as exc:
            QtWidgets.QMessageBox.warning(self._widget, "Draft save failed", str(exc))

    def _revert_kinematic_draft(self) -> None:
        if self._mapping_preview_requested:
            self._stop_mapping_preview(restore_runtime_graph=True, quiet=True)
        dialog = self._ensure_hand_map_dialog()
        dialog.view.revert_topology_draft()
        self._refresh_kinematic_mapping_matrix()

    def _toggle_instructions(self, visible: bool) -> None:
        visible = bool(visible)
        if visible:
            # Help and Debug are alternate views of one lower information pane.
            if getattr(self, "debug_toggle", None) is not None and self.debug_toggle.isChecked():
                self.debug_toggle.setChecked(False)
            if hasattr(self, "lower_container"):
                self.lower_container.setMinimumHeight(0)
                self.lower_container.setMaximumHeight(16777215)
            self.lower_middle.setCurrentWidget(self.instructions_panel)
            self.lower_middle.setVisible(True)
            self._restore_content_splitter_sizes()
            self._schedule_relayout(compact=False)
        elif not bool(getattr(self, "debug_toggle", None) and self.debug_toggle.isChecked()):
            QtCore.QTimer.singleShot(0, self._fit_lower_pane_to_content)

    def _reset_sensor_to_reference(self, name: str) -> None:
        """Restore one sensor from the current session reference and apply it live."""
        if name not in self._states:
            return
        points = self._session_reference_calibration.get(name)
        if not points:
            points = self._working_base_calibration.get(name)
        if not points:
            self._last_apply_message = "row reset unavailable for {}".format(name)
            self._refresh_status()
            return
        state = self._states[name]
        try:
            restored = SensorCalibrationState.from_points(
                name, points, enabled=state.enabled, auto_enabled=state.auto_enabled
            )
            if not restored.supports_delta1_editing:
                raise CalibrationError("session reference is not role-editable")
            state.replace_points(points)
            row = self._rows.get(name)
            if row is not None:
                row.baseline_points = copy.deepcopy(list(points))
                row.sync_editors_from_state()
            self._dirty = True
            self._session_modified = (self._working_calibration() != self._baseline_calibration)
            self._apply_live_calibration()
            if self._pending_calibration_apply:
                self._last_apply_message = "{} restored; live apply pending".format(name)
            else:
                self._last_apply_message = "{} restored to session reference".format(name)
            self._refresh_status()
        except Exception as exc:
            self._last_apply_message = "row reset failed: {}".format(exc)
            rospy.logerr("Delta-1.15 row reset failed for %s: %s", name, exc)
            self._refresh_status()

    # ----- save / reset safety -------------------------------------------
    def _reset_session(self) -> None:
        self.run_button.setChecked(False)
        self._working_base_calibration = clone_calibration(self._session_reference_calibration)
        names = list(self._inventory)
        self._states = OrderedDict()
        self._rebuild_rows(names)
        self._apply_calibration_map(self._working_base_calibration, reason="session reset")
        self._dirty = False
        self._session_modified = (self._working_base_calibration != self._baseline_calibration)
        self._last_apply_monotonic = time.monotonic()

    def _load_session_calibration(self) -> None:
        start = self.calibration_file or os.path.expanduser("~/bend_calib.cal")
        filters = "Calibration / backup XML (*.cal *.cal.bak *.cal.bak-* *.bak *.xml);;Calibration (*.cal);;All files (*)"
        path, _ = QtWidgets.QFileDialog.getOpenFileName(
            self._widget, "Load bend calibration", start, filters
        )
        if not path:
            return
        try:
            path = os.path.abspath(path)
            calibration = parse_calibration_xml(path)
            errors = validate_calibration_map(calibration)
            if errors:
                raise CalibrationError("; ".join(errors))

            # The loaded file becomes the active session source.  This is more
            # intuitive than keeping the previously opened filename in the
            # Active field.  Backups can be loaded for replay/recovery but are
            # never overwritten directly by Save active.
            self.calibration_file = path
            self._loaded_session_source = path
            self._baseline_calibration = clone_calibration(calibration)
            self._working_base_calibration = clone_calibration(calibration)
            self._session_reference_calibration = clone_calibration(calibration)
            self._session_start_calibration = clone_calibration(calibration)
            self._calibration_order = list(calibration.keys())
            self._states = OrderedDict()
            self._rebuild_rows(list(self._inventory))
            applied = self._apply_calibration_map(self._working_calibration(), reason="loaded")
            if not applied and not self._pending_calibration_apply:
                raise CalibrationError(self._last_apply_message)
            self._dirty = False
            self._session_modified = False
            self._last_apply_monotonic = time.monotonic()
            self._refresh_header()
            self._refresh_status()
        except Exception as exc:
            QtWidgets.QMessageBox.critical(self._widget, "Load failed", str(exc))

    def _save_active(self) -> None:
        target = self.calibration_file
        if not target:
            QtWidgets.QMessageBox.warning(
                self._widget,
                "Active calibration path unknown",
                "The running calibration node did not expose path_to_calibration. "
                "Delta-1 will not guess an active file path. Use Export… for a copy.",
            )
            return

        if is_calibration_backup_path(target):
            suggested = recovery_path_for_backup(target)
            target, _ = QtWidgets.QFileDialog.getSaveFileName(
                self._widget,
                "Save recovered calibration (backup is read-only)",
                suggested,
                "Calibration XML (*.cal);;All files (*)",
            )
            if not target:
                return
            target = os.path.abspath(target)

        calibration = self._working_calibration()
        metadata = {
            "tool": "RBM Posture Calibrator Delta-1.15",
            "version": PLUGIN_VERSION,
            "namespace": self.ns,
            "serial_number": self._serial_number,
            "product_number": self._product_number,
            "calibration_param": self.calibration_param,
            "reload_service": self.reload_service_name,
        }
        try:
            result = safe_write_calibration(
                target,
                calibration,
                order=self._calibration_order,
                metadata=metadata,
            )
            # Ensure running node and disk contain the same calibration.
            if not self._apply_calibration_map(calibration, reason="saved"):
                raise CalibrationError(
                    "file was saved safely, but live reload did not succeed; the backup remains available"
                )
            self._baseline_calibration = clone_calibration(calibration)
            self._working_base_calibration = clone_calibration(calibration)
            self._session_reference_calibration = clone_calibration(calibration)
            self._session_start_calibration = clone_calibration(calibration)
            self.calibration_file = os.path.abspath(target)
            self._loaded_session_source = ""
            self._dirty = False
            self._session_modified = False
            self._last_apply_monotonic = time.monotonic()
            backup_text = result.get("backup") or "(no previous file existed)"
            QtWidgets.QMessageBox.information(
                self._widget,
                "Calibration saved safely",
                "Active file:\n{}\n\nBackup:\n{}\n\nAudit log:\n{}".format(
                    result.get("target"), backup_text, result.get("history") or "not available"
                ),
            )
            self._rebuild_rows(list(self._inventory))
        except Exception as exc:
            rospy.logerr("Delta-1 save failed: %s", exc)
            QtWidgets.QMessageBox.critical(
                self._widget,
                "Calibration save failed",
                str(exc),
            )

    def _export_copy(self, active_fallback: bool = False) -> None:
        start = self.calibration_file or os.path.expanduser("~/bend_calib.cal")
        path, _ = QtWidgets.QFileDialog.getSaveFileName(
            self._widget,
            "Export calibration",
            start,
            "Calibration XML (*.cal);;All files (*)",
        )
        if not path:
            return
        calibration = self._working_calibration()
        try:
            result = safe_write_calibration(
                path,
                calibration,
                order=self._calibration_order,
                metadata={
                    "tool": "RBM Posture Calibrator Delta-1.15",
                    "version": PLUGIN_VERSION,
                    "namespace": self.ns,
                    "action": "export",
                },
            )
            QtWidgets.QMessageBox.information(
                self._widget,
                "Calibration exported",
                "Written:\n{}\n\nBackup (if any):\n{}".format(
                    result.get("target"), result.get("backup") or "—"
                ),
            )
        except Exception as exc:
            QtWidgets.QMessageBox.critical(self._widget, "Export failed", str(exc))

    # ----- header / debug -------------------------------------------------
    def _refresh_header(self) -> None:
        side = self.ns.strip("/") or "global"
        count_received = len(self._inventory)
        count_enabled = sum(1 for st in self._states.values() if st.enabled)
        tactile = "—" if self._tactile_count is None else str(self._tactile_count)
        imu = "—" if self._imu_present is None else ("yes" if self._imu_present else "no")
        text = "{} · SN {} · PN {} · Bend {}/{} · Tactile {} · IMU {}".format(side.upper(), self._serial_number, self._product_number, count_received, count_enabled, tactile, imu)
        self.header_details.setFullText(text)
        if hasattr(self, "path_label"):
            self.path_label.setFullText(self.calibration_file or "active calibration path unknown")
        self._refresh_task_tab_labels()
        try:
            title = "RBM Posture Calibration — {}".format(side.upper())
            if self._serial_number not in ("", "—"):
                title += " / " + str(self._serial_number)
            self._widget.setWindowTitle(title)
            if self._standalone_rqt:
                top_window = self._widget.window()
                top_window.setWindowTitle(title)
                try:
                    posture_icon = QtGui.QIcon(resource_path(False))
                    top_window.setWindowIcon(posture_icon)
                    app = QtWidgets.QApplication.instance()
                    if app is not None:
                        app.setWindowIcon(posture_icon)
                except Exception:
                    pass
        except Exception:
            pass
        self._refresh_debug()

    def _refresh_status(self) -> None:
        self._refresh_task_tab_labels()
        dirty = "calib UNSAVED" if self._session_modified else "calib saved/baseline"
        mapping = "mapping UNSAVED" if self._mapping_dirty else "mapping saved/baseline"
        run = "CALIBRATING" if self._calibration_running else "frozen"
        loaded = (" · loaded " + os.path.basename(self._loaded_session_source)) if self._loaded_session_source else ""
        text = "{} · {} · {} · {}{}".format(run, dirty, mapping, self._last_apply_message, loaded)
        lower = text.lower()
        if any(word in lower for word in ("failed", "blocked", "rejected", "error")):
            colour = QtGui.QColor(190, 60, 45)
        elif "pending" in lower or "unsaved" in lower:
            colour = QtGui.QColor(185, 120, 20)
        elif self._calibration_running:
            colour = QtGui.QColor(40, 105, 165)
        else:
            colour = self._widget.palette().color(QtGui.QPalette.Mid)
        cache = (text, colour.rgba())
        if cache == getattr(self, "_status_ui_cache", None):
            return
        self._status_ui_cache = cache
        self.status_label.setFullText(text)
        palette = self.status_label.palette()
        palette.setColor(QtGui.QPalette.WindowText, colour)
        self.status_label.setPalette(palette)

    def _debug_build_snapshot(self):
        cached = getattr(self, "_debug_build_cache", None)
        if cached is not None:
            return cached
        remappers_version = "unknown"
        commit = "unknown"
        dirty = "?"
        try:
            remappers_version = str(rospkg.RosPack().get_manifest("sr_remappers").version)
        except Exception:
            pass
        try:
            package_path = rospkg.RosPack().get_path("sr_gui_cyberglove_calibrator")
            commit = subprocess.check_output(
                ["git", "-C", package_path, "rev-parse", "--short", "HEAD"],
                stderr=subprocess.DEVNULL, text=True).strip() or "unknown"
            status = subprocess.check_output(
                ["git", "-C", package_path, "status", "--porcelain", "--untracked-files=no"],
                stderr=subprocess.DEVNULL, text=True)
            dirty = "dirty" if status.strip() else "clean"
        except Exception:
            pass
        cached = {
            "remappers_version": remappers_version,
            "commit": commit,
            "dirty": dirty,
        }
        self._debug_build_cache = cached
        return cached

    def _refresh_debug(self) -> None:
        if not hasattr(self, "debug_panel"):
            return
        # The descriptor requires ROS parameter-server round trips.  Never poll
        # them from unrelated UI events while the Debug panel is hidden.
        if hasattr(self, "debug_toggle") and not self.debug_toggle.isChecked():
            return
        fusion_type = "not published"
        fusion_inputs = []
        fusion_outputs = []
        thumb_fusion_type = "not published"
        thumb_fusion_inputs = []
        thumb_fusion_outputs = []
        thumb_flex_gain = None
        thumb_abd_gain = None
        thumb_rot_limit = None
        try:
            fusion_type = str(rospy.get_param(self.fusion_descriptor_base + "/type", fusion_type))
            fusion_inputs = list(rospy.get_param(self.fusion_descriptor_base + "/inputs", []))
            fusion_outputs = list(rospy.get_param(self.fusion_descriptor_base + "/outputs", []))
            thumb_fusion_type = str(rospy.get_param(self.thumb_fusion_descriptor_base + "/type", thumb_fusion_type))
            thumb_fusion_inputs = list(rospy.get_param(self.thumb_fusion_descriptor_base + "/inputs", []))
            thumb_fusion_outputs = list(rospy.get_param(self.thumb_fusion_descriptor_base + "/outputs", []))
            thumb_flex_gain = rospy.get_param(self.thumb_fusion_descriptor_base + "/rotation_flex_gain", None)
            thumb_abd_gain = rospy.get_param(self.thumb_fusion_descriptor_base + "/rotation_abd_gain", None)
            thumb_rot_limit = rospy.get_param(self.thumb_fusion_descriptor_base + "/rotation_limit_deg", None)
        except Exception:
            pass
        build = self._debug_build_snapshot()
        lines = [
            "posture calibrator: {}".format(PLUGIN_VERSION),
            "scene editor:      {}".format(SCENE_VIEW_VERSION),
            "theme module:      {} · schema {}".format(THEME_MODULE_VERSION, THEME_SCHEMA_VERSION),
            "layout schema:     {}".format(LAYOUT_SCHEMA_VERSION),
            "sr_remappers:      {}".format(build.get("remappers_version", "unknown")),
            "repository:        {} [{}]".format(build.get("commit", "unknown"), build.get("dirty", "?")),
            "theme source:      {}".format(_UI_THEME_SOURCE),
            "namespace:       {}".format(self.ns),
            "source raw:      {}".format(self.source_raw_topic),
            "canonical raw:   {}".format(self.raw_topic),
            "cal topic:       {}".format(self.calibrated_topic),
            "channel map:     {}".format(self.channel_mapping_file or "NOT CREATED"),
            "map reload srv:  {}".format(self.mapping_reload_service_name),
            "map status:      {}".format(self._mapping_last_message),
            "fusion node:     {}".format(fusion_type),
            "fusion inputs:   {}".format(", ".join(str(x) for x in fusion_inputs) or "—"),
            "fusion outputs:  {}".format(", ".join(str(x) for x in fusion_outputs) or "—"),
            "thumb fusion:    {}".format(thumb_fusion_type),
            "thumb inputs:    {}".format(", ".join(str(x) for x in thumb_fusion_inputs) or "—"),
            "thumb outputs:   {}".format(", ".join(str(x) for x in thumb_fusion_outputs) or "—"),
            "thumb coupling:  k_f={} · k_a={} · limit={}°".format(
                "—" if thumb_flex_gain is None else thumb_flex_gain,
                "—" if thumb_abd_gain is None else thumb_abd_gain,
                "—" if thumb_rot_limit is None else thumb_rot_limit),
            "derived topic:   {}".format(self.derived_topic),
            "mapping preview: {}".format(
                self._mapping_preview_last_status or ("requested" if self._mapping_preview_requested else "off")),
            "graph runtime:    {}".format(self.remapper_runtime_base),
            "calib param:     {}".format(self.calibration_param),
            "reload service:  {}".format(self.reload_service_name or "NOT FOUND"),
            "active file:     {}".format(self.calibration_file or "NOT DISCOVERED"),
            "session source:  {}".format(self._loaded_session_source or "active baseline"),
            "calib state:     {}".format("running" if self._calibration_running else "frozen"),
            "live inventory:  {}".format(", ".join(self._inventory) or "none"),
            "selected:        {}".format(self._selected_name or "none"),
            "last apply:      {}".format(self._last_apply_message),
        ]
        new_text = "\n".join(lines)
        if self.debug_panel.toPlainText() == new_text:
            return
        scroll = self.debug_panel.verticalScrollBar()
        previous_scroll = scroll.value()
        cursor = self.debug_panel.textCursor()
        previous_position = cursor.position()
        self.debug_panel.setPlainText(new_text)
        cursor = self.debug_panel.textCursor()
        cursor.setPosition(min(previous_position, len(new_text)))
        self.debug_panel.setTextCursor(cursor)
        scroll.setValue(min(previous_scroll, scroll.maximum()))

    def _toggle_debug_panel(self, visible: bool) -> None:
        visible = bool(visible)
        self.debug_toggle.setText("Debug / architecture")
        if visible:
            if getattr(self, "instructions_toggle", None) is not None and self.instructions_toggle.isChecked():
                self.instructions_toggle.setChecked(False)
            if hasattr(self, "lower_container"):
                self.lower_container.setMinimumHeight(0)
                self.lower_container.setMaximumHeight(16777215)
            if hasattr(self, "lower_middle"):
                self.lower_middle.setCurrentWidget(self.debug_panel)
                self.lower_middle.setVisible(True)
            self._restore_content_splitter_sizes()
            self._refresh_debug()
            self._schedule_relayout(compact=False)
        elif not bool(getattr(self, "instructions_toggle", None) and self.instructions_toggle.isChecked()):
            QtCore.QTimer.singleShot(0, self._fit_lower_pane_to_content)

    def _toggle_debug_shortcut(self) -> None:
        self.debug_toggle.setChecked(not self.debug_toggle.isChecked())

    def eventFilter(self, obj, event):  # noqa: N802
        if obj is getattr(self, "_widget", None) and event.type() == QtCore.QEvent.Close and self._standalone_rqt:
            app = QtWidgets.QApplication.instance()
            if app is not None:
                QtCore.QTimer.singleShot(0, app.quit)
        if obj is getattr(self, "_calibration_viewport", None):
            if event.type() == QtCore.QEvent.Leave:
                self._on_sensor_row_hovered(None)
                if self._kinematic_mapping_enabled:
                    self._kinematic_matrix_hover = (-1, -1)
                    self._refresh_kinematic_matrix_highlight()
            elif event.type() == QtCore.QEvent.Resize:
                QtCore.QTimer.singleShot(0, self._fit_calibration_column_to_viewport)
        return super(SrGuiCybergloveCalibrator, self).eventFilter(obj, event)

    # ----- rqt lifecycle --------------------------------------------------
    def shutdown_plugin(self):
        """Restore last saved/session baseline if unsaved live changes remain."""
        self._shutdown = True
        try:
            if getattr(self, "_mapping_preview_requested", False):
                self._stop_mapping_preview(restore_runtime_graph=True, quiet=True)
        except Exception:
            pass
        try:
            if hasattr(self, "_timer"):
                self._timer.stop()
        except Exception:
            pass
        try:
            if hasattr(self, "hand_xray_box"):
                self._settings.setValue("handmap/xray", bool(self.hand_xray_box.isChecked()))
        except Exception:
            pass
        try:
            if self._session_modified and self._baseline_calibration:
                self._apply_calibration_map(self._baseline_calibration, reason="shutdown restore")
        except Exception as exc:
            rospy.logwarn("Delta-1.12: could not restore calibration baseline on shutdown: %s", exc)
        try:
            if self._mapping_dirty and self._mapping_available:
                self._apply_channel_mapping(self._baseline_channel_map, reason="shutdown restore")
                self._channel_map = list(self._baseline_channel_map)
                self._mapping_dirty = False
        except Exception as exc:
            rospy.logwarn("Delta-1.12: could not restore channel mapping baseline on shutdown: %s", exc)
        for sub_name in ("_source_raw_sub", "_raw_sub", "_cal_sub", "_derived_sub", "_tactile_sub"):
            sub = getattr(self, sub_name, None)
            try:
                if sub is not None:
                    sub.unregister()
            except Exception:
                pass
        try:
            if self._hand_map_dialog is not None:
                if hasattr(self._hand_map_dialog, "force_close"):
                    self._hand_map_dialog.force_close()
                else:
                    self._hand_map_dialog.close()
        except Exception:
            pass
        if self._standalone_rqt:
            app = QtWidgets.QApplication.instance()
            if app is not None:
                QtCore.QTimer.singleShot(0, app.quit)

    def save_settings(self, plugin_settings, instance_settings):
        instance_settings.set_value("persistence_ms", int(self.persistence_ms.value()))
        instance_settings.set_value("narrow_enabled", bool(self.narrow_enabled.isChecked()))
        instance_settings.set_value("narrow_rate", float(self.narrow_rate.value()))
        instance_settings.set_value("apply_hz", float(self.apply_hz.value()))
        instance_settings.set_value("expert", bool(self.expert_toggle.isChecked()))
        instance_settings.set_value("hand_xray", bool(self.hand_xray_box.isChecked()))
        self._capture_task_column_state()
        # Keep legacy keys as the Calibration preference for backward compatibility.
        cal_state = self._task_column_states.get(0, (True, True, True, True))
        instance_settings.set_value("column_calibration", bool(cal_state[0]))
        instance_settings.set_value("column_current", bool(cal_state[1]))
        instance_settings.set_value("column_exact", bool(cal_state[2]))
        instance_settings.set_value("column_auto", bool(cal_state[3]))
        for mode, prefix in ((0, "cal"), (1, "kin"), (2, "hw")):
            state = self._task_column_states.get(mode, (True, True, True, True))
            for key, value in zip(("calibration", "current", "exact", "auto"), state):
                instance_settings.set_value("columns_{}_{}".format(prefix, key), bool(value))
        try:
            instance_settings.set_value("content_splitter_sizes", ",".join(str(int(x)) for x in self.content_splitter.sizes()[:2]))
        except Exception:
            pass

    def restore_settings(self, plugin_settings, instance_settings):
        try:
            self.persistence_ms.setValue(int(instance_settings.value("persistence_ms", DEFAULT_PERSISTENCE_MS)))
            narrow = str(instance_settings.value("narrow_enabled", "true")).lower() in ("1", "true")
            self.narrow_enabled.setChecked(narrow)
            self.narrow_rate.setValue(float(instance_settings.value("narrow_rate", 30.0)))
            self.apply_hz.setValue(float(instance_settings.value("apply_hz", DEFAULT_APPLY_HZ)))
            expert = str(instance_settings.value("expert", "true")).lower() in ("1", "true")
            self.expert_toggle.setChecked(expert)
            xray = str(instance_settings.value("hand_xray", "false")).lower() in ("1", "true")
            self.hand_xray_box.setChecked(xray)
            legacy_cal = (
                str(instance_settings.value("column_calibration", "true")).lower() in ("1", "true"),
                str(instance_settings.value("column_current", "true")).lower() in ("1", "true"),
                str(instance_settings.value("column_exact", "true")).lower() in ("1", "true"),
                str(instance_settings.value("column_auto", "true")).lower() in ("1", "true"),
            )
            defaults = {0: legacy_cal, 1: (False, False, False, False), 2: (False, True, False, False)}
            for mode, prefix in ((0, "cal"), (1, "kin"), (2, "hw")):
                base = defaults[mode]
                restored = []
                for idx, key in enumerate(("calibration", "current", "exact", "auto")):
                    raw = instance_settings.value("columns_{}_{}".format(prefix, key), "true" if base[idx] else "false")
                    restored.append(str(raw).lower() in ("1", "true"))
                self._task_column_states[mode] = tuple(restored)
            self._load_task_column_state(getattr(self, "_task_mode", 0))
            splitter_sizes = str(instance_settings.value("content_splitter_sizes", ""))
            if splitter_sizes:
                self._settings.setValue("ui/content_splitter_sizes", splitter_sizes)
        except Exception:
            pass
        self.run_button.setChecked(False)
        self._set_expert_visible(self.expert_toggle.isChecked())
        self._refresh_hierarchy_ui()
