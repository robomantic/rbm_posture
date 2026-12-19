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

"""Pure SVG geometry helpers for the RBM posture sensor map.

No Qt dependency lives here.  Keeping XML/geometry generation separate makes
the alignment and hit-mask logic testable off-line and reusable by future GUIs.
"""
from __future__ import annotations

import copy
import json
import os
import re
import tempfile
import math
import xml.etree.ElementTree as ET
from typing import Dict, List, Optional, Tuple

SVG_NS = "http://www.w3.org/2000/svg"
XLINK_NS = "http://www.w3.org/1999/xlink"
INKSCAPE_NS = "http://www.inkscape.org/namespaces/inkscape"
SODIPODI_NS = "http://sodipodi.sourceforge.net/DTD/sodipodi-0.dtd"
INK_LABEL = "{%s}label" % INKSCAPE_NS
XLINK_HREF = "{%s}href" % XLINK_NS

# QtSvg 5 is stricter than XML namespace semantics require: after an
# ElementTree round-trip it may fail to resolve embedded images and <use>
# references if xlink receives an anonymous nsN prefix.  Preserve the familiar
# prefixes explicitly before serialising any editable SVG.
ET.register_namespace("", SVG_NS)
ET.register_namespace("xlink", XLINK_NS)
ET.register_namespace("inkscape", INKSCAPE_NS)
ET.register_namespace("sodipodi", SODIPODI_NS)
ET.register_namespace("dc", "http://purl.org/dc/elements/1.1/")
ET.register_namespace("cc", "http://creativecommons.org/ns#")
ET.register_namespace("rdf", "http://www.w3.org/1999/02/22-rdf-syntax-ns#")

# Physical sensor identity -> SVG element id.  The revised X-ray SVG uses
# ids as the only semantic identity; Inkscape labels are deliberately absent.
SENSOR_TO_SVG_ID: Dict[str, str] = {
    "G_ThumbMPJ": "G_ThumbMPJ",
    "G_ThumbIJ": "G_ThumbIJ",
    "G_ThumbRotate": "G_ThumbRotate",
    "G_ThumbAb": "G_ThumbAb",
    "G_IndexMPJ": "G_IndexMPJ",
    "G_IndexPIJ": "G_IndexPIJ",
    "G_MiddleIndexAb": "G_MiddleIndexAb",
    "G_MiddleMPJ": "G_MiddleMPJ",
    "G_MiddlePIJ": "G_MiddlePIJ",
    "G_RingMiddleAb": "G_RingMiddleAb",
    "G_RingMPJ": "G_RingMPJ",
    "G_RingPIJ": "G_RingPIJ",
    "G_PinkieRingAb": "G_PinkieRingAb",
    "G_PinkieMPJ": "G_PinkieMPJ",
    "G_PinkiePIJ": "G_PinkiePIJ",
    "G_PalmArch": "",
}

# Compatibility labels used only by the legacy non-X-ray SVG.
SENSOR_TO_SVG_LABEL: Dict[str, str] = {
    "G_ThumbMPJ": "1_MCP_flex", "G_ThumbIJ": "1_IP",
    "G_ThumbRotate": "1_TM", "G_ThumbAb": "1_CMC_abd",
    "G_IndexMPJ": "2_MCP_flex", "G_IndexPIJ": "2_PIP",
    "G_MiddleIndexAb": "2-3_abd", "G_MiddleMPJ": "3_MCP_flex",
    "G_MiddlePIJ": "3_PIP", "G_RingMiddleAb": "3-4_abd",
    "G_RingMPJ": "4_MCP-flex", "G_RingPIJ": "4_PIP",
    "G_PinkieRingAb": "4-5_abd", "G_PinkieMPJ": "5_MCP_flex",
    "G_PinkiePIJ": "5_PIP", "G_PalmArch": "",
}

# Developer-layout editor.  Logical mapping remains independent of visual
# geometry.  Physical sensors, explicit fusion nodes and anatomical joint nodes
# may be positioned.  Prototype glyphs remain definitions, never editor items.
LAYOUT_SCHEMA_VERSION = 2
LAYOUT_JOINT_IDS = (
    "joint_thumb_CMC_TM", "joint_thumb_MCP", "joint_thumb_IP",
    "joint_index_CMC", "joint_index_MCP", "joint_index_PIP", "joint_index_DIP",
    "joint_middle_CMC", "joint_middle_MCP", "joint_middle_PIP", "joint_middle_DIP",
    "joint_ring_CMC", "joint_ring_MCP", "joint_ring_PIP", "joint_ring_DIP",
    "joint_little_CMC", "joint_little_MCP", "joint_little_PIP", "joint_little_DIP",
)
# The anatomical bone/joint drawing is the fixed scaffold.  Layout editing is
# deliberately limited to physical sensors and explicit fusion nodes; semantic
# 1-/2-/3-DoF overlays are centred on the scaffold and are not free layout
# objects.
LAYOUT_EDITABLE_IDS = tuple(
    [x for x in SENSOR_TO_SVG_ID.values() if x]
    + ["fusion_finger_abduction", "fusion_thumb_cmc"]
)
PORT_PRIMITIVE_IDS = ("port_out", "port_in")
PROTOTYPE_IDS = ("sensor_flex", "sensor_abd", "fusion_node", "1dof", "2dof", "3dof")

# D125 semantic connection-port contract.  <use> instances keep one stable
# semantic id in the XML DOM; the child ids of their referenced prototype are
# *not* cloned into unique DOM ids.  Therefore editor/runtime code identifies a
# port by (instance id, prototype-local role) and synthesises a unique anchor id
# of the form ``port__<instance>__<role>``.  This keeps Inkscape clone creation
# cheap and deterministic: a new instance needs one id and one href only.
PROTOTYPE_PORT_IDS = {
    "sensor_flex": {"out": "port_out_sensor_flex"},
    "sensor_abd": {"out": "port_out_sensor_abd"},
    "1dof": {"in_flex": "port_in_1dof_flex"},
    "2dof": {"in_flex": "port_in_2dof_flex", "in_abd": "port_in_2dof_abd"},
    "3dof": {
        "in_flex": "port_in_3dof_flex",
        "in_abd": "port_in_3dof_abd",
        "in_rot": "port_in_3dof_rot",
    },
    "fusion_node": {"in": "port_in_fusion_node", "out": "port_out_fusion_node"},
}
SEMANTIC_INSTANCE_PREFIXES = ("G_", "vdof_", "fusion_")
SEMANTIC_PORT_LAYER_ID = "rbm_semantic_port_anchors"
_MATRIX_RE = re.compile(
    r"^\s*matrix\(\s*([-+0-9.eE]+)[, ]+([-+0-9.eE]+)[, ]+([-+0-9.eE]+)[, ]+"
    r"([-+0-9.eE]+)[, ]+([-+0-9.eE]+)[, ]+([-+0-9.eE]+)\s*\)\s*$"
)
_TRANSLATE_RE = re.compile(
    r"^\s*translate\(\s*([-+0-9.eE]+)(?:[, ]+([-+0-9.eE]+))?\s*\)\s*$"
)

_ROTATE_RE = re.compile(
    r"^\s*rotate\(\s*([-+0-9.eE]+)(?:[, ]+([-+0-9.eE]+)[, ]+([-+0-9.eE]+))?\s*\)\s*$"
)
_SCALE_RE = re.compile(
    r"^\s*scale\(\s*([-+0-9.eE]+)(?:[, ]+([-+0-9.eE]+))?\s*\)\s*$"
)


def default_layout_path() -> str:
    override = os.environ.get("RBM_POSTURE_LAYOUT_PATH", "").strip()
    if override:
        return os.path.abspath(os.path.expanduser(override))
    return os.path.expanduser("~/.ros/rbm_posture/hand_layout.json")


def _normalise_layout_items(items) -> Dict[str, Dict[str, float]]:
    result: Dict[str, Dict[str, float]] = {}
    if not isinstance(items, dict):
        return result
    for element_id, values in items.items():
        if str(element_id) not in LAYOUT_EDITABLE_IDS or not isinstance(values, dict):
            continue
        try:
            dx = float(values.get("dx", 0.0))
            dy = float(values.get("dy", 0.0))
            rotation_deg = float(values.get("rotation_deg", values.get("rotation", 0.0)))
        except (TypeError, ValueError):
            continue
        if not (abs(dx) < 1.0e6 and abs(dy) < 1.0e6 and abs(rotation_deg) < 1.0e6):
            continue
        # Keep a compact canonical angle while allowing repeated editor turns.
        rotation_deg = ((rotation_deg + 180.0) % 360.0) - 180.0
        if abs(dx) < 1.0e-12 and abs(dy) < 1.0e-12 and abs(rotation_deg) < 1.0e-12:
            continue
        result[str(element_id)] = {
            "dx": dx, "dy": dy, "rotation_deg": rotation_deg,
        }
    return result


def load_layout_profile(path: Optional[str] = None) -> Dict[str, Dict[str, float]]:
    path = path or default_layout_path()
    if not path or not os.path.isfile(path):
        return {}
    try:
        with open(path, "r", encoding="utf-8") as handle:
            data = json.load(handle)
    except Exception:
        return {}
    # D121 schema 1 stored dx/dy only; read it as rotation=0.  New saves use
    # schema 2 so existing workstation layouts migrate without user action.
    if int(data.get("schema_version", -1)) not in (1, LAYOUT_SCHEMA_VERSION):
        return {}
    return _normalise_layout_items(data.get("items", {}))


def save_layout_profile(items, path: Optional[str] = None) -> str:
    path = os.path.abspath(os.path.expanduser(path or default_layout_path()))
    folder = os.path.dirname(path)
    os.makedirs(folder, exist_ok=True)
    payload = {
        "schema_version": LAYOUT_SCHEMA_VERSION,
        "kind": "rbm_posture_development_layout",
        "base_svg": "hand_sensors_xray.svg",
        "items": _normalise_layout_items(items),
    }
    fd, temp_path = tempfile.mkstemp(prefix=".hand_layout.", suffix=".json", dir=folder)
    try:
        with os.fdopen(fd, "w", encoding="utf-8") as handle:
            json.dump(payload, handle, indent=2, sort_keys=True)
            handle.write("\n")
            handle.flush()
            os.fsync(handle.fileno())
        os.replace(temp_path, path)
    except Exception:
        try:
            os.unlink(temp_path)
        except Exception:
            pass
        raise
    return path


def _affine_from_transform(transform: str):
    transform = str(transform or "").strip()
    match = _MATRIX_RE.match(transform)
    if match:
        return [float(x) for x in match.groups()]
    match = _TRANSLATE_RE.match(transform)
    if match:
        return [1.0, 0.0, 0.0, 1.0, float(match.group(1)), float(match.group(2) or 0.0)]
    match = _ROTATE_RE.match(transform)
    if match:
        angle = float(match.group(1))
        cx = float(match.group(2) or 0.0)
        cy = float(match.group(3) or 0.0)
        return _rotation_about(angle, (cx, cy))
    match = _SCALE_RE.match(transform)
    if match:
        sx = float(match.group(1)); sy = float(match.group(2) or sx)
        return [sx, 0.0, 0.0, sy, 0.0, 0.0]
    if not transform:
        return [1.0, 0.0, 0.0, 1.0, 0.0, 0.0]
    return None


def _affine_multiply(left, right):
    """Compose two SVG affine matrices (left * right)."""
    la, lb, lc, ld, le, lf = [float(x) for x in left]
    ra, rb, rc, rd, re, rf = [float(x) for x in right]
    return [
        la * ra + lc * rb,
        lb * ra + ld * rb,
        la * rc + lc * rd,
        lb * rc + ld * rd,
        la * re + lc * rf + le,
        lb * re + ld * rf + lf,
    ]



def _identity_affine():
    return [1.0, 0.0, 0.0, 1.0, 0.0, 0.0]


def _translation_affine(x=0.0, y=0.0):
    return [1.0, 0.0, 0.0, 1.0, float(x or 0.0), float(y or 0.0)]


def _element_own_affine(element):
    """Return the authored transform of one SVG element.

    ``<use>`` x/y placement is represented explicitly before its transform.
    Current RBM semantic instances use x=y=0, but retaining the terms makes
    the editor robust to future authored clones.
    """
    result = _identity_affine()
    tag = element.tag.split("}")[-1]
    if tag == "use":
        try:
            result = _affine_multiply(result, _translation_affine(
                float(element.attrib.get("x", "0") or 0.0),
                float(element.attrib.get("y", "0") or 0.0)))
        except Exception:
            pass
    authored = _affine_from_transform(element.attrib.get("transform", ""))
    if authored is not None:
        result = _affine_multiply(result, authored)
    return result


def _ancestor_affine(root, element):
    """Compose transforms of all authored ancestors, root -> parent."""
    parents = _parent_map(root)
    chain = []
    cursor = parents.get(element)
    while cursor is not None and cursor is not root:
        chain.append(cursor)
        cursor = parents.get(cursor)
    result = _identity_affine()
    for ancestor in reversed(chain):
        authored = _affine_from_transform(ancestor.attrib.get("transform", ""))
        if authored is not None:
            result = _affine_multiply(result, authored)
    return result


def semantic_instance_parent_affine(source, element_id: str):
    """Return the exact authored ancestor transform for one semantic instance.

    QtSvg 5.12 does not reliably include the translated ``sensors`` layer in
    ``transformForElement(<use>)``.  Keeping the item itself on QtSvg's proven
    element-id renderer while supplying this XML-derived parent transform
    preserves D139 hit testing and the exact D140 anatomical placement.
    """
    _, root = _parse_svg(source)
    if root is None:
        return _identity_affine()
    element = _find_by_id(root, str(element_id))
    if element is None:
        return _identity_affine()
    return _ancestor_affine(root, element)


def semantic_instance_affine(source, element_id: str):
    """Return the complete authored transform for one semantic ``<use>``.

    The result maps the referenced prototype's local coordinate frame directly
    into the source SVG coordinate frame. QGraphics can therefore render the
    clean prototype locally and keep translation/rotation as an item transform.
    This preserves oriented hit/selection geometry instead of baking a rotated
    sensor into a large axis-aligned rectangle.
    """
    _, root = _parse_svg(source)
    if root is None:
        return _identity_affine()
    element = _find_by_id(root, str(element_id))
    if element is None:
        return _identity_affine()
    result = _ancestor_affine(root, element)
    return _affine_multiply(result, _element_own_affine(element))


def semantic_port_source_spec(source, instance_id: str, role: str):
    """Return ``(primitive_id, affine)`` for one inherited semantic port.

    The affine maps the *authored base port primitive* directly into source SVG
    coordinates.  It intentionally avoids synthetic invisible port-anchor IDs:
    those helpers are valid XML but QtSvg 5.12 does not expose them reliably to
    ``elementExists``/``matrixForElement``, which left established noodles
    unresolved while native draft ports worked.
    """
    _, root = _parse_svg(source)
    if root is None:
        return None
    instance = _find_by_id(root, str(instance_id))
    if instance is None or instance.tag.split("}")[-1] != "use":
        return None
    prototype_id = _href_target_id(instance)
    role_map = PROTOTYPE_PORT_IDS.get(prototype_id, {})
    local_id = role_map.get(str(role))
    if not local_id:
        return None
    prototype = _find_by_id(root, prototype_id)
    local = _find_by_id(root, local_id)
    if prototype is None or local is None:
        return None
    primitive_id = _href_target_id(local)
    if not primitive_id:
        return None

    result = _ancestor_affine(root, instance)
    result = _affine_multiply(result, _element_own_affine(instance))
    proto_transform = _affine_from_transform(prototype.attrib.get("transform", ""))
    if proto_transform is not None:
        result = _affine_multiply(result, proto_transform)

    # Preserve any authored groups between prototype and local port.
    parents = _parent_map(root)
    chain = []
    cursor = parents.get(local)
    while cursor is not None and cursor is not prototype:
        chain.append(cursor)
        cursor = parents.get(cursor)
    for ancestor in reversed(chain):
        authored = _affine_from_transform(ancestor.attrib.get("transform", ""))
        if authored is not None:
            result = _affine_multiply(result, authored)
    result = _affine_multiply(result, _element_own_affine(local))
    return str(primitive_id), result

def _rotation_about(angle_deg: float, center):
    cx, cy = float(center[0]), float(center[1])
    rad = math.radians(float(angle_deg))
    co, si = math.cos(rad), math.sin(rad)
    return [
        co, si, -si, co,
        cx - co * cx + si * cy,
        cy - si * cx - co * cy,
    ]


def _layout_transform(transform: str, dx: float, dy: float, rotation_deg: float = 0.0, center=None) -> str:
    """Apply layout translation in parent coordinates and rotation locally.

    ``center`` is the referenced prototype's local rendered centre.  Rotation is
    therefore composed *before* the instance's authored placement transform, so
    it remains centred on the glyph even when the instance lives inside a
    translated SVG layer.  This avoids mixing document/global coordinates with
    the element's parent coordinate system.
    """
    values = _affine_from_transform(transform)
    angle = float(rotation_deg or 0.0)
    if values is None:
        # Future-safe fallback for an authored transform list we do not yet
        # decompose.  Current editable sensor/fusion instances use matrix() or
        # translate(), so the normal path below is deterministic.
        pieces = ["translate({:.9g},{:.9g})".format(float(dx), float(dy))]
        if abs(angle) > 1.0e-12 and center is not None:
            pieces.append("rotate({:.9g},{:.9g},{:.9g})".format(
                angle, float(center[0]), float(center[1])))
        if str(transform or "").strip():
            pieces.append(str(transform).strip())
        return " ".join(pieces)

    result = list(values)
    if abs(angle) > 1.0e-12 and center is not None:
        # M_authored * R_local: rotate the referenced glyph about its own local
        # centre, then place/orient it using the original authored transform.
        result = _affine_multiply(result, _rotation_about(angle, center))
    # Layout dx/dy are defined in the instance parent's coordinate system.
    result[4] += float(dx)
    result[5] += float(dy)
    return "matrix({:.9g},{:.9g},{:.9g},{:.9g},{:.9g},{:.9g})".format(*result)


def _set_display(element, visible: bool) -> None:
    style = _style_dict(element.attrib.get("style", ""))
    style["display"] = "inline" if visible else "none"
    element.attrib["style"] = ";".join("{}:{}".format(k, v) for k, v in style.items())


def _move_prototypes_to_defs(root) -> None:
    """Keep reusable glyphs addressable by <use> but out of the visible canvas."""
    parents = _parent_map(root)
    defs = None
    for child in list(root):
        if child.tag.split("}")[-1] == "defs":
            defs = child
            break
    if defs is None:
        defs = ET.Element("{{{}}}defs".format(SVG_NS), {"id": "rbm_layout_defs"})
        root.insert(0, defs)
    # QtSvg 5 does not reliably resolve forward <use> references.  Move the
    # primitive port shapes into <defs> *before* the higher-level prototypes
    # that reference them, then move the prototypes themselves.
    for element_id in PORT_PRIMITIVE_IDS + PROTOTYPE_IDS:
        element = _find_by_id(root, element_id)
        if element is None or parents.get(element) is defs:
            continue
        parent = parents.get(element)
        if parent is None:
            continue
        parent.remove(element)
        defs.append(element)


def prepared_svg_bytes(source_path: str, xray: bool = True) -> Optional[bytes]:
    """Return a QtSvg-safe baseline SVG without editor helper anchors."""
    tree, root = _parse_svg(source_path)
    if root is None:
        return None
    _move_prototypes_to_defs(root)
    for element in root.iter():
        if element.tag.split("}")[-1] == "image":
            _set_display(element, bool(xray))
    return ET.tostring(root, encoding="utf-8", xml_declaration=True)


def preview_svg_bytes(source_path: str, items, published_sensors=None,
                      xray: bool = True, centers=None) -> Optional[bytes]:
    """Return the compact preview derived from the canonical hand scene.

    The miniature contains the static hand scaffold plus only currently
    published physical sensor instances. Virtual-DoF/fusion overlays and
    historical experimental dynamic artwork are excluded; topology/noodles are
    owned by the large QGraphics scene. The preview is therefore disposable
    output, never a second mapping source of truth.
    """
    tree, root = _parse_svg(source_path)
    if root is None:
        return None
    _move_prototypes_to_defs(root)
    for element in root.iter():
        if element.tag.split("}")[-1] == "image":
            _set_display(element, bool(xray))
    centers = centers or {}
    for element_id, offset in _normalise_layout_items(items).items():
        element = _find_by_id(root, element_id)
        if element is None:
            continue
        element.attrib["transform"] = _layout_transform(
            element.attrib.get("transform", ""),
            offset["dx"], offset["dy"], offset.get("rotation_deg", 0.0),
            centers.get(element_id),
        )

    virtual = _find_by_id(root, "virtual_dof_overlays")
    if virtual is not None:
        parent = _parent_map(root).get(virtual)
        if parent is not None:
            parent.remove(virtual)

    allowed = None if published_sensors is None else set(str(x) for x in published_sensors)
    sensors = _find_by_id(root, "sensors")
    if sensors is not None:
        for child in list(sensors):
            cid = str(child.attrib.get("id", ""))
            if child.tag.split("}")[-1] != "use" or (allowed is not None and cid not in allowed):
                sensors.remove(child)

    return ET.tostring(root, encoding="utf-8", xml_declaration=True)


def layout_svg_bytes(source_path: str, items, xray: bool = True, centers=None) -> Optional[bytes]:
    tree, root = _parse_svg(source_path)
    if root is None:
        return None
    _move_prototypes_to_defs(root)
    for element in root.iter():
        if element.tag.split("}")[-1] == "image":
            _set_display(element, bool(xray))
    centers = centers or {}
    for element_id, offset in _normalise_layout_items(items).items():
        element = _find_by_id(root, element_id)
        if element is None:
            continue
        element.attrib["transform"] = _layout_transform(
            element.attrib.get("transform", ""),
            offset["dx"], offset["dy"], offset.get("rotation_deg", 0.0),
            centers.get(element_id),
        )
    # Expand prototype-local ports into invisible unique anchors only after the
    # final instance transforms have been applied.  Visible geometry remains
    # clone-based; the helper ids exist purely for noodle routing/hit testing.
    _inject_semantic_port_anchors(root)
    return ET.tostring(root, encoding="utf-8", xml_declaration=True)

def resource_path(xray: bool = False) -> str:
    # D119: the cleaned X-ray map is the single runtime source of truth.
    # The argument remains for API compatibility with existing widgets/settings.
    return os.path.join(os.path.dirname(__file__), "resources", "hand_sensors_xray.svg")


def _parse_svg(source):
    try:
        if isinstance(source, ET.Element):
            return ET.ElementTree(source), source
        if isinstance(source, ET.ElementTree):
            return source, source.getroot()
        if isinstance(source, (bytes, bytearray)):
            root = ET.fromstring(bytes(source))
            return ET.ElementTree(root), root
        tree = ET.parse(source)
        return tree, tree.getroot()
    except Exception:
        return None, None


def _parent_map(root) -> Dict[object, object]:
    return {child: parent for parent in root.iter() for child in parent}


def svg_label_index(path: str) -> Dict[str, str]:
    """Return Inkscape label -> SVG element id for a supplied hand SVG."""
    result: Dict[str, str] = {}
    _, root = _parse_svg(path)
    if root is None:
        return result
    for element in root.iter():
        label = element.attrib.get(INK_LABEL)
        element_id = element.attrib.get("id")
        if label and element_id:
            result[str(label)] = str(element_id)
    return result


def anatomical_labels(path: str) -> Dict[str, str]:
    """Return id -> readable anatomical name for hover diagnostics.

    Revised SVGs use semantic ids only.  Legacy label-based files remain
    readable as a fallback during migration.
    """
    result: Dict[str, str] = {}
    _, root = _parse_svg(path)
    if root is None:
        return result
    sensor_ids = {x for x in SENSOR_TO_SVG_ID.values() if x}
    for element in root.iter():
        element_id = element.attrib.get("id")
        if not element_id or element_id in sensor_ids:
            continue
        if element_id.startswith("joint_"):
            result[str(element_id)] = "scaffold · " + element_id[len("joint_"):].replace("_", " ")
            continue
        if element_id.startswith("dof_"):
            result[str(element_id)] = "DoF · " + element_id[len("dof_"):].replace("_", " ")
            continue
        # Legacy fallback.
        if element.tag.split("}")[-1] != "path":
            continue
        label = element.attrib.get(INK_LABEL)
        if label:
            result[str(element_id)] = str(label).strip()
    return result


def _style_dict(style: str) -> Dict[str, str]:
    out: Dict[str, str] = {}
    for item in str(style or "").split(";"):
        if ":" not in item:
            continue
        key, value = item.split(":", 1)
        out[key.strip()] = value.strip()
    return out


def _find_by_id(root, element_id: str):
    for element in root.iter():
        if element.attrib.get("id") == element_id:
            return element
    return None


def _href_target_id(element) -> str:
    href = str(element.attrib.get(XLINK_HREF, element.attrib.get("href", "")) or "")
    return href[1:] if href.startswith("#") else ""


def semantic_port_id(instance_id: str, role: str) -> str:
    """Return the synthetic unique DOM id used for one inherited port role."""
    return "port__{}__{}".format(str(instance_id), str(role))


def svg_semantic_instance_port_catalog(source) -> Dict[str, Dict[str, object]]:
    """Return instance/prototype/port roles without expanding SVG clones.

    SVG ``<use>`` is clone-like: the referenced prototype's child ids do not
    become new unique XML ids.  The editor therefore treats ``instance id +
    local role`` as identity.  This makes adding/deleting an instance
    systematic and avoids tedious per-clone renaming in Inkscape.
    """
    _, root = _parse_svg(source)
    if root is None:
        return {}
    result: Dict[str, Dict[str, object]] = {}
    parents = _parent_map(root)
    for element in root.iter():
        if element.tag.split("}")[-1] != "use":
            continue
        instance_id = str(element.attrib.get("id", ""))
        if not instance_id.startswith(SEMANTIC_INSTANCE_PREFIXES):
            continue
        prototype_id = _href_target_id(element)
        role_ids = PROTOTYPE_PORT_IDS.get(prototype_id)
        if not role_ids:
            continue
        ports = {}
        valid = True
        for role, local_id in role_ids.items():
            local = _find_by_id(root, local_id)
            if local is None or not _href_target_id(local):
                valid = False
                break
            ports[str(role)] = semantic_port_id(instance_id, role)
        if valid:
            parent = parents.get(element)
            result[instance_id] = {
                "prototype": prototype_id,
                "parent": str(parent.attrib.get("id", "")) if parent is not None else "",
                "parent_transform": str(parent.attrib.get("transform", "")) if parent is not None else "",
                "transform": str(element.attrib.get("transform", "")),
                "x": float(element.attrib.get("x", "0") or 0.0),
                "y": float(element.attrib.get("y", "0") or 0.0),
                "ports": ports,
            }
    return result


def semantic_port_ids(source) -> Tuple[str, ...]:
    catalog = svg_semantic_instance_port_catalog(source)
    values = []
    for instance_id in sorted(catalog):
        ports = catalog[instance_id].get("ports", {})
        for role in sorted(ports):
            values.append(str(ports[role]))
    return tuple(values)


def _clone_port_anchor(root, layer, instance, prototype, local_port, anchor_id: str) -> None:
    """Create an invisible, uniquely-addressable port anchor for QtSvg.

    Nested groups deliberately preserve the exact transform hierarchy of the
    instance, prototype and local port.  QtSvg can then return the real global
    bounds/centre of ``anchor_id`` even though the visible object remains a
    normal SVG ``<use>`` clone.
    """
    # The helper layer lives at SVG root level.  Recreate the complete ancestor
    # transform chain of the semantic instance before applying its own transform;
    # otherwise instances inside translated layers (notably ``sensors``) produce
    # port anchors in a different Cartesian frame from their visible glyphs.
    parent_map = _parent_map(root)
    chain = []
    cursor = parent_map.get(instance)
    while cursor is not None and cursor is not root:
        chain.append(cursor)
        cursor = parent_map.get(cursor)
    outer_parent = layer
    for ancestor in reversed(chain):
        wrapper = ET.SubElement(outer_parent, "{{{}}}g".format(SVG_NS))
        transform = str(ancestor.attrib.get("transform", "") or "").strip()
        if transform:
            wrapper.attrib["transform"] = transform
        outer_parent = wrapper

    outer = ET.SubElement(outer_parent, "{{{}}}g".format(SVG_NS))
    instance_transform = str(instance.attrib.get("transform", "") or "").strip()
    x = str(instance.attrib.get("x", "0") or "0")
    y = str(instance.attrib.get("y", "0") or "0")
    transforms = []
    try:
        if abs(float(x)) > 1.0e-12 or abs(float(y)) > 1.0e-12:
            transforms.append("translate({},{})".format(x, y))
    except Exception:
        pass
    if instance_transform:
        transforms.append(instance_transform)
    if transforms:
        outer.attrib["transform"] = " ".join(transforms)

    proto_group = ET.SubElement(outer, "{{{}}}g".format(SVG_NS))
    prototype_transform = str(prototype.attrib.get("transform", "") or "").strip()
    if prototype_transform:
        proto_group.attrib["transform"] = prototype_transform

    # Current primitives place their ports directly in the prototype group.
    # Preserve any immediate parent transform as a future-safe extension.
    parent = parent_map.get(local_port)
    target_parent = proto_group
    if parent is not None and parent is not prototype:
        chain = []
        cursor = parent
        while cursor is not None and cursor is not prototype:
            chain.append(cursor)
            cursor = parent_map.get(cursor)
        for ancestor in reversed(chain):
            wrapper = ET.SubElement(target_parent, "{{{}}}g".format(SVG_NS))
            transform = str(ancestor.attrib.get("transform", "") or "").strip()
            if transform:
                wrapper.attrib["transform"] = transform
            target_parent = wrapper

    attrs = {
        "id": str(anchor_id),
        XLINK_HREF: "#" + _href_target_id(local_port),
        "x": str(local_port.attrib.get("x", "0")),
        "y": str(local_port.attrib.get("y", "0")),
        "width": str(local_port.attrib.get("width", "100%")),
        "height": str(local_port.attrib.get("height", "100%")),
    }
    transform = str(local_port.attrib.get("transform", "") or "").strip()
    if transform:
        attrs["transform"] = transform
    ET.SubElement(target_parent, "{{{}}}use".format(SVG_NS), attrs)


def _inject_semantic_port_anchors(root) -> None:
    existing = _find_by_id(root, SEMANTIC_PORT_LAYER_ID)
    if existing is not None:
        parent = _parent_map(root).get(existing)
        if parent is not None:
            parent.remove(existing)
    layer = ET.SubElement(root, "{{{}}}g".format(SVG_NS), {
        "id": SEMANTIC_PORT_LAYER_ID,
        # Keep the geometry addressable to QtSvg while making the helper layer
        # visually imperceptible in normal rendering.
        "style": "opacity:0;pointer-events:none",
    })
    catalog = svg_semantic_instance_port_catalog(root)
    for instance_id, info in catalog.items():
        instance = _find_by_id(root, instance_id)
        prototype = _find_by_id(root, str(info.get("prototype", "")))
        if instance is None or prototype is None:
            continue
        for role, anchor_id in info.get("ports", {}).items():
            local_id = PROTOTYPE_PORT_IDS[str(info["prototype"])][str(role)]
            local_port = _find_by_id(root, local_id)
            if local_port is None:
                continue
            _clone_port_anchor(root, layer, instance, prototype, local_port, str(anchor_id))


def _new_svg_root(source_root):
    attrs = {}
    for key in ("viewBox", "width", "height", "preserveAspectRatio"):
        if key in source_root.attrib:
            attrs[key] = source_root.attrib[key]
    if "viewBox" not in attrs:
        attrs["viewBox"] = "0 0 {} {}".format(
            source_root.attrib.get("width", "350"),
            source_root.attrib.get("height", "500"),
        )
    return ET.Element("{{{}}}svg".format(SVG_NS), attrs)


def _strip_prototype_port_uses(element) -> None:
    """Remove editor-only port glyph references from temporary highlight SVGs.

    Temporary interaction/highlight documents intentionally contain only the
    visual asset being hit-tested/recoloured.  Carrying ``#port_in/#port_out``
    references into those tiny documents makes QtSvg warn because their shared
    definitions are not copied as well.  Ports are rendered separately by the
    main semantic-port overlay, so dropping them here is correct and cheaper.
    """
    for child in list(element):
        if child.tag.split("}")[-1] == "use" and _href_target_id(child) in PORT_PRIMITIVE_IDS:
            element.remove(child)
            continue
        _strip_prototype_port_uses(child)


def _clone_with_ancestor_transforms(source_root, parent_map, target, destination_parent):
    """Clone target with the transform chain needed for exact placement.

    D119 also resolves SVG ``use`` instances to their referenced primitive so
    interaction masks/highlights can recolour each instance independently.
    """
    ancestors = []
    parent = parent_map.get(target)
    while parent is not None and parent is not source_root:
        ancestors.append(parent)
        parent = parent_map.get(parent)
    current = destination_parent
    for ancestor in reversed(ancestors):
        attrs = {}
        for key in ("transform", "clip-path", "mask", "display", "opacity"):
            if key in ancestor.attrib:
                attrs[key] = ancestor.attrib[key]
        current = ET.SubElement(current, "{{{}}}g".format(SVG_NS), attrs)

    if target.tag.split("}")[-1] == "use":
        attrs = {}
        for key in ("transform", "x", "y", "display", "opacity"):
            if key in target.attrib:
                attrs[key] = target.attrib[key]
        current = ET.SubElement(current, "{{{}}}g".format(SVG_NS), attrs)
        href = target.attrib.get(XLINK_HREF) or target.attrib.get("href") or ""
        referenced = _find_by_id(source_root, href[1:]) if href.startswith("#") else None
        if referenced is None:
            return None
        cloned = copy.deepcopy(referenced)
        _strip_prototype_port_uses(cloned)
        current.append(cloned)
        return cloned

    cloned = copy.deepcopy(target)
    current.append(cloned)
    return cloned


def _set_sensor_colour(element, colour: str, interaction: bool = False) -> None:
    style = _style_dict(element.attrib.get("style", ""))
    fill = style.get("fill", element.attrib.get("fill", "none"))
    open_curve = str(fill).lower() in ("none", "transparent", "")
    if open_curve:
        # Interaction masks get a little spline-shaped tolerance, never a box.
        width = "6.0" if interaction else "4.2"
        new_style = (
            "display:inline;fill:none;stroke:{c};stroke-width:{w};"
            "stroke-linecap:round;stroke-linejoin:round;stroke-opacity:1"
        ).format(c=colour, w=width)
    else:
        new_style = (
            "display:inline;fill:{c};fill-opacity:0.78;stroke:{c};"
            "stroke-width:2.6;stroke-linejoin:round;stroke-opacity:1"
        ).format(c=colour)
    element.attrib["style"] = new_style
    # Explicit attributes must not override the style.
    for key in ("fill", "stroke", "fill-opacity", "stroke-opacity", "stroke-width"):
        element.attrib.pop(key, None)


def _set_colour_recursive(element, colour: str, interaction: bool = False) -> None:
    tag = element.tag.split("}")[-1]
    if tag in ("path", "rect", "circle", "ellipse", "polygon", "polyline", "line"):
        _set_sensor_colour(element, colour, interaction=interaction)
        return
    for child in list(element):
        _set_colour_recursive(child, colour, interaction=interaction)




def semantic_instance_svg_bytes(source, element_id: str) -> Optional[bytes]:
    """Return one semantic instance in the *original document coordinate frame*.

    The enlarged QGraphics editor must keep active sensor/DoF/fusion artwork in
    exactly the same Cartesian frame as the immutable X-ray scaffold.  Rendering
    a ``<use>`` element directly through QtSvg and then re-applying its transform
    in QGraphics is provider-dependent and previously displaced the active layer.

    This helper resolves the instance to its referenced prototype while cloning
    the complete ancestor-transform chain into a tiny SVG that retains the source
    viewBox.  The resulting renderer can therefore be painted 1:1 in source SVG
    coordinates; user layout offsets remain ordinary QGraphics translations.
    """
    _, source_root = _parse_svg(source)
    if source_root is None:
        return None
    target = _find_by_id(source_root, str(element_id))
    if target is None:
        return None
    overlay = _new_svg_root(source_root)
    # Preserve reusable definitions (clips, masks, gradients) used by an
    # instance/prototype without retaining unrelated visible document content.
    for child in list(source_root):
        if child.tag.split("}")[-1] == "defs":
            overlay.append(copy.deepcopy(child))
    cloned = _clone_with_ancestor_transforms(
        source_root, _parent_map(source_root), target, overlay)
    if cloned is None:
        return None
    return ET.tostring(overlay, encoding="utf-8", xml_declaration=True)

def _overlay_svg_bytes(source_path: str, element_id: str, colour: str) -> Optional[bytes]:
    """Create an in-memory highlight using the exact source spline/path placement."""
    _, source_root = _parse_svg(source_path)
    if source_root is None:
        return None
    target = _find_by_id(source_root, element_id)
    if target is None:
        return None
    tag = target.tag.split("}")[-1]
    if tag not in ("path", "rect", "circle", "ellipse", "polygon", "polyline", "line", "use"):
        return None
    overlay = _new_svg_root(source_root)
    cloned = _clone_with_ancestor_transforms(source_root, _parent_map(source_root), target, overlay)
    if cloned is None:
        return None
    _set_colour_recursive(cloned, colour, interaction=False)
    return ET.tostring(overlay, encoding="utf-8", xml_declaration=True)




def _label_interaction_svg_bytes(source_path: str, element_labels: Dict[str, str]):
    """Return a colour-coded path mask SVG and RGB->label lookup.

    ``element_labels`` maps SVG element id -> user-facing anatomical label.  The
    same ancestor-transform preserving clone path used for sensor interaction is
    used here, so hit testing follows the *actual* SVG geometry instead of
    transformed bounding rectangles.  This fixes the historic bone/joint hover
    offset while keeping the supplied SVG files untouched.
    """
    _, source_root = _parse_svg(source_path)
    if source_root is None:
        return None, {}
    overlay = _new_svg_root(source_root)
    parents = _parent_map(source_root)
    colour_to_label: Dict[Tuple[int, int, int], str] = {}
    ordered_labels = sorted(
        element_labels.items(),
        key=lambda item: (0 if str(item[0]).startswith("joint_") else 1, str(item[0])),
    )
    # Paint fixed scaffold hit regions first and semantic DoF overlays last so
    # the populated virtual joint wins hover/selection where they overlap.
    for idx, (element_id, label) in enumerate(ordered_labels):
        target = _find_by_id(source_root, element_id)
        if target is None:
            continue
        # Use a disjoint deterministic palette from the sensor-mask palette.
        r = 30 + ((idx * 97 + 17) % 200)
        g = 30 + ((idx * 131 + 53) % 200)
        b = 30 + ((idx * 173 + 91) % 200)
        colour = "#{:02x}{:02x}{:02x}".format(r, g, b)
        cloned = _clone_with_ancestor_transforms(source_root, parents, target, overlay)
        if cloned is None:
            continue
        _set_colour_recursive(cloned, colour, interaction=True)
        colour_to_label[(r, g, b)] = str(label)
    return ET.tostring(overlay, encoding="utf-8", xml_declaration=True), colour_to_label

def _interaction_svg_bytes(source_path: str, sensor_ids: Dict[str, str]):
    """Return one colour-coded spline mask SVG and RGB->sensor lookup.

    A single rendered mask gives precise path-shaped mouse hit testing with no
    rectangular activation areas and avoids rendering 15 SVGs on every move.
    """
    _, source_root = _parse_svg(source_path)
    if source_root is None:
        return None, {}
    overlay = _new_svg_root(source_root)
    parents = _parent_map(source_root)
    colour_to_sensor: Dict[Tuple[int, int, int], str] = {}
    for idx, (sensor, element_id) in enumerate(sorted(sensor_ids.items())):
        target = _find_by_id(source_root, element_id)
        if target is None:
            continue
        # Deterministic well-separated opaque colours; not user-visible.
        r = 40 + ((idx * 71) % 190)
        g = 40 + ((idx * 113) % 190)
        b = 40 + ((idx * 157) % 190)
        colour = "#{:02x}{:02x}{:02x}".format(r, g, b)
        cloned = _clone_with_ancestor_transforms(source_root, parents, target, overlay)
        if cloned is None:
            continue
        _set_colour_recursive(cloned, colour, interaction=True)
        colour_to_sensor[(r, g, b)] = sensor
    return ET.tostring(overlay, encoding="utf-8", xml_declaration=True), colour_to_sensor


def scene_scaffold_svg_bytes(source_path: str, xray: bool = True) -> Optional[bytes]:
    """Return only the immutable anatomical scaffold for QGraphicsScene.

    Sensors, semantic DoF overlays, fusion nodes and reusable prototypes are
    removed.  The original viewBox and embedded X-ray are preserved so a
    QGraphicsView can fit the scene with the source aspect ratio intact.
    """
    try:
        tree = ET.parse(source_path)
        root = tree.getroot()
    except Exception:
        return None
    for group_id in ("virtual_dof_overlays", "sensors", "instance_primitives"):
        target = _find_by_id(root, group_id)
        if target is not None:
            parent = _parent_map(root).get(target)
            if parent is not None:
                parent.remove(target)
    xray_element = _find_by_id(root, "hand_xray")
    if xray_element is not None:
        _set_display(xray_element, bool(xray))
    return ET.tostring(root, encoding="utf-8", xml_declaration=True)


def scene_asset_svg_bytes(source_path: str) -> Optional[bytes]:
    """Return prototype definitions suitable for QGraphicsSvgItem assets.

    Prototype-local editor port glyphs are stripped because the graphics scene
    renders ports as native child items.  This keeps ports hidden unless the
    user explicitly enables them and avoids SVG link-resolution warnings.
    """
    try:
        tree = ET.parse(source_path)
        root = tree.getroot()
    except Exception:
        return None
    _move_prototypes_to_defs(root)
    for prototype_id in PROTOTYPE_IDS:
        prototype = _find_by_id(root, prototype_id)
        if prototype is not None:
            _strip_prototype_port_uses(prototype)
    return ET.tostring(root, encoding="utf-8", xml_declaration=True)
