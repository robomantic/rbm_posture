#!/usr/bin/env python3
# -*- coding: utf-8 -*-
# Copyright 2026 Gereon Buescher
# Copyright 2026 Robomantic
# SPDX-License-Identifier: GPL-2.0-only

"""Shared presentation theme for RBM posture calibration/mapping views.

The theme is UI-only state.  It must never affect calibration or mapping
mathematics.  A packaged YAML provides defaults; an optional user override at
``~/.ros/rbm_posture/posture_ui_theme.yaml`` may change presentation values.
"""
from __future__ import annotations

import copy
import os

try:
    import yaml
except Exception:  # pragma: no cover - defaults remain usable without PyYAML
    yaml = None

THEME_SCHEMA_VERSION = 1
THEME_MODULE_VERSION = "D143B1a"

_DEFAULTS = {
    "schema_version": THEME_SCHEMA_VERSION,
    "sensor": {
        "available_colour": "#f2b35d",
        "hover_colour": "#78c7e8",
        "active_colour": "#287fb8",
        "selection_width": 2.2,
        "hover_width": 1.7,
        "hit_margin": 2.0,
    },
    "table": {
        "row_base_colour": "#ffffff",
        "row_alt_colour": "#f4f4f4",
        "row_hover_colour": "#d8edf8",
        "row_active_colour": "#b2d7ee",
    },
    "port": {
        "scale": 1.0,
        "hit_radius": 5.0,
        "hover_width": 1.2,
        "tangent_length": 10.0,
        "input_rotation_deg": 90.0,
        "output_rotation_deg": -90.0,
    },
    "noodle": {
        "normal_colour": "#235f69af",
        "topology_colour": "#00a5afeb",
        "active_colour": "#00b4beff",
        "draft_colour": "#00969bbe",
        "normal_width": 1.35,
        "topology_width": 2.2,
        "active_width": 3.2,
        "draft_width": 1.6,
        "hit_width": 8.0,
        "weight_label_background": "#f2f2f2b8",
        "weight_label_text_colour": "#111111ff",
    },
    "glyph": {
        "port_scale": 1.0,
        "fusion_scale": 1.0,
        "unplaced_sensor_scale": 1.0,
    },
    "diagnostic": {
        "invalid_colour": "#e53935ff",
        "incomplete_colour": "#f0a000ff",
        "model_unbound_colour": "#6e86a6ff",
        "open_colour": "#72b85cff",
        "status_text_colour": "#111111ff",
        "port_width": 2.2,
        "noodle_width": 2.6,
        "flash_ms": 850,
        "details_background": "#f4f4f4ff",
    },
}


def packaged_theme_path():
    return os.path.join(os.path.dirname(__file__), "resources", "posture_ui_theme.yaml")


def user_theme_path():
    return os.path.expanduser("~/.ros/rbm_posture/posture_ui_theme.yaml")


def _deep_update(base, update):
    for key, value in (update or {}).items():
        if isinstance(value, dict) and isinstance(base.get(key), dict):
            _deep_update(base[key], value)
        else:
            base[key] = value
    return base


def _read_yaml(path):
    if yaml is None or not path or not os.path.isfile(path):
        return {}
    try:
        with open(path, "r", encoding="utf-8") as handle:
            data = yaml.safe_load(handle) or {}
        return data if isinstance(data, dict) else {}
    except Exception:
        return {}


def load_ui_theme(path=None):
    """Return merged theme and the path of the highest-priority source used."""
    theme = copy.deepcopy(_DEFAULTS)
    source = "built-in defaults"
    packaged = packaged_theme_path()
    packaged_data = _read_yaml(packaged)
    if packaged_data and int(packaged_data.get("schema_version", -1)) == THEME_SCHEMA_VERSION:
        _deep_update(theme, packaged_data)
        source = packaged
    override = os.path.abspath(os.path.expanduser(str(path))) if path else user_theme_path()
    override_data = _read_yaml(override)
    if override_data and int(override_data.get("schema_version", -1)) == THEME_SCHEMA_VERSION:
        _deep_update(theme, override_data)
        source = override
    return theme, source


def theme_value(theme, section, key, default=None):
    try:
        return theme.get(section, {}).get(key, default)
    except Exception:
        return default
