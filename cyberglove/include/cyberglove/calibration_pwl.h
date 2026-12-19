/*
 * Copyright 2026 Robomantic / Gereon Buescher.
 * SPDX-License-Identifier: GPL-2.0-only
 *
 * Pure calibration mathematics. Input values and node positions are normalised to [0, 1].
 */
#ifndef CYBERGLOVE_CALIBRATION_PWL_H_
#define CYBERGLOVE_CALIBRATION_PWL_H_

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <vector>

namespace cyberglove_calibration
{
struct Point
{
  float raw_value;
  float calibrated_value;
};

inline void validate(const std::vector<Point>& nodes)
{
  if (nodes.size() < 2)
    throw std::invalid_argument("Calibration needs at least two nodes");
  for (size_t i = 0; i < nodes.size(); ++i)
  {
    if (!std::isfinite(nodes[i].raw_value) || !std::isfinite(nodes[i].calibrated_value) ||
        nodes[i].raw_value < 0.0f || nodes[i].raw_value > 1.0f)
      throw std::invalid_argument("Non-finite or out-of-range normalised calibration node");
  }
  const bool ascending = nodes[1].raw_value > nodes[0].raw_value;
  if (nodes[1].raw_value == nodes[0].raw_value)
    throw std::invalid_argument("Duplicate raw calibration coordinates");
  for (size_t i = 2; i < nodes.size(); ++i)
  {
    const float delta = nodes[i].raw_value - nodes[i - 1].raw_value;
    if (delta == 0.0f || (delta > 0.0f) != ascending)
      throw std::invalid_argument("Raw calibration nodes must be strictly monotonic");
  }
}

// For 2-node legacy files, preserve extrapolation within normalised input rails.
// For N>=3 nodes, terminal nodes bound the PWL output.
// No special soft-stop algorithm is needed: extra terminal nodes shape it.
inline float evaluate(const std::vector<Point>& nodes, float raw)
{
  validate(nodes);
  if (!std::isfinite(raw))
    throw std::invalid_argument("Non-finite normalised input");
  raw = std::max(0.0f, std::min(1.0f, raw));
  const bool ascending = nodes[1].raw_value > nodes[0].raw_value;
  const auto before = [ascending](float a, float b) { return ascending ? a < b : a > b; };
  if (nodes.size() > 2)
  {
    if (before(raw, nodes.front().raw_value))
      return nodes.front().calibrated_value;
    if (before(nodes.back().raw_value, raw))
      return nodes.back().calibrated_value;
  }
  size_t segment = nodes.size() - 2;
  for (size_t i = 0; i + 1 < nodes.size(); ++i)
  {
    if (!before(nodes[i + 1].raw_value, raw))
    {
      segment = i;
      break;
    }
  }
  const Point& a = nodes[segment];
  const Point& b = nodes[segment + 1];
  return a.calibrated_value + (raw - a.raw_value) *
             ((b.calibrated_value - a.calibrated_value) / (b.raw_value - a.raw_value));
}
}  // namespace cyberglove_calibration
#endif  // CYBERGLOVE_CALIBRATION_PWL_H_
