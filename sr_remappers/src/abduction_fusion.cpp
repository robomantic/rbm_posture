/*
 * Copyright 2026 Gereon Buescher
 * Copyright 2026 Robomantic
 *
 * This program is free software: you can redistribute it and/or modify it
 * under the terms of the GNU General Public License as published by the Free
 * Software Foundation version 2 of the License.
 *
 * SPDX-License-Identifier: GPL-2.0-only
 */

#include "sr_remappers/abduction_fusion.h"

#include <algorithm>
#include <cmath>

namespace sr_remappers
{
namespace fusion
{
namespace
{

double clamp_value(double value, double low, double high)
{
  return std::max(low, std::min(value, high));
}

}  // namespace

const char* AbductionFusion::historical_type_name()
{
  return "relative_abduction_v1";
}

const char* AbductionFusion::elastic_chain_type_name()
{
  return "elastic_chain_v1";
}

bool AbductionFusion::is_supported_model(const std::string& model)
{
  return model == historical_type_name() || model == elastic_chain_type_name();
}

AbductionFusionOutput AbductionFusion::compute_historical(double middle_index_ab,
                                                          double ring_middle_ab,
                                                          double pinkie_ring_ab,
                                                          double abduction_max,
                                                          bool legacy_abduction)
{
  middle_index_ab = std::max(0.0, middle_index_ab);
  ring_middle_ab = std::max(0.0, ring_middle_ab);
  pinkie_ring_ab = std::max(0.0, pinkie_ring_ab);

  const double limit = std::max(0.0, abduction_max);
  AbductionFusionOutput out = {0.0, 0.0, 0.0, 0.0};

  if (legacy_abduction)
  {
    const double ab_total = middle_index_ab + ring_middle_ab + pinkie_ring_ab;

    if (ab_total / 2.0 < middle_index_ab)
    {
      out.index_mcp_abd = clamp_value(-ab_total / 2.0, -limit, limit);
      out.middle_mcp_abd = clamp_value(middle_index_ab - ab_total / 2.0, -limit, limit);
      out.ring_mcp_abd = clamp_value(ring_middle_ab + out.middle_mcp_abd, -limit, limit);
      out.little_mcp_abd = clamp_value(pinkie_ring_ab + out.ring_mcp_abd, -limit, limit);
    }
    else if (ab_total / 2.0 < middle_index_ab + ring_middle_ab)
    {
      out.middle_mcp_abd = clamp_value(-(ab_total / 2.0 - middle_index_ab), -limit, limit);
      out.index_mcp_abd = clamp_value(-middle_index_ab + out.middle_mcp_abd, -limit, limit);
      out.ring_mcp_abd = clamp_value(ring_middle_ab + out.middle_mcp_abd, -limit, limit);
      out.little_mcp_abd = clamp_value(pinkie_ring_ab + out.ring_mcp_abd, -limit, limit);
    }
    else
    {
      out.little_mcp_abd = clamp_value(ab_total / 2.0, -limit, limit);
      out.ring_mcp_abd = clamp_value(-pinkie_ring_ab + out.little_mcp_abd, -limit, limit);
      out.middle_mcp_abd = clamp_value(-ring_middle_ab + out.ring_mcp_abd, -limit, limit);
      out.index_mcp_abd = clamp_value(-middle_index_ab + out.middle_mcp_abd, -limit, limit);
    }
    return out;
  }

  if (ring_middle_ab / 2.0 + middle_index_ab <= limit &&
      ring_middle_ab / 2.0 + pinkie_ring_ab <= limit)
  {
    out.index_mcp_abd = -middle_index_ab - ring_middle_ab / 2.0;
    out.middle_mcp_abd = -ring_middle_ab / 2.0;
    out.ring_mcp_abd = ring_middle_ab / 2.0;
    out.little_mcp_abd = pinkie_ring_ab + ring_middle_ab / 2.0;
  }
  else if (middle_index_ab > pinkie_ring_ab)
  {
    out.index_mcp_abd = -limit;
    out.little_mcp_abd = std::min(limit, (middle_index_ab - limit) + ring_middle_ab + pinkie_ring_ab);
    out.ring_mcp_abd = std::min(
        out.little_mcp_abd,
        ((out.index_mcp_abd + middle_index_ab + ring_middle_ab) +
         (out.little_mcp_abd - pinkie_ring_ab)) / 2.0);
    out.middle_mcp_abd = std::min(
        out.little_mcp_abd,
        ((out.index_mcp_abd + middle_index_ab) +
         (out.little_mcp_abd - pinkie_ring_ab - ring_middle_ab)) / 2.0);
  }
  else
  {
    out.little_mcp_abd = limit;
    out.index_mcp_abd = std::max(-limit, -(pinkie_ring_ab - limit) - ring_middle_ab - middle_index_ab);
    out.middle_mcp_abd = std::max(
        out.index_mcp_abd,
        ((out.little_mcp_abd - pinkie_ring_ab - ring_middle_ab) +
         (out.index_mcp_abd + middle_index_ab)) / 2.0);
    out.ring_mcp_abd = std::max(
        out.index_mcp_abd,
        ((out.little_mcp_abd - pinkie_ring_ab) +
         (out.index_mcp_abd + middle_index_ab + ring_middle_ab)) / 2.0);
  }

  return out;
}

AbductionFusionOutput AbductionFusion::compute_elastic_chain(double middle_index_ab,
                                                             double ring_middle_ab,
                                                             double pinkie_ring_ab,
                                                             double abduction_max)
{
  const double d0 = std::max(0.0, middle_index_ab);
  const double d1 = std::max(0.0, ring_middle_ab);
  const double d2 = std::max(0.0, pinkie_ring_ab);
  const double limit = std::max(0.0, abduction_max);

  if (limit <= 0.0)
  {
    return {0.0, 0.0, 0.0, 0.0};
  }

  const double span = d0 + d1 + d2;
  const double scale = (span > 2.0 * limit && span > 0.0) ? (2.0 * limit / span) : 1.0;

  const double p0 = 0.0;
  const double p1 = scale * d0;
  const double p2 = scale * (d0 + d1);
  const double p3 = scale * span;

  // Equal restoring springs to the neutral hand select the chain translation.
  const double neutral_offset = -(p0 + p1 + p2 + p3) / 4.0;
  const double min_offset = -limit;
  const double max_offset = limit - p3;
  const double offset = clamp_value(neutral_offset, min_offset, max_offset);

  return {
      clamp_value(offset + p0, -limit, limit),
      clamp_value(offset + p1, -limit, limit),
      clamp_value(offset + p2, -limit, limit),
      clamp_value(offset + p3, -limit, limit)};
}

AbductionFusionOutput AbductionFusion::compute(const std::string& model,
                                               double middle_index_ab,
                                               double ring_middle_ab,
                                               double pinkie_ring_ab,
                                               double abduction_max,
                                               bool legacy_abduction)
{
  if (model == elastic_chain_type_name())
  {
    return compute_elastic_chain(middle_index_ab, ring_middle_ab, pinkie_ring_ab, abduction_max);
  }
  return compute_historical(middle_index_ab, ring_middle_ab, pinkie_ring_ab, abduction_max, legacy_abduction);
}

}  // namespace fusion
}  // namespace sr_remappers
