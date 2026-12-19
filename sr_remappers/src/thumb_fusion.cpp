/*
 * Copyright 2026 Gereon Buescher
 * Copyright 2026 Robomantic
 * SPDX-License-Identifier: GPL-2.0-only
 */
#include "sr_remappers/thumb_fusion.h"

#include <algorithm>
#include <cmath>

namespace sr_remappers
{
namespace fusion
{
namespace
{

double symmetricClamp(double value, double limit)
{
  const double finite_limit = std::fabs(limit);
  if (finite_limit <= 0.0)
    return 0.0;
  return std::max(-finite_limit, std::min(finite_limit, value));
}

}  // namespace

const char* ThumbFusion::disabled_type_name()
{
  return "disabled";
}

const char* ThumbFusion::neutral_prior_type_name()
{
  return "neutral_rotation_v1";
}

const char* ThumbFusion::opposition_type_name()
{
  return "opposition_coupling_v1";
}

bool ThumbFusion::is_supported_model(const std::string& model)
{
  return model == disabled_type_name() ||
         model == neutral_prior_type_name() ||
         model == opposition_type_name();
}

ThumbFusionOutput ThumbFusion::compute_neutral_prior(double thumb_rotate,
                                                     double thumb_abduction)
{
  return {thumb_rotate, thumb_abduction, 0.0};
}

ThumbFusionOutput ThumbFusion::compute_opposition_coupling(
    double thumb_rotate,
    double thumb_abduction,
    const ThumbFusionParameters& parameters)
{
  const double unconstrained_rotation =
      parameters.rotation_flex_gain * thumb_rotate +
      parameters.rotation_abd_gain * thumb_abduction;
  const double rotation = symmetricClamp(
      unconstrained_rotation, parameters.rotation_limit_deg);
  return {thumb_rotate, thumb_abduction, rotation};
}

ThumbFusionOutput ThumbFusion::compute(
    const std::string& model,
    double thumb_rotate,
    double thumb_abduction,
    const ThumbFusionParameters& parameters)
{
  if (model == opposition_type_name())
    return compute_opposition_coupling(thumb_rotate, thumb_abduction, parameters);
  if (model == neutral_prior_type_name())
    return compute_neutral_prior(thumb_rotate, thumb_abduction);
  return {thumb_rotate, thumb_abduction, 0.0};
}

}  // namespace fusion
}  // namespace sr_remappers
