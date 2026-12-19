/*
 * Copyright 2026 Gereon Buescher
 * Copyright 2026 Robomantic
 * SPDX-License-Identifier: GPL-2.0-only
 */
#ifndef SR_REMAPPERS_THUMB_FUSION_H_
#define SR_REMAPPERS_THUMB_FUSION_H_

#include <string>

namespace sr_remappers
{
namespace fusion
{

struct ThumbFusionOutput
{
  double cmc_flex;
  double cmc_abd;
  double cmc_rot;
};

struct ThumbFusionParameters
{
  ThumbFusionParameters()
    : rotation_flex_gain(0.50),
      rotation_abd_gain(0.25),
      rotation_limit_deg(35.0)
  {}

  double rotation_flex_gain;
  double rotation_abd_gain;
  double rotation_limit_deg;
};

/**
 * Explicit ZHN thumb-base 2->3 fusion block.
 *
 * ZHN measures two calibrated quantities around a three-DoF CMC/TM region.
 * The measured flexion and abduction quantities are always passed through
 * unchanged.  The third semantic axial-rotation quantity is supplied by a
 * named prior/coupling model.
 *
 * neutral_rotation_v1:
 *   compatibility prior, cmc_rot = 0.
 *
 * opposition_coupling_v1:
 *   bounded linear opposition prior
 *     cmc_rot = k_f * cmc_flex + k_a * cmc_abd
 *   with symmetric saturation at +/- rotation_limit_deg.
 *
 * The default coefficients are deliberately exposed as runtime parameters;
 * they are an initial biomechanical prior, not wearer-specific ground truth.
 */
class ThumbFusion
{
public:
  static const char* disabled_type_name();
  static const char* neutral_prior_type_name();
  static const char* opposition_type_name();
  static bool is_supported_model(const std::string& model);

  static ThumbFusionOutput compute_neutral_prior(double thumb_rotate,
                                                  double thumb_abduction);

  static ThumbFusionOutput compute_opposition_coupling(
      double thumb_rotate,
      double thumb_abduction,
      const ThumbFusionParameters& parameters = ThumbFusionParameters());

  static ThumbFusionOutput compute(
      const std::string& model,
      double thumb_rotate,
      double thumb_abduction,
      const ThumbFusionParameters& parameters = ThumbFusionParameters());
};

}  // namespace fusion
}  // namespace sr_remappers

#endif  // SR_REMAPPERS_THUMB_FUSION_H_
