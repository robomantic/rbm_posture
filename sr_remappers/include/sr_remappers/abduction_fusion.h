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

#ifndef SR_REMAPPERS_ABDUCTION_FUSION_H_
#define SR_REMAPPERS_ABDUCTION_FUSION_H_

#include <string>

namespace sr_remappers
{
namespace fusion
{

struct AbductionFusionOutput
{
  double index_mcp_abd;
  double middle_mcp_abd;
  double ring_mcp_abd;
  double little_mcp_abd;
};

/** First-class fusion block for the three inter-finger abduction sensors. */
class AbductionFusion
{
public:
  static const char* historical_type_name();
  static const char* elastic_chain_type_name();
  static bool is_supported_model(const std::string& model);

  /** Historical pre-D117 mapping, preserved as regression reference. */
  static AbductionFusionOutput compute_historical(double middle_index_ab,
                                                   double ring_middle_ab,
                                                   double pinkie_ring_ab,
                                                   double abduction_max,
                                                   bool legacy_abduction);

  /**
   * D119 elastic-chain reconstruction.
   *
   * The calibrated ABD sensors specify the three adjacent finger separations.
   * Four equal neutral-restoring springs select the otherwise undetermined
   * global offset of the MCP-abduction chain.  If the total measured spread
   * exceeds the available symmetric joint window, all three separations are
   * compressed by one common scale factor before centring.  This preserves
   * their relative distribution and keeps every output inside +/- limit.
   */
  static AbductionFusionOutput compute_elastic_chain(double middle_index_ab,
                                                      double ring_middle_ab,
                                                      double pinkie_ring_ab,
                                                      double abduction_max);

  /** Dispatch by model name; unsupported names fall back to historical. */
  static AbductionFusionOutput compute(const std::string& model,
                                       double middle_index_ab,
                                       double ring_middle_ab,
                                       double pinkie_ring_ab,
                                       double abduction_max,
                                       bool legacy_abduction);
};

}  // namespace fusion
}  // namespace sr_remappers

#endif  // SR_REMAPPERS_ABDUCTION_FUSION_H_
