/*
 * Dependency-light tests for the explicit abduction fusion block.
 * SPDX-License-Identifier: GPL-2.0-only
 */

#include "sr_remappers/abduction_fusion.h"

#include <algorithm>
#include <cmath>
#include <vector>

#include <gtest/gtest.h>

namespace
{

struct ReferenceOutput
{
  double index;
  double middle;
  double ring;
  double little;
};

ReferenceOutput historical_reference(double middle_index_ab,
                                     double ring_middle_ab,
                                     double pinkie_ring_ab,
                                     double abduction_max,
                                     bool legacy_abduction)
{
  if (middle_index_ab < 0.0) middle_index_ab = 0.0;
  if (ring_middle_ab < 0.0) ring_middle_ab = 0.0;
  if (pinkie_ring_ab < 0.0) pinkie_ring_ab = 0.0;

  ReferenceOutput out = {0.0, 0.0, 0.0, 0.0};
  if (legacy_abduction)
  {
    const double ab_total = middle_index_ab + ring_middle_ab + pinkie_ring_ab;
    if (ab_total / 2.0 < middle_index_ab)
    {
      out.index = std::max(-abduction_max, std::min(abduction_max, -ab_total / 2.0));
      out.middle = std::max(-abduction_max, std::min(middle_index_ab - ab_total / 2.0, abduction_max));
      out.ring = std::max(-abduction_max, std::min(ring_middle_ab + out.middle, abduction_max));
      out.little = std::max(-abduction_max, std::min(pinkie_ring_ab + out.ring, abduction_max));
    }
    else if (ab_total / 2.0 < middle_index_ab + ring_middle_ab)
    {
      out.middle = std::max(-abduction_max, std::min(-(ab_total / 2.0 - middle_index_ab), abduction_max));
      out.index = std::max(-abduction_max, std::min(-middle_index_ab + out.middle, abduction_max));
      out.ring = std::max(-abduction_max, std::min(ring_middle_ab + out.middle, abduction_max));
      out.little = std::max(-abduction_max, std::min(pinkie_ring_ab + out.ring, abduction_max));
    }
    else
    {
      out.little = std::max(-abduction_max, std::min(ab_total / 2.0, abduction_max));
      out.ring = std::max(-abduction_max, std::min(-pinkie_ring_ab + out.little, abduction_max));
      out.middle = std::max(-abduction_max, std::min(-ring_middle_ab + out.ring, abduction_max));
      out.index = std::max(-abduction_max, std::min(-middle_index_ab + out.middle, abduction_max));
    }
    return out;
  }

  if (ring_middle_ab / 2.0 + middle_index_ab <= abduction_max &&
      ring_middle_ab / 2.0 + pinkie_ring_ab <= abduction_max)
  {
    out.index = -middle_index_ab - ring_middle_ab / 2.0;
    out.middle = -ring_middle_ab / 2.0;
    out.ring = ring_middle_ab / 2.0;
    out.little = pinkie_ring_ab + ring_middle_ab / 2.0;
  }
  else if (middle_index_ab > pinkie_ring_ab)
  {
    out.index = -abduction_max;
    out.little = std::min(abduction_max, (middle_index_ab - abduction_max) + ring_middle_ab + pinkie_ring_ab);
    out.ring = std::min(out.little, ((out.index + middle_index_ab + ring_middle_ab) + (out.little - pinkie_ring_ab)) / 2.0);
    out.middle = std::min(out.little, ((out.index + middle_index_ab) + (out.little - pinkie_ring_ab - ring_middle_ab)) / 2.0);
  }
  else
  {
    out.little = abduction_max;
    out.index = std::max(-abduction_max, -(pinkie_ring_ab - abduction_max) - ring_middle_ab - middle_index_ab);
    out.middle = std::max(out.index, ((out.little - pinkie_ring_ab - ring_middle_ab) + (out.index + middle_index_ab)) / 2.0);
    out.ring = std::max(out.index, ((out.little - pinkie_ring_ab) + (out.index + middle_index_ab + ring_middle_ab)) / 2.0);
  }
  return out;
}

void expect_historical_case(double a, double b, double c, double limit, bool legacy)
{
  const ReferenceOutput ref = historical_reference(a, b, c, limit, legacy);
  const sr_remappers::fusion::AbductionFusionOutput got =
      sr_remappers::fusion::AbductionFusion::compute_historical(a, b, c, limit, legacy);
  EXPECT_NEAR(ref.index, got.index_mcp_abd, 1e-12);
  EXPECT_NEAR(ref.middle, got.middle_mcp_abd, 1e-12);
  EXPECT_NEAR(ref.ring, got.ring_mcp_abd, 1e-12);
  EXPECT_NEAR(ref.little, got.little_mcp_abd, 1e-12);
}

}  // namespace

TEST(AbductionFusion, DescriptorsAreStable)
{
  EXPECT_STREQ("relative_abduction_v1", sr_remappers::fusion::AbductionFusion::historical_type_name());
  EXPECT_STREQ("elastic_chain_v1", sr_remappers::fusion::AbductionFusion::elastic_chain_type_name());
  EXPECT_TRUE(sr_remappers::fusion::AbductionFusion::is_supported_model("relative_abduction_v1"));
  EXPECT_TRUE(sr_remappers::fusion::AbductionFusion::is_supported_model("elastic_chain_v1"));
  EXPECT_FALSE(sr_remappers::fusion::AbductionFusion::is_supported_model("unknown"));
}

TEST(AbductionFusion, HistoricalReferenceStillMatches3072Cases)
{
  const std::vector<double> values = {-5.0, 0.0, 2.5, 10.0, 20.0, 25.0, 35.0, 60.0};
  const std::vector<double> limits = {15.0, 25.0, 40.0};
  for (std::size_t li = 0; li < limits.size(); ++li)
    for (int legacy = 0; legacy <= 1; ++legacy)
      for (std::size_t i = 0; i < values.size(); ++i)
        for (std::size_t j = 0; j < values.size(); ++j)
          for (std::size_t k = 0; k < values.size(); ++k)
            expect_historical_case(values[i], values[j], values[k], limits[li], legacy != 0);
}

TEST(AbductionFusion, ElasticChainCentresSymmetricSpread)
{
  const auto out = sr_remappers::fusion::AbductionFusion::compute_elastic_chain(10.0, 10.0, 10.0, 40.0);
  EXPECT_NEAR(-15.0, out.index_mcp_abd, 1e-12);
  EXPECT_NEAR(-5.0, out.middle_mcp_abd, 1e-12);
  EXPECT_NEAR(5.0, out.ring_mcp_abd, 1e-12);
  EXPECT_NEAR(15.0, out.little_mcp_abd, 1e-12);
}

TEST(AbductionFusion, ElasticChainPreservesMeasuredAdjacentDifferences)
{
  const auto out = sr_remappers::fusion::AbductionFusion::compute_elastic_chain(20.0, 5.0, 2.0, 40.0);
  EXPECT_NEAR(20.0, out.middle_mcp_abd - out.index_mcp_abd, 1e-12);
  EXPECT_NEAR(5.0, out.ring_mcp_abd - out.middle_mcp_abd, 1e-12);
  EXPECT_NEAR(2.0, out.little_mcp_abd - out.ring_mcp_abd, 1e-12);
}

TEST(AbductionFusion, ElasticChainCompressesOnlyWhenWindowIsExceeded)
{
  const auto out = sr_remappers::fusion::AbductionFusion::compute_elastic_chain(50.0, 30.0, 20.0, 40.0);
  const double scale = 80.0 / 100.0;
  EXPECT_NEAR(50.0 * scale, out.middle_mcp_abd - out.index_mcp_abd, 1e-12);
  EXPECT_NEAR(30.0 * scale, out.ring_mcp_abd - out.middle_mcp_abd, 1e-12);
  EXPECT_NEAR(20.0 * scale, out.little_mcp_abd - out.ring_mcp_abd, 1e-12);
  EXPECT_GE(out.index_mcp_abd, -40.0);
  EXPECT_LE(out.little_mcp_abd, 40.0);
}

TEST(AbductionFusion, NegativeSensorArtefactsRemainZeroSeparation)
{
  const auto out = sr_remappers::fusion::AbductionFusion::compute_elastic_chain(-5.0, 10.0, -1.0, 40.0);
  EXPECT_NEAR(0.0, out.middle_mcp_abd - out.index_mcp_abd, 1e-12);
  EXPECT_NEAR(10.0, out.ring_mcp_abd - out.middle_mcp_abd, 1e-12);
  EXPECT_NEAR(0.0, out.little_mcp_abd - out.ring_mcp_abd, 1e-12);
}

TEST(AbductionFusion, NamedDispatcherSelectsElasticChain)
{
  const auto direct = sr_remappers::fusion::AbductionFusion::compute_elastic_chain(12.0, 8.0, 4.0, 40.0);
  const auto dispatched = sr_remappers::fusion::AbductionFusion::compute("elastic_chain_v1", 12.0, 8.0, 4.0, 40.0, false);
  EXPECT_NEAR(direct.index_mcp_abd, dispatched.index_mcp_abd, 1e-12);
  EXPECT_NEAR(direct.middle_mcp_abd, dispatched.middle_mcp_abd, 1e-12);
  EXPECT_NEAR(direct.ring_mcp_abd, dispatched.ring_mcp_abd, 1e-12);
  EXPECT_NEAR(direct.little_mcp_abd, dispatched.little_mcp_abd, 1e-12);
}

int main(int argc, char **argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
