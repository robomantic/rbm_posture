#include <gtest/gtest.h>
#include "sr_remappers/thumb_fusion.h"

TEST(ThumbFusion, NeutralPriorPreservesMeasuredAxes)
{
  const auto out = sr_remappers::fusion::ThumbFusion::compute_neutral_prior(37.5, 21.0);
  EXPECT_DOUBLE_EQ(37.5, out.cmc_flex);
  EXPECT_DOUBLE_EQ(21.0, out.cmc_abd);
  EXPECT_DOUBLE_EQ(0.0, out.cmc_rot);
}

TEST(ThumbFusion, OppositionPriorPreservesMeasuredAxes)
{
  sr_remappers::fusion::ThumbFusionParameters parameters;
  const auto out = sr_remappers::fusion::ThumbFusion::compute_opposition_coupling(
      20.6, 25.8, parameters);
  EXPECT_DOUBLE_EQ(20.6, out.cmc_flex);
  EXPECT_DOUBLE_EQ(25.8, out.cmc_abd);
}

TEST(ThumbFusion, OppositionPriorMatchesDefaultReferenceCombination)
{
  sr_remappers::fusion::ThumbFusionParameters parameters;
  const auto out = sr_remappers::fusion::ThumbFusion::compute_opposition_coupling(
      20.6, 25.8, parameters);
  EXPECT_NEAR(16.75, out.cmc_rot, 1e-12);
}

TEST(ThumbFusion, OppositionPriorClampsBothSigns)
{
  sr_remappers::fusion::ThumbFusionParameters parameters;
  parameters.rotation_limit_deg = 30.0;
  EXPECT_DOUBLE_EQ(30.0,
      sr_remappers::fusion::ThumbFusion::compute_opposition_coupling(100.0, 100.0, parameters).cmc_rot);
  EXPECT_DOUBLE_EQ(-30.0,
      sr_remappers::fusion::ThumbFusion::compute_opposition_coupling(-100.0, -100.0, parameters).cmc_rot);
}

TEST(ThumbFusion, NamedDispatcherSelectsOppositionPrior)
{
  sr_remappers::fusion::ThumbFusionParameters parameters;
  parameters.rotation_flex_gain = 0.4;
  parameters.rotation_abd_gain = 0.2;
  parameters.rotation_limit_deg = 90.0;
  const auto out = sr_remappers::fusion::ThumbFusion::compute(
      "opposition_coupling_v1", 10.0, 20.0, parameters);
  EXPECT_DOUBLE_EQ(10.0, out.cmc_flex);
  EXPECT_DOUBLE_EQ(20.0, out.cmc_abd);
  EXPECT_DOUBLE_EQ(8.0, out.cmc_rot);
}

TEST(ThumbFusion, NamedDispatcherKeepsNeutralCompatibility)
{
  const auto out = sr_remappers::fusion::ThumbFusion::compute(
      "neutral_rotation_v1", 18.0, 44.0);
  EXPECT_DOUBLE_EQ(18.0, out.cmc_flex);
  EXPECT_DOUBLE_EQ(44.0, out.cmc_abd);
  EXPECT_DOUBLE_EQ(0.0, out.cmc_rot);
}

int main(int argc, char **argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
