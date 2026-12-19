#include <gtest/gtest.h>

#include <limits>
#include <string>

#include "sr_remappers/abduction_fusion.h"
#include "sr_remappers/static_fusion_kernel.h"
#include "sr_remappers/thumb_fusion.h"

TEST(StaticFusionKernel, RegistryExposesOnlyAuditedStaticTypes)
{
  using namespace sr_remappers::fusion;
  StaticFusionDescriptor d;
  std::string error;

  ASSERT_TRUE(resolveStaticFusion("relative_abduction_v1", &d, &error)) << error;
  EXPECT_EQ(3u, d.input_count);
  EXPECT_EQ(4u, d.output_count);

  ASSERT_TRUE(resolveStaticFusion("elastic_chain_v1", &d, &error)) << error;
  EXPECT_EQ(3u, d.input_count);
  EXPECT_EQ(4u, d.output_count);

  ASSERT_TRUE(resolveStaticFusion("neutral_rotation_v1", &d, &error)) << error;
  EXPECT_EQ(2u, d.input_count);
  EXPECT_EQ(3u, d.output_count);

  ASSERT_TRUE(resolveStaticFusion("opposition_coupling_v1", &d, &error)) << error;
  EXPECT_EQ(2u, d.input_count);
  EXPECT_EQ(3u, d.output_count);
}

TEST(StaticFusionKernel, RegistryPublishesSemanticPortsForEditorAndRuntime)
{
  using namespace sr_remappers::fusion;
  StaticFusionDescriptor d;
  std::string error;
  ASSERT_TRUE(resolveStaticFusion("elastic_chain_v1", &d, &error)) << error;
  ASSERT_EQ(3u, d.input_ports.size());
  ASSERT_EQ(4u, d.output_ports.size());
  EXPECT_EQ("index_middle_abd", d.input_ports[0].name);
  EXPECT_EQ("middle_ring_abd", d.input_ports[1].name);
  EXPECT_EQ("ring_little_abd", d.input_ports[2].name);
  EXPECT_EQ("index_mcp_abd", d.output_ports[0].name);
  EXPECT_EQ("little_mcp_abd", d.output_ports[3].name);
  EXPECT_EQ("deg", d.input_ports[0].unit);
  EXPECT_FALSE(d.input_ports[0].display_label.empty());

  ASSERT_TRUE(resolveStaticFusion("opposition_coupling_v1", &d, &error)) << error;
  ASSERT_EQ(2u, d.input_ports.size());
  ASSERT_EQ(3u, d.output_ports.size());
  EXPECT_EQ("rotation", d.input_ports[0].name);
  EXPECT_EQ("abduction", d.input_ports[1].name);
  EXPECT_EQ("cmc_flex", d.output_ports[0].name);
  EXPECT_EQ("cmc_abd", d.output_ports[1].name);
  EXPECT_EQ("cmc_rot", d.output_ports[2].name);
}

TEST(StaticFusionKernel, SemanticPortLookupIsExplicitAndRejectsUnknownNames)
{
  using namespace sr_remappers::fusion;
  StaticFusionDescriptor d;
  std::string error;
  ASSERT_TRUE(resolveStaticFusion("opposition_coupling_v1", &d, &error)) << error;
  std::size_t index = 99u;
  ASSERT_TRUE(staticFusionInputPortIndex(d, "abduction", &index, &error)) << error;
  EXPECT_EQ(1u, index);
  ASSERT_TRUE(staticFusionOutputPortIndex(d, "cmc_rot", &index, &error)) << error;
  EXPECT_EQ(2u, index);
  EXPECT_FALSE(staticFusionInputPortIndex(d, "input1", &index, &error));
  EXPECT_NE(std::string::npos, error.find("unknown static fusion input port"));
}

TEST(StaticFusionKernel, ArbitraryScriptTypeIsRejected)
{
  sr_remappers::fusion::StaticFusionDescriptor d;
  std::string error;
  EXPECT_FALSE(sr_remappers::fusion::resolveStaticFusion("python_script_v1", &d, &error));
  EXPECT_NE(std::string::npos, error.find("unsupported"));
}

TEST(StaticFusionKernel, ElasticChainMatchesEstablishedImplementation)
{
  using namespace sr_remappers::fusion;
  StaticFusionDescriptor d;
  StaticFusionParameters p;
  p.limit_deg = 40.0;
  std::string error;
  ASSERT_TRUE(resolveStaticFusion("elastic_chain_v1", &d, &error)) << error;

  const double input[3] = {12.0, 7.0, 4.0};
  double output[STATIC_FUSION_MAX_ARITY] = {0.0};
  ASSERT_TRUE(evaluateStaticFusion(d, input, 3u, p, output, STATIC_FUSION_MAX_ARITY, &error)) << error;

  const AbductionFusionOutput expected = AbductionFusion::compute(
      "elastic_chain_v1", input[0], input[1], input[2], p.limit_deg, p.legacy_mode);
  EXPECT_DOUBLE_EQ(expected.index_mcp_abd, output[0]);
  EXPECT_DOUBLE_EQ(expected.middle_mcp_abd, output[1]);
  EXPECT_DOUBLE_EQ(expected.ring_mcp_abd, output[2]);
  EXPECT_DOUBLE_EQ(expected.little_mcp_abd, output[3]);
}

TEST(StaticFusionKernel, HistoricalAbductionMatchesEstablishedImplementation)
{
  using namespace sr_remappers::fusion;
  StaticFusionDescriptor d;
  StaticFusionParameters p;
  p.limit_deg = 40.0;
  p.legacy_mode = true;
  std::string error;
  ASSERT_TRUE(resolveStaticFusion("relative_abduction_v1", &d, &error)) << error;

  const double input[3] = {8.0, 6.0, 3.0};
  double output[STATIC_FUSION_MAX_ARITY] = {0.0};
  ASSERT_TRUE(evaluateStaticFusion(d, input, 3u, p, output, STATIC_FUSION_MAX_ARITY, &error)) << error;

  const AbductionFusionOutput expected = AbductionFusion::compute(
      "relative_abduction_v1", input[0], input[1], input[2], p.limit_deg, p.legacy_mode);
  EXPECT_DOUBLE_EQ(expected.index_mcp_abd, output[0]);
  EXPECT_DOUBLE_EQ(expected.middle_mcp_abd, output[1]);
  EXPECT_DOUBLE_EQ(expected.ring_mcp_abd, output[2]);
  EXPECT_DOUBLE_EQ(expected.little_mcp_abd, output[3]);
}

TEST(StaticFusionKernel, ThumbOppositionMatchesEstablishedImplementation)
{
  using namespace sr_remappers::fusion;
  StaticFusionDescriptor d;
  StaticFusionParameters p;
  p.rotation_flex_gain = 0.5;
  p.rotation_abd_gain = 0.25;
  p.rotation_limit_deg = 35.0;
  std::string error;
  ASSERT_TRUE(resolveStaticFusion("opposition_coupling_v1", &d, &error)) << error;

  const double input[2] = {30.0, 12.0};
  double output[STATIC_FUSION_MAX_ARITY] = {0.0};
  ASSERT_TRUE(evaluateStaticFusion(d, input, 2u, p, output, STATIC_FUSION_MAX_ARITY, &error)) << error;

  ThumbFusionParameters old;
  old.rotation_flex_gain = p.rotation_flex_gain;
  old.rotation_abd_gain = p.rotation_abd_gain;
  old.rotation_limit_deg = p.rotation_limit_deg;
  const ThumbFusionOutput expected = ThumbFusion::compute(
      "opposition_coupling_v1", input[0], input[1], old);
  EXPECT_DOUBLE_EQ(expected.cmc_flex, output[0]);
  EXPECT_DOUBLE_EQ(expected.cmc_abd, output[1]);
  EXPECT_DOUBLE_EQ(expected.cmc_rot, output[2]);
}

TEST(StaticFusionKernel, NeutralThumbIsPureStaticPassThrough)
{
  using namespace sr_remappers::fusion;
  StaticFusionDescriptor d;
  StaticFusionParameters p;
  std::string error;
  ASSERT_TRUE(resolveStaticFusion("neutral_rotation_v1", &d, &error)) << error;

  const double input[2] = {-11.0, 24.0};
  double output[STATIC_FUSION_MAX_ARITY] = {0.0};
  ASSERT_TRUE(evaluateStaticFusion(d, input, 2u, p, output, STATIC_FUSION_MAX_ARITY, &error)) << error;
  EXPECT_DOUBLE_EQ(input[0], output[0]);
  EXPECT_DOUBLE_EQ(input[1], output[1]);
  EXPECT_DOUBLE_EQ(0.0, output[2]);
}

TEST(StaticFusionKernel, InvalidParametersAreRejectedBeforeEvaluation)
{
  using namespace sr_remappers::fusion;
  StaticFusionDescriptor d;
  StaticFusionParameters p;
  std::string error;
  ASSERT_TRUE(resolveStaticFusion("elastic_chain_v1", &d, &error)) << error;
  p.limit_deg = -1.0;
  EXPECT_FALSE(validateStaticFusion(d, p, &error));

  ASSERT_TRUE(resolveStaticFusion("opposition_coupling_v1", &d, &error)) << error;
  p = StaticFusionParameters();
  p.rotation_flex_gain = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(validateStaticFusion(d, p, &error));
}

TEST(StaticFusionKernel, ArityMismatchIsRejected)
{
  using namespace sr_remappers::fusion;
  StaticFusionDescriptor d;
  StaticFusionParameters p;
  std::string error;
  ASSERT_TRUE(resolveStaticFusion("elastic_chain_v1", &d, &error)) << error;
  const double input[2] = {1.0, 2.0};
  double output[STATIC_FUSION_MAX_ARITY] = {0.0};
  EXPECT_FALSE(evaluateStaticFusion(d, input, 2u, p, output, STATIC_FUSION_MAX_ARITY, &error));
}

int main(int argc, char **argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
