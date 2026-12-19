#include <gtest/gtest.h>

#include <string>
#include <vector>

#include "sr_remappers/abduction_fusion.h"
#include "sr_remappers/posture_mapping_runtime.h"
#include "sr_remappers/thumb_fusion.h"

namespace
{

std::vector<std::string> canonicalInputs()
{
  return std::vector<std::string>{
      "G_PinkieRingAb", "G_ThumbIJ", "G_ThumbMPJ", "G_IndexPIJ",
      "G_IndexMPJ", "G_MiddlePIJ", "G_MiddleMPJ", "G_RingPIJ",
      "G_RingMPJ", "G_PinkieMPJ", "G_PinkiePIJ", "G_PalmArch",
      "G_ThumbRotate", "G_ThumbAb", "G_MiddleIndexAb", "G_RingMiddleAb"};
}

std::vector<std::string> outputNames()
{
  return std::vector<std::string>{
      "thumb_distal_joint", "thumb_middle_joint", "thumb_abduction_joint",
      "thumb_proximal_joint", "index_middle_joint", "index_distal_joint",
      "index_proximal_joint", "index_abduction_joint", "middle_middle_joint",
      "middle_distal_joint", "middle_proximal_joint", "middle_abduction_joint",
      "ring_middle_joint", "ring_distal_joint", "ring_proximal_joint",
      "ring_abduction_joint", "little_middle_joint", "little_distal_joint",
      "little_proximal_joint", "little_abduction_joint"};
}

sr_remappers::mapping::RuntimeFusionInput fusionInput(const std::string& port,
                                                       const std::string& sensor)
{
  sr_remappers::mapping::RuntimeFusionInput in;
  in.port = port;
  in.sensor = sensor;
  return in;
}

sr_remappers::mapping::RuntimeFusionOutput fusionOutput(const std::string& port,
                                                         std::size_t output_index,
                                                         double gain = 1.0)
{
  sr_remappers::mapping::RuntimeFusionOutput out;
  out.port = port;
  out.projection.valid = true;
  out.projection.output_index = output_index;
  out.projection.gain = gain;
  return out;
}

sr_remappers::mapping::RuntimeFusionPort fusionPort(
    const std::string& id,
    sr_remappers::mapping::RuntimeFusionPortDirection direction,
    const std::string& semantic,
    const std::string& label = std::string())
{
  sr_remappers::mapping::RuntimeFusionPort port;
  port.id = id;
  port.direction = direction;
  port.semantic = semantic;
  port.signal_kind = "angle";
  port.unit = "deg";
  port.display_label = label;
  return port;
}

sr_remappers::mapping::RuntimeFusionInput persistentInput(
    const std::string& port_id, const std::string& sensor)
{
  sr_remappers::mapping::RuntimeFusionInput in;
  in.port_id = port_id;
  in.sensor = sensor;
  return in;
}

sr_remappers::mapping::RuntimeFusionOutput persistentOutput(
    const std::string& port_id, std::size_t output_index, double gain = 1.0)
{
  sr_remappers::mapping::RuntimeFusionOutput out;
  out.port_id = port_id;
  out.projection.valid = true;
  out.projection.output_index = output_index;
  out.projection.gain = gain;
  return out;
}

sr_remappers::mapping::RuntimeGraphDefinition definition()
{
  using sr_remappers::mapping::RuntimeDirectEdge;
  using sr_remappers::mapping::RuntimeFusionNode;
  using sr_remappers::mapping::RuntimeGraphDefinition;

  RuntimeGraphDefinition d;
  d.output_names = outputNames();
  d.output_count = d.output_names.size();
  d.direct_edges = std::vector<RuntimeDirectEdge>{
      {"G_ThumbIJ", 0, 1.0}, {"G_ThumbMPJ", 1, 1.0},
      {"G_IndexPIJ", 4, 1.0}, {"G_IndexPIJ", 5, 1.0},
      {"G_IndexMPJ", 6, 1.0}, {"G_MiddlePIJ", 8, 1.0},
      {"G_MiddlePIJ", 9, 1.0}, {"G_MiddleMPJ", 10, 1.0},
      {"G_RingPIJ", 12, 1.0}, {"G_RingPIJ", 13, 1.0},
      {"G_RingMPJ", 14, 1.0}, {"G_PinkiePIJ", 16, 1.0},
      {"G_PinkiePIJ", 17, 1.0}, {"G_PinkieMPJ", 18, 1.0}};

  RuntimeFusionNode finger;
  finger.name = "fusion_finger_abduction";
  finger.type = "elastic_chain_v1";
  // Deliberately not descriptor order: semantic port identity must determine
  // the compiled order rather than vector position.
  finger.inputs.push_back(fusionInput("ring_little_abd", "G_PinkieRingAb"));
  finger.inputs.push_back(fusionInput("index_middle_abd", "G_MiddleIndexAb"));
  finger.inputs.push_back(fusionInput("middle_ring_abd", "G_RingMiddleAb"));
  finger.parameters.limit_deg = 40.0;
  finger.parameters.legacy_mode = false;
  finger.outputs.push_back(fusionOutput("ring_mcp_abd", 15));
  finger.outputs.push_back(fusionOutput("index_mcp_abd", 7));
  finger.outputs.push_back(fusionOutput("little_mcp_abd", 19));
  finger.outputs.push_back(fusionOutput("middle_mcp_abd", 11));
  d.fusion_nodes.push_back(finger);

  RuntimeFusionNode thumb;
  thumb.name = "fusion_thumb_cmc";
  thumb.type = "opposition_coupling_v1";
  thumb.inputs.push_back(fusionInput("abduction", "G_ThumbAb"));
  thumb.inputs.push_back(fusionInput("rotation", "G_ThumbRotate"));
  thumb.parameters.rotation_flex_gain = 0.50;
  thumb.parameters.rotation_abd_gain = 0.25;
  thumb.parameters.rotation_limit_deg = 35.0;
  thumb.outputs.push_back(fusionOutput("cmc_abd", 2));
  thumb.outputs.push_back(fusionOutput("cmc_flex", 3));
  d.fusion_nodes.push_back(thumb);

  return d;
}

}  // namespace

TEST(PostureMappingAuthority, LegacyRemainsDefault)
{
  EXPECT_EQ(sr_remappers::mapping::MAPPING_PUBLISH_LEGACY,
            sr_remappers::mapping::selectMappingPublishSource(false, true, 20u, 20u));
}

TEST(PostureMappingAuthority, ValidGraphCanBecomeAuthority)
{
  EXPECT_EQ(sr_remappers::mapping::MAPPING_PUBLISH_GRAPH,
            sr_remappers::mapping::selectMappingPublishSource(true, true, 20u, 20u));
}

TEST(PostureMappingAuthority, EvaluationFailureFallsBackToLegacy)
{
  EXPECT_EQ(sr_remappers::mapping::MAPPING_PUBLISH_LEGACY,
            sr_remappers::mapping::selectMappingPublishSource(true, false, 0u, 20u));
}

TEST(PostureMappingAuthority, SizeMismatchFallsBackToLegacy)
{
  EXPECT_EQ(sr_remappers::mapping::MAPPING_PUBLISH_LEGACY,
            sr_remappers::mapping::selectMappingPublishSource(true, true, 19u, 20u));
}

TEST(PostureMappingAuthority, ShadowDifferenceIsDiagnosticAfterActivation)
{
  EXPECT_TRUE(sr_remappers::mapping::mappingGraphAuthoritySampleValid(true));
}

TEST(PostureMappingAuthority, EvaluationFailureStillBlocksGraphAuthority)
{
  EXPECT_FALSE(sr_remappers::mapping::mappingGraphAuthoritySampleValid(false));
}

TEST(PostureMappingAuthority, OperatorPreviewRequiresLiveLeaseAndExactGeneration)
{
  using sr_remappers::mapping::mappingGraphOperatorPreviewEffective;
  EXPECT_TRUE(mappingGraphOperatorPreviewEffective(true, true, true, true, 7, 7));
  EXPECT_FALSE(mappingGraphOperatorPreviewEffective(true, false, true, true, 7, 7));
  EXPECT_FALSE(mappingGraphOperatorPreviewEffective(true, true, true, true, 8, 7));
  EXPECT_FALSE(mappingGraphOperatorPreviewEffective(true, true, false, true, 7, 7));
}

TEST(PostureMappingRuntime, SemanticPortsMatchCurrentPipelineIndependentOfDeclarationOrder)
{
  sr_remappers::mapping::PostureMappingRuntime runtime;
  std::string error;
  ASSERT_TRUE(runtime.configure(definition(), &error)) << error;
  const std::vector<std::string> names = canonicalInputs();
  ASSERT_TRUE(runtime.bindInputs(names, &error)) << error;

  std::vector<double> input(names.size());
  for (std::size_t i = 0; i < input.size(); ++i) input[i] = static_cast<double>(i + 1);
  std::vector<double> output;
  ASSERT_TRUE(runtime.evaluate(input, &output, &error)) << error;
  ASSERT_EQ(20u, output.size());

  EXPECT_DOUBLE_EQ(input[1], output[0]);
  EXPECT_DOUBLE_EQ(input[2], output[1]);
  EXPECT_DOUBLE_EQ(input[3], output[4]);
  EXPECT_DOUBLE_EQ(input[3], output[5]);
  EXPECT_DOUBLE_EQ(input[4], output[6]);
  EXPECT_DOUBLE_EQ(input[10], output[16]);
  EXPECT_DOUBLE_EQ(input[9], output[18]);

  const auto abd = sr_remappers::fusion::AbductionFusion::compute(
      "elastic_chain_v1", input[14], input[15], input[0], 40.0, false);
  EXPECT_DOUBLE_EQ(abd.index_mcp_abd, output[7]);
  EXPECT_DOUBLE_EQ(abd.middle_mcp_abd, output[11]);
  EXPECT_DOUBLE_EQ(abd.ring_mcp_abd, output[15]);
  EXPECT_DOUBLE_EQ(abd.little_mcp_abd, output[19]);

  sr_remappers::fusion::ThumbFusionParameters thumb;
  thumb.rotation_flex_gain = 0.50;
  thumb.rotation_abd_gain = 0.25;
  thumb.rotation_limit_deg = 35.0;
  const auto tf = sr_remappers::fusion::ThumbFusion::compute(
      "opposition_coupling_v1", input[12], input[13], thumb);
  EXPECT_DOUBLE_EQ(tf.cmc_flex, output[3]);
  EXPECT_DOUBLE_EQ(tf.cmc_abd, output[2]);
}

TEST(PostureMappingRuntime, SensorOrderIsBoundByName)
{
  sr_remappers::mapping::PostureMappingRuntime runtime;
  std::string error;
  ASSERT_TRUE(runtime.configure(definition(), &error)) << error;
  std::vector<std::string> names = canonicalInputs();
  std::vector<double> values(names.size());
  for (std::size_t i = 0; i < values.size(); ++i) values[i] = static_cast<double>(100 + i);

  std::vector<double> reference;
  ASSERT_TRUE(runtime.bindInputs(names, &error)) << error;
  ASSERT_TRUE(runtime.evaluate(values, &reference, &error)) << error;

  std::vector<std::string> reversed_names(names.rbegin(), names.rend());
  std::vector<double> reversed_values(values.rbegin(), values.rend());
  ASSERT_TRUE(runtime.bindInputs(reversed_names, &error)) << error;
  std::vector<double> reordered;
  ASSERT_TRUE(runtime.evaluate(reversed_values, &reordered, &error)) << error;
  ASSERT_EQ(reference.size(), reordered.size());
  for (std::size_t i = 0; i < reference.size(); ++i)
    EXPECT_DOUBLE_EQ(reference[i], reordered[i]);
}

TEST(PostureMappingRuntime, MissingNamedInputIsRejected)
{
  sr_remappers::mapping::PostureMappingRuntime runtime;
  std::string error;
  ASSERT_TRUE(runtime.configure(definition(), &error)) << error;
  std::vector<std::string> names = canonicalInputs();
  names.pop_back();
  EXPECT_FALSE(runtime.bindInputs(names, &error));
  EXPECT_NE(std::string::npos, error.find("G_RingMiddleAb"));
}

TEST(PostureMappingRuntime, FusionSensorNamesAreDataDriven)
{
  using sr_remappers::mapping::RuntimeFusionNode;
  using sr_remappers::mapping::RuntimeGraphDefinition;

  RuntimeGraphDefinition d;
  d.output_names = std::vector<std::string>{"out_flex", "out_abd"};
  d.output_count = d.output_names.size();

  RuntimeFusionNode thumb;
  thumb.name = "arbitrary_thumb_node";
  thumb.type = "opposition_coupling_v1";
  thumb.inputs.push_back(fusionInput("abduction", "developer_named_sensor_beta"));
  thumb.inputs.push_back(fusionInput("rotation", "developer_named_sensor_alpha"));
  thumb.outputs.push_back(fusionOutput("cmc_flex", 0));
  thumb.outputs.push_back(fusionOutput("cmc_abd", 1));
  d.fusion_nodes.push_back(thumb);

  sr_remappers::mapping::PostureMappingRuntime runtime;
  std::string error;
  ASSERT_TRUE(runtime.configure(d, &error)) << error;
  ASSERT_TRUE(runtime.bindInputs(
      std::vector<std::string>{"developer_named_sensor_beta", "developer_named_sensor_alpha"}, &error)) << error;

  std::vector<double> output;
  ASSERT_TRUE(runtime.evaluate(std::vector<double>{7.0, 12.0}, &output, &error)) << error;
  ASSERT_EQ(2u, output.size());
  EXPECT_DOUBLE_EQ(12.0, output[0]);
  EXPECT_DOUBLE_EQ(7.0, output[1]);
}

TEST(PostureMappingRuntime, UnknownFusionPortIsRejectedAtConfigure)
{
  sr_remappers::mapping::RuntimeGraphDefinition d;
  d.output_names = std::vector<std::string>{"out"};
  d.output_count = 1u;
  sr_remappers::mapping::RuntimeFusionNode node;
  node.name = "bad_port";
  node.type = "opposition_coupling_v1";
  node.inputs.push_back(fusionInput("rotation", "a"));
  node.inputs.push_back(fusionInput("wrong_port", "b"));
  node.outputs.push_back(fusionOutput("cmc_flex", 0));
  d.fusion_nodes.push_back(node);

  sr_remappers::mapping::PostureMappingRuntime runtime;
  std::string error;
  EXPECT_FALSE(runtime.configure(d, &error));
  EXPECT_NE(std::string::npos, error.find("unknown static fusion input port"));
}

TEST(PostureMappingRuntime, DuplicateFusionPortIsRejectedAtConfigure)
{
  sr_remappers::mapping::RuntimeGraphDefinition d;
  d.output_names = std::vector<std::string>{"out"};
  d.output_count = 1u;
  sr_remappers::mapping::RuntimeFusionNode node;
  node.name = "duplicate_port";
  node.type = "opposition_coupling_v1";
  node.inputs.push_back(fusionInput("rotation", "a"));
  node.inputs.push_back(fusionInput("rotation", "b"));
  node.outputs.push_back(fusionOutput("cmc_flex", 0));
  d.fusion_nodes.push_back(node);

  sr_remappers::mapping::PostureMappingRuntime runtime;
  std::string error;
  EXPECT_FALSE(runtime.configure(d, &error));
  EXPECT_NE(std::string::npos, error.find("binds input port more than once"));
}

TEST(PostureMappingRuntime, UnknownFusionTypeIsRejectedAtConfigure)
{
  sr_remappers::mapping::RuntimeGraphDefinition d;
  d.output_names = std::vector<std::string>{"out"};
  d.output_count = 1u;
  sr_remappers::mapping::RuntimeFusionNode node;
  node.name = "bad";
  node.type = "python_script_v1";
  node.inputs.push_back(fusionInput("input", "sensor"));
  node.outputs.push_back(fusionOutput("output", 0));
  d.fusion_nodes.push_back(node);

  sr_remappers::mapping::PostureMappingRuntime runtime;
  std::string error;
  EXPECT_FALSE(runtime.configure(d, &error));
  EXPECT_NE(std::string::npos, error.find("unsupported static fusion type"));
}


TEST(PostureMappingRuntime, MultipleDirectInputsMayAccumulateOnOneOutput)
{
  sr_remappers::mapping::RuntimeGraphDefinition d;
  d.output_names = std::vector<std::string>{"out"};
  d.output_count = 1u;
  d.direct_edges.push_back(sr_remappers::mapping::RuntimeDirectEdge{"sensor_a", 0u, 1.0});
  d.direct_edges.push_back(sr_remappers::mapping::RuntimeDirectEdge{"sensor_b", 0u, 0.5});

  sr_remappers::mapping::PostureMappingRuntime runtime;
  std::string error;
  ASSERT_TRUE(runtime.configure(d, &error)) << error;
  ASSERT_TRUE(runtime.bindInputs(std::vector<std::string>{"sensor_a", "sensor_b"}, &error)) << error;
  std::vector<double> output;
  ASSERT_TRUE(runtime.evaluate(std::vector<double>{10.0, 4.0}, &output, &error)) << error;
  ASSERT_EQ(1u, output.size());
  EXPECT_DOUBLE_EQ(12.0, output[0]);
}

TEST(PostureMappingRuntime, DirectAndFusionCannotOwnSameOutput)
{
  sr_remappers::mapping::RuntimeGraphDefinition d;
  d.output_names = std::vector<std::string>{"out"};
  d.output_count = 1u;
  d.direct_edges.push_back(sr_remappers::mapping::RuntimeDirectEdge{"sensor_direct", 0u, 1.0});

  sr_remappers::mapping::RuntimeFusionNode thumb;
  thumb.name = "fusion_thumb";
  thumb.type = "opposition_coupling_v1";
  thumb.inputs.push_back(fusionInput("rotation", "sensor_rot"));
  thumb.inputs.push_back(fusionInput("abduction", "sensor_ab"));
  thumb.outputs.push_back(fusionOutput("cmc_flex", 0u));
  d.fusion_nodes.push_back(thumb);

  sr_remappers::mapping::PostureMappingRuntime runtime;
  std::string error;
  EXPECT_FALSE(runtime.configure(d, &error));
  EXPECT_NE(std::string::npos, error.find("mixes direct-edge accumulation with fusion ownership"));
}

TEST(PostureMappingRuntime, TwoFusionNodesCannotOwnSameOutput)
{
  sr_remappers::mapping::RuntimeGraphDefinition d;
  d.output_names = std::vector<std::string>{"out"};
  d.output_count = 1u;

  sr_remappers::mapping::RuntimeFusionNode first;
  first.name = "fusion_thumb_a";
  first.type = "opposition_coupling_v1";
  first.inputs.push_back(fusionInput("rotation", "sensor_rot_a"));
  first.inputs.push_back(fusionInput("abduction", "sensor_ab_a"));
  first.outputs.push_back(fusionOutput("cmc_flex", 0u));
  d.fusion_nodes.push_back(first);

  sr_remappers::mapping::RuntimeFusionNode second;
  second.name = "fusion_thumb_b";
  second.type = "opposition_coupling_v1";
  second.inputs.push_back(fusionInput("rotation", "sensor_rot_b"));
  second.inputs.push_back(fusionInput("abduction", "sensor_ab_b"));
  second.outputs.push_back(fusionOutput("cmc_flex", 0u));
  d.fusion_nodes.push_back(second);

  sr_remappers::mapping::PostureMappingRuntime runtime;
  std::string error;
  EXPECT_FALSE(runtime.configure(d, &error));
  EXPECT_NE(std::string::npos, error.find("has more than one fusion owner"));
}

TEST(PostureMappingRuntime, PersistentPortIdsDecoupleConnectionFromSemanticOrder)
{
  using sr_remappers::mapping::FUSION_PORT_INPUT;
  using sr_remappers::mapping::FUSION_PORT_OUTPUT;
  using sr_remappers::mapping::RuntimeFusionNode;
  using sr_remappers::mapping::RuntimeGraphDefinition;

  RuntimeGraphDefinition d;
  d.output_names = std::vector<std::string>{"out_flex", "out_abd"};
  d.output_count = d.output_names.size();

  RuntimeFusionNode thumb;
  thumb.name = "thumb_dynamic_interface";
  thumb.type = "opposition_coupling_v1";
  // Stable ids and declaration order are intentionally unrelated to the
  // implementation's semantic order.
  thumb.ports.push_back(fusionPort("p-out-rot", FUSION_PORT_OUTPUT, "cmc_rot"));
  thumb.ports.push_back(fusionPort("p-in-ab", FUSION_PORT_INPUT, "abduction"));
  thumb.ports.push_back(fusionPort("p-out-flex", FUSION_PORT_OUTPUT, "cmc_flex"));
  thumb.ports.push_back(fusionPort("p-in-rot", FUSION_PORT_INPUT, "rotation"));
  thumb.ports.push_back(fusionPort("p-out-ab", FUSION_PORT_OUTPUT, "cmc_abd"));
  thumb.inputs.push_back(persistentInput("p-in-ab", "sensor_beta"));
  thumb.inputs.push_back(persistentInput("p-in-rot", "sensor_alpha"));
  thumb.outputs.push_back(persistentOutput("p-out-ab", 1));
  thumb.outputs.push_back(persistentOutput("p-out-flex", 0));
  d.fusion_nodes.push_back(thumb);

  sr_remappers::mapping::PostureMappingRuntime runtime;
  std::string error;
  ASSERT_TRUE(runtime.configure(d, &error)) << error;
  ASSERT_TRUE(runtime.bindInputs(std::vector<std::string>{"sensor_beta", "sensor_alpha"}, &error)) << error;

  std::vector<double> output;
  ASSERT_TRUE(runtime.evaluate(std::vector<double>{7.0, 12.0}, &output, &error)) << error;
  ASSERT_EQ(2u, output.size());
  EXPECT_DOUBLE_EQ(12.0, output[0]);
  EXPECT_DOUBLE_EQ(7.0, output[1]);
}

TEST(PostureMappingRuntime, UnconnectedDraftFusionNodeCanCoexistWithAuthority)
{
  using sr_remappers::mapping::FUSION_PORT_INPUT;
  using sr_remappers::mapping::FUSION_PORT_OUTPUT;
  sr_remappers::mapping::RuntimeGraphDefinition d;
  d.output_names = std::vector<std::string>{"out"};
  d.output_count = 1u;
  d.direct_edges.push_back(sr_remappers::mapping::RuntimeDirectEdge{"sensor", 0u, 1.0});

  sr_remappers::mapping::RuntimeFusionNode draft;
  draft.name = "future_fusion";
  draft.type = "unconfigured_static";
  draft.draft = true;
  draft.ports.push_back(fusionPort("p1", FUSION_PORT_INPUT, "", "Provisional input"));
  draft.ports.push_back(fusionPort("p2", FUSION_PORT_OUTPUT, "", "Provisional output"));
  d.fusion_nodes.push_back(draft);

  sr_remappers::mapping::PostureMappingRuntime runtime;
  std::string error;
  ASSERT_TRUE(runtime.configure(d, &error)) << error;
  ASSERT_TRUE(runtime.bindInputs(std::vector<std::string>{"sensor"}, &error)) << error;
  std::vector<double> output;
  ASSERT_TRUE(runtime.evaluate(std::vector<double>{23.0}, &output, &error)) << error;
  ASSERT_EQ(1u, output.size());
  EXPECT_DOUBLE_EQ(23.0, output[0]);
}

TEST(PostureMappingRuntime, ConnectedDraftFusionNodeCannotBecomeAuthority)
{
  using sr_remappers::mapping::FUSION_PORT_INPUT;
  sr_remappers::mapping::RuntimeGraphDefinition d;
  d.output_names = std::vector<std::string>{"out"};
  d.output_count = 1u;

  sr_remappers::mapping::RuntimeFusionNode draft;
  draft.name = "future_fusion";
  draft.type = "unconfigured_static";
  draft.draft = true;
  draft.ports.push_back(fusionPort("p1", FUSION_PORT_INPUT, ""));
  draft.inputs.push_back(persistentInput("p1", "sensor"));
  d.fusion_nodes.push_back(draft);

  sr_remappers::mapping::PostureMappingRuntime runtime;
  std::string error;
  EXPECT_FALSE(runtime.configure(d, &error));
  EXPECT_NE(std::string::npos, error.find("draft fusion node"));
  EXPECT_NE(std::string::npos, error.find("cannot become runtime-authoritative"));
}

TEST(PostureMappingRuntime, PersistentPortSurvivesDisconnect)
{
  using sr_remappers::mapping::FUSION_PORT_INPUT;
  using sr_remappers::mapping::FUSION_PORT_OUTPUT;
  sr_remappers::mapping::RuntimeGraphDefinition d;
  d.output_names = std::vector<std::string>{"out"};
  d.output_count = 1u;
  d.direct_edges.push_back(sr_remappers::mapping::RuntimeDirectEdge{"sensor", 0u, 1.0});

  sr_remappers::mapping::RuntimeFusionNode draft;
  draft.name = "persistent_interface";
  draft.type = "unconfigured_static";
  draft.draft = true;
  draft.ports.push_back(fusionPort("kept-input", FUSION_PORT_INPUT, "", "Sensor-derived label"));
  draft.ports.push_back(fusionPort("kept-output", FUSION_PORT_OUTPUT, "", "Joint-derived label"));
  // No inputs/outputs: both noodles were removed, but the interface remains.
  d.fusion_nodes.push_back(draft);

  sr_remappers::mapping::PostureMappingRuntime runtime;
  std::string error;
  ASSERT_TRUE(runtime.configure(d, &error)) << error;
  EXPECT_EQ(2u, d.fusion_nodes[0].ports.size());
  EXPECT_EQ("kept-input", d.fusion_nodes[0].ports[0].id);
  EXPECT_EQ("kept-output", d.fusion_nodes[0].ports[1].id);
}

TEST(PostureMappingRuntime, DuplicatePersistentPortIdIsRejected)
{
  using sr_remappers::mapping::FUSION_PORT_INPUT;
  using sr_remappers::mapping::FUSION_PORT_OUTPUT;
  sr_remappers::mapping::RuntimeGraphDefinition d;
  d.output_names = std::vector<std::string>{"out"};
  d.output_count = 1u;

  sr_remappers::mapping::RuntimeFusionNode draft;
  draft.name = "bad_interface";
  draft.type = "unconfigured_static";
  draft.draft = true;
  draft.ports.push_back(fusionPort("same", FUSION_PORT_INPUT, ""));
  draft.ports.push_back(fusionPort("same", FUSION_PORT_OUTPUT, ""));
  d.fusion_nodes.push_back(draft);

  sr_remappers::mapping::PostureMappingRuntime runtime;
  std::string error;
  EXPECT_FALSE(runtime.configure(d, &error));
  EXPECT_NE(std::string::npos, error.find("repeats persistent port id"));
}

TEST(PostureMappingRuntime, ExecutablePersistentInterfaceMustMatchRegisteredType)
{
  using sr_remappers::mapping::FUSION_PORT_INPUT;
  using sr_remappers::mapping::FUSION_PORT_OUTPUT;
  sr_remappers::mapping::RuntimeGraphDefinition d;
  d.output_names = std::vector<std::string>{"out"};
  d.output_count = 1u;

  sr_remappers::mapping::RuntimeFusionNode node;
  node.name = "incomplete_thumb";
  node.type = "opposition_coupling_v1";
  node.ports.push_back(fusionPort("rot", FUSION_PORT_INPUT, "rotation"));
  node.ports.push_back(fusionPort("ab", FUSION_PORT_INPUT, "abduction"));
  node.ports.push_back(fusionPort("flex", FUSION_PORT_OUTPUT, "cmc_flex"));
  // cmc_abd and cmc_rot are intentionally absent.
  node.inputs.push_back(persistentInput("rot", "r"));
  node.inputs.push_back(persistentInput("ab", "a"));
  node.outputs.push_back(persistentOutput("flex", 0));
  d.fusion_nodes.push_back(node);

  sr_remappers::mapping::PostureMappingRuntime runtime;
  std::string error;
  EXPECT_FALSE(runtime.configure(d, &error));
  EXPECT_NE(std::string::npos, error.find("persistent port count does not match"));
}

TEST(PostureMappingRuntime, ConnectionDirectionIsValidatedFromPersistentPort)
{
  using sr_remappers::mapping::FUSION_PORT_INPUT;
  using sr_remappers::mapping::FUSION_PORT_OUTPUT;
  sr_remappers::mapping::RuntimeGraphDefinition d;
  d.output_names = std::vector<std::string>{"out"};
  d.output_count = 1u;

  sr_remappers::mapping::RuntimeFusionNode thumb;
  thumb.name = "wrong_direction";
  thumb.type = sr_remappers::fusion::ThumbFusion::neutral_prior_type_name();
  thumb.ports.push_back(fusionPort("rot", FUSION_PORT_INPUT, "rotation"));
  thumb.ports.push_back(fusionPort("ab", FUSION_PORT_INPUT, "abduction"));
  thumb.ports.push_back(fusionPort("flex", FUSION_PORT_OUTPUT, "cmc_flex"));
  thumb.ports.push_back(fusionPort("abd", FUSION_PORT_OUTPUT, "cmc_abd"));
  thumb.ports.push_back(fusionPort("cmcrot", FUSION_PORT_OUTPUT, "cmc_rot"));
  thumb.inputs.push_back(persistentInput("flex", "sensor_a"));  // output used as input
  thumb.inputs.push_back(persistentInput("ab", "sensor_b"));
  thumb.outputs.push_back(persistentOutput("abd", 0));
  d.fusion_nodes.push_back(thumb);

  sr_remappers::mapping::PostureMappingRuntime runtime;
  std::string error;
  EXPECT_FALSE(runtime.configure(d, &error));
  EXPECT_NE(std::string::npos, error.find("input connection targets an output port"));
}

int main(int argc, char **argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
