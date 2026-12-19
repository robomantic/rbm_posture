/*
 * Copyright 2026 Gereon Buescher
 * Copyright 2026 Robomantic
 * SPDX-License-Identifier: GPL-2.0-only
 */
#include <gtest/gtest.h>

#include <string>
#include <vector>

#include <XmlRpcValue.h>

#include "sr_remappers/posture_mapping_ros_loader.h"

namespace
{

XmlRpc::XmlRpcValue endpoint(const std::string& node, const std::string& port)
{
  XmlRpc::XmlRpcValue value;
  value["node"] = node;
  value["port"] = port;
  return value;
}

XmlRpc::XmlRpcValue edge(const std::string& source_node,
                         const std::string& source_port,
                         const std::string& target_node,
                         const std::string& target_port)
{
  XmlRpc::XmlRpcValue value;
  value["from"] = endpoint(source_node, source_port);
  value["to"] = endpoint(target_node, target_port);
  return value;
}

XmlRpc::XmlRpcValue roleNode(const std::string& role)
{
  XmlRpc::XmlRpcValue value;
  value["role"] = role;
  return value;
}

XmlRpc::XmlRpcValue port(const std::string& id,
                         const std::string& direction,
                         const std::string& semantic)
{
  XmlRpc::XmlRpcValue value;
  value["id"] = id;
  value["direction"] = direction;
  value["semantic"] = semantic;
  value["signal_kind"] = std::string("angle");
  value["unit"] = std::string("deg");
  return value;
}

XmlRpc::XmlRpcValue schema3Root()
{
  XmlRpc::XmlRpcValue root;
  root["schema_version"] = 3;
  root["kind"] = std::string("rbm_posture_mapping");
  root["scope"] = std::string("semantic_mapping_v1");
  root["nodes"] = XmlRpc::XmlRpcValue();
  root["edges"].setSize(0);
  root["model_projection"]["outputs"] = XmlRpc::XmlRpcValue();
  return root;
}

}  // namespace

TEST(PostureMappingRosLoader, Schema3DirectModelUnboundEdgeIsIgnored)
{
  XmlRpc::XmlRpcValue root = schema3Root();
  root["nodes"]["G_IndexPIJ"] = roleNode("sensor");
  root["nodes"]["vdof_index_PIP"] = roleNode("vdof");
  root["nodes"]["vdof_future"] = roleNode("vdof");
  root["edges"].setSize(2);
  root["edges"][0] = edge("G_IndexPIJ", "out", "vdof_index_PIP", "in_flex");
  root["edges"][1] = edge("G_IndexPIJ", "out", "vdof_future", "in_rot");
  root["model_projection"]["outputs"]["index_middle_joint"]["from"] =
      endpoint("vdof_index_PIP", "in_flex");

  sr_remappers::mapping::RuntimeGraphDefinition definition;
  std::string error;
  ASSERT_TRUE(sr_remappers::mapping::loadRuntimeGraphFromXmlRpc(
      root, std::vector<std::string>{"index_middle_joint"}, &definition, &error)) << error;
  ASSERT_EQ(1u, definition.direct_edges.size());
  EXPECT_EQ("G_IndexPIJ", definition.direct_edges[0].sensor);
}

TEST(PostureMappingRosLoader, Schema3ThumbRotationMayRemainSemanticOnly)
{
  XmlRpc::XmlRpcValue root = schema3Root();
  root["nodes"]["G_ThumbRotate"] = roleNode("sensor");
  root["nodes"]["G_ThumbAb"] = roleNode("sensor");
  root["nodes"]["vdof_thumb_CMC"] = roleNode("vdof");

  XmlRpc::XmlRpcValue fusion = roleNode("fusion");
  fusion["status"] = std::string("active");
  fusion["implementation"] = std::string("opposition_coupling_v1");
  fusion["ports"].setSize(5);
  fusion["ports"][0] = port("in_rotation", "input", "rotation");
  fusion["ports"][1] = port("in_abduction", "input", "abduction");
  fusion["ports"][2] = port("out_cmc_flex", "output", "cmc_flex");
  fusion["ports"][3] = port("out_cmc_abd", "output", "cmc_abd");
  fusion["ports"][4] = port("out_cmc_rot", "output", "cmc_rot");
  root["nodes"]["fusion_thumb_cmc"] = fusion;

  root["edges"].setSize(5);
  root["edges"][0] = edge("G_ThumbRotate", "out", "fusion_thumb_cmc", "in_rotation");
  root["edges"][1] = edge("G_ThumbAb", "out", "fusion_thumb_cmc", "in_abduction");
  root["edges"][2] = edge("fusion_thumb_cmc", "out_cmc_flex", "vdof_thumb_CMC", "in_flex");
  root["edges"][3] = edge("fusion_thumb_cmc", "out_cmc_abd", "vdof_thumb_CMC", "in_abd");
  root["edges"][4] = edge("fusion_thumb_cmc", "out_cmc_rot", "vdof_thumb_CMC", "in_rot");

  root["model_projection"]["outputs"]["thumb_proximal_joint"]["from"] =
      endpoint("vdof_thumb_CMC", "in_flex");
  root["model_projection"]["outputs"]["thumb_abduction_joint"]["from"] =
      endpoint("vdof_thumb_CMC", "in_abd");

  sr_remappers::mapping::RuntimeGraphDefinition definition;
  std::string error;
  ASSERT_TRUE(sr_remappers::mapping::loadRuntimeGraphFromXmlRpc(
      root,
      std::vector<std::string>{"thumb_proximal_joint", "thumb_abduction_joint"},
      &definition, &error)) << error;
  ASSERT_EQ(1u, definition.fusion_nodes.size());
  EXPECT_EQ(2u, definition.fusion_nodes[0].inputs.size());
  EXPECT_EQ(2u, definition.fusion_nodes[0].outputs.size());
}

int main(int argc, char **argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
