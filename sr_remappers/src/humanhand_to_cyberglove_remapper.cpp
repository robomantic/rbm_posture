/**
 * @file   humanhand_to_cyberglove_remapper.cpp
 * @author Ugo Cupcic <ugo@shadowrobot.com>, Contact <contact@shadowrobot.com>
 * @date   Thu May 13 09:44:52 2010
 *
 * @author Guillaume Walck <gwalck@techfak.uni-bielefeld.de>
 * @date   Fri Apr 28 10:20 2010
*
* Copyright 2011 Shadow Robot Company Ltd.
*
* This program is free software: you can redistribute it and/or modify it
* under the terms of the GNU General Public License as published by the Free
* Software Foundation, either version 2 of the License, or (at your option)
* any later version.
*
* This program is distributed in the hope that it will be useful, but WITHOUT
* ANY WARRANTY; without even the implied warranty of MERCHANTABILITY or
* FITNESS FOR A PARTICULAR PURPOSE.  See the GNU General Public License for
* more details.
*
* You should have received a copy of the GNU General Public License along
* with this program.  If not, see <http://www.gnu.org/licenses/>.
*
 * @brief This program remaps the cyberglove joint information to 
 * joint_states in of a human hand display
 *
 */

//ROS include
#include <ros/ros.h>

//generic include
#include <string>
#include <sstream>

//own .h
#include "sr_remappers/humanhand_to_cyberglove_remapper.h"
#include "sr_remappers/abduction_fusion.h"
#include "sr_remappers/thumb_fusion.h"
#include "sr_remappers/posture_mapping_ros_loader.h"
#include <sensor_msgs/JointState.h>
#include <algorithm>
#include <cmath>

using namespace ros;

namespace humanhand_to_cyberglove_remapper
{

const unsigned int HumanhandToCybergloveRemapper::number_hand_joints = 20;

HumanhandToCybergloveRemapper::HumanhandToCybergloveRemapper() :
    n_tilde("~")
{
    finger_abduction_jointnames_found = false;
    thumb_jointnames_found = false;
    joints_names.resize(number_hand_joints);
    HumanhandToCybergloveRemapper::init_names();

    mapping_graph_shadow_enabled = false;
    mapping_graph_authority_enabled = false;
    mapping_graph_runtime_configured = false;
    mapping_graph_runtime_bound = false;
    mapping_graph_shadow_tolerance_deg = 1.0e-8;
    mapping_graph_shadow_samples = 0;
    mapping_graph_shadow_mismatches = 0;
    mapping_graph_shadow_max_error_deg = 0.0;
    mapping_graph_shadow_last_diagnostics = ros::WallTime(0.0);
    mapping_graph_authority_graph_samples = 0;
    mapping_graph_authority_fallback_samples = 0;
    mapping_graph_authority_last_diagnostics = ros::WallTime(0.0);
    mapping_graph_operator_authorized_requested = false;
    mapping_graph_operator_authorized_effective = false;
    mapping_graph_operator_lease_until_wall = 0.0;
    mapping_graph_reload_generation_requested = 0;
    mapping_graph_reload_generation_loaded = 0;
    mapping_graph_control_last_poll = ros::WallTime(0.0);
    mapping_graph_pre_preview_available = false;
    mapping_graph_pre_preview_configured = false;
    mapping_graph_pre_preview_bound = false;
    mapping_graph_pre_preview_generation = 0;

    std::string param;
    std::string path;
    n_tilde.searchParam("cyberglove_mapping_path", param);
    n_tilde.param(param, path, std::string());
    n_tilde.searchParam("abduction_max", param);
    n_tilde.param(param, abduction_max, 25.0);
    n_tilde.searchParam("legacy_abduction", param);
    n_tilde.param(param, legacy_abduction, false);
    n_tilde.param<std::string>("abduction_fusion_model", abduction_fusion_model,
                               sr_remappers::fusion::AbductionFusion::historical_type_name());
    if (!sr_remappers::fusion::AbductionFusion::is_supported_model(abduction_fusion_model))
    {
      ROS_WARN("Unsupported abduction_fusion_model '%s'; falling back to %s",
               abduction_fusion_model.c_str(),
               sr_remappers::fusion::AbductionFusion::historical_type_name());
      abduction_fusion_model = sr_remappers::fusion::AbductionFusion::historical_type_name();
    }

    n_tilde.param<std::string>("thumb_fusion_model", thumb_fusion_model,
                               sr_remappers::fusion::ThumbFusion::disabled_type_name());
    n_tilde.param<double>("thumb_rotation_flex_gain", thumb_rotation_flex_gain, 0.50);
    n_tilde.param<double>("thumb_rotation_abd_gain", thumb_rotation_abd_gain, 0.25);
    n_tilde.param<double>("thumb_rotation_limit_deg", thumb_rotation_limit_deg, 35.0);
    if (!sr_remappers::fusion::ThumbFusion::is_supported_model(thumb_fusion_model))
    {
      ROS_WARN("Unsupported thumb_fusion_model '%s'; falling back to disabled",
               thumb_fusion_model.c_str());
      thumb_fusion_model = sr_remappers::fusion::ThumbFusion::disabled_type_name();
    }

    // Publish a read-only runtime descriptor for the explicit fusion block.
    // fusion block.  The implementation remains hard-coded in this pilot, but
    // its semantic inputs/outputs are no longer hidden in positional branches.
    n_tilde.setParam("fusion_nodes/finger_abduction/type",
                     abduction_fusion_model);
    n_tilde.setParam("fusion_nodes/finger_abduction/inputs",
                     std::vector<std::string>{"G_MiddleIndexAb", "G_RingMiddleAb", "G_PinkieRingAb"});
    n_tilde.setParam("fusion_nodes/finger_abduction/outputs",
                     std::vector<std::string>{"index_MCP_abd", "middle_MCP_abd", "ring_MCP_abd", "little_MCP_abd"});
    n_tilde.setParam("fusion_nodes/finger_abduction/legacy_mode", legacy_abduction);
    n_tilde.setParam("fusion_nodes/finger_abduction/limit_deg", abduction_max);
    n_tilde.setParam("fusion_nodes/finger_abduction/topic", node.resolveName("derived/joint_states"));

    n_tilde.setParam("fusion_nodes/thumb_cmc/type", thumb_fusion_model);
    n_tilde.setParam("fusion_nodes/thumb_cmc/inputs",
                     std::vector<std::string>{"G_ThumbRotate", "G_ThumbAb"});
    n_tilde.setParam("fusion_nodes/thumb_cmc/outputs",
                     std::vector<std::string>{"thumb_CMC_flex", "thumb_CMC_abd", "thumb_CMC_rot"});
    n_tilde.setParam("fusion_nodes/thumb_cmc/prior",
                     thumb_fusion_model == sr_remappers::fusion::ThumbFusion::opposition_type_name()
                         ? std::string("bounded_linear_opposition_coupling")
                         : std::string("minimum_norm_rotation_zero"));
    n_tilde.setParam("fusion_nodes/thumb_cmc/rotation_flex_gain", thumb_rotation_flex_gain);
    n_tilde.setParam("fusion_nodes/thumb_cmc/rotation_abd_gain", thumb_rotation_abd_gain);
    n_tilde.setParam("fusion_nodes/thumb_cmc/rotation_limit_deg", thumb_rotation_limit_deg);
    n_tilde.setParam("fusion_nodes/thumb_cmc/projected_outputs",
                     std::vector<std::string>{"thumb_proximal_joint", "thumb_abduction_joint", "unprojected"});
    n_tilde.setParam("fusion_nodes/thumb_cmc/topic", node.resolveName("derived/joint_states"));

    n_tilde.param<bool>("mapping_graph_shadow_enabled", mapping_graph_shadow_enabled, false);
    n_tilde.param<bool>("mapping_graph_authority_enabled", mapping_graph_authority_enabled, false);
    n_tilde.param<bool>("mapping_graph_operator_authorized",
                        mapping_graph_operator_authorized_requested, false);
    n_tilde.param<int>("mapping_graph_reload_generation",
                       mapping_graph_reload_generation_requested, 0);
    mapping_graph_reload_generation_loaded = mapping_graph_reload_generation_requested;
    n_tilde.setParam("mapping_graph_control/loaded_generation",
                     mapping_graph_reload_generation_loaded);
    n_tilde.setParam("mapping_graph_control/reload_status", std::string("STARTUP"));
    n_tilde.setParam("mapping_graph_control/reload_error", std::string(""));
    n_tilde.setParam("mapping_graph_control/operator_authorized_effective", false);
    n_tilde.param<double>("mapping_graph_shadow_tolerance_deg",
                         mapping_graph_shadow_tolerance_deg, 1.0e-8);
    if (mapping_graph_shadow_tolerance_deg <= 0.0 ||
        !std::isfinite(mapping_graph_shadow_tolerance_deg))
    {
      ROS_WARN("Invalid mapping_graph_shadow_tolerance_deg; using 1e-8 deg");
      mapping_graph_shadow_tolerance_deg = 1.0e-8;
    }
    configureMappingGraphRuntime();

    bool transposed;
    n_tilde.param<bool>("transposed", transposed, true);
    try{
      calibration_parser = new CalibrationParser(path, transposed);
    }
    catch (const std::runtime_error& e){
      ROS_ERROR("Failed to instantiated calibration parser (%s) ", e.what());
      exit(-1);
    }
    ROS_INFO("Mapping file loaded for the Cyberglove: %s", path.c_str());

    std::string prefix;
    std::string searched_param;
    n_tilde.searchParam("cyberglove_prefix", searched_param);
    n_tilde.param(searched_param, prefix, std::string());

    std::string full_topic = prefix + "/calibrated/joint_states";
    std::string remapped_full_topic = prefix + "/remapped/joint_states";

    cyberglove_jointstates_sub = node.subscribe(full_topic, 10, &HumanhandToCybergloveRemapper::jointstatesCallback, this);
    js_pub = node.advertise<sensor_msgs::JointState> (remapped_full_topic, 5);
    derived_pub = node.advertise<sensor_msgs::JointState>("derived/joint_states", 5);
    if (mapping_graph_shadow_enabled && mapping_graph_runtime_configured)
    {
      mapping_graph_shadow_pub = node.advertise<sensor_msgs::JointState>(
          "mapping_graph_shadow/joint_states", 5);
      mapping_graph_shadow_msg.name = joints_names;
      mapping_graph_shadow_msg.position.resize(number_hand_joints);
    }
    derived_msg.name = std::vector<std::string>{
        "index_MCP_abd", "middle_MCP_abd", "ring_MCP_abd", "little_MCP_abd"};
    if (thumb_fusion_model != sr_remappers::fusion::ThumbFusion::disabled_type_name())
    {
      derived_msg.name.push_back("thumb_CMC_flex");
      derived_msg.name.push_back("thumb_CMC_abd");
      derived_msg.name.push_back("thumb_CMC_rot");
    }
    derived_msg.position.resize(derived_msg.name.size());
}

void HumanhandToCybergloveRemapper::init_names()
{
    // TODO(guihome): get the names from the mapping file (at the beginning of the line)
    joints_names[0] = "thumb_distal_joint";
    joints_names[1] = "thumb_middle_joint";
    joints_names[2] = "thumb_abduction_joint";
    joints_names[3] = "thumb_proximal_joint";
    joints_names[4] = "index_middle_joint";
    joints_names[5] = "index_distal_joint";
    joints_names[6] = "index_proximal_joint";
    joints_names[7] = "index_abduction_joint";
    joints_names[8] = "middle_middle_joint";
    joints_names[9] = "middle_distal_joint";
    joints_names[10] = "middle_proximal_joint";
    joints_names[11] = "middle_abduction_joint";
    joints_names[12] = "ring_middle_joint";
    joints_names[13] = "ring_distal_joint";
    joints_names[14] = "ring_proximal_joint";
    joints_names[15] = "ring_abduction_joint";
    joints_names[16] = "little_middle_joint";
    joints_names[17] = "little_distal_joint";
    joints_names[18] = "little_proximal_joint";
    joints_names[19] = "little_abduction_joint";

    js_msg.name = joints_names;
    js_msg.position.resize(number_hand_joints);
}

void HumanhandToCybergloveRemapper::jointstatesCallback( const sensor_msgs::JointStateConstPtr& msg )
{
    // D143B2 low-rate live-preview control/reload.  This never mutates the
    // legacy path; an expired lease automatically returns publication to the
    // ordinary D133 guarded-authority decision.
    pollMappingGraphControl();

    //Do conversion
    std::vector<double> vect = calibration_parser->get_remapped_vector(msg->position);
    
    // find at which index finger abduction angles are (once)
    if (!finger_abduction_jointnames_found)
    {
      for(unsigned int i = 0; i < msg->name.size(); ++i )
      {
        if (msg->name[i] == "G_MiddleIndexAb")
          abduction_indices["G_MiddleIndexAb"] = i;
        if (msg->name[i] == "G_RingMiddleAb")
          abduction_indices["G_RingMiddleAb"] = i;
        if (msg->name[i] == "G_PinkieRingAb")
          abduction_indices["G_PinkieRingAb"] = i;
      }
      if (abduction_indices.size() == 3)
      {
        finger_abduction_jointnames_found = true;
      }
    }

    if (!thumb_jointnames_found &&
        thumb_fusion_model != sr_remappers::fusion::ThumbFusion::disabled_type_name())
    {
      for (unsigned int i = 0; i < msg->name.size(); ++i)
      {
        if (msg->name[i] == "G_ThumbRotate")
          thumb_indices["G_ThumbRotate"] = i;
        if (msg->name[i] == "G_ThumbAb")
          thumb_indices["G_ThumbAb"] = i;
      }
      thumb_jointnames_found = (thumb_indices.size() == 2);
    }

    // Process explicit fusion blocks.
    getAbductionJoints(msg, vect);
    getThumbJoints(msg, vect);

    // MappingGraph authority bridge.  The legacy vector is always computed
    // first, so runtime load/bind/evaluation/size failures can fall back
    // immediately.  Shadow comparison remains diagnostic and must not veto an
    // intentionally edited graph after explicit persistent activation.
    std::vector<double> graph_output;
    std::string graph_failure_reason;
    bool shadow_match = true;
    const bool graph_output_valid =
        evaluateMappingGraph(msg, vect, &graph_output, &graph_failure_reason, &shadow_match);
    const bool graph_authority_valid =
        sr_remappers::mapping::mappingGraphAuthoritySampleValid(graph_output_valid);

    const sr_remappers::mapping::MappingPublishSource publish_source =
        sr_remappers::mapping::selectMappingPublishSource(
            mapping_graph_authority_enabled, graph_authority_valid,
            graph_output.size(), vect.size());
    const std::vector<double>& published_output =
        publish_source == sr_remappers::mapping::MAPPING_PUBLISH_GRAPH
            ? graph_output : vect;

    if (mapping_graph_authority_enabled)
    {
      if (publish_source == sr_remappers::mapping::MAPPING_PUBLISH_GRAPH)
      {
        ++mapping_graph_authority_graph_samples;
        if (mapping_graph_operator_authorized_effective)
          updateMappingGraphAuthorityDiagnostics("PREVIEW", "graph_preview", "operator-authorised draft lease");
        else
          updateMappingGraphAuthorityDiagnostics("ACTIVE", "graph", "");
      }
      else
      {
        ++mapping_graph_authority_fallback_samples;
        if (graph_failure_reason.empty())
          graph_failure_reason = "graph output unavailable or size mismatch";
        updateMappingGraphAuthorityDiagnostics("FALLBACK", "legacy", graph_failure_reason);
      }
    }

    //Generate message
    for(unsigned int i = 0; i < number_hand_joints; ++i )
    {
        js_msg.position[i] = published_output[i] / 180.0 * M_PI; //radians in joint_states
    }
    
    js_msg.header.stamp = ros::Time::now();
    js_pub.publish(js_msg);
}

void HumanhandToCybergloveRemapper::getAbductionJoints( const sensor_msgs::JointStateConstPtr& msg, std::vector<double>& vect)
{
  if (!finger_abduction_jointnames_found)
  {
    ROS_WARN_ONCE("No abduction joint data found, abduction remapping will not be computed");
    return;
  }

  const sr_remappers::fusion::AbductionFusionOutput fused =
      sr_remappers::fusion::AbductionFusion::compute(
          abduction_fusion_model,
          msg->position[abduction_indices["G_MiddleIndexAb"]],
          msg->position[abduction_indices["G_RingMiddleAb"]],
          msg->position[abduction_indices["G_PinkieRingAb"]],
          abduction_max, legacy_abduction);

  // Existing human-hand message indices remain unchanged for compatibility.
  vect[7] = fused.index_mcp_abd;
  vect[11] = fused.middle_mcp_abd;
  vect[15] = fused.ring_mcp_abd;
  vect[19] = fused.little_mcp_abd;

  // D118 observability topic: semantic fusion outputs only. JointState follows
  // ROS convention and publishes radians; the calibrator converts to degrees.
  derived_msg.header.stamp = ros::Time::now();
  derived_msg.position[0] = fused.index_mcp_abd / 180.0 * M_PI;
  derived_msg.position[1] = fused.middle_mcp_abd / 180.0 * M_PI;
  derived_msg.position[2] = fused.ring_mcp_abd / 180.0 * M_PI;
  derived_msg.position[3] = fused.little_mcp_abd / 180.0 * M_PI;
  // Publish after all enabled fusion blocks have written their slots.
  if (thumb_fusion_model == sr_remappers::fusion::ThumbFusion::disabled_type_name())
    derived_pub.publish(derived_msg);
}

void HumanhandToCybergloveRemapper::getThumbJoints(const sensor_msgs::JointStateConstPtr& msg,
                                                    std::vector<double>& vect)
{
  if (thumb_fusion_model == sr_remappers::fusion::ThumbFusion::disabled_type_name())
    return;
  if (!thumb_jointnames_found)
  {
    ROS_WARN_ONCE("No thumb fusion input data found; thumb CMC/TM fusion will not be computed");
    return;
  }

  sr_remappers::fusion::ThumbFusionParameters thumb_parameters;
  thumb_parameters.rotation_flex_gain = thumb_rotation_flex_gain;
  thumb_parameters.rotation_abd_gain = thumb_rotation_abd_gain;
  thumb_parameters.rotation_limit_deg = thumb_rotation_limit_deg;
  const sr_remappers::fusion::ThumbFusionOutput fused =
      sr_remappers::fusion::ThumbFusion::compute(
          thumb_fusion_model,
          msg->position[thumb_indices["G_ThumbRotate"]],
          msg->position[thumb_indices["G_ThumbAb"]],
          thumb_parameters);

  // Current human-hand projection exposes two of the three semantic CMC/TM
  // quantities.  Preserve its historical numerical behaviour exactly.
  vect[3] = fused.cmc_flex;
  vect[2] = fused.cmc_abd;
  // fused.cmc_rot intentionally remains semantic-only until a target model
  // exposes a corresponding axis.

  if (derived_msg.position.size() >= 7)
  {
    derived_msg.position[4] = fused.cmc_flex / 180.0 * M_PI;
    derived_msg.position[5] = fused.cmc_abd / 180.0 * M_PI;
    derived_msg.position[6] = fused.cmc_rot / 180.0 * M_PI;
  }
  derived_msg.header.stamp = ros::Time::now();
  derived_pub.publish(derived_msg);
}


bool HumanhandToCybergloveRemapper::buildMappingGraphRuntimeCandidate(
    sr_remappers::mapping::PostureMappingRuntime* candidate,
    sr_remappers::mapping::RuntimeGraphDefinition* definition,
    std::string* error)
{
  if (!candidate || !definition)
  {
    if (error) *error = "null MappingGraph candidate output";
    return false;
  }

  XmlRpc::XmlRpcValue graph_param;
  if (!n_tilde.getParam("mapping_graph", graph_param))
  {
    if (error) *error = "mapping_graph parameter absent";
    return false;
  }

  sr_remappers::mapping::RuntimeGraphDefinition local_definition;
  std::string local_error;
  if (!sr_remappers::mapping::loadRuntimeGraphFromXmlRpc(
          graph_param, joints_names, &local_definition, &local_error))
  {
    if (error) *error = local_error;
    return false;
  }

  sr_remappers::mapping::PostureMappingRuntime local_runtime;
  if (!local_runtime.configure(local_definition, &local_error))
  {
    if (error) *error = local_error;
    return false;
  }

  *candidate = local_runtime;
  *definition = local_definition;
  if (error) error->clear();
  return true;
}

void HumanhandToCybergloveRemapper::configureMappingGraphRuntime()
{
  if (!mapping_graph_shadow_enabled)
    n_tilde.setParam("mapping_graph_shadow/status", std::string("DISABLED"));

  if (!mapping_graph_authority_enabled)
  {
    n_tilde.setParam("mapping_graph_authority/status", std::string("DISABLED"));
    n_tilde.setParam("mapping_graph_authority/published_source", std::string("legacy"));
  }

  if (!mapping_graph_shadow_enabled && !mapping_graph_authority_enabled)
    return;

  sr_remappers::mapping::PostureMappingRuntime candidate;
  sr_remappers::mapping::RuntimeGraphDefinition definition;
  std::string error;
  if (!buildMappingGraphRuntimeCandidate(&candidate, &definition, &error))
  {
    ROS_ERROR("MappingGraph rejected: %s. Legacy .map remains available as authority/fallback", error.c_str());
    if (mapping_graph_shadow_enabled)
    {
      n_tilde.setParam("mapping_graph_shadow/status", std::string("INVALID_GRAPH"));
      n_tilde.setParam("mapping_graph_shadow/error", error);
    }
    if (mapping_graph_authority_enabled)
    {
      n_tilde.setParam("mapping_graph_authority/status", std::string("FALLBACK_CONFIG"));
      n_tilde.setParam("mapping_graph_authority/published_source", std::string("legacy"));
      n_tilde.setParam("mapping_graph_authority/fallback_reason", error);
    }
    n_tilde.setParam("mapping_graph_control/reload_status", std::string("REFUSED"));
    n_tilde.setParam("mapping_graph_control/reload_error", error);
    return;
  }

  mapping_graph_runtime = candidate;
  mapping_graph_runtime_configured = true;
  mapping_graph_runtime_bound = false;
  if (mapping_graph_shadow_enabled)
  {
    n_tilde.setParam("mapping_graph_shadow/status", std::string("READY"));
    n_tilde.setParam("mapping_graph_shadow/tolerance_deg", mapping_graph_shadow_tolerance_deg);
    n_tilde.setParam("mapping_graph_shadow/sample_count", 0);
    n_tilde.setParam("mapping_graph_shadow/mismatch_count", 0);
    n_tilde.setParam("mapping_graph_shadow/max_abs_error_deg", 0.0);
  }
  if (mapping_graph_authority_enabled)
  {
    n_tilde.setParam("mapping_graph_authority/status", std::string("READY"));
    n_tilde.setParam("mapping_graph_authority/published_source", std::string("legacy"));
    n_tilde.setParam("mapping_graph_authority/graph_sample_count", 0);
    n_tilde.setParam("mapping_graph_authority/fallback_count", 0);
    n_tilde.setParam("mapping_graph_authority/fallback_reason", std::string(""));
  }
  n_tilde.setParam("mapping_graph_control/loaded_generation",
                   mapping_graph_reload_generation_loaded);
  n_tilde.setParam("mapping_graph_control/reload_status", std::string("READY"));
  n_tilde.setParam("mapping_graph_control/reload_error", std::string(""));

  if (mapping_graph_authority_enabled)
    ROS_INFO("D143B2 MappingGraph runtime loaded: %zu direct edges; guarded authority ready",
             definition.direct_edges.size());
  else
    ROS_INFO("D143B2 MappingGraph shadow loaded: %zu direct edges; legacy .map remains runtime authority",
             definition.direct_edges.size());
}

void HumanhandToCybergloveRemapper::pollMappingGraphControl()
{
  const ros::WallTime now = ros::WallTime::now();
  if ((now - mapping_graph_control_last_poll).toSec() < 0.20)
    return;
  mapping_graph_control_last_poll = now;

  bool requested_authorized = false;
  int requested_generation = mapping_graph_reload_generation_requested;
  double lease_until = 0.0;
  n_tilde.param<bool>("mapping_graph_operator_authorized", requested_authorized, false);
  n_tilde.param<int>("mapping_graph_reload_generation", requested_generation,
                     mapping_graph_reload_generation_requested);
  n_tilde.param<double>("mapping_graph_operator_lease_until_wall", lease_until, 0.0);

  mapping_graph_operator_authorized_requested = requested_authorized;
  mapping_graph_operator_lease_until_wall = lease_until;
  mapping_graph_reload_generation_requested = requested_generation;
  const bool lease_valid =
      mapping_graph_operator_lease_until_wall > now.toSec();
  const bool preview_request_valid =
      mapping_graph_operator_authorized_requested && lease_valid;

  // Lease/operator removal is an immediate rollback boundary.  This makes the
  // preview safe even when the ordinary D133 shadow comparison is disabled:
  // the pre-preview runtime itself is restored, not merely de-authorised.
  if (mapping_graph_pre_preview_available && !preview_request_valid)
  {
    mapping_graph_runtime = mapping_graph_pre_preview_runtime;
    mapping_graph_runtime_configured = mapping_graph_pre_preview_configured;
    mapping_graph_runtime_bound = mapping_graph_pre_preview_bound;
    mapping_graph_reload_generation_loaded = mapping_graph_pre_preview_generation;
    mapping_graph_pre_preview_available = false;
    n_tilde.setParam("mapping_graph_control/loaded_generation",
                     mapping_graph_reload_generation_loaded);
    n_tilde.setParam("mapping_graph_control/reload_status", std::string("LEASE_REVERTED"));
    n_tilde.setParam("mapping_graph_control/reload_error", std::string(""));
    ROS_INFO("D143B2 operator preview lease ended; restored pre-preview MappingGraph runtime");
  }

  // A stale/expired preview request must not be reloaded merely because its
  // generation differs from the restored active generation.  Normal (non-
  // operator) reload requests are always eligible.
  const bool reload_allowed =
      !mapping_graph_operator_authorized_requested || preview_request_valid;
  if (reload_allowed &&
      mapping_graph_reload_generation_requested != mapping_graph_reload_generation_loaded)
  {
    sr_remappers::mapping::PostureMappingRuntime candidate;
    sr_remappers::mapping::RuntimeGraphDefinition definition;
    std::string error;
    if (buildMappingGraphRuntimeCandidate(&candidate, &definition, &error))
    {
      if (preview_request_valid && !mapping_graph_pre_preview_available)
      {
        mapping_graph_pre_preview_runtime = mapping_graph_runtime;
        mapping_graph_pre_preview_configured = mapping_graph_runtime_configured;
        mapping_graph_pre_preview_bound = mapping_graph_runtime_bound;
        mapping_graph_pre_preview_generation = mapping_graph_reload_generation_loaded;
        mapping_graph_pre_preview_available = true;
      }

      mapping_graph_runtime = candidate;
      mapping_graph_runtime_configured = true;
      mapping_graph_runtime_bound = false;
      mapping_graph_reload_generation_loaded = mapping_graph_reload_generation_requested;
      mapping_graph_shadow_samples = 0;
      mapping_graph_shadow_mismatches = 0;
      mapping_graph_shadow_max_error_deg = 0.0;
      n_tilde.setParam("mapping_graph_control/loaded_generation",
                       mapping_graph_reload_generation_loaded);
      n_tilde.setParam("mapping_graph_control/reload_status",
                       preview_request_valid ? std::string("PREVIEW_APPLIED") : std::string("APPLIED"));
      n_tilde.setParam("mapping_graph_control/reload_error", std::string(""));
      ROS_INFO("D143B2 MappingGraph reload generation %d applied: %zu direct edges%s",
               mapping_graph_reload_generation_loaded, definition.direct_edges.size(),
               preview_request_valid ? " [operator preview]" : "");
    }
    else
    {
      // Atomic reload: never leave an older experimental preview driving the
      // hand after a newer preview request was rejected.  Roll all the way
      // back to the pre-preview runtime and revoke the operator lease.
      if (preview_request_valid && mapping_graph_pre_preview_available)
      {
        mapping_graph_runtime = mapping_graph_pre_preview_runtime;
        mapping_graph_runtime_configured = mapping_graph_pre_preview_configured;
        mapping_graph_runtime_bound = mapping_graph_pre_preview_bound;
        mapping_graph_reload_generation_loaded = mapping_graph_pre_preview_generation;
        mapping_graph_pre_preview_available = false;
        n_tilde.setParam("mapping_graph_control/loaded_generation",
                         mapping_graph_reload_generation_loaded);
      }
      if (preview_request_valid)
      {
        mapping_graph_operator_authorized_requested = false;
        mapping_graph_operator_lease_until_wall = 0.0;
        n_tilde.setParam("mapping_graph_operator_authorized", false);
        n_tilde.setParam("mapping_graph_operator_lease_until_wall", 0.0);
      }
      n_tilde.setParam("mapping_graph_control/reload_status", std::string("REFUSED"));
      n_tilde.setParam("mapping_graph_control/reload_error", error);
      ROS_ERROR_THROTTLE(1.0,
          "D143B2 MappingGraph reload generation %d refused: %s; active graph restored",
          mapping_graph_reload_generation_requested, error.c_str());
    }
  }

  mapping_graph_operator_authorized_effective =
      sr_remappers::mapping::mappingGraphOperatorPreviewEffective(
          mapping_graph_operator_authorized_requested, lease_valid,
          mapping_graph_authority_enabled, mapping_graph_runtime_configured,
          mapping_graph_reload_generation_requested,
          mapping_graph_reload_generation_loaded);

  n_tilde.setParam("mapping_graph_control/requested_generation",
                   mapping_graph_reload_generation_requested);
  n_tilde.setParam("mapping_graph_control/operator_authorized_requested",
                   mapping_graph_operator_authorized_requested);
  n_tilde.setParam("mapping_graph_control/operator_authorized_effective",
                   mapping_graph_operator_authorized_effective);
  n_tilde.setParam("mapping_graph_control/operator_lease_valid", lease_valid);
}


bool HumanhandToCybergloveRemapper::evaluateMappingGraph(
    const sensor_msgs::JointStateConstPtr& msg,
    const std::vector<double>& legacy_output,
    std::vector<double>* graph_output,
    std::string* failure_reason,
    bool* shadow_match)
{
  if (failure_reason) failure_reason->clear();
  if (graph_output) graph_output->clear();
  if (shadow_match) *shadow_match = true;

  if (!mapping_graph_shadow_enabled && !mapping_graph_authority_enabled)
  {
    if (failure_reason) *failure_reason = "MappingGraph runtime not requested";
    return false;
  }
  if (!mapping_graph_runtime_configured)
  {
    if (failure_reason) *failure_reason = "MappingGraph runtime not configured";
    return false;
  }
  if (!graph_output)
  {
    if (failure_reason) *failure_reason = "MappingGraph output pointer is null";
    return false;
  }

  std::string error;
  if (!mapping_graph_runtime_bound)
  {
    if (!mapping_graph_runtime.bindInputs(msg->name, &error))
    {
      ROS_ERROR("MappingGraph input binding failed: %s. D133 authority falls back to legacy", error.c_str());
      mapping_graph_runtime_configured = false;
      if (mapping_graph_shadow_enabled)
      {
        n_tilde.setParam("mapping_graph_shadow/status", std::string("BIND_ERROR"));
        n_tilde.setParam("mapping_graph_shadow/error", error);
      }
      if (failure_reason) *failure_reason = error;
      return false;
    }
    mapping_graph_runtime_bound = true;
    ROS_INFO("MappingGraph runtime bound to %zu named calibrated inputs", msg->name.size());
  }

  if (!mapping_graph_runtime.evaluate(msg->position, graph_output, &error))
  {
    ROS_ERROR_THROTTLE(1.0, "MappingGraph evaluation failed: %s; D133 authority uses legacy fallback", error.c_str());
    if (mapping_graph_shadow_enabled)
      n_tilde.setParam("mapping_graph_shadow/status", std::string("EVAL_ERROR"));
    if (failure_reason) *failure_reason = error;
    graph_output->clear();
    return false;
  }
  if (graph_output->size() != legacy_output.size())
  {
    std::ostringstream reason;
    reason << "MappingGraph output size " << graph_output->size()
           << " differs from legacy output size " << legacy_output.size();
    ROS_ERROR_THROTTLE(1.0, "%s; D133 authority uses legacy fallback", reason.str().c_str());
    if (mapping_graph_shadow_enabled)
      n_tilde.setParam("mapping_graph_shadow/status", std::string("SIZE_ERROR"));
    if (failure_reason) *failure_reason = reason.str();
    graph_output->clear();
    return false;
  }

  if (mapping_graph_shadow_enabled)
  {
    double sample_max_error = 0.0;
    for (std::size_t i = 0; i < graph_output->size(); ++i)
    {
      sample_max_error = std::max(sample_max_error,
                                  std::fabs((*graph_output)[i] - legacy_output[i]));
    }
    ++mapping_graph_shadow_samples;
    mapping_graph_shadow_max_error_deg = std::max(mapping_graph_shadow_max_error_deg,
                                                   sample_max_error);
    if (shadow_match)
      *shadow_match = sample_max_error <= mapping_graph_shadow_tolerance_deg;
    if (sample_max_error > mapping_graph_shadow_tolerance_deg)
    {
      ++mapping_graph_shadow_mismatches;
      if (!mapping_graph_operator_authorized_effective)
      {
        ROS_WARN_THROTTLE(1.0,
            "MappingGraph shadow CHECK: max error %.12g deg exceeds tolerance %.12g deg",
            sample_max_error, mapping_graph_shadow_tolerance_deg);
      }
    }

    mapping_graph_shadow_msg.header = js_msg.header;
    mapping_graph_shadow_msg.header.stamp = ros::Time::now();
    for (std::size_t i = 0; i < graph_output->size(); ++i)
      mapping_graph_shadow_msg.position[i] = (*graph_output)[i] / 180.0 * M_PI;
    mapping_graph_shadow_pub.publish(mapping_graph_shadow_msg);

    if (mapping_graph_operator_authorized_effective)
      updateMappingGraphShadowDiagnostics(
          mapping_graph_shadow_mismatches == 0 ? std::string("PREVIEW_MATCH") : std::string("PREVIEW_DIFF"));
    else
      updateMappingGraphShadowDiagnostics(
          mapping_graph_shadow_mismatches == 0 ? std::string("PASS") : std::string("CHECK"));
  }

  return true;
}

void HumanhandToCybergloveRemapper::updateMappingGraphShadowDiagnostics(
    const std::string& status)
{
  const ros::WallTime now = ros::WallTime::now();
  if ((now - mapping_graph_shadow_last_diagnostics).toSec() < 1.0)
    return;
  mapping_graph_shadow_last_diagnostics = now;
  n_tilde.setParam("mapping_graph_shadow/status", status);
  n_tilde.setParam("mapping_graph_shadow/sample_count",
                   static_cast<int>(std::min<unsigned long long>(mapping_graph_shadow_samples, 2147483647ULL)));
  n_tilde.setParam("mapping_graph_shadow/mismatch_count",
                   static_cast<int>(std::min<unsigned long long>(mapping_graph_shadow_mismatches, 2147483647ULL)));
  n_tilde.setParam("mapping_graph_shadow/max_abs_error_deg", mapping_graph_shadow_max_error_deg);
}

void HumanhandToCybergloveRemapper::updateMappingGraphAuthorityDiagnostics(
    const std::string& status,
    const std::string& published_source,
    const std::string& fallback_reason)
{
  const ros::WallTime now = ros::WallTime::now();
  if ((now - mapping_graph_authority_last_diagnostics).toSec() < 1.0)
    return;
  mapping_graph_authority_last_diagnostics = now;
  n_tilde.setParam("mapping_graph_authority/status", status);
  n_tilde.setParam("mapping_graph_authority/published_source", published_source);
  n_tilde.setParam("mapping_graph_authority/graph_sample_count",
                   static_cast<int>(std::min<unsigned long long>(mapping_graph_authority_graph_samples, 2147483647ULL)));
  n_tilde.setParam("mapping_graph_authority/fallback_count",
                   static_cast<int>(std::min<unsigned long long>(mapping_graph_authority_fallback_samples, 2147483647ULL)));
  n_tilde.setParam("mapping_graph_authority/fallback_reason", fallback_reason);
}

}//end namespace
