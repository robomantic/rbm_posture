/*
 * Copyright 2026 Gereon Buescher
 * Copyright 2026 Robomantic
 * SPDX-License-Identifier: GPL-2.0-only
 */
#include "sr_remappers/posture_mapping_ros_loader.h"

#include <cmath>
#include <map>
#include <set>
#include <sstream>

namespace sr_remappers
{
namespace mapping
{
namespace
{

bool isStruct(XmlRpc::XmlRpcValue& v) { return v.getType() == XmlRpc::XmlRpcValue::TypeStruct; }
bool isArray(XmlRpc::XmlRpcValue& v) { return v.getType() == XmlRpc::XmlRpcValue::TypeArray; }

bool has(XmlRpc::XmlRpcValue& v, const std::string& key)
{
  return isStruct(v) && v.hasMember(key);
}

bool asString(XmlRpc::XmlRpcValue& v, std::string* out)
{
  if (v.getType() != XmlRpc::XmlRpcValue::TypeString) return false;
  *out = static_cast<std::string>(v);
  return true;
}

bool asDouble(XmlRpc::XmlRpcValue& v, double* out)
{
  if (v.getType() == XmlRpc::XmlRpcValue::TypeDouble)
  {
    *out = static_cast<double>(v);
    return std::isfinite(*out);
  }
  if (v.getType() == XmlRpc::XmlRpcValue::TypeInt)
  {
    *out = static_cast<int>(v);
    return true;
  }
  return false;
}

bool asBool(XmlRpc::XmlRpcValue& v, bool* out)
{
  if (v.getType() == XmlRpc::XmlRpcValue::TypeBoolean)
  {
    *out = static_cast<bool>(v);
    return true;
  }
  return false;
}

std::string key(const std::string& node, const std::string& port)
{
  return node + "\x1f" + port;
}

bool nodePort(XmlRpc::XmlRpcValue& edge_side,
              std::string* node,
              std::string* port)
{
  if (!has(edge_side, "node") || !has(edge_side, "port")) return false;
  return asString(edge_side["node"], node) && asString(edge_side["port"], port);
}

RuntimeFusionProjection projectionFor(
    const std::map<std::string, RuntimeFusionProjection>& projections,
    const std::string& node,
    const std::string& port)
{
  std::map<std::string, RuntimeFusionProjection>::const_iterator found = projections.find(key(node, port));
  return found == projections.end() ? RuntimeFusionProjection() : found->second;
}

RuntimeFusionInput fusionInput(const std::string& port, const std::string& sensor)
{
  RuntimeFusionInput input;
  input.port = port;
  input.sensor = sensor;
  return input;
}

RuntimeFusionOutput fusionOutput(const std::string& port,
                                 const RuntimeFusionProjection& projection)
{
  RuntimeFusionOutput output;
  output.port = port;
  output.projection = projection;
  return output;
}

}  // namespace

static bool loadSchema2(XmlRpc::XmlRpcValue root,
                                const std::vector<std::string>& model_output_names,
                                RuntimeGraphDefinition* definition,
                                std::string* error)
{
  if (!definition)
  {
    if (error) *error = "runtime graph definition pointer is null";
    return false;
  }
  if (!isStruct(root))
  {
    if (error) *error = "mapping_graph ROS parameter is not a dictionary";
    return false;
  }

  if (!has(root, "schema_version") || root["schema_version"].getType() != XmlRpc::XmlRpcValue::TypeInt ||
      static_cast<int>(root["schema_version"]) != 2)
  {
    if (error) *error = "runtime MappingGraph requires schema_version 2";
    return false;
  }
  std::string kind, scope;
  if (!has(root, "kind") || !asString(root["kind"], &kind) || kind != "rbm_posture_mapping" ||
      !has(root, "scope") || !asString(root["scope"], &scope) || scope != "semantic_mapping_v1")
  {
    if (error) *error = "unexpected MappingGraph kind/scope";
    return false;
  }
  if (!has(root, "legacy_linear_mapping") || !isStruct(root["legacy_linear_mapping"]) ||
      !has(root["legacy_linear_mapping"], "migration_status"))
  {
    if (error) *error = "MappingGraph has no imported legacy-linear migration metadata";
    return false;
  }
  std::string migration_status;
  if (!asString(root["legacy_linear_mapping"]["migration_status"], &migration_status) ||
      migration_status.find("imported") != 0)
  {
    if (error) *error = "MappingGraph direct mapping is not imported/equivalence-gated";
    return false;
  }

  RuntimeGraphDefinition result;
  result.output_count = model_output_names.size();
  result.output_names = model_output_names;
  std::map<std::string, std::size_t> output_indices;
  for (std::size_t i = 0; i < model_output_names.size(); ++i) output_indices[model_output_names[i]] = i;

  if (!has(root, "nodes") || !isStruct(root["nodes"]))
  {
    if (error) *error = "MappingGraph nodes dictionary is missing";
    return false;
  }
  XmlRpc::XmlRpcValue& nodes = root["nodes"];

  // D135: node role must not be inferred from a historical sensor-name prefix.
  // For schema-2 compatibility, collect the registered fusion nodes by their
  // declared type.  Every other source node is allowed to be a physical sensor
  // regardless of whether its name begins with G_, sensor_, or a developer-
  // supplied semantic label.
  std::set<std::string> fusion_node_names;
  for (XmlRpc::XmlRpcValue::ValueStruct::iterator it = nodes.begin(); it != nodes.end(); ++it)
  {
    XmlRpc::XmlRpcValue& spec = it->second;
    if (!isStruct(spec) || !has(spec, "type")) continue;
    std::string type;
    if (!asString(spec["type"], &type)) continue;
    if (type == "disabled")
    {
      fusion_node_names.insert(it->first);
      continue;
    }
    sr_remappers::fusion::StaticFusionDescriptor descriptor;
    if (sr_remappers::fusion::resolveStaticFusion(type, &descriptor, 0))
      fusion_node_names.insert(it->first);
  }

  if (!has(root, "model_projection") || !isStruct(root["model_projection"]) ||
      !has(root["model_projection"], "outputs") || !isStruct(root["model_projection"]["outputs"]))
  {
    if (error) *error = "MappingGraph model_projection.outputs is missing";
    return false;
  }

  std::map<std::string, RuntimeFusionProjection> projections;
  XmlRpc::XmlRpcValue& outputs = root["model_projection"]["outputs"];
  for (XmlRpc::XmlRpcValue::ValueStruct::iterator it = outputs.begin(); it != outputs.end(); ++it)
  {
    const std::string output_name = it->first;
    std::map<std::string, std::size_t>::const_iterator output_index = output_indices.find(output_name);
    if (output_index == output_indices.end()) continue;
    XmlRpc::XmlRpcValue& spec = it->second;
    if (!isStruct(spec) || !has(spec, "from") || !isStruct(spec["from"])) continue;
    std::string node, port;
    if (!nodePort(spec["from"], &node, &port)) continue;
    double gain = 1.0;
    if (has(spec, "gain") && !asDouble(spec["gain"], &gain))
    {
      if (error) *error = "model_projection gain is not finite/numeric";
      return false;
    }
    RuntimeFusionProjection projection;
    projection.valid = true;
    projection.output_index = output_index->second;
    projection.gain = gain;
    projections[key(node, port)] = projection;
  }

  if (!has(root, "edges") || !isArray(root["edges"]))
  {
    if (error) *error = "MappingGraph edges array is missing";
    return false;
  }
  XmlRpc::XmlRpcValue& edges = root["edges"];
  for (int i = 0; i < edges.size(); ++i)
  {
    XmlRpc::XmlRpcValue& edge = edges[i];
    if (!isStruct(edge) || !has(edge, "from") || !has(edge, "to"))
    {
      if (error) *error = "MappingGraph contains an invalid edge object";
      return false;
    }
    std::string source, source_port, target, target_port;
    if (!nodePort(edge["from"], &source, &source_port) ||
        !nodePort(edge["to"], &target, &target_port))
    {
      if (error) *error = "MappingGraph edge lacks named nodes/ports";
      return false;
    }

    // Schema-2 direct edges are recognised by topology: a non-fusion source
    // feeding a projected virtual-DoF port.  No naming convention is required.
    if (!fusion_node_names.count(source) && !fusion_node_names.count(target))
    {
      RuntimeFusionProjection projection = projectionFor(projections, target, target_port);
      if (!projection.valid) continue;  // not a direct sensor -> projected DoF edge

      double weight = 1.0;
      if (has(edge, "weight") && !asDouble(edge["weight"], &weight))
      {
        if (error) *error = "MappingGraph direct-edge weight is not finite/numeric";
        return false;
      }
      RuntimeDirectEdge direct = {source, projection.output_index, weight * projection.gain};
      result.direct_edges.push_back(direct);
    }
  }
  if (result.direct_edges.empty())
  {
    if (error) *error = "MappingGraph contains no imported direct edges";
    return false;
  }

  // D135 compatibility adapter: schema-2 stores the two established fusion
  // nodes but does not yet expose their full semantic port set in the editor.
  // Convert them into the D135 port-semantic runtime representation.  The
  // compatibility names remain isolated here; neither the fusion kernel nor
  // the live evaluator depends on historical G_ sensor naming.
  if (has(nodes, "fusion_finger_abduction"))
  {
    XmlRpc::XmlRpcValue& spec = nodes["fusion_finger_abduction"];
    RuntimeFusionNode node;
    node.name = "fusion_finger_abduction";
    if (!isStruct(spec) || !has(spec, "type") || !asString(spec["type"], &node.type))
    {
      if (error) *error = "finger-abduction fusion type is missing";
      return false;
    }
    node.inputs.push_back(fusionInput("index_middle_abd", "G_MiddleIndexAb"));
    node.inputs.push_back(fusionInput("middle_ring_abd", "G_RingMiddleAb"));
    node.inputs.push_back(fusionInput("ring_little_abd", "G_PinkieRingAb"));

    if (has(spec, "parameters") && isStruct(spec["parameters"]))
    {
      XmlRpc::XmlRpcValue& params = spec["parameters"];
      if (has(params, "legacy_mode") && !asBool(params["legacy_mode"], &node.parameters.legacy_mode))
      {
        if (error) *error = "finger legacy_mode must be boolean";
        return false;
      }
      if (has(params, "limit_deg") && !asDouble(params["limit_deg"], &node.parameters.limit_deg))
      {
        if (error) *error = "finger limit_deg must be numeric";
        return false;
      }
    }

    const char* ports[] = {
        "index_mcp_abd", "middle_mcp_abd", "ring_mcp_abd", "little_mcp_abd"};
    const RuntimeFusionProjection finger_projections[] = {
        projectionFor(projections, "vdof_index_MCP", "in_abd"),
        projectionFor(projections, "vdof_middle_MCP", "in_abd"),
        projectionFor(projections, "vdof_ring_MCP", "in_abd"),
        projectionFor(projections, "vdof_little_MCP", "in_abd")};
    for (std::size_t i = 0; i < 4; ++i)
    {
      if (!finger_projections[i].valid)
      {
        if (error) *error = "finger fusion outputs are not fully projected";
        return false;
      }
      node.outputs.push_back(fusionOutput(ports[i], finger_projections[i]));
    }
    result.fusion_nodes.push_back(node);
  }

  if (has(nodes, "fusion_thumb_cmc"))
  {
    XmlRpc::XmlRpcValue& spec = nodes["fusion_thumb_cmc"];
    RuntimeFusionNode node;
    node.name = "fusion_thumb_cmc";
    if (!isStruct(spec) || !has(spec, "type") || !asString(spec["type"], &node.type))
    {
      if (error) *error = "thumb fusion type is missing";
      return false;
    }

    if (node.type != "disabled")
    {
      node.inputs.push_back(fusionInput("rotation", "G_ThumbRotate"));
      node.inputs.push_back(fusionInput("abduction", "G_ThumbAb"));
      if (has(spec, "parameters") && isStruct(spec["parameters"]))
      {
        XmlRpc::XmlRpcValue& params = spec["parameters"];
        if (has(params, "rotation_flex_gain") &&
            !asDouble(params["rotation_flex_gain"], &node.parameters.rotation_flex_gain))
        {
          if (error) *error = "thumb rotation_flex_gain must be numeric";
          return false;
        }
        if (has(params, "rotation_abd_gain") &&
            !asDouble(params["rotation_abd_gain"], &node.parameters.rotation_abd_gain))
        {
          if (error) *error = "thumb rotation_abd_gain must be numeric";
          return false;
        }
        if (has(params, "rotation_limit_deg") &&
            !asDouble(params["rotation_limit_deg"], &node.parameters.rotation_limit_deg))
        {
          if (error) *error = "thumb rotation_limit_deg must be numeric";
          return false;
        }
      }

      const RuntimeFusionProjection thumb_flex =
          projectionFor(projections, "vdof_thumb_CMC", "in_flex");
      const RuntimeFusionProjection thumb_abd =
          projectionFor(projections, "vdof_thumb_CMC", "in_abd");
      if (!thumb_flex.valid || !thumb_abd.valid)
      {
        if (error) *error = "thumb fusion's projected flex/abduction outputs are incomplete";
        return false;
      }

      node.outputs.push_back(fusionOutput("cmc_flex", thumb_flex));
      node.outputs.push_back(fusionOutput("cmc_abd", thumb_abd));

      // The kernel computes semantic CMC rotation as well.  It is deliberately
      // not projected until the target hand model exposes that semantic/model
      // axis.  The semantic output port nevertheless exists in the registry.
      result.fusion_nodes.push_back(node);
    }
  }


  *definition = result;
  return true;
}

static RuntimeFusionPortDirection parsePortDirection(const std::string& direction)
{
  if (direction == "input") return FUSION_PORT_INPUT;
  if (direction == "output") return FUSION_PORT_OUTPUT;
  return FUSION_PORT_DIRECTION_INVALID;
}

static bool parseSchema3FusionPorts(XmlRpc::XmlRpcValue& spec,
                                    RuntimeFusionNode* node,
                                    std::string* error)
{
  if (!has(spec, "ports") || !isArray(spec["ports"]))
  {
    if (error) *error = "schema-3 fusion node '" + node->name + "' has no persistent ports array";
    return false;
  }
  XmlRpc::XmlRpcValue& ports = spec["ports"];
  for (int i = 0; i < ports.size(); ++i)
  {
    XmlRpc::XmlRpcValue& p = ports[i];
    if (!isStruct(p) || !has(p, "id") || !has(p, "direction"))
    {
      if (error) *error = "schema-3 fusion node '" + node->name + "' contains an invalid port declaration";
      return false;
    }
    RuntimeFusionPort port;
    std::string direction;
    if (!asString(p["id"], &port.id) || !asString(p["direction"], &direction))
    {
      if (error) *error = "schema-3 fusion port id/direction must be strings";
      return false;
    }
    port.direction = parsePortDirection(direction);
    if (port.direction == FUSION_PORT_DIRECTION_INVALID)
    {
      if (error) *error = "schema-3 fusion port has invalid direction: " + direction;
      return false;
    }
    if (has(p, "semantic") && !asString(p["semantic"], &port.semantic))
    {
      if (error) *error = "schema-3 fusion port semantic must be a string";
      return false;
    }
    if (has(p, "signal_kind") && !asString(p["signal_kind"], &port.signal_kind))
    {
      if (error) *error = "schema-3 fusion port signal_kind must be a string";
      return false;
    }
    if (has(p, "unit") && !asString(p["unit"], &port.unit))
    {
      if (error) *error = "schema-3 fusion port unit must be a string";
      return false;
    }
    if (has(p, "label") && !asString(p["label"], &port.display_label))
    {
      if (error) *error = "schema-3 fusion port label must be a string";
      return false;
    }
    node->ports.push_back(port);
  }
  return true;
}

static bool parseSchema3Parameters(XmlRpc::XmlRpcValue& spec,
                                   RuntimeFusionNode* node,
                                   std::string* error)
{
  if (!has(spec, "parameters")) return true;
  if (!isStruct(spec["parameters"]))
  {
    if (error) *error = "schema-3 fusion parameters must be a dictionary";
    return false;
  }
  XmlRpc::XmlRpcValue& params = spec["parameters"];
  if (has(params, "legacy_mode") && !asBool(params["legacy_mode"], &node->parameters.legacy_mode))
  {
    if (error) *error = "fusion legacy_mode must be boolean";
    return false;
  }
  if (has(params, "limit_deg") && !asDouble(params["limit_deg"], &node->parameters.limit_deg))
  {
    if (error) *error = "fusion limit_deg must be numeric";
    return false;
  }
  if (has(params, "rotation_flex_gain") &&
      !asDouble(params["rotation_flex_gain"], &node->parameters.rotation_flex_gain))
  {
    if (error) *error = "fusion rotation_flex_gain must be numeric";
    return false;
  }
  if (has(params, "rotation_abd_gain") &&
      !asDouble(params["rotation_abd_gain"], &node->parameters.rotation_abd_gain))
  {
    if (error) *error = "fusion rotation_abd_gain must be numeric";
    return false;
  }
  if (has(params, "rotation_limit_deg") &&
      !asDouble(params["rotation_limit_deg"], &node->parameters.rotation_limit_deg))
  {
    if (error) *error = "fusion rotation_limit_deg must be numeric";
    return false;
  }
  return true;
}

static bool loadSchema3(XmlRpc::XmlRpcValue root,
                        const std::vector<std::string>& model_output_names,
                        RuntimeGraphDefinition* definition,
                        std::string* error)
{
  std::string kind, scope;
  if (!has(root, "kind") || !asString(root["kind"], &kind) || kind != "rbm_posture_mapping" ||
      !has(root, "scope") || !asString(root["scope"], &scope) || scope != "semantic_mapping_v1")
  {
    if (error) *error = "unexpected MappingGraph kind/scope";
    return false;
  }
  if (!has(root, "nodes") || !isStruct(root["nodes"]))
  {
    if (error) *error = "MappingGraph nodes dictionary is missing";
    return false;
  }
  if (!has(root, "edges") || !isArray(root["edges"]))
  {
    if (error) *error = "MappingGraph edges array is missing";
    return false;
  }
  if (!has(root, "model_projection") || !isStruct(root["model_projection"]) ||
      !has(root["model_projection"], "outputs") || !isStruct(root["model_projection"]["outputs"]))
  {
    if (error) *error = "MappingGraph model_projection.outputs is missing";
    return false;
  }

  RuntimeGraphDefinition result;
  result.output_count = model_output_names.size();
  result.output_names = model_output_names;
  std::map<std::string, std::size_t> output_indices;
  for (std::size_t i = 0; i < model_output_names.size(); ++i) output_indices[model_output_names[i]] = i;

  XmlRpc::XmlRpcValue& nodes = root["nodes"];
  std::map<std::string, std::string> roles;
  std::map<std::string, std::size_t> fusion_indices;

  // D136: node role is explicit.  Fusion node count and identities are not
  // hard-coded; new draft or registered fusion instances may be added freely.
  for (XmlRpc::XmlRpcValue::ValueStruct::iterator it = nodes.begin(); it != nodes.end(); ++it)
  {
    const std::string node_name = it->first;
    XmlRpc::XmlRpcValue& spec = it->second;
    if (!isStruct(spec) || !has(spec, "role"))
    {
      if (error) *error = "schema-3 node lacks explicit role: " + node_name;
      return false;
    }
    std::string role;
    if (!asString(spec["role"], &role) || (role != "sensor" && role != "fusion" && role != "vdof"))
    {
      if (error) *error = "schema-3 node has unsupported role: " + node_name;
      return false;
    }
    roles[node_name] = role;
    if (role != "fusion") continue;

    RuntimeFusionNode node;
    node.name = node_name;
    std::string status = "active";
    if (has(spec, "status") && !asString(spec["status"], &status))
    {
      if (error) *error = "schema-3 fusion status must be a string";
      return false;
    }
    if (status == "draft") node.draft = true;
    else if (status == "active") node.draft = false;
    else
    {
      if (error) *error = "schema-3 fusion status must be active or draft";
      return false;
    }

    if (has(spec, "implementation"))
    {
      if (!asString(spec["implementation"], &node.type))
      {
        if (error) *error = "schema-3 fusion implementation must be a string";
        return false;
      }
    }
    else if (has(spec, "type"))  // transitional convenience
    {
      if (!asString(spec["type"], &node.type))
      {
        if (error) *error = "schema-3 fusion type must be a string";
        return false;
      }
    }
    else if (node.draft)
    {
      node.type = "unconfigured_static";
    }
    else
    {
      if (error) *error = "active schema-3 fusion node has no implementation: " + node_name;
      return false;
    }

    if (!parseSchema3FusionPorts(spec, &node, error) ||
        !parseSchema3Parameters(spec, &node, error))
      return false;

    fusion_indices[node_name] = result.fusion_nodes.size();
    result.fusion_nodes.push_back(node);
  }

  std::map<std::string, RuntimeFusionProjection> projections;
  XmlRpc::XmlRpcValue& outputs = root["model_projection"]["outputs"];
  for (XmlRpc::XmlRpcValue::ValueStruct::iterator it = outputs.begin(); it != outputs.end(); ++it)
  {
    std::map<std::string, std::size_t>::const_iterator output_index = output_indices.find(it->first);
    if (output_index == output_indices.end()) continue;
    XmlRpc::XmlRpcValue& spec = it->second;
    if (!isStruct(spec) || !has(spec, "from") || !isStruct(spec["from"])) continue;
    std::string node, port;
    if (!nodePort(spec["from"], &node, &port)) continue;
    double gain = 1.0;
    if (has(spec, "gain") && !asDouble(spec["gain"], &gain))
    {
      if (error) *error = "model_projection gain is not finite/numeric";
      return false;
    }
    RuntimeFusionProjection projection;
    projection.valid = true;
    projection.output_index = output_index->second;
    projection.gain = gain;
    projections[key(node, port)] = projection;
  }

  XmlRpc::XmlRpcValue& edges = root["edges"];
  for (int i = 0; i < edges.size(); ++i)
  {
    XmlRpc::XmlRpcValue& edge = edges[i];
    if (!isStruct(edge) || !has(edge, "from") || !has(edge, "to"))
    {
      if (error) *error = "MappingGraph contains an invalid edge object";
      return false;
    }
    std::string source, source_port, target, target_port;
    if (!nodePort(edge["from"], &source, &source_port) ||
        !nodePort(edge["to"], &target, &target_port))
    {
      if (error) *error = "MappingGraph edge lacks named nodes/ports";
      return false;
    }
    if (!roles.count(source) || !roles.count(target))
    {
      if (error) *error = "MappingGraph edge references an unknown node";
      return false;
    }

    const std::string& source_role = roles[source];
    const std::string& target_role = roles[target];
    if (source_role == "sensor" && target_role == "vdof")
    {
      RuntimeFusionProjection projection = projectionFor(projections, target, target_port);
      if (!projection.valid)
      {
        // Schema-3 is a semantic mapping graph, not a declaration that every
        // semantic DoF is exposed by this particular hand model.  Preserve
        // such edges in the persisted graph and simply omit them from this
        // model-specific runtime projection (same policy as schema-2 and the
        // GUI live-preview adapter).
        continue;
      }
      double weight = 1.0;
      if (has(edge, "weight") && !asDouble(edge["weight"], &weight))
      {
        if (error) *error = "MappingGraph direct-edge weight is not finite/numeric";
        return false;
      }
      RuntimeDirectEdge direct = {source, projection.output_index, weight * projection.gain};
      result.direct_edges.push_back(direct);
      continue;
    }

    if (source_role == "sensor" && target_role == "fusion")
    {
      RuntimeFusionInput input;
      input.port_id = target_port;
      input.sensor = source;
      result.fusion_nodes[fusion_indices[target]].inputs.push_back(input);
      continue;
    }

    if (source_role == "fusion" && target_role == "vdof")
    {
      RuntimeFusionProjection projection = projectionFor(projections, target, target_port);
      if (!projection.valid)
      {
        // A registered fusion may expose a semantic output (for example thumb
        // CMC rotation) that the current URDF/model cannot consume.  The edge
        // remains first-class graph state but is not instantiated as a runtime
        // output until a matching model projection exists.
        continue;
      }
      RuntimeFusionOutput output;
      output.port_id = source_port;
      output.projection = projection;
      result.fusion_nodes[fusion_indices[source]].outputs.push_back(output);
      continue;
    }

    // Initial graph depth remains intentionally shallow.  In particular,
    // fusion-to-fusion execution is not introduced by the editor schema.
    if (error) *error = "schema-3 edge topology is not supported (allowed: sensor->vdof, sensor->fusion, fusion->vdof)";
    return false;
  }

  *definition = result;
  return true;
}

bool loadRuntimeGraphFromXmlRpc(XmlRpc::XmlRpcValue root,
                                const std::vector<std::string>& model_output_names,
                                RuntimeGraphDefinition* definition,
                                std::string* error)
{
  if (!definition)
  {
    if (error) *error = "runtime graph definition pointer is null";
    return false;
  }
  if (!isStruct(root) || !has(root, "schema_version") ||
      root["schema_version"].getType() != XmlRpc::XmlRpcValue::TypeInt)
  {
    if (error) *error = "MappingGraph schema_version is missing/invalid";
    return false;
  }
  const int schema = static_cast<int>(root["schema_version"]);
  if (schema == 2) return loadSchema2(root, model_output_names, definition, error);
  if (schema == 3) return loadSchema3(root, model_output_names, definition, error);
  if (error) *error = "runtime MappingGraph supports schema_version 2 or 3";
  return false;
}

}  // namespace mapping
}  // namespace sr_remappers
