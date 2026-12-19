/*
 * Copyright 2026 Gereon Buescher
 * Copyright 2026 Robomantic
 * SPDX-License-Identifier: GPL-2.0-only
 */
#include "sr_remappers/posture_mapping_runtime.h"

#include <cmath>
#include <limits>
#include <map>
#include <set>

namespace sr_remappers
{
namespace mapping
{
namespace
{

const RuntimeFusionPort* fusionPortById(const RuntimeFusionNode& node,
                                        const std::string& id)
{
  for (std::size_t i = 0; i < node.ports.size(); ++i)
    if (node.ports[i].id == id) return &node.ports[i];
  return 0;
}

bool validatePersistentPorts(const RuntimeFusionNode& node,
                             const sr_remappers::fusion::StaticFusionDescriptor* descriptor,
                             std::string* error)
{
  if (node.ports.empty()) return true;  // D135 compatibility representation.

  std::set<std::string> ids;
  std::set<std::string> input_semantics;
  std::set<std::string> output_semantics;

  for (std::size_t i = 0; i < node.ports.size(); ++i)
  {
    const RuntimeFusionPort& port = node.ports[i];
    if (port.id.empty())
    {
      if (error) *error = "fusion node '" + node.name + "' has a persistent port without stable id";
      return false;
    }
    if (!ids.insert(port.id).second)
    {
      if (error) *error = "fusion node '" + node.name + "' repeats persistent port id: " + port.id;
      return false;
    }
    if (port.direction != FUSION_PORT_INPUT && port.direction != FUSION_PORT_OUTPUT)
    {
      if (error) *error = "fusion node '" + node.name + "' has a port with invalid direction: " + port.id;
      return false;
    }

    // Draft ports are allowed to be semantically unassigned.  Once assigned,
    // semantic names must still be unique within each direction so a later
    // implementation cannot acquire ambiguous bindings.
    if (!port.semantic.empty())
    {
      std::set<std::string>& semantics =
          (port.direction == FUSION_PORT_INPUT) ? input_semantics : output_semantics;
      if (!semantics.insert(port.semantic).second)
      {
        if (error) *error = "fusion node '" + node.name + "' repeats semantic port: " + port.semantic;
        return false;
      }
    }
  }

  if (!descriptor) return true;  // Draft/interface-only validation.

  if (node.ports.size() != descriptor->input_count + descriptor->output_count)
  {
    if (error) *error = "fusion node '" + node.name + "' persistent port count does not match implementation '" +
                        descriptor->type_name + "'";
    return false;
  }

  // An executable node has a complete one-to-one assignment between stable
  // instance ports and the registered implementation's semantic interface.
  for (std::size_t i = 0; i < node.ports.size(); ++i)
  {
    const RuntimeFusionPort& port = node.ports[i];
    if (port.semantic.empty())
    {
      if (error) *error = "fusion node '" + node.name + "' executable port has no semantic assignment: " + port.id;
      return false;
    }
    std::size_t ignored = 0;
    std::string fusion_error;
    const bool known = (port.direction == FUSION_PORT_INPUT)
        ? sr_remappers::fusion::staticFusionInputPortIndex(*descriptor, port.semantic, &ignored, &fusion_error)
        : sr_remappers::fusion::staticFusionOutputPortIndex(*descriptor, port.semantic, &ignored, &fusion_error);
    if (!known)
    {
      if (error) *error = "fusion node '" + node.name + "' persistent port '" + port.id + "': " + fusion_error;
      return false;
    }
  }

  if (input_semantics.size() != descriptor->input_count ||
      output_semantics.size() != descriptor->output_count)
  {
    if (error) *error = "fusion node '" + node.name + "' does not assign every implementation port exactly once";
    return false;
  }
  return true;
}

bool semanticInputPort(const RuntimeFusionNode& node,
                       const RuntimeFusionInput& input,
                       std::string* semantic,
                       std::string* error)
{
  if (node.ports.empty())
  {
    if (input.port.empty())
    {
      if (error) *error = "fusion node '" + node.name + "' has an empty input semantic port";
      return false;
    }
    *semantic = input.port;
    return true;
  }

  if (input.port_id.empty())
  {
    if (error) *error = "fusion node '" + node.name + "' connected input has no stable port id";
    return false;
  }
  const RuntimeFusionPort* port = fusionPortById(node, input.port_id);
  if (!port)
  {
    if (error) *error = "fusion node '" + node.name + "' input references unknown persistent port id: " + input.port_id;
    return false;
  }
  if (port->direction != FUSION_PORT_INPUT)
  {
    if (error) *error = "fusion node '" + node.name + "' input connection targets an output port: " + input.port_id;
    return false;
  }
  if (port->semantic.empty())
  {
    if (error) *error = "fusion node '" + node.name + "' input port is not semantically assigned: " + input.port_id;
    return false;
  }
  *semantic = port->semantic;
  return true;
}

bool semanticOutputPort(const RuntimeFusionNode& node,
                        const RuntimeFusionOutput& output,
                        std::string* semantic,
                        std::string* error)
{
  if (node.ports.empty())
  {
    if (output.port.empty())
    {
      if (error) *error = "fusion node '" + node.name + "' has an empty output semantic port";
      return false;
    }
    *semantic = output.port;
    return true;
  }

  if (output.port_id.empty())
  {
    if (error) *error = "fusion node '" + node.name + "' connected output has no stable port id";
    return false;
  }
  const RuntimeFusionPort* port = fusionPortById(node, output.port_id);
  if (!port)
  {
    if (error) *error = "fusion node '" + node.name + "' output references unknown persistent port id: " + output.port_id;
    return false;
  }
  if (port->direction != FUSION_PORT_OUTPUT)
  {
    if (error) *error = "fusion node '" + node.name + "' output connection starts at an input port: " + output.port_id;
    return false;
  }
  if (port->semantic.empty())
  {
    if (error) *error = "fusion node '" + node.name + "' output port is not semantically assigned: " + output.port_id;
    return false;
  }
  *semantic = port->semantic;
  return true;
}

}  // namespace

MappingPublishSource selectMappingPublishSource(bool authority_enabled,
                                                bool graph_output_valid,
                                                std::size_t graph_output_size,
                                                std::size_t legacy_output_size)
{
  if (authority_enabled && graph_output_valid && legacy_output_size > 0 &&
      graph_output_size == legacy_output_size)
    return MAPPING_PUBLISH_GRAPH;
  return MAPPING_PUBLISH_LEGACY;
}

bool mappingGraphAuthoritySampleValid(bool graph_output_valid)
{
  return graph_output_valid;
}

bool mappingGraphOperatorPreviewEffective(bool requested,
                                          bool lease_valid,
                                          bool authority_enabled,
                                          bool runtime_configured,
                                          int requested_generation,
                                          int loaded_generation)
{
  return requested && lease_valid && authority_enabled && runtime_configured &&
         requested_generation == loaded_generation;
}

RuntimeGraphDefinition::RuntimeGraphDefinition()
  : output_count(0)
{}

PostureMappingRuntime::PostureMappingRuntime()
  : configured_(false), bound_(false)
{}

bool PostureMappingRuntime::configure(const RuntimeGraphDefinition& definition,
                                      std::string* error)
{
  if (definition.output_count == 0 || definition.output_names.size() != definition.output_count)
  {
    if (error) *error = "mapping graph output catalogue is empty/inconsistent";
    return false;
  }

  // D143A output ownership: direct sensor contributions may accumulate on one
  // output, but a fusion output is exclusive.  This prevents the evaluator's
  // later fusion assignment from silently overwriting an accumulated direct
  // result (or another fusion result).
  enum OutputOwner { OUTPUT_UNOWNED = 0, OUTPUT_DIRECT = 1, OUTPUT_FUSION = 2 };
  std::vector<int> output_owners(definition.output_count, OUTPUT_UNOWNED);
  for (std::size_t i = 0; i < definition.direct_edges.size(); ++i)
  {
    const RuntimeDirectEdge& edge = definition.direct_edges[i];
    if (edge.sensor.empty() || edge.output_index >= definition.output_count || !std::isfinite(edge.weight))
    {
      if (error) *error = "mapping graph contains an invalid direct edge";
      return false;
    }
    output_owners[edge.output_index] = OUTPUT_DIRECT;  // multiple direct inputs are additive by design
  }

  std::set<std::string> fusion_names;
  for (std::size_t i = 0; i < definition.fusion_nodes.size(); ++i)
  {
    const RuntimeFusionNode& node = definition.fusion_nodes[i];
    if (node.name.empty())
    {
      if (error) *error = "mapping graph contains an unnamed fusion node";
      return false;
    }
    if (!fusion_names.insert(node.name).second)
    {
      if (error) *error = "mapping graph repeats fusion node identity: " + node.name;
      return false;
    }

    if (node.draft)
    {
      if (!validatePersistentPorts(node, 0, error)) return false;
      if (!node.inputs.empty() || !node.outputs.empty())
      {
        if (error) *error = "draft fusion node '" + node.name +
                            "' is connected and cannot become runtime-authoritative";
        return false;
      }
      continue;  // Unconnected draft is editor metadata only.
    }

    if (node.type.empty())
    {
      if (error) *error = "mapping graph contains an executable fusion node without implementation type";
      return false;
    }

    sr_remappers::fusion::StaticFusionDescriptor descriptor;
    std::string fusion_error;
    if (!sr_remappers::fusion::resolveStaticFusion(node.type, &descriptor, &fusion_error))
    {
      if (error) *error = "fusion node '" + node.name + "': " + fusion_error;
      return false;
    }
    if (!sr_remappers::fusion::validateStaticFusion(descriptor, node.parameters, &fusion_error))
    {
      if (error) *error = "fusion node '" + node.name + "': " + fusion_error;
      return false;
    }
    if (!validatePersistentPorts(node, &descriptor, error)) return false;

    if (node.inputs.size() != descriptor.input_count)
    {
      if (error) *error = "fusion node '" + node.name + "' input arity does not match type '" + node.type + "'";
      return false;
    }
    std::vector<bool> input_seen(descriptor.input_count, false);
    std::set<std::string> connected_input_ids;
    for (std::size_t j = 0; j < node.inputs.size(); ++j)
    {
      const RuntimeFusionInput& in = node.inputs[j];
      if (in.sensor.empty())
      {
        if (error) *error = "fusion node '" + node.name + "' has an empty input sensor identity";
        return false;
      }
      if (!node.ports.empty() && !connected_input_ids.insert(in.port_id).second)
      {
        if (error) *error = "fusion node '" + node.name + "' connects persistent input port more than once: " + in.port_id;
        return false;
      }
      std::string semantic;
      if (!semanticInputPort(node, in, &semantic, error)) return false;
      std::size_t port_index = 0;
      if (!sr_remappers::fusion::staticFusionInputPortIndex(descriptor, semantic, &port_index, &fusion_error))
      {
        if (error) *error = "fusion node '" + node.name + "': " + fusion_error;
        return false;
      }
      if (input_seen[port_index])
      {
        if (error) *error = "fusion node '" + node.name + "' binds input port more than once: " + semantic;
        return false;
      }
      input_seen[port_index] = true;
    }
    for (std::size_t j = 0; j < input_seen.size(); ++j)
    {
      if (!input_seen[j])
      {
        if (error)
          *error = "fusion node '" + node.name +
                   "' is missing required input port: " + descriptor.input_ports[j].name;
        return false;
      }
    }

    if (node.outputs.empty())
    {
      if (error) *error = "fusion node '" + node.name + "' has no projected outputs";
      return false;
    }
    std::vector<bool> output_seen(descriptor.output_count, false);
    std::set<std::string> connected_output_ids;
    for (std::size_t j = 0; j < node.outputs.size(); ++j)
    {
      const RuntimeFusionOutput& out = node.outputs[j];
      if (!out.projection.valid ||
          out.projection.output_index >= definition.output_count ||
          !std::isfinite(out.projection.gain))
      {
        if (error) *error = "fusion node '" + node.name + "' contains an invalid output projection";
        return false;
      }
      const std::size_t owned_output = out.projection.output_index;
      if (output_owners[owned_output] == OUTPUT_DIRECT)
      {
        if (error) *error = "mapping graph output '" + definition.output_names[owned_output] +
                            "' mixes direct-edge accumulation with fusion ownership";
        return false;
      }
      if (output_owners[owned_output] == OUTPUT_FUSION)
      {
        if (error) *error = "mapping graph output '" + definition.output_names[owned_output] +
                            "' has more than one fusion owner";
        return false;
      }
      output_owners[owned_output] = OUTPUT_FUSION;
      if (!node.ports.empty() && !connected_output_ids.insert(out.port_id).second)
      {
        if (error) *error = "fusion node '" + node.name + "' connects persistent output port more than once: " + out.port_id;
        return false;
      }
      std::string semantic;
      if (!semanticOutputPort(node, out, &semantic, error)) return false;
      std::size_t port_index = 0;
      if (!sr_remappers::fusion::staticFusionOutputPortIndex(descriptor, semantic, &port_index, &fusion_error))
      {
        if (error) *error = "fusion node '" + node.name + "': " + fusion_error;
        return false;
      }
      if (output_seen[port_index])
      {
        if (error) *error = "fusion node '" + node.name + "' projects output port more than once: " + semantic;
        return false;
      }
      output_seen[port_index] = true;
    }
  }

  definition_ = definition;
  configured_ = true;
  bound_ = false;
  bound_direct_edges_.clear();
  bound_fusion_nodes_.clear();
  bound_input_indices_.clear();
  return true;
}

bool PostureMappingRuntime::bindInputs(const std::vector<std::string>& input_names,
                                       std::string* error)
{
  if (!configured_)
  {
    if (error) *error = "mapping graph runtime is not configured";
    return false;
  }

  bound_input_indices_.clear();
  for (std::size_t i = 0; i < input_names.size(); ++i)
  {
    if (bound_input_indices_.count(input_names[i]))
    {
      if (error) *error = "duplicate calibrated sensor identity: " + input_names[i];
      return false;
    }
    bound_input_indices_[input_names[i]] = i;
  }

  bound_direct_edges_.clear();
  for (std::size_t i = 0; i < definition_.direct_edges.size(); ++i)
  {
    const RuntimeDirectEdge& edge = definition_.direct_edges[i];
    std::map<std::string, std::size_t>::const_iterator found = bound_input_indices_.find(edge.sensor);
    if (found == bound_input_indices_.end())
    {
      if (error) *error = "mapping graph input sensor is absent from calibrated JointState: " + edge.sensor;
      return false;
    }
    BoundDirectEdge bound = {found->second, edge.output_index, edge.weight};
    bound_direct_edges_.push_back(bound);
  }

  bound_fusion_nodes_.clear();
  for (std::size_t i = 0; i < definition_.fusion_nodes.size(); ++i)
  {
    const RuntimeFusionNode& node = definition_.fusion_nodes[i];
    if (node.draft) continue;  // configure() already proved it is disconnected.

    BoundFusionNode bound;
    bound.name = node.name;
    bound.parameters = node.parameters;

    std::string fusion_error;
    if (!sr_remappers::fusion::resolveStaticFusion(node.type, &bound.descriptor, &fusion_error))
    {
      if (error) *error = "fusion node '" + node.name + "': " + fusion_error;
      return false;
    }

    const std::size_t invalid_index = std::numeric_limits<std::size_t>::max();
    bound.input_indices.assign(bound.descriptor.input_count, invalid_index);
    for (std::size_t j = 0; j < node.inputs.size(); ++j)
    {
      std::string semantic;
      if (!semanticInputPort(node, node.inputs[j], &semantic, error)) return false;
      std::size_t port_index = 0;
      if (!sr_remappers::fusion::staticFusionInputPortIndex(
              bound.descriptor, semantic, &port_index, &fusion_error))
      {
        if (error) *error = "fusion node '" + node.name + "': " + fusion_error;
        return false;
      }
      std::map<std::string, std::size_t>::const_iterator found =
          bound_input_indices_.find(node.inputs[j].sensor);
      if (found == bound_input_indices_.end())
      {
        if (error) *error = "fusion node '" + node.name + "' input sensor is absent: " + node.inputs[j].sensor;
        return false;
      }
      bound.input_indices[port_index] = found->second;
    }
    for (std::size_t j = 0; j < bound.input_indices.size(); ++j)
    {
      if (bound.input_indices[j] == invalid_index)
      {
        if (error) *error = "fusion node '" + node.name + "' has an unresolved semantic input port";
        return false;
      }
    }

    for (std::size_t j = 0; j < node.outputs.size(); ++j)
    {
      std::string semantic;
      if (!semanticOutputPort(node, node.outputs[j], &semantic, error)) return false;
      std::size_t port_index = 0;
      if (!sr_remappers::fusion::staticFusionOutputPortIndex(
              bound.descriptor, semantic, &port_index, &fusion_error))
      {
        if (error) *error = "fusion node '" + node.name + "': " + fusion_error;
        return false;
      }
      BoundFusionOutput out;
      out.fusion_output_index = port_index;
      out.projection = node.outputs[j].projection;
      bound.outputs.push_back(out);
    }
    bound_fusion_nodes_.push_back(bound);
  }

  bound_ = true;
  return true;
}

bool PostureMappingRuntime::evaluate(const std::vector<double>& input,
                                     std::vector<double>* output,
                                     std::string* error) const
{
  if (!configured_ || !bound_)
  {
    if (error) *error = "mapping graph runtime is not configured/bound";
    return false;
  }
  if (!output)
  {
    if (error) *error = "mapping graph output pointer is null";
    return false;
  }

  output->assign(definition_.output_count, 0.0);
  for (std::size_t i = 0; i < bound_direct_edges_.size(); ++i)
  {
    const BoundDirectEdge& edge = bound_direct_edges_[i];
    if (edge.input_index >= input.size())
    {
      if (error) *error = "calibrated JointState position vector is shorter than its name vector";
      return false;
    }
    (*output)[edge.output_index] += input[edge.input_index] * edge.weight;
  }

  // Fusion arity is intentionally small.  Fixed stack buffers keep the live
  // callback allocation-free for fusion evaluation.
  double fusion_inputs[sr_remappers::fusion::STATIC_FUSION_MAX_ARITY];
  double fusion_outputs[sr_remappers::fusion::STATIC_FUSION_MAX_ARITY];

  for (std::size_t i = 0; i < bound_fusion_nodes_.size(); ++i)
  {
    const BoundFusionNode& node = bound_fusion_nodes_[i];
    for (std::size_t j = 0; j < node.input_indices.size(); ++j)
    {
      if (node.input_indices[j] >= input.size())
      {
        if (error) *error = "fusion node '" + node.name + "' input vector is shorter than its bound name vector";
        return false;
      }
      fusion_inputs[j] = input[node.input_indices[j]];
    }

    std::string fusion_error;
    if (!sr_remappers::fusion::evaluateStaticFusion(
            node.descriptor,
            fusion_inputs,
            node.input_indices.size(),
            node.parameters,
            fusion_outputs,
            sr_remappers::fusion::STATIC_FUSION_MAX_ARITY,
            &fusion_error))
    {
      if (error) *error = "fusion node '" + node.name + "': " + fusion_error;
      return false;
    }

    for (std::size_t j = 0; j < node.outputs.size(); ++j)
    {
      const BoundFusionOutput& out = node.outputs[j];
      (*output)[out.projection.output_index] =
          fusion_outputs[out.fusion_output_index] * out.projection.gain;
    }
  }

  return true;
}

}  // namespace mapping
}  // namespace sr_remappers
