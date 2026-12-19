/*
 * Copyright 2026 Gereon Buescher
 * Copyright 2026 Robomantic
 * SPDX-License-Identifier: GPL-2.0-only
 */
#include "sr_remappers/static_fusion_kernel.h"

#include <cmath>

#include "sr_remappers/abduction_fusion.h"
#include "sr_remappers/thumb_fusion.h"

namespace sr_remappers
{
namespace fusion
{
namespace
{

bool finite(double value)
{
  return std::isfinite(value);
}

StaticFusionPortDescriptor port(const char* name, const char* label)
{
  return StaticFusionPortDescriptor(name, "angle", "deg", label);
}

void setAbductionDescriptor(StaticFusionDescriptor* descriptor,
                            StaticFusionKind kind,
                            const std::string& type_name)
{
  *descriptor = StaticFusionDescriptor();
  descriptor->kind = kind;
  descriptor->type_name = type_name;
  descriptor->input_ports.push_back(port("index_middle_abd", "Index-middle relative abduction"));
  descriptor->input_ports.push_back(port("middle_ring_abd", "Middle-ring relative abduction"));
  descriptor->input_ports.push_back(port("ring_little_abd", "Ring-little relative abduction"));
  descriptor->output_ports.push_back(port("index_mcp_abd", "Index MCP abduction"));
  descriptor->output_ports.push_back(port("middle_mcp_abd", "Middle MCP abduction"));
  descriptor->output_ports.push_back(port("ring_mcp_abd", "Ring MCP abduction"));
  descriptor->output_ports.push_back(port("little_mcp_abd", "Little MCP abduction"));
  descriptor->input_count = descriptor->input_ports.size();
  descriptor->output_count = descriptor->output_ports.size();
}

void setThumbDescriptor(StaticFusionDescriptor* descriptor,
                        StaticFusionKind kind,
                        const std::string& type_name)
{
  *descriptor = StaticFusionDescriptor();
  descriptor->kind = kind;
  descriptor->type_name = type_name;
  descriptor->input_ports.push_back(port("rotation", "Thumb base rotation sensor"));
  descriptor->input_ports.push_back(port("abduction", "Thumb base abduction sensor"));
  descriptor->output_ports.push_back(port("cmc_flex", "Thumb CMC flexion"));
  descriptor->output_ports.push_back(port("cmc_abd", "Thumb CMC abduction"));
  descriptor->output_ports.push_back(port("cmc_rot", "Thumb CMC rotation"));
  descriptor->input_count = descriptor->input_ports.size();
  descriptor->output_count = descriptor->output_ports.size();
}

bool portIndex(const std::vector<StaticFusionPortDescriptor>& ports,
               const std::string& port_name,
               std::size_t* index,
               const char* direction,
               std::string* error)
{
  if (!index)
  {
    if (error) *error = std::string("static fusion ") + direction + " port index pointer is null";
    return false;
  }
  for (std::size_t i = 0; i < ports.size(); ++i)
  {
    if (ports[i].name == port_name)
    {
      *index = i;
      return true;
    }
  }
  if (error) *error = std::string("unknown static fusion ") + direction + " port: " + port_name;
  return false;
}

}  // namespace

bool resolveStaticFusion(const std::string& type_name,
                         StaticFusionDescriptor* descriptor,
                         std::string* error)
{
  if (!descriptor)
  {
    if (error) *error = "static fusion descriptor pointer is null";
    return false;
  }

  if (type_name == AbductionFusion::historical_type_name())
  {
    setAbductionDescriptor(descriptor, STATIC_FUSION_ABDUCTION_HISTORICAL, type_name);
    return true;
  }
  if (type_name == AbductionFusion::elastic_chain_type_name())
  {
    setAbductionDescriptor(descriptor, STATIC_FUSION_ABDUCTION_ELASTIC_CHAIN, type_name);
    return true;
  }
  if (type_name == ThumbFusion::neutral_prior_type_name())
  {
    setThumbDescriptor(descriptor, STATIC_FUSION_THUMB_NEUTRAL, type_name);
    return true;
  }
  if (type_name == ThumbFusion::opposition_type_name())
  {
    setThumbDescriptor(descriptor, STATIC_FUSION_THUMB_OPPOSITION, type_name);
    return true;
  }

  if (error) *error = "unsupported static fusion type: " + type_name;
  *descriptor = StaticFusionDescriptor();
  return false;
}

bool staticFusionInputPortIndex(const StaticFusionDescriptor& descriptor,
                                const std::string& port_name,
                                std::size_t* index,
                                std::string* error)
{
  return portIndex(descriptor.input_ports, port_name, index, "input", error);
}

bool staticFusionOutputPortIndex(const StaticFusionDescriptor& descriptor,
                                 const std::string& port_name,
                                 std::size_t* index,
                                 std::string* error)
{
  return portIndex(descriptor.output_ports, port_name, index, "output", error);
}

bool validateStaticFusion(const StaticFusionDescriptor& descriptor,
                          const StaticFusionParameters& parameters,
                          std::string* error)
{
  if (descriptor.kind == STATIC_FUSION_INVALID ||
      descriptor.input_count == 0 || descriptor.output_count == 0 ||
      descriptor.input_count != descriptor.input_ports.size() ||
      descriptor.output_count != descriptor.output_ports.size() ||
      descriptor.input_count > STATIC_FUSION_MAX_ARITY ||
      descriptor.output_count > STATIC_FUSION_MAX_ARITY)
  {
    if (error) *error = "static fusion descriptor is invalid";
    return false;
  }

  if (descriptor.kind == STATIC_FUSION_ABDUCTION_HISTORICAL ||
      descriptor.kind == STATIC_FUSION_ABDUCTION_ELASTIC_CHAIN)
  {
    if (!finite(parameters.limit_deg) || parameters.limit_deg < 0.0)
    {
      if (error) *error = "abduction fusion limit_deg must be finite and non-negative";
      return false;
    }
  }

  if (descriptor.kind == STATIC_FUSION_THUMB_OPPOSITION)
  {
    if (!finite(parameters.rotation_flex_gain) ||
        !finite(parameters.rotation_abd_gain) ||
        !finite(parameters.rotation_limit_deg) ||
        parameters.rotation_limit_deg < 0.0)
    {
      if (error) *error = "thumb fusion gains/limit must be finite and limit non-negative";
      return false;
    }
  }

  return true;
}

bool evaluateStaticFusion(const StaticFusionDescriptor& descriptor,
                          const double* inputs,
                          std::size_t input_count,
                          const StaticFusionParameters& parameters,
                          double* outputs,
                          std::size_t output_capacity,
                          std::string* error)
{
  if (!inputs || !outputs)
  {
    if (error) *error = "static fusion input/output pointer is null";
    return false;
  }
  if (input_count != descriptor.input_count || output_capacity < descriptor.output_count)
  {
    if (error) *error = "static fusion arity/capacity mismatch";
    return false;
  }
  if (!validateStaticFusion(descriptor, parameters, error)) return false;

  switch (descriptor.kind)
  {
    case STATIC_FUSION_ABDUCTION_HISTORICAL:
    case STATIC_FUSION_ABDUCTION_ELASTIC_CHAIN:
    {
      const AbductionFusionOutput fused = AbductionFusion::compute(
          descriptor.type_name,
          inputs[0], inputs[1], inputs[2],
          parameters.limit_deg, parameters.legacy_mode);
      outputs[0] = fused.index_mcp_abd;
      outputs[1] = fused.middle_mcp_abd;
      outputs[2] = fused.ring_mcp_abd;
      outputs[3] = fused.little_mcp_abd;
      return true;
    }

    case STATIC_FUSION_THUMB_NEUTRAL:
    case STATIC_FUSION_THUMB_OPPOSITION:
    {
      ThumbFusionParameters thumb;
      thumb.rotation_flex_gain = parameters.rotation_flex_gain;
      thumb.rotation_abd_gain = parameters.rotation_abd_gain;
      thumb.rotation_limit_deg = parameters.rotation_limit_deg;
      const ThumbFusionOutput fused = ThumbFusion::compute(
          descriptor.type_name, inputs[0], inputs[1], thumb);
      outputs[0] = fused.cmc_flex;
      outputs[1] = fused.cmc_abd;
      outputs[2] = fused.cmc_rot;
      return true;
    }

    default:
      if (error) *error = "static fusion kind is unresolved";
      return false;
  }
}

}  // namespace fusion
}  // namespace sr_remappers
