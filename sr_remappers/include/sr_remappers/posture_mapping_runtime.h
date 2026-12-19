/*
 * Copyright 2026 Gereon Buescher
 * Copyright 2026 Robomantic
 * SPDX-License-Identifier: GPL-2.0-only
 */
#ifndef SR_REMAPPERS_POSTURE_MAPPING_RUNTIME_H_
#define SR_REMAPPERS_POSTURE_MAPPING_RUNTIME_H_

#include <cstddef>
#include <map>
#include <string>
#include <utility>
#include <vector>

#include "sr_remappers/static_fusion_kernel.h"

namespace sr_remappers
{
namespace mapping
{

enum MappingPublishSource
{
  MAPPING_PUBLISH_LEGACY = 0,
  MAPPING_PUBLISH_GRAPH = 1
};

/**
 * D133 guarded authority selector.  The graph may drive publication only
 * when authority is explicitly enabled and a complete graph output exists.
 * Every other state selects the already-computed legacy output.
 */
MappingPublishSource selectMappingPublishSource(bool authority_enabled,
                                                bool graph_output_valid,
                                                std::size_t graph_output_size,
                                                std::size_t legacy_output_size);

/**
 * Persistent MappingGraph authority sample gate.  Once graph authority is
 * enabled, legacy shadow comparison is diagnostic only: a deliberately edited
 * and activated graph is allowed to differ from the legacy .map.  Runtime
 * load/bind/evaluation and output-size guards remain mandatory.
 */
bool mappingGraphAuthoritySampleValid(bool graph_output_valid);

/** Return true only while a requested operator preview has a live lease and
 * the exact requested MappingGraph generation is loaded under graph authority. */
bool mappingGraphOperatorPreviewEffective(bool requested,
                                          bool lease_valid,
                                          bool authority_enabled,
                                          bool runtime_configured,
                                          int requested_generation,
                                          int loaded_generation);

struct RuntimeDirectEdge
{
  std::string sensor;
  std::size_t output_index;
  double weight;
};

struct RuntimeFusionProjection
{
  RuntimeFusionProjection() : valid(false), output_index(0), gain(1.0) {}
  bool valid;
  std::size_t output_index;
  double gain;
};

/** D136 persistent fusion-interface port direction. */
enum RuntimeFusionPortDirection
{
  FUSION_PORT_DIRECTION_INVALID = 0,
  FUSION_PORT_INPUT,
  FUSION_PORT_OUTPUT
};

/**
 * D136 persistent port owned by a fusion-node instance.
 *
 * `id` is the stable graph identity used by noodles/connections.  It must not
 * change when the display label changes.  `semantic` binds an executable port
 * to a registered fusion implementation (for example `rotation` or
 * `cmc_flex`).  Draft ports may leave `semantic` empty until the expert assigns
 * a computational purpose in the fusion editor.
 */
struct RuntimeFusionPort
{
  RuntimeFusionPort() : direction(FUSION_PORT_DIRECTION_INVALID) {}

  std::string id;
  RuntimeFusionPortDirection direction;
  std::string semantic;
  std::string signal_kind;
  std::string unit;
  std::string display_label;
};

/** One currently connected input port of a typed static fusion node. */
struct RuntimeFusionInput
{
  std::string port;     // D135 semantic name; kept for schema-2 compatibility.
  std::string port_id;  // D136 stable instance-port identity.
  std::string sensor;
};

/** One currently connected output port projected to the hand model. */
struct RuntimeFusionOutput
{
  std::string port;     // D135 semantic name; kept for schema-2 compatibility.
  std::string port_id;  // D136 stable instance-port identity.
  RuntimeFusionProjection projection;
};

/**
 * D134-D136 generic typed static fusion node.
 *
 * `ports` is the persistent node interface.  Connections may be removed while
 * ports remain.  `draft` nodes are editor-valid but deliberately non-
 * executable.  An unconnected draft may coexist with an authoritative graph;
 * a connected draft is rejected before runtime authority can be established.
 *
 * Empty `ports` retains the D135 compatibility representation in which
 * RuntimeFusionInput/Output::port directly names the registered semantic port.
 */
struct RuntimeFusionNode
{
  RuntimeFusionNode() : draft(false) {}

  std::string name;
  std::string type;
  bool draft;
  std::vector<RuntimeFusionPort> ports;
  std::vector<RuntimeFusionInput> inputs;
  sr_remappers::fusion::StaticFusionParameters parameters;
  std::vector<RuntimeFusionOutput> outputs;
};

struct RuntimeGraphDefinition
{
  RuntimeGraphDefinition();

  std::size_t output_count;
  std::vector<std::string> output_names;
  std::vector<RuntimeDirectEdge> direct_edges;
  std::vector<RuntimeFusionNode> fusion_nodes;
};

/**
 * Dependency-light compiled evaluator for the semantic posture MappingGraph.
 *
 * The YAML/ROS parameter parser is intentionally separated from this class.
 * After configuration the evaluator binds named physical sensor inputs once
 * and evaluates only precompiled indices/weights in the live callback.
 */
class PostureMappingRuntime
{
public:
  PostureMappingRuntime();

  bool configure(const RuntimeGraphDefinition& definition, std::string* error = 0);
  bool bindInputs(const std::vector<std::string>& input_names, std::string* error = 0);
  bool isConfigured() const { return configured_; }
  bool isBound() const { return bound_; }
  std::size_t outputCount() const { return definition_.output_count; }
  const std::vector<std::string>& outputNames() const { return definition_.output_names; }

  bool evaluate(const std::vector<double>& input,
                std::vector<double>* output,
                std::string* error = 0) const;

private:
  struct BoundDirectEdge
  {
    std::size_t input_index;
    std::size_t output_index;
    double weight;
  };

  struct BoundFusionOutput
  {
    std::size_t fusion_output_index;
    RuntimeFusionProjection projection;
  };

  struct BoundFusionNode
  {
    std::string name;
    sr_remappers::fusion::StaticFusionDescriptor descriptor;
    sr_remappers::fusion::StaticFusionParameters parameters;
    std::vector<std::size_t> input_indices;
    std::vector<BoundFusionOutput> outputs;
  };

  RuntimeGraphDefinition definition_;
  bool configured_;
  bool bound_;
  std::vector<BoundDirectEdge> bound_direct_edges_;
  std::vector<BoundFusionNode> bound_fusion_nodes_;
  std::map<std::string, std::size_t> bound_input_indices_;
};

}  // namespace mapping
}  // namespace sr_remappers

#endif  // SR_REMAPPERS_POSTURE_MAPPING_RUNTIME_H_
