/*
 * Copyright 2026 Gereon Buescher
 * Copyright 2026 Robomantic
 * SPDX-License-Identifier: GPL-2.0-only
 */
#ifndef SR_REMAPPERS_STATIC_FUSION_KERNEL_H_
#define SR_REMAPPERS_STATIC_FUSION_KERNEL_H_

#include <cstddef>
#include <string>
#include <vector>

namespace sr_remappers
{
namespace fusion
{

/**
 * D134/D135: small, stateless fusion registry for posture reconstruction.
 *
 * These blocks express static kinematic/coupling relations only.  They do not
 * contain mass, inertia, damping, integration, hidden state or user-supplied
 * executable code.  The physical names used by the GUI (e.g. spring/lever)
 * are therefore explanatory metaphors for deterministic algebraic relations,
 * not a dynamics simulator.
 */
enum StaticFusionKind
{
  STATIC_FUSION_INVALID = 0,
  STATIC_FUSION_ABDUCTION_HISTORICAL,
  STATIC_FUSION_ABDUCTION_ELASTIC_CHAIN,
  STATIC_FUSION_THUMB_NEUTRAL,
  STATIC_FUSION_THUMB_OPPOSITION
};

/** Semantic port metadata.  Labels are intended for hover/inspect UI, not
 * permanent drawing text.  The port name is the stable graph identity. */
struct StaticFusionPortDescriptor
{
  StaticFusionPortDescriptor() {}
  StaticFusionPortDescriptor(const std::string& port_name,
                             const std::string& port_signal_kind,
                             const std::string& port_unit,
                             const std::string& port_display_label)
    : name(port_name),
      signal_kind(port_signal_kind),
      unit(port_unit),
      display_label(port_display_label) {}

  std::string name;
  std::string signal_kind;
  std::string unit;
  std::string display_label;
};

struct StaticFusionDescriptor
{
  StaticFusionDescriptor()
    : kind(STATIC_FUSION_INVALID), input_count(0), output_count(0) {}

  StaticFusionKind kind;
  std::string type_name;
  std::size_t input_count;
  std::size_t output_count;
  std::vector<StaticFusionPortDescriptor> input_ports;
  std::vector<StaticFusionPortDescriptor> output_ports;
};

/**
 * Superset of the small parameter sets used by the registered blocks.
 * Unused fields are ignored by a block.  Keeping this POD-like structure
 * avoids maps/string lookup in the live callback.
 */
struct StaticFusionParameters
{
  StaticFusionParameters()
    : limit_deg(40.0),
      legacy_mode(false),
      rotation_flex_gain(0.50),
      rotation_abd_gain(0.25),
      rotation_limit_deg(35.0) {}

  double limit_deg;
  bool legacy_mode;
  double rotation_flex_gain;
  double rotation_abd_gain;
  double rotation_limit_deg;
};

/** Maximum supported input/output arity for a static block in the live path. */
static const std::size_t STATIC_FUSION_MAX_ARITY = 8u;

/** Resolve a public type name once while configuring the graph. */
bool resolveStaticFusion(const std::string& type_name,
                         StaticFusionDescriptor* descriptor,
                         std::string* error = 0);

/** Resolve semantic port names once while compiling the graph. */
bool staticFusionInputPortIndex(const StaticFusionDescriptor& descriptor,
                                const std::string& port_name,
                                std::size_t* index,
                                std::string* error = 0);

bool staticFusionOutputPortIndex(const StaticFusionDescriptor& descriptor,
                                 const std::string& port_name,
                                 std::size_t* index,
                                 std::string* error = 0);

/** Validate the finite/static parameters for a resolved block. */
bool validateStaticFusion(const StaticFusionDescriptor& descriptor,
                          const StaticFusionParameters& parameters,
                          std::string* error = 0);

/**
 * Evaluate one resolved fusion block without allocation or string dispatch.
 * `inputs` are ordered by descriptor.input_ports and `outputs` are ordered by
 * descriptor.output_ports.  `outputs` must provide at least
 * descriptor.output_count entries.
 */
bool evaluateStaticFusion(const StaticFusionDescriptor& descriptor,
                          const double* inputs,
                          std::size_t input_count,
                          const StaticFusionParameters& parameters,
                          double* outputs,
                          std::size_t output_capacity,
                          std::string* error = 0);

}  // namespace fusion
}  // namespace sr_remappers

#endif  // SR_REMAPPERS_STATIC_FUSION_KERNEL_H_
