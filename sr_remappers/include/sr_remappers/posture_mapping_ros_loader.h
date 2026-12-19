/*
 * Copyright 2026 Gereon Buescher
 * Copyright 2026 Robomantic
 * SPDX-License-Identifier: GPL-2.0-only
 */
#ifndef SR_REMAPPERS_POSTURE_MAPPING_ROS_LOADER_H_
#define SR_REMAPPERS_POSTURE_MAPPING_ROS_LOADER_H_

#include <string>
#include <vector>

#include <XmlRpcValue.h>

#include "sr_remappers/posture_mapping_runtime.h"

namespace sr_remappers
{
namespace mapping
{

/**
 * Parse MappingGraph schema 2 (legacy imported graph) or schema 3 (D136
 * persistent dynamic fusion interfaces).  Schema 2 remains fully compatible;
 * schema 3 adds explicit node roles and stable fusion-port instance IDs.
 */
bool loadRuntimeGraphFromXmlRpc(XmlRpc::XmlRpcValue root,
                                const std::vector<std::string>& model_output_names,
                                RuntimeGraphDefinition* definition,
                                std::string* error);

}  // namespace mapping
}  // namespace sr_remappers

#endif  // SR_REMAPPERS_POSTURE_MAPPING_ROS_LOADER_H_
