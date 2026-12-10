#pragma once

#include "modules/carla_cosim/carla_cosim_config.pb.h"

namespace apollo::carla_cosim {
// Resolve inherited .pb.txt files and the camera rig before applying mode defaults.
void LoadProfileFiles(const std::string& path, CarlaCosimConfig* config);
// Resolve omitted fields once, before opening any RPC or Cyber endpoint.
void ResolveConfig(CarlaCosimConfig* config);
}  // namespace apollo::carla_cosim
