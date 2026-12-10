#pragma once

#include <string>

#include "modules/e2e/proto/e2e_planner.pb.h"

namespace apollo {
namespace perception {
namespace camera {

inline std::string QualifyE2EPluginName(const std::string& type) {
  return type.find("::") == std::string::npos
             ? "apollo::perception::camera::" + type
             : type;
}

struct E2EPipelineTypes {
  // Kept for parsing old configs. The runtime does not instantiate this input
  // plugin: the selected planner owns its complete input lifecycle.
  std::string input;
  std::string model;
  // The output plugin is still a shared safety/conversion boundary.
  std::string output;
};

// pipeline.model is the primary planner selection. model_plugin remains an
// old-config fallback. pipeline.input is compatibility metadata only; it is
// deliberately not a second model lifecycle. Explicit model conflicts must
// not be silently ignored.
inline bool ResolveE2EPipelineTypes(const e2e::E2EConfig& config,
                                    E2EPipelineTypes* types,
                                    std::string* error) {
  if (types == nullptr) return false;
  if (error != nullptr) error->clear();
  const auto& pipeline = config.pipeline();
  const std::string model = pipeline.model().type().empty()
                                ? config.model_plugin()
                                : pipeline.model().type();
  if (model.empty() ||
      (config.has_model_plugin() && !pipeline.model().type().empty() &&
       QualifyE2EPluginName(config.model_plugin()) !=
           QualifyE2EPluginName(pipeline.model().type()))) {
    if (error != nullptr) {
      *error = "model selection is empty or pipeline.model conflicts with model_plugin";
    }
    return false;
  }
  types->input = pipeline.input().type().empty()
                     ? "MultiCameraInput" : pipeline.input().type();
  types->model = model;
  types->output = pipeline.output().type().empty()
                      ? "EgoTrajectoryOutput" : pipeline.output().type();
  // Old identity wrappers are accepted, not executed. Reject custom stage
  // names rather than silently skipping user-specified preprocessing/output.
  const auto input = QualifyE2EPluginName(types->input);
  const auto output = QualifyE2EPluginName(types->output);
  if ((input != QualifyE2EPluginName("MultiCameraInput") &&
       input != QualifyE2EPluginName("VadInput")) ||
      (output != QualifyE2EPluginName("EgoTrajectoryOutput") &&
       output != QualifyE2EPluginName("VadTrajectoryOutput"))) {
    if (error != nullptr) {
      *error = "custom pipeline input/output stages are unsupported; select a complete planner";
    }
    return false;
  }
  return true;
}

}  // namespace camera
}  // namespace perception
}  // namespace apollo
