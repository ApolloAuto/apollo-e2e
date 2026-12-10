#pragma once

#include <string>

#include "modules/e2e/pipeline/multi_camera_input.h"

namespace apollo {
namespace perception {
namespace camera {

// Compatibility name for old VAD pipeline configurations. New configurations
// should use MultiCameraInput; no model-specific logic belongs in this alias.
class VadInput : public MultiCameraInput {
 public:
  std::string Name() const override { return "VadInput"; }
};

}  // namespace camera
}  // namespace perception
}  // namespace apollo
