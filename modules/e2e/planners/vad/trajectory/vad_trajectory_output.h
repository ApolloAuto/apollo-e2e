#pragma once

#include <string>

#include "modules/e2e/pipeline/ego_trajectory_output.h"

namespace apollo {
namespace perception {
namespace camera {

// Compatibility name for old VAD pipeline configurations. The implementation
// and safety checks are owned by the shared EgoTrajectoryOutput stage.
class VadTrajectoryOutput : public EgoTrajectoryOutput {
 public:
  std::string Name() const override { return "VadTrajectoryOutput"; }
};

}  // namespace camera
}  // namespace perception
}  // namespace apollo
