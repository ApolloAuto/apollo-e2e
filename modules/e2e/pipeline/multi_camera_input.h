#pragma once

#include <string>

#include "modules/e2e/e2e_interface_base/base_e2e_pipeline.h"

namespace apollo {
namespace perception {
namespace camera {

// Legacy observation validator. It does not pack tensors or execute a planner.
// Camera order, calibration, normalization and temporal state belong to the
// selected planner's Step(), not a shared input plugin.
class MultiCameraInput : public BaseE2EInput {
 public:
  bool Process(E2EObservation* observation) override;
  std::string Name() const override { return "MultiCameraInput"; }
};

}  // namespace camera
}  // namespace perception
}  // namespace apollo
