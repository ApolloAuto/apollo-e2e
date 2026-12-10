#include "modules/e2e/pipeline/multi_camera_input.h"

#include "cyber/common/log.h"

namespace apollo {
namespace perception {
namespace camera {

bool MultiCameraInput::Process(E2EObservation* observation) {
  if (observation == nullptr || observation->frame == nullptr) {
    AERROR << "MultiCameraInput: observation frame is null";
    return false;
  }
  if (model_ == nullptr) {
    AERROR << "MultiCameraInput: model is not attached";
    return false;
  }
  const auto spec = model_->InputSpec();
  if (!spec.IsValid() || observation->frame->data_provider.size() !=
                             static_cast<size_t>(spec.num_cameras)) {
    AERROR << "MultiCameraInput: invalid model geometry or camera count, expected="
           << spec.num_cameras << " got="
           << observation->frame->data_provider.size();
    return false;
  }
  for (const auto& provider : observation->frame->data_provider) {
    if (provider == nullptr) {
      AERROR << "MultiCameraInput: camera provider is null";
      return false;
    }
  }
  if (observation->localization == nullptr) {
    AERROR << "MultiCameraInput: localization is null";
    return false;
  }
  // Compatibility validator only. Tensor packing belongs to planner Step().
  return true;
}

}  // namespace camera
}  // namespace perception
}  // namespace apollo
