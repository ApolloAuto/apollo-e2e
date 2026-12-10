#pragma once

#include <memory>
#include <vector>

#include "Eigen/Core"

#include "modules/common_msgs/basic_msgs/pnc_point.pb.h"
#include "modules/perception/common/base/object.h"
#include "modules/perception/common/camera/common/data_provider.h"
#include "modules/perception/common/lib/interface/base_init_options.h"

namespace apollo {
namespace perception {
namespace camera {

// Discrete driving command. VAD uses this to pick an ego-trajectory branch.
// Models with a single trajectory leave it as STRAIGHT.
enum class TurnType {
  STRAIGHT = 0,
  TURN_LEFT = 1,
  TURN_RIGHT = 2,
};

// Legacy internal scratch representation for decoders and runtime helpers.
// The public planner boundary returns E2EPlanOutput explicitly; its results
// must not be conveyed by mutating the observation's camera frame.
// Ego path x is forward, y is left, in meters from this frame's ego origin.
// Detection boxes use Apollo sensor FLU after the planner's conversion, whose
// origin differs from the ego origin by the calibrated sensor mount.

// Shared frame for every e2e model plugin. Same role as planning::Frame.
struct CameraFrame {
  std::uint64_t frame_id = 0;
  double timestamp = 0.0;
  std::vector<std::shared_ptr<DataProvider>> data_provider;
  std::vector<base::ObjectPtr> detected_objects;
  apollo::common::Trajectory trajectory;
  // True when trajectory points are absolute Apollo lidar coordinates.
  bool ego_waypoints_are_absolute = false;
};

struct E2EInitOptions : public BaseInitOptions {
  int image_height = 0;
  int image_width = 0;
  Eigen::Matrix3f intrinsic = Eigen::Matrix3f::Identity();
};

}  // namespace camera
}  // namespace perception
}  // namespace apollo
