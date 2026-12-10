#pragma once

#include "modules/common_msgs/basic_msgs/pnc_point.pb.h"

namespace apollo {
namespace perception {
namespace camera {

// Fit the ADVersa closed-loop bicycle model to all eight future XY poses.
// Inputs and output use the rear axle, x forward, y left, angles left positive.
bool BuildAdversaCarlaTrajectory(const apollo::common::Trajectory& model_poses,
                                 double speed, double wheel_angle,
                                 double wheelbase, double max_wheel_angle,
                                 apollo::common::Trajectory* trajectory);

}  // namespace camera
}  // namespace perception
}  // namespace apollo
