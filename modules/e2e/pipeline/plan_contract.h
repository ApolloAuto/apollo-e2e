#pragma once

#include <algorithm>
#include <array>
#include <cmath>

#include "modules/e2e/e2e_interface_base/base_e2e_model.h"

namespace apollo {
namespace perception {
namespace camera {

// A planner can include the measured initial state before its future points.
// A zero timestamp on a future waypoint is still invalid.
inline bool ValidEgoSampleTime(const apollo::common::TrajectoryPoint& point,
                               int index, double previous_time) {
  const double time = point.relative_time();
  if (index == 0 && time == 0.0) {
    const auto& pose = point.path_point();
    return point.has_relative_time() && pose.has_x() && pose.x() == 0.0 &&
           pose.has_y() && pose.y() == 0.0 && pose.z() == 0.0 && pose.has_theta() &&
           pose.theta() == 0.0 && point.has_v() && std::isfinite(point.v()) &&
           point.has_a() && std::isfinite(point.a());
  }
  return std::isfinite(time) && time > previous_time;
}

// Semantic checks at the planner/runtime boundary, not network-shape checks.
inline bool ValidE2EPlanOutput(const E2EPlanOutput& output) {
  if (!std::isfinite(output.agent_future_dt_s) ||
      output.agent_future_dt_s <= 0.0 || output.agent_future_points < 1 ||
      output.agent_future_points > 100 ||
      output.ego_plan.trajectory_point_size() < 2) {
    return false;
  }
  double previous_time = 0.0;
  for (int i = 0; i < output.ego_plan.trajectory_point_size(); ++i) {
    const auto& point = output.ego_plan.trajectory_point(i);
    if (!std::isfinite(point.path_point().x()) ||
        !std::isfinite(point.path_point().y()) ||
        !ValidEgoSampleTime(point, i, previous_time)) {
      return false;
    }
    previous_time = point.relative_time();
  }
  return true;
}

// A source grid must be supplied explicitly. FlowAD already produces 100
// samples at 0.05 s; VAD produces six at 0.5 s. Never infer this from a name.
inline void ResampleAgentFutures(std::vector<base::ObjectPtr>* objects,
                                int source_points, double source_dt,
                                int output_points, double output_dt) {
  if (objects == nullptr || source_points < 1 || source_points > 100 ||
      !std::isfinite(source_dt) || source_dt <= 0.0 || output_points < 1 ||
      !std::isfinite(output_dt) || output_dt <= 0.0) {
    return;
  }
  output_points = std::min(output_points, 100);
  for (auto& object : *objects) {
    if (!object) continue;
    std::array<Eigen::Vector3d, 100> source;
    for (int i = 0; i < source_points; ++i) source[i] = object->drops[i];
    for (int k = 0; k < output_points; ++k) {
      const double t = output_dt * k;
      if (source_points == 1 || t >= source_dt * (source_points - 1)) {
        object->drops[k] = source[source_points - 1];
      } else {
        const double f = t / source_dt;
        const int left = std::min(static_cast<int>(f), source_points - 2);
        const double alpha = f - left;
        object->drops[k] = source[left] * (1.0 - alpha) +
                           source[left + 1] * alpha;
      }
    }
    object->drop_num = static_cast<std::size_t>(output_points);
  }
}

}  // namespace camera
}  // namespace perception
}  // namespace apollo
