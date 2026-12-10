#include "modules/e2e/pipeline/ego_trajectory_output.h"

#include <algorithm>
#include <cmath>
#include <utility>
#include <vector>

#include "cyber/common/log.h"
#include "modules/e2e/pipeline/plan_contract.h"

namespace apollo {
namespace perception {
namespace camera {
namespace {

double NormalizeHeading(double angle) {
  return std::atan2(std::sin(angle), std::cos(angle));
}

bool FinitePoint(const apollo::common::TrajectoryPoint& point) {
  const auto& p = point.path_point();
  for (double value : {p.x(), p.y(), p.z(), p.theta(), p.s(), p.kappa(),
                       p.dkappa(), p.ddkappa(), point.relative_time(), point.v(),
                       point.a(), point.da(), point.steer()}) {
    if (!std::isfinite(value)) {
      return false;
    }
  }
  return true;
}

// Interface adaptation only: retain the model's samples, times and any
// supplied dynamics. Finite differences fill fields absent from the model;
// no smoothing, resampling, speed limits or map constraints are applied.
bool BuildModelTrajectory(const CameraFrame& frame,
                          const Eigen::Affine3d& ego2world, double timestamp,
                          uint32_t seq_num,
                          apollo::planning::ADCTrajectory* trajectory) {
  const auto& source = frame.trajectory.trajectory_point();
  const int n = source.size();
  if (!frame.ego_waypoints_are_absolute || n < 2 ||
      !ego2world.matrix().allFinite() || !std::isfinite(timestamp)) {
    return false;
  }
  std::vector<double> times(n), distance(n), headings(n), speed(n),
      acceleration(n), curvature(n), dkappa(n);
  for (int i = 0; i < n; ++i) {
    const auto& point = source.Get(i);
    times[i] = point.relative_time();
    if (!point.has_path_point() || !FinitePoint(point) ||
        !ValidEgoSampleTime(point, i, i == 0 ? 0.0 : times[i - 1])) {
      return false;
    }
    const auto& p = point.path_point();
    distance[i] = i == 0
        ? std::hypot(p.x(), p.y())
        : distance[i - 1] + std::hypot(
              p.x() - source.Get(i - 1).path_point().x(),
              p.y() - source.Get(i - 1).path_point().y());
    const int left = std::max(0, i - 1);
    const int right = std::min(n - 1, i + 1);
    const double dx =
        source.Get(right).path_point().x() - source.Get(left).path_point().x();
    const double dy =
        source.Get(right).path_point().y() - source.Get(left).path_point().y();
    headings[i] = p.has_theta() ? p.theta() : std::atan2(dy, dx);
  }
  const auto derivative = [n](const std::vector<double>& values,
                              const std::vector<double>& grid, int i) {
    const int left = std::max(0, i - 1);
    const int right = std::min(n - 1, i + 1);
    const double delta = grid[right] - grid[left];
    return delta > 0.0 ? (values[right] - values[left]) / delta : 0.0;
  };
  for (int i = 0; i < n; ++i) {
    const auto& point = source.Get(i);
    speed[i] = point.has_v() ? point.v() : derivative(distance, times, i);
    const int left = std::max(0, i - 1);
    const int right = std::min(n - 1, i + 1);
    const double ds = distance[right] - distance[left];
    curvature[i] = point.path_point().has_kappa()
        ? point.path_point().kappa()
        : (ds > 1e-6
               ? NormalizeHeading(headings[right] - headings[left]) / ds
               : 0.0);
  }
  for (int i = 0; i < n; ++i) {
    const auto& point = source.Get(i);
    acceleration[i] = point.has_a() ? point.a() : derivative(speed, times, i);
    dkappa[i] = point.path_point().has_dkappa()
        ? point.path_point().dkappa() : derivative(curvature, distance, i);
  }

  apollo::planning::ADCTrajectory result;
  const double yaw = std::atan2(ego2world.linear()(1, 0),
                                ego2world.linear()(0, 0));
  for (int i = 0; i < n; ++i) {
    auto* point = result.add_trajectory_point();
    *point = source.Get(i);
    auto* p = point->mutable_path_point();
    const Eigen::Vector3d world =
        ego2world * Eigen::Vector3d(p->x(), p->y(), p->z());
    p->set_x(world.x());
    p->set_y(world.y());
    p->set_z(world.z());
    p->set_theta(NormalizeHeading(yaw + headings[i]));
    p->set_s(distance[i]);
    p->set_kappa(curvature[i]);
    p->set_dkappa(dkappa[i]);
    if (!p->has_ddkappa()) {
      p->set_ddkappa(derivative(dkappa, distance, i));
    }
    point->set_v(speed[i]);
    point->set_a(acceleration[i]);
    if (!point->has_da()) {
      point->set_da(derivative(acceleration, times, i));
    }
    if (!FinitePoint(*point)) {
      return false;
    }
  }
  auto* header = result.mutable_header();
  header->set_timestamp_sec(timestamp);
  header->set_module_name("planning_e2e");
  header->set_sequence_num(seq_num);
  result.set_gear(apollo::canbus::Chassis::GEAR_DRIVE);
  result.set_total_path_length(distance.back());
  result.set_total_path_time(times.back());
  result.set_is_replan(false);
  trajectory->Swap(&result);
  return true;
}

}  // namespace

bool EgoTrajectoryOutput::Init(const E2EOutputInitOptions& options) {
  enable_postprocessing_ = options.enable_postprocessing;
  enable_obstacle_bypass_ =
      enable_postprocessing_ && options.enable_obstacle_bypass;
  ResetLaneManeuver();
  converter_.reset();
  if (!enable_postprocessing_) {
    return true;
  }
  PlanningConverterConfig cfg;
  cfg.num_output_points = options.num_output_points;
  cfg.trajectory_time_step = options.trajectory_time_step;
  cfg.straight_debias_enable = options.straight_debias_enable;
  cfg.straight_debias_strength = options.straight_debias_strength;
  cfg.lane_boundary_margin_m = options.lane_boundary_margin_m;
  cfg.lane_pull = options.lane_pull;
  cfg.max_kappa = options.max_kappa;
  cfg.max_step_m = options.max_step_m;
  cfg.obstacle_corridor_half_width_m = options.obstacle_corridor_half_width_m;
  cfg.obstacle_stop_buffer_m = options.obstacle_stop_buffer_m;
  cfg.obstacle_stop_min_confidence = options.obstacle_stop_min_confidence;
  cfg.vehicle_front_edge_m = options.vehicle_front_edge_m;
  cfg.vehicle_back_edge_m = options.vehicle_back_edge_m;
  cfg.speed_cfg.max_velocity_mps = options.max_velocity_mps;
  cfg.speed_cfg.max_acceleration_mps2 = options.max_acceleration_mps2;
  cfg.speed_cfg.min_acceleration_mps2 = options.min_acceleration_mps2;
  cfg.speed_cfg.max_jerk_mps3 = options.max_jerk_mps3;
  cfg.speed_cfg.max_lateral_acceleration_mps2 =
      options.max_lateral_acceleration_mps2;
  converter_ = std::make_unique<E2EPlanningConverter>(cfg);
  return true;
}

bool EgoTrajectoryOutput::Build(const E2EObservation& observation,
                                TurnType command, double ego_heading,
                                double ego_speed,
                                const Eigen::Affine3d& lidar2world,
                                double timestamp, uint32_t seq_num,
                                apollo::planning::ADCTrajectory* trajectory) {
  return BuildWithRoute(observation, command, ego_heading, ego_speed,
                        lidar2world, timestamp, seq_num, trajectory, nullptr);
}

bool EgoTrajectoryOutput::BuildWithRoute(
    const E2EObservation& observation, TurnType command, double ego_heading,
    double ego_speed, const Eigen::Affine3d& lidar2world, double timestamp,
    uint32_t seq_num, apollo::planning::ADCTrajectory* trajectory,
    const std::unordered_set<std::string>* route_lanes,
    const DestinationStopConstraint* destination_stop,
    double route_departure_distance_m,
    const std::vector<apollo::common::PathPoint>* route_curve,
    PlanningObstacleStop* obstacle_stop,
    const hdmap::LaneSegment* bypass_route,
    const std::vector<base::ObjectPtr>* bypass_occupancy,
    std::shared_ptr<const RouteLaneChange> lane_change,
    const hdmap::RouteSegments* bypass_passage) {
  if (trajectory == nullptr || observation.frame == nullptr) {
    return false;
  }
  if (!enable_postprocessing_) {
    return BuildModelTrajectory(*observation.frame, lidar2world, timestamp,
                                seq_num, trajectory);
  }
  if (converter_ == nullptr) {
    return false;
  }
  const auto& path = observation.frame->trajectory;
  if (path.trajectory_point_size() < 2) {
    return false;  // Never invent a forward path for an empty planner result.
  }
  const bool absolute = observation.frame->ego_waypoints_are_absolute;
  std::vector<std::pair<double, double>> ego_points;
  ego_points.reserve(path.trajectory_point_size());
  for (int i = 0; i < path.trajectory_point_size(); ++i) {
    const auto& pp = path.trajectory_point(i).path_point();
    if (absolute) {
      ego_points.emplace_back(pp.x(), pp.y());
    } else {
      // Legacy raw nuScenes deltas.
      ego_points.emplace_back(pp.y(), -pp.x());
    }
  }
  const hdmap::LaneSegment empty_route;
  LaneManeuverContext bypass{
      bypass_route != nullptr ? *bypass_route : empty_route, &lane_maneuver_,
      bypass_occupancy, false, lane_change, bypass_passage, false};
  const bool check_maneuver = enable_obstacle_bypass_ || lane_change;
  converter_->Convert(ego_points, ego_heading, ego_speed, lidar2world,
                      timestamp, seq_num, trajectory, command, absolute,
                      &observation.frame->detected_objects, route_lanes,
                      destination_stop, route_departure_distance_m, route_curve,
                      obstacle_stop, check_maneuver ? &bypass : nullptr);
  if (trajectory->trajectory_point_size() < 2) {
    // The converter rejects the plan when the model's checked path is shorter
    // than the braking distance at the measured speed. Keep the reason once
    // per frame so a model that only outputs a standstill plan is visible.
    bool points_finite = true;
    for (const auto& p : ego_points) {
      if (!std::isfinite(p.first) || !std::isfinite(p.second)) {
        points_finite = false;
        break;
      }
    }
    AWARN << "E2E output: converted trajectory has "
          << trajectory->trajectory_point_size() << " points (raw="
          << path.trajectory_point_size() << " absolute=" << absolute
          << " ego_speed=" << ego_speed << " points_finite=" << points_finite
          << " lidar2world_finite=" << lidar2world.matrix().allFinite();
    return false;
  }

  double ego_disp = 0.0;
  if (!ego_points.empty()) {
    ego_disp = std::hypot(ego_points.back().first, ego_points.back().second);
  }
  if (!bypass.selected && ego_speed < 0.1 && ego_disp < 0.3 &&
      (route_departure_distance_m <= 0.0 ||
       trajectory->total_path_length() < 0.3)) {
    for (int i = 0; i < trajectory->trajectory_point_size(); ++i) {
      auto* pt = trajectory->mutable_trajectory_point(i);
      pt->mutable_path_point()->set_kappa(0.0);
      pt->set_v(0.0);
      pt->set_a(0.0);
      pt->set_da(0.0);
    }
  }
  double max_gap = 0.0;
  for (int i = 1; i < trajectory->trajectory_point_size(); ++i) {
    const auto& a = trajectory->trajectory_point(i - 1);
    const auto& b = trajectory->trajectory_point(i);
    const double ds = std::hypot(b.path_point().x() - a.path_point().x(),
                                 b.path_point().y() - a.path_point().y());
    const double dt = b.relative_time() - a.relative_time();
    const double expected = 0.5 * (a.v() + b.v()) * std::max(dt, 0.0);
    max_gap = std::max(max_gap, std::fabs(ds - expected));
  }
  if (max_gap > 0.25) {
    AWARN << "E2E trajectory spacing mismatch max_m=" << max_gap;
  }
  return true;
}

}  // namespace camera
}  // namespace perception
}  // namespace apollo
