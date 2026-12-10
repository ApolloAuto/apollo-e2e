/******************************************************************************
 * Copyright 2024 The Apollo Authors. All Rights Reserved.
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 * http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 *****************************************************************************/
#pragma once

#include <limits>
#include <memory>
#include <string>
#include <unordered_set>
#include <vector>

#include "Eigen/Core"
#include "Eigen/Geometry"

#include "modules/common_msgs/basic_msgs/pnc_point.pb.h"
#include "modules/common_msgs/planning_msgs/planning.pb.h"
#include "modules/common_msgs/localization_msgs/localization.pb.h"
#include "modules/common_msgs/chassis_msgs/chassis.pb.h"
#include "modules/map/pnc_map/path.h"
#include "modules/perception/common/base/object.h"
#include "modules/e2e/e2e_interface_base/e2e_frame.h"
#include "modules/e2e/util/route_lane_change.h"

namespace apollo {
namespace perception {
namespace camera {

struct SpeedPlannerConfig {
  bool enable = true;
  double max_velocity_mps = 1.2;
  double max_acceleration_mps2 = 0.5;
  double min_acceleration_mps2 = -0.8;
  // Comfort target, not enforced by the spatial acceleration envelope yet.
  // Published da reports the actual derivative instead of clipping metadata.
  double max_jerk_mps3 = 0.8;
  double max_lateral_acceleration_mps2 = 0.6;
  double min_path_step_m = 1e-3;
};

struct PlanningConverterConfig {
  int num_output_points = 60;
  double trajectory_time_step = 0.05;
  // STRAIGHT-branch lateral de-bias: this exported model's straight ego branch
  // carries a small constant right bias (~3.7deg net over the horizon). Open-loop
  // replanning accumulates it into a steady drift toward the road's right edge.
  // When enabled, on STRAIGHT only (LEFT/RIGHT untouched) the ego-frame lateral
  // component is suppressed toward zero by straight_debias_strength so a straight
  // command yields a path straight along the current heading (no left/right drift).
  // strength=1.0 fully flattens lateral; 0.0 disables. Rotating by the endpoint
  // heading was tried but over-corrected the near field and drifted left.
  bool straight_debias_enable = false;
  double straight_debias_strength = 0.0;
  double lane_boundary_margin_m = 0.2;
  double lane_pull = 0.65;
  double max_kappa = 0.4;
  double max_step_m = 4.0;
  double obstacle_corridor_half_width_m = 1.2;
  double obstacle_stop_buffer_m = 2.0;
  // Publish/stop split: every detection above the model threshold reaches
  // /apollo/perception/obstacles, but only boxes at or above this confidence
  // may truncate the plan. Keeps a raised-recall model from making the plan
  // stop on weak boxes.
  double obstacle_stop_min_confidence = 0.5;
  double vehicle_front_edge_m = 2.151;
  double vehicle_back_edge_m = 2.151;
  SpeedPlannerConfig speed_cfg;
};

struct DestinationStopConstraint {
  double distance_m = 0.0;
  double max_deceleration_mps2 = 1.5;
};

struct PlanningObstacleStop {
  double distance_m = std::numeric_limits<double>::infinity();
  base::ObjectPtr obstacle;
};

struct LaneManeuver {
  hdmap::LaneSegment route;
  hdmap::LaneInfoConstPtr neighbor;
  base::ObjectPtr obstacle;
  double start_s = 0.0;
  double start_l = 0.0;
  double start_slope = 0.0;
  double shift_end_s = 0.0;
  double passing_l = 0.0;
  double return_start_s = 0.0;
  double return_end_s = 0.0;
  std::shared_ptr<const RouteLaneChange> corridor;

  bool IsActive() const { return obstacle || corridor; }
  bool IsRouteLaneChange() const { return corridor && !obstacle; }
  double EndStation() const {
    return IsRouteLaneChange() ? shift_end_s : return_end_s;
  }
};

struct LaneManeuverContext {
  const hdmap::LaneSegment& route;
  LaneManeuver* maneuver;
  const std::vector<base::ObjectPtr>* occupancy = nullptr;
  bool selected = false;
  std::shared_ptr<const RouteLaneChange> lane_change;
  const hdmap::RouteSegments* bypass_passage = nullptr;
  // A blocked route lane change keeps the nominal route path overridden by a
  // checked source-lane centerline. This is separate from selected because no
  // target-lane maneuver has been committed yet.
  bool path_override = false;
};

class E2EPlanningConverter {
 public:
  explicit E2EPlanningConverter(const PlanningConverterConfig &config);

  /**
   * @brief Convert the planner's ego-frame waypoints into a world-frame
   *        ADCTrajectory on the configured output time grid.
   *
   * @param ego_deltas  Apollo FLU points. Deltas unless waypoints_are_absolute.
   * @param ego_heading Current ego heading in world frame (rad).
   * @param ego_speed   Current ego longitudinal speed (m/s).
   * @param lidar2world Transform from LiDAR/ego frame to world.
   * @param timestamp   Current frame timestamp (seconds).
   * @param seq_num     Sequence number for the header.
   * @param adc_traj    [out] Filled ADCTrajectory message.
   */
  void Convert(
      const std::vector<std::pair<double, double>> &ego_deltas,
      double ego_heading,
      double ego_speed,
      const Eigen::Affine3d &lidar2world,
      double timestamp,
      uint32_t seq_num,
      apollo::planning::ADCTrajectory *adc_traj,
      TurnType turn_type = TurnType::STRAIGHT,
      bool waypoints_are_absolute = false,
      const std::vector<base::ObjectPtr> *objects = nullptr,
      const std::unordered_set<std::string> *route_lanes = nullptr,
      const DestinationStopConstraint *destination_stop = nullptr,
      double route_departure_distance_m = 0.0,
      const std::vector<apollo::common::PathPoint>* route_curve = nullptr,
      PlanningObstacleStop* obstacle_stop = nullptr,
      LaneManeuverContext* bypass = nullptr) const;

 private:
  static double NormalizeAngle(double angle);
  static double Clamp(double v, double lo, double hi);
  // Signed curvature at each point from the chords to the points about
  // 0.5 m behind and ahead; robust to crowded or pinned-heading points.
  static void SetWindowedKappa(apollo::planning::ADCTrajectory *traj);
  bool GuidePathOnCurve(const std::vector<apollo::common::PathPoint>& route_curve,
                        const Eigen::Affine3d& lidar2world,
                        double min_braking_path_m, std::vector<double>* xs,
                        std::vector<double>* ys, bool* braking_only) const;
  PlanningObstacleStop FindObstacleStop(
      const std::vector<double>& xs, const std::vector<double>& ys,
      const std::vector<double>& headings, const Eigen::Affine3d& lidar2world,
      const std::vector<base::ObjectPtr>& objects,
      bool checking_bypass = false) const;

  // An active maneuver with invalid geometry must stop in place.
  bool SelectObstacleBypass(
      const Eigen::Affine3d& lidar2world, double timestamp, double ego_speed,
      const std::vector<base::ObjectPtr>& objects,
      const PlanningObstacleStop& normal_stop, LaneManeuverContext* bypass,
      std::vector<double>* xs, std::vector<double>* ys,
      std::vector<double>* headings, PlanningObstacleStop* stop) const;
  bool SelectRouteLaneChange(const Eigen::Affine3d& lidar2world, double ego_speed,
                             const std::vector<base::ObjectPtr>& objects,
                             LaneManeuverContext* context,
                             std::vector<double>* xs, std::vector<double>* ys,
                             std::vector<double>* headings,
                             PlanningObstacleStop* stop,
                             bool* ready_to_finish) const;
  bool SampleLaneManeuver(
      const LaneManeuver& maneuver, const Eigen::Affine3d& lidar2world,
      double start_s, double start_l, double heading_error,
      std::vector<double>* xs, std::vector<double>* ys,
      std::vector<double>* headings, double correction_length = 5.0) const;
  bool SampleRouteCenterline(
      const hdmap::RouteSegments& passage,
      const Eigen::Affine3d& lidar2world, double start_s, double start_l,
      double heading_error, std::vector<double>* xs, std::vector<double>* ys,
      std::vector<double>* headings) const;
  bool ReplanBypassReturn(const Eigen::Affine3d& ego_pose, double ego_s,
                          double ego_l, double heading_error,
                          const base::Object& conflict,
                          const std::vector<base::ObjectPtr>& occupancy,
                          LaneManeuver* active, std::vector<double>* xs,
                          std::vector<double>* ys, std::vector<double>* headings) const;

  void CubicBSplineInterpolate(
      const std::vector<double> &xs, const std::vector<double> &ys,
      int num_out,
      std::vector<double> *out_x, std::vector<double> *out_y) const;

  void PlanSpeed(double initial_speed,
                 std::vector<apollo::common::TrajectoryPoint> *pts,
                 bool stop_at_end,
                 bool seed_launch_speed,
                 double speed_limit,
                 const DestinationStopConstraint *destination_stop) const;
  bool BuildTrajectory(const std::vector<double>& xs,
                       const std::vector<double>& ys,
                       const std::vector<double>& headings,
                       const Eigen::Affine3d& lidar2world, double ego_speed,
                       double speed_limit, bool stop_at_end,
                       bool seed_launch_speed,
                       const DestinationStopConstraint* destination_stop,
                       apollo::planning::ADCTrajectory* trajectory) const;

  // Cap curvature and cut the path where it leaves the drivable corridor.
  // A routed straight plan may also converge toward the lane center.
  bool ApplyRoadRules(std::vector<double> *abs_x, std::vector<double> *abs_y,
                      const Eigen::Affine3d &lidar2world,
                      const std::unordered_set<std::string> *route_lanes,
                      TurnType turn_type) const;

  PlanningConverterConfig config_;
};

}  // namespace camera
}  // namespace perception
}  // namespace apollo
