/******************************************************************************
 * Copyright 2024 The Apollo Authors. All Rights Reserved.
 *
 * Licensed under the Apache License, Version 2.0 (the License);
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

#include <cstdint>
#include <cmath>
#include <memory>
#include <string>
#include <unordered_set>
#include <vector>

#include "modules/common/vehicle_state/vehicle_state_provider.h"
#include "modules/common_msgs/chassis_msgs/chassis.pb.h"
#include "modules/common_msgs/localization_msgs/localization.pb.h"
#include "modules/common_msgs/planning_msgs/pad_msg.pb.h"
#include "modules/common_msgs/routing_msgs/routing.pb.h"
#include "modules/e2e/e2e_interface_base/e2e_frame.h"
#include "modules/e2e/util/e2e_map.h"

namespace apollo {
namespace perception {
namespace camera {

struct LaneManeuver;

// HD-map and routing checks shared by every model plugin.
// A model must not decide destination, off-map, or no-routing stops.
class E2ESceneGuard {
 public:
  E2ESceneGuard();

  void SetOffMapGuardParams(bool enable, double lane_boundary_margin_m,
                            double hdmap_search_radius_m);
  void SetVehicleBox(double front_m, double back_m, double left_m,
                     double right_m);
  void SetNoRoutingHoldStopEnabled(bool enable);
  void SetRouteDepartureEnabled(bool enable);
  void SetTurnParams(double heading_diff_thr_deg, double lookahead_m);
  void SetStopLineHoldDistance(double distance_m);
  TurnType DrivingCommand() const { return driving_command_; }
  bool ShouldStopForStopLine() const { return stop_for_stop_line_; }
  double DistanceToStopLineMeters() const { return stop_line_distance_m_; }

  void Update(const apollo::routing::RoutingResponse* routing,
              const localization::LocalizationEstimate& localization,
              const canbus::Chassis* chassis,
              const LaneManeuver* bypass = nullptr,
              const planning::PadMessage* pad_message = nullptr);

  bool ShouldStopForDestination() const;
  bool ShouldStopForPad() const { return pad_stop_active_; }
  double DistanceToDestinationMeters() const;
  // Called with the outcome of an obstacle check on a synchronized frame
  // while the vehicle is stopped.
  void UpdateObstacleHold(bool blocking);
  double RouteDepartureDistanceMeters() const;
  hdmap::RouteSegments ObstacleBypassPassage() const;
  std::shared_ptr<const RouteLaneChange> GetRouteLaneChange(
      const LaneManeuver* active) const;
  bool RouteChanged() const { return route_changed_; }
  const std::vector<apollo::common::PathPoint>& RouteCurve() const {
    return route_curve_;
  }
  bool ShouldStopForOffMap() const;
  bool ShouldStopForNoRouting() const;
  const std::unordered_set<std::string>* ActiveRouteLanes() const;
  const std::string& OffMapStopReason() const;

 private:
  void ArmRouteDeparture();
  void UpdateStopLine();
  // Heading of the lane `lookahead_m` ahead of the vehicle minus the vehicle
  // heading, following successors. False when off the lanes, at a fork, or
  // at a dead end.
  bool LaneHeadingDiffAhead(double lookahead_m, double* diff) const;
  void UpdateManualLaneChangeState();

  std::shared_ptr<E2EMap> map_;
  apollo::common::VehicleStateProvider vehicle_state_;
  bool enable_no_routing_hold_stop_ = true;
  bool route_loaded_ = false;
  bool route_matched_ = false;
  bool route_changed_ = false;
  bool has_routing_header_ = false;
  double last_routing_timestamp_sec_ = 0.0;
  uint32_t last_routing_sequence_num_ = 0;
  planning::PadMessage::DrivingAction last_pad_action_ =
      planning::PadMessage::NONE;
  bool has_last_pad_action_ = false;
  double last_pad_timestamp_sec_ = 0.0;
  uint32_t last_pad_sequence_num_ = 0;
  bool has_last_pad_header_ = false;
  bool pad_stop_active_ = false;
  bool manual_lane_change_active_ = false;
  bool manual_lane_change_left_ = false;
  std::shared_ptr<const RouteLaneChange> manual_lane_change_;
  std::vector<apollo::common::PathPoint> route_curve_;
  bool enable_route_departure_ = false;
  bool stopped_for_obstacle_ = false;
  std::string departure_lane_id_;
  double departure_start_s_ = 0.0;
  double turn_heading_diff_thr_deg_ = 15.0;
  double turn_heading_lookahead_m_ = 5.0;
  double stop_line_hold_distance_m_ = 2.0;
  TurnType driving_command_ = TurnType::STRAIGHT;
  bool stop_for_stop_line_ = false;
  double stop_line_distance_m_ = 1e9;
};

}  // namespace camera
}  // namespace perception
}  // namespace apollo
