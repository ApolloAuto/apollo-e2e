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
#include "modules/e2e/scene/e2e_scene_guard.h"

#include "modules/e2e/util/e2e_planning_converter.h"

#include "modules/common_msgs/planning_msgs/planning_command.pb.h"

#include <algorithm>
#include <cmath>
#include <vector>

#include "cyber/common/log.h"
#include "modules/common/math/vec2d.h"
#include "modules/common/util/point_factory.h"
#include "modules/map/hdmap/hdmap_util.h"

namespace apollo {
namespace perception {
namespace camera {

namespace {

constexpr double kMaxDepartureDistanceM = 3.0;

void FillSyntheticChassis(const localization::LocalizationEstimate& loc,
                          canbus::Chassis* chassis) {
  chassis->Clear();
  double speed = 0.0;
  if (loc.pose().has_linear_velocity()) {
    speed = std::hypot(loc.pose().linear_velocity().x(),
                       loc.pose().linear_velocity().y());
  }
  chassis->set_speed_mps(static_cast<float>(speed));
}

double NormalizeAngleRad(double a) {
  return std::remainder(a, 2.0 * M_PI);
}

}  // namespace

E2ESceneGuard::E2ESceneGuard() : map_(std::make_shared<E2EMap>()) {}

void E2ESceneGuard::SetVehicleBox(double front_m, double back_m, double left_m,
                                 double right_m) {
  map_->SetVehicleBox(front_m, back_m, left_m, right_m);
}

void E2ESceneGuard::SetOffMapGuardParams(bool enable,
                                        double lane_boundary_margin_m,
                                        double hdmap_search_radius_m) {
  map_->SetOffMapGuardParams(enable, lane_boundary_margin_m,
                             hdmap_search_radius_m);
}

void E2ESceneGuard::SetNoRoutingHoldStopEnabled(bool enable) {
  enable_no_routing_hold_stop_ = enable;
}

void E2ESceneGuard::SetRouteDepartureEnabled(bool enable) {
  enable_route_departure_ = enable;
}

void E2ESceneGuard::SetTurnParams(double heading_diff_thr_deg,
                                 double lookahead_m) {
  if (heading_diff_thr_deg > 0.0) {
    turn_heading_diff_thr_deg_ = heading_diff_thr_deg;
  }
  if (lookahead_m > 0.0) {
    turn_heading_lookahead_m_ = lookahead_m;
  }
}

void E2ESceneGuard::SetStopLineHoldDistance(double distance_m) {
  if (distance_m > 0.0) {
    stop_line_hold_distance_m_ = distance_m;
  }
}


namespace {

double DistanceToSegment(double px, double py, double ax, double ay, double bx,
                         double by, double* closest_x, double* closest_y) {
  const double vx = bx - ax;
  const double vy = by - ay;
  const double len2 = vx * vx + vy * vy;
  double t = 0.0;
  if (len2 > 1e-6) {
    t = ((px - ax) * vx + (py - ay) * vy) / len2;
    t = std::max(0.0, std::min(1.0, t));
  }
  const double cx = ax + t * vx;
  const double cy = ay + t * vy;
  if (closest_x != nullptr) {
    *closest_x = cx;
  }
  if (closest_y != nullptr) {
    *closest_y = cy;
  }
  return std::hypot(cx - px, cy - py);
}

}  // namespace

void E2ESceneGuard::Update(
    const apollo::routing::RoutingResponse* routing,
    const localization::LocalizationEstimate& localization,
    const canbus::Chassis* chassis, const LaneManeuver* maneuver,
    const planning::PadMessage* pad_message) {
  route_changed_ = false;
  if (pad_message != nullptr && pad_message->has_action()) {
    const auto pad_action = pad_message->action();
    bool message_changed =
        !has_last_pad_action_ || pad_action != last_pad_action_;
    if (!message_changed && pad_message->has_header()) {
      const auto& header = pad_message->header();
      message_changed =
          !has_last_pad_header_ ||
          header.timestamp_sec() != last_pad_timestamp_sec_ ||
          header.sequence_num() != last_pad_sequence_num_;
    }
    if (message_changed) {
      if (pad_action == planning::PadMessage::CLEAR_PLANNING) {
        pad_stop_active_ = false;
        manual_lane_change_active_ = false;
        manual_lane_change_.reset();
      } else if (pad_action == planning::PadMessage::STOP) {
        pad_stop_active_ = true;
        manual_lane_change_active_ = false;
        manual_lane_change_.reset();
      } else if (pad_action == planning::PadMessage::CHANGE_LEFT ||
                 pad_action == planning::PadMessage::CHANGE_RIGHT) {
        pad_stop_active_ = false;
        manual_lane_change_active_ = true;
        manual_lane_change_left_ =
            pad_action == planning::PadMessage::CHANGE_LEFT;
        manual_lane_change_.reset();
      } else if (pad_action == planning::PadMessage::FOLLOW ||
                 pad_action == planning::PadMessage::RESUME_CRUISE) {
        pad_stop_active_ = false;
        manual_lane_change_active_ = false;
        manual_lane_change_.reset();
      }
    }
    last_pad_action_ = pad_action;
    has_last_pad_action_ = true;
    if (pad_message->has_header()) {
      last_pad_timestamp_sec_ = pad_message->header().timestamp_sec();
      last_pad_sequence_num_ = pad_message->header().sequence_num();
      has_last_pad_header_ = true;
    } else {
      has_last_pad_header_ = false;
    }
  }
  canbus::Chassis synthetic;
  const canbus::Chassis* chassis_ptr = chassis;
  if (chassis_ptr == nullptr) {
    FillSyntheticChassis(localization, &synthetic);
    chassis_ptr = &synthetic;
  }
  const auto state_status = vehicle_state_.Update(localization, *chassis_ptr);
  map_->RefreshOffMapGuard(vehicle_state_.vehicle_state());
  const TurnType previous_command = driving_command_;
  driving_command_ = TurnType::STRAIGHT;
  route_matched_ = false;
  const bool previously_guided_curve = !route_curve_.empty();
  route_curve_.clear();
  UpdateStopLine();

  // A default-constructed RoutingResponse is not a route. Updating the map
  // with it logs an error on every frame and clears the route index.
  if (routing == nullptr || routing->road_size() == 0 ||
      !routing->has_routing_request() ||
      routing->routing_request().waypoint_size() < 2) {
    departure_lane_id_.clear();
    stopped_for_obstacle_ = false;
    route_loaded_ = false;
    has_routing_header_ = false;
    last_routing_timestamp_sec_ = 0.0;
    last_routing_sequence_num_ = 0;
    // No route to look ahead on. Use the measured yaw rate so the model runs
    // its turn branch, and the straight de-bias stays off, while the vehicle
    // is actually turning.
    if (!enable_no_routing_hold_stop_ && state_status.ok()) {
      const double wz = vehicle_state_.angular_velocity();
      const double enter_thr = 0.05;  // rad/s
      const double exit_thr = 0.02;
      const double thr =
          previous_command == TurnType::STRAIGHT ? enter_thr : exit_thr;
      if (wz > thr) {
        driving_command_ = TurnType::TURN_LEFT;
      } else if (wz < -thr) {
        driving_command_ = TurnType::TURN_RIGHT;
      } else if (std::fabs(wz) < exit_thr) {
        driving_command_ = TurnType::STRAIGHT;
      }
      // Before the yaw rate appears (start from standstill, turn entry),
      // look at the lane ahead. Only an unambiguous successor chain counts;
      // at a fork without a route we cannot know which branch is wanted.
      if (driving_command_ == TurnType::STRAIGHT) {
        double lane_diff = 0.0;
        if (LaneHeadingDiffAhead(turn_heading_lookahead_m_, &lane_diff)) {
          const double thr = turn_heading_diff_thr_deg_ * M_PI / 180.0;
          if (lane_diff > thr) {
            driving_command_ = TurnType::TURN_LEFT;
          } else if (lane_diff < -thr) {
            driving_command_ = TurnType::TURN_RIGHT;
          }
          if (driving_command_ != TurnType::STRAIGHT) {
            AINFO_EVERY(10) << "[E2E_TURN] lane ahead turns, heading_diff_deg="
                            << lane_diff * 180.0 / M_PI;
          }
        }
      }
    }
    return;
  }
  apollo::planning::PlanningCommand command;
  if (routing->has_header()) {
    command.mutable_header()->CopyFrom(routing->header());
  }
  command.set_is_motion_command(true);
  command.mutable_lane_follow_command()->CopyFrom(*routing);
  bool routing_header_changed = false;
  if (routing->has_header()) {
    const auto& header = routing->header();
    routing_header_changed =
        !has_routing_header_ ||
        header.timestamp_sec() != last_routing_timestamp_sec_ ||
        header.sequence_num() != last_routing_sequence_num_;
  }
  const bool restart_completed_route =
      route_loaded_ && map_->IsStopForDestination() &&
      routing_header_changed;
  const bool new_route =
      !route_loaded_ || map_->IsNewPlanningCommand(command) ||
      restart_completed_route;
  route_changed_ = new_route;
  if (new_route) {
    departure_lane_id_.clear();
    stopped_for_obstacle_ = false;
    manual_lane_change_active_ = false;
    manual_lane_change_.reset();
    route_loaded_ = map_->UpdatePlanningCommand(command);
    if (route_loaded_) {
      if (routing->has_header()) {
        const auto& header = routing->header();
        has_routing_header_ = true;
        last_routing_timestamp_sec_ = header.timestamp_sec();
        last_routing_sequence_num_ = header.sequence_num();
      } else {
        has_routing_header_ = false;
        last_routing_timestamp_sec_ = 0.0;
        last_routing_sequence_num_ = 0;
      }
      const auto& waypoints = routing->routing_request().waypoint();
      if (restart_completed_route) {
        AINFO << "[E2E_ROUTE] restarted completed route from new routing "
                 "header";
      } else {
        AINFO << "[E2E_ROUTE] loaded route from " << waypoints.Get(0).id()
              << " to " << waypoints.Get(waypoints.size() - 1).id();
      }
    }
  }
  route_matched_ = route_loaded_ && state_status.ok() &&
                   map_->UpdateVehicleState(vehicle_state_.vehicle_state());
  if (!route_matched_) {
    departure_lane_id_.clear();
    stopped_for_obstacle_ = false;
    return;
  }
  const auto waypoint = map_->GetAdcWaypoint();
  double left_width = 0.0;
  double right_width = 0.0;
  waypoint.lane->GetWidth(waypoint.s, &left_width, &right_width);
  // Leave room to join the route from the curb.
  constexpr double kRouteJoinToleranceM = 1.0;
  const double yaw_error = NormalizeAngleRad(
      waypoint.lane->Heading(waypoint.s) - vehicle_state_.heading());
  route_matched_ = waypoint.l <= left_width + kRouteJoinToleranceM &&
                   waypoint.l >= -right_width - kRouteJoinToleranceM &&
                   std::fabs(yaw_error) < M_PI_2;
  // Keep the route matched while a checked maneuver crosses into its neighbor.
  const RouteLaneChange* manual_change =
      manual_lane_change_active_ && manual_lane_change_
          ? manual_lane_change_.get()
          : nullptr;
  if (!route_matched_ && !new_route &&
      ((maneuver != nullptr && maneuver->corridor) || manual_change) &&
      ((maneuver != nullptr && !maneuver->corridor->target.empty()) ||
       (manual_change != nullptr && !manual_change->target.empty())) &&
      std::fabs(yaw_error) < 0.45) {
    const auto& pose = vehicle_state_.vehicle_state();
    const apollo::common::math::Vec2d xy(pose.x(), pose.y());
    double source_progress = 0.0;
    hdmap::LaneWaypoint adjacent;
    const auto& corridor =
        maneuver != nullptr ? *maneuver->corridor : *manual_change;
    hdmap::LaneWaypoint from;
    double target_s = 0.0;
    const bool source_projected =
        ProjectOnPassage(corridor.source, xy, &from, &source_progress);
    const bool target_projected =
        ProjectOnPassage(corridor.target, xy, &adjacent, &target_s) &&
        adjacent.lane != nullptr && target_s >= 0.0;
    const bool on_source = corridor.source.IsWaypointOnSegment(waypoint);
    const bool on_target = corridor.target.IsWaypointOnSegment(waypoint);
    const bool in_transition =
        maneuver != nullptr && source_projected &&
        source_progress >= maneuver->start_s &&
        source_progress <= maneuver->EndStation();
    const double current_heading_error = std::fabs(NormalizeAngleRad(
        waypoint.lane->Heading(waypoint.s) - pose.heading()));
    const double target_heading_error =
        target_projected
            ? std::fabs(NormalizeAngleRad(
                  adjacent.lane->Heading(adjacent.s) - pose.heading()))
            : M_PI;
    const bool manual_on_target =
        manual_change != nullptr && target_projected &&
        target_heading_error < 0.6;
    if (source_projected && target_projected && (on_source || on_target) &&
        ((in_transition && current_heading_error < 0.45) ||
         manual_on_target)) {
      double current_left_width = 0.0;
      double current_right_width = 0.0;
      waypoint.lane->GetWidth(waypoint.s, &current_left_width,
                              &current_right_width);
      const bool within_current_lane =
          waypoint.l <= current_left_width + kRouteJoinToleranceM + 1.5 &&
          waypoint.l >= -current_right_width - kRouteJoinToleranceM - 1.5;
      route_matched_ = within_current_lane && target_heading_error < 0.6;
    }
  }
  if (!route_matched_) {
    departure_lane_id_.clear();
    stopped_for_obstacle_ = false;
    return;
  }
  UpdateManualLaneChangeState();

  const double speed = std::fabs(vehicle_state_.linear_velocity());
  if (speed >= 0.15) {
    stopped_for_obstacle_ = false;
  }
  if (new_route) {
    ArmRouteDeparture();
  } else if (departure_lane_id_ != waypoint.lane->id().id() ||
             std::abs(waypoint.s - departure_start_s_) >=
                 kMaxDepartureDistanceM ||
             speed > 1.0) {
    departure_lane_id_.clear();
  }

  double heading_diff = 0.0;
  auto forward_route = map_->SampleForwardRoute(16.0);
  const bool has_turn_lookahead = forward_route.size() >= 5;
  if (forward_route.size() >= 2) {
    const double entry_heading = forward_route.front().theta();
    const double lookahead_m = std::max(turn_heading_lookahead_m_, 7.0);
    double curve_heading_change = 0.0;
    for (const auto& point : forward_route) {
      const double diff = NormalizeAngleRad(point.theta() - entry_heading);
      if (point.s() <= lookahead_m && std::abs(diff) > std::abs(heading_diff)) {
        heading_diff = diff;
      }
      if (point.s() <= lookahead_m + 3.0) {
        curve_heading_change = std::max(curve_heading_change, std::abs(diff));
      }
    }
    // Lane following needs the bend even when the model's command stays straight.
    constexpr double kCurveGuidanceThresholdRad = 0.10;
    // The remaining route can end inside the same bend.
    const bool shortened_curve =
        !new_route && previously_guided_curve &&
        forward_route.back().s() < lookahead_m + 3.0;
    if (((has_turn_lookahead &&
          curve_heading_change > kCurveGuidanceThresholdRad) ||
         shortened_curve) &&
        std::abs(waypoint.l) <= 0.8 &&
        std::abs(NormalizeAngleRad(entry_heading - vehicle_state_.heading())) <
            0.35) {
      route_curve_ = std::move(forward_route);
    }
  }
  if (!has_turn_lookahead) {
    map_->GetForwardHeadingDiffUsingAdcWaypoint(
        vehicle_state_.vehicle_state(), turn_heading_lookahead_m_, heading_diff);
  }
  const double enter_threshold = turn_heading_diff_thr_deg_ * M_PI / 180.0;
  const bool same_turn =
      !new_route &&
      ((heading_diff > 0.0 && previous_command == TurnType::TURN_LEFT) ||
       (heading_diff < 0.0 && previous_command == TurnType::TURN_RIGHT));
  const double threshold = same_turn ? 0.65 * enter_threshold : enter_threshold;
  if (heading_diff > threshold) {
    driving_command_ = TurnType::TURN_LEFT;
  } else if (heading_diff < -threshold) {
    driving_command_ = TurnType::TURN_RIGHT;
  }
}

void E2ESceneGuard::UpdateManualLaneChangeState() {
  if (!manual_lane_change_active_ || !route_matched_) {
    manual_lane_change_.reset();
    return;
  }
  if (!manual_lane_change_) {
    manual_lane_change_ = map_->GetManualLaneChange(manual_lane_change_left_);
  }
  if (!manual_lane_change_) {
    return;
  }

  const auto& pose = vehicle_state_.vehicle_state();
  hdmap::LaneWaypoint target_waypoint;
  double target_s = 0.0;
  if (!ProjectOnPassage(manual_lane_change_->target,
                        {pose.x(), pose.y()}, &target_waypoint, &target_s) ||
      target_waypoint.lane == nullptr) {
    return;
  }
  const double heading_error = std::fabs(NormalizeAngleRad(
      pose.heading() - target_waypoint.lane->Heading(target_waypoint.s)));
  if (std::fabs(target_waypoint.l) < 0.35 && heading_error < 0.18 &&
      target_s > 0.5) {
    AINFO << "[E2E_MANUAL_LANE_CHANGE] completed target_lane="
          << target_waypoint.lane->id().id();
    manual_lane_change_active_ = false;
    manual_lane_change_.reset();
  }
}

bool E2ESceneGuard::LaneHeadingDiffAhead(double lookahead_m,
                                         double* diff) const {
  const auto* hdmap = hdmap::HDMapUtil::BaseMapPtr();
  if (hdmap == nullptr || diff == nullptr || lookahead_m <= 0.0) {
    return false;
  }
  const auto& vs = vehicle_state_.vehicle_state();
  const auto point =
      apollo::common::util::PointFactory::ToPointENU(vs.x(), vs.y(), vs.z());
  hdmap::LaneInfoConstPtr lane;
  double s = 0.0;
  double l = 0.0;
  constexpr double kSearchRadiusM = 2.0;
  constexpr double kMaxHeadingDiffRad = M_PI / 4.0;
  if (hdmap->GetNearestLaneWithHeading(point, kSearchRadiusM, vs.heading(),
                                       kMaxHeadingDiffRad, &lane, &s,
                                       &l) != 0 ||
      lane == nullptr || std::fabs(l) > kSearchRadiusM) {
    return false;
  }
  double remaining = lookahead_m;
  for (int hops = 0; hops < 8; ++hops) {
    const double room = lane->total_length() - s;
    if (remaining <= room) {
      *diff = NormalizeAngleRad(lane->Heading(s + remaining) - vs.heading());
      return true;
    }
    remaining -= std::max(room, 0.0);
    if (lane->lane().successor_id_size() != 1) {
      return false;
    }
    lane = hdmap->GetLaneById(lane->lane().successor_id(0));
    if (lane == nullptr) {
      return false;
    }
    s = 0.0;
  }
  return false;
}

void E2ESceneGuard::UpdateStopLine() {
  stop_for_stop_line_ = false;
  stop_line_distance_m_ = 1e9;
  const auto* hdmap = hdmap::HDMapUtil::BaseMapPtr();
  if (hdmap == nullptr) {
    return;
  }
  const auto& vs = vehicle_state_.vehicle_state();
  const double front_x =
      vs.x() + std::cos(vs.heading()) * map_->VehicleFrontEdge();
  const double front_y =
      vs.y() + std::sin(vs.heading()) * map_->VehicleFrontEdge();
  auto point = apollo::common::util::PointFactory::ToPointENU(vs.x(), vs.y(),
                                                              vs.z());
  std::vector<hdmap::StopSignInfoConstPtr> stop_signs;
  if (hdmap->GetStopSigns(point, 30.0, &stop_signs) != 0) {
    return;
  }
  const double hx = std::cos(vs.heading());
  const double hy = std::sin(vs.heading());
  for (const auto& sign : stop_signs) {
    if (sign == nullptr) {
      continue;
    }
    const auto& proto = sign->stop_sign();
    for (int c = 0; c < proto.stop_line_size(); ++c) {
      const auto& curve = proto.stop_line(c);
      for (int s = 0; s < curve.segment_size(); ++s) {
        const auto& segment = curve.segment(s);
        if (!segment.has_line_segment() ||
            segment.line_segment().point_size() < 2) {
          continue;
        }
        const auto& pts = segment.line_segment().point();
        for (int p = 1; p < pts.size(); ++p) {
          double cx = 0.0;
          double cy = 0.0;
          DistanceToSegment(front_x, front_y, pts.Get(p - 1).x(),
                            pts.Get(p - 1).y(), pts.Get(p).x(), pts.Get(p).y(),
                            &cx, &cy);
          const double along = (cx - front_x) * hx + (cy - front_y) * hy;
          const double lateral = (cx - front_x) * -hy + (cy - front_y) * hx;
          if (along < 0.0 || along > 20.0 || std::fabs(lateral) > 4.0) {
            continue;
          }
          if (along < stop_line_distance_m_) {
            stop_line_distance_m_ = along;
          }
        }
      }
    }
  }
  stop_for_stop_line_ =
      stop_line_distance_m_ <= stop_line_hold_distance_m_;
}

bool E2ESceneGuard::ShouldStopForDestination() const {
  return route_matched_ && map_->IsStopForDestination();
}

double E2ESceneGuard::DistanceToDestinationMeters() const {
  return map_->GetDistanceToDestination();
}

hdmap::RouteSegments E2ESceneGuard::ObstacleBypassPassage() const {
  if (!route_matched_ || ShouldStopForOffMap() || ShouldStopForStopLine() ||
      ShouldStopForDestination()) {
    return {};
  }
  return map_->ObstacleBypassPassage();
}

std::shared_ptr<const RouteLaneChange> E2ESceneGuard::GetRouteLaneChange(
    const LaneManeuver* active) const {
  if (!route_matched_ || ShouldStopForOffMap() || ShouldStopForStopLine() ||
      ShouldStopForDestination()) {
    return {};
  }
  if (active && active->IsRouteLaneChange()) {
    const auto waypoint = map_->GetAdcWaypoint();
    const auto& change = active->corridor;
    if (change->source.IsWaypointOnSegment(waypoint) ||
        change->target.IsWaypointOnSegment(waypoint)) {
      return change;
    }
  }
  const auto routed_change = map_->GetRouteLaneChange();
  if (routed_change) {
    return routed_change;
  }
  if (manual_lane_change_active_) {
    return manual_lane_change_;
  }
  return {};
}

void E2ESceneGuard::ArmRouteDeparture() {
  if (!enable_route_departure_ || !route_matched_ ||
      std::abs(vehicle_state_.linear_velocity()) >= 0.15) {
    return;
  }
  const auto& waypoint = map_->GetAdcWaypoint();
  departure_lane_id_ = waypoint.lane->id().id();
  departure_start_s_ = waypoint.s;
}

void E2ESceneGuard::UpdateObstacleHold(bool blocking) {
  if (stopped_for_obstacle_ && !blocking && departure_lane_id_.empty()) {
    ArmRouteDeparture();
    if (RouteDepartureDistanceMeters() > 0.0) {
      AINFO << "[E2E_ROUTE] stopped obstacle cleared, enabled low-speed departure";
    } else {
      departure_lane_id_.clear();
    }
  }
  stopped_for_obstacle_ = blocking;
}

double E2ESceneGuard::RouteDepartureDistanceMeters() const {
  if (!route_matched_ || departure_lane_id_.empty() ||
      driving_command_ != TurnType::STRAIGHT || ShouldStopForOffMap()) {
    return 0.0;
  }
  const double remaining = std::min(
      kMaxDepartureDistanceM -
          std::max(0.0, map_->GetAdcWaypoint().s - departure_start_s_),
      DistanceToDestinationMeters());
  if (!std::isfinite(remaining) || remaining <= 0.0 ||
      DistanceToStopLineMeters() <= remaining + stop_line_hold_distance_m_ ||
      !map_->HasClearStraightRouteAhead(remaining, vehicle_state_.heading())) {
    return 0.0;
  }
  return remaining;
}

bool E2ESceneGuard::ShouldStopForOffMap() const {
  return map_->IsOffMapStopRequired();
}

bool E2ESceneGuard::ShouldStopForNoRouting() const {
  return enable_no_routing_hold_stop_ && !route_matched_;
}

const std::unordered_set<std::string>* E2ESceneGuard::ActiveRouteLanes() const {
  return route_matched_ ? &map_->ActiveRouteLanes() : nullptr;
}

const std::string& E2ESceneGuard::OffMapStopReason() const {
  return map_->OffMapStopReason();
}

}  // namespace camera
}  // namespace perception
}  // namespace apollo
