/******************************************************************************
 * Copyright 2017 The Apollo Authors. All Rights Reserved.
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
/**
 * @file lane_follow_map.cc
 **/

#include "modules/e2e/util/e2e_map.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <mutex>

#include "absl/strings/str_cat.h"
#include "google/protobuf/text_format.h"

#include "modules/common_msgs/map_msgs/map_id.pb.h"

#include "cyber/common/log.h"
#include "modules/common/util/point_factory.h"
#include "modules/common/util/string_util.h"
#include "modules/common/util/util.h"
#include "modules/map/hdmap/hdmap_util.h"

namespace apollo {
namespace perception {

using apollo::common::PointENU;
using apollo::common::VehicleState;
using apollo::common::util::PointFactory;
using apollo::routing::RoutingResponse;
using apollo::hdmap::LaneInfoConstPtr;

namespace {

// Maximum lateral error used in trajectory approximation.
const double kTrajectoryApproximationMaxError = 2.0;
static constexpr double replan_lateral_distance_threshold = 1.0;
static constexpr double replan_longitudinal_distance_threshold = 2.5;
static constexpr double reference_line_endpoint_extend_length = 10.0;
}  // namespace

E2EMap::E2EMap() : hdmap_(hdmap::HDMapUtil::BaseMapPtr()) {}

void E2EMap::SetVehicleBox(double front_m, double back_m, double left_m,
                           double right_m) {
  if (front_m > 0.0) {
    vehicle_front_m_ = front_m;
  }
  if (back_m > 0.0) {
    vehicle_back_m_ = back_m;
  }
  if (left_m > 0.0) {
    vehicle_left_m_ = left_m;
  }
  if (right_m > 0.0) {
    vehicle_right_m_ = right_m;
  }
}

void E2EMap::SetOffMapGuardParams(bool enable, double lane_boundary_margin_m,
                                  double hdmap_search_radius_m) {
  enable_off_map_guard_ = enable;
  if (lane_boundary_margin_m >= 0.0) {
    lane_boundary_margin_m_ = lane_boundary_margin_m;
  }
  if (hdmap_search_radius_m > 0.5) {
    hdmap_lane_search_radius_m_ = hdmap_search_radius_m;
  }
}

void E2EMap::ClearOffMapStop() {
  off_map_stop_ = false;
  off_map_lateral_m_ = 0.0;
  off_map_reason_.clear();
}

void E2EMap::RefreshOffMapGuard(
    const apollo::common::VehicleState &vehicle_state) {
  off_map_stop_ = false;
  off_map_lateral_m_ = 0.0;
  off_map_reason_.clear();
  if (!enable_off_map_guard_) {
    return;
  }
  static std::once_flag once;
  std::call_once(once, []() {
    AINFO << "E2E off-map guard: ignore lanes farther than their full width";
  });
  double boundary_violation_m = 0.0;
  const double heading = vehicle_state.heading();
  const double c = std::cos(heading);
  const double s = std::sin(heading);
  const double dxs[5] = {0.0, vehicle_front_m_, vehicle_front_m_,
                         -vehicle_back_m_, -vehicle_back_m_};
  const double dys[5] = {0.0, vehicle_left_m_, -vehicle_right_m_,
                         vehicle_left_m_, -vehicle_right_m_};
  bool inside = true;
  double worst = 0.0;
  // Use the pose origin only. Corner points of a long vehicle reach a
  // neighboring lane and were reported as off-map for the whole drive.
  for (int i = 0; i < 1; ++i) {
    apollo::common::VehicleState corner = vehicle_state;
    corner.set_x(vehicle_state.x() + dxs[i] * c - dys[i] * s);
    corner.set_y(vehicle_state.y() + dxs[i] * s + dys[i] * c);
    double violation = 0.0;
    if (!IsWithinHdMapLaneBoundary(corner, &violation)) {
      inside = false;
      worst = std::max(worst, violation);
    }
  }
  if (!inside) {
    off_map_lateral_m_ = worst;
    MarkOffMapStop("vehicle_outside_hdmap_lane");
  }
}

bool E2EMap::HasValidRoutingCommand() const {
  return IsValid(last_command_);
}

void E2EMap::MarkOffMapStop(const std::string &reason) {
  off_map_stop_ = true;
  off_map_reason_ = reason;
  ADEBUG << "E2EMap off-map stop triggered: " << reason
         << " lateral_m=" << off_map_lateral_m_;
}

bool E2EMap::IsWithinHdMapLaneBoundary(
    const apollo::common::VehicleState &vehicle_state,
    double *boundary_violation_m) const {
  if (boundary_violation_m != nullptr) {
    *boundary_violation_m = 0.0;
  }
  if (hdmap_ == nullptr) {
    hdmap_ = hdmap::HDMapUtil::BaseMapPtr();
  }
  if (hdmap_ == nullptr) {
    return true;
  }
  const auto point = PointFactory::ToPointENU(vehicle_state);
  std::vector<hdmap::LaneInfoConstPtr> lanes;
  if (hdmap_->GetLanes(point, hdmap_lane_search_radius_m_, &lanes) != 0 ||
      lanes.empty()) {
    // No lane near the pose: the map does not cover this point. That is not
    // "left the lane", so do not force a stop.
    return true;
  }
  static constexpr double kSEpsilon = 0.5;
  static constexpr double kMinHalfWidth = 0.5;
  double max_violation = 0.0;
  for (const auto &lane : lanes) {
    if (lane == nullptr) {
      continue;
    }
    double s = 0.0;
    double l = 0.0;
    if (!lane->GetProjection({point.x(), point.y()}, &s, &l)) {
      continue;
    }
    if (s > (lane->total_length() + kSEpsilon) || (s + kSEpsilon) < 0.0) {
      continue;
    }
    double left_width = 0.0;
    double right_width = 0.0;
    lane->GetWidth(s, &left_width, &right_width);
    if (left_width < kMinHalfWidth) {
      left_width = kMinHalfWidth;
    }
    if (right_width < kMinHalfWidth) {
      right_width = kMinHalfWidth;
    }
    const double margin = lane_boundary_margin_m_;
    const double left_limit = left_width - margin;
    const double right_limit = right_width - margin;
    if (left_limit < 0.0 || right_limit < 0.0) {
      continue;
    }
    if (l <= left_limit && l >= -right_limit) {
      return true;
    }
    // The recorded vehicle rides the curb, a few tenths of a meter outside
    // the mapped lane line. That is still on the road edge.
    const double outside =
        std::max(0.0, std::max(l - left_width, -right_width - l));
    if (outside <= 0.8) {
      return true;
    }
    const double associate_m = std::max(left_width, right_width) + 0.5;
    if (std::fabs(l) > associate_m && outside > 0.8) {
      continue;
    }
    const double violation =
        std::max({0.0, l - left_limit, -right_limit - l});
    max_violation = std::max(max_violation, violation);
  }
  if (boundary_violation_m != nullptr) {
    *boundary_violation_m = max_violation;
  }
  // max_violation == 0 means every nearby lane was too far to be this road.
  return max_violation == 0.0;
}

bool E2EMap::CanProcess(const planning::PlanningCommand &command) const {
  return command.has_lane_follow_command();
}

hdmap::LaneWaypoint E2EMap::ToLaneWaypoint(
    const routing::LaneWaypoint &waypoint) const {
  auto lane = hdmap_->GetLaneById(hdmap::MakeMapId(waypoint.id()));
  ACHECK(lane) << "Invalid lane id: " << waypoint.id();
  return hdmap::LaneWaypoint(lane, waypoint.s());
}

hdmap::LaneSegment E2EMap::ToLaneSegment(
    const routing::LaneSegment &segment) const {
  auto lane = hdmap_->GetLaneById(hdmap::MakeMapId(segment.id()));
  ACHECK(lane) << "Invalid lane id: " << segment.id();
  return hdmap::LaneSegment(lane, segment.start_s(), segment.end_s());
}

void E2EMap::UpdateNextRoutingWaypointIndex(int cur_index) {
  if (cur_index < 0) {
    next_routing_waypoint_index_ = 0;
    return;
  }
  if (cur_index >= static_cast<int>(route_indices_.size())) {
    next_routing_waypoint_index_ = routing_waypoint_index_.size() - 1;
    return;
  }
  // Search backwards when the car is driven backward on the route.
  while (next_routing_waypoint_index_ != 0 &&
         next_routing_waypoint_index_ < routing_waypoint_index_.size() &&
         routing_waypoint_index_[next_routing_waypoint_index_].index >
             cur_index) {
    --next_routing_waypoint_index_;
  }
  while (next_routing_waypoint_index_ != 0 &&
         next_routing_waypoint_index_ < routing_waypoint_index_.size() &&
         routing_waypoint_index_[next_routing_waypoint_index_].index ==
             cur_index &&
         adc_waypoint_.s <
             routing_waypoint_index_[next_routing_waypoint_index_].waypoint.s) {
    --next_routing_waypoint_index_;
  }
  // Search forwards
  while (next_routing_waypoint_index_ < routing_waypoint_index_.size() &&
         routing_waypoint_index_[next_routing_waypoint_index_].index <
             cur_index) {
    ++next_routing_waypoint_index_;
  }
  while (next_routing_waypoint_index_ < routing_waypoint_index_.size() &&
         cur_index ==
             routing_waypoint_index_[next_routing_waypoint_index_].index &&
         adc_waypoint_.s >=
             routing_waypoint_index_[next_routing_waypoint_index_].waypoint.s) {
    ++next_routing_waypoint_index_;
  }
  if (next_routing_waypoint_index_ >= routing_waypoint_index_.size()) {
    next_routing_waypoint_index_ = routing_waypoint_index_.size() - 1;
  }
}

std::vector<routing::LaneWaypoint> E2EMap::FutureRouteWaypoints() const {
  const auto &waypoints =
      last_command_.lane_follow_command().routing_request().waypoint();
  return std::vector<routing::LaneWaypoint>(
      waypoints.begin() + next_routing_waypoint_index_, waypoints.end());
}

void E2EMap::GetEndLaneWayPoint(
    std::shared_ptr<routing::LaneWaypoint> &end_point) const {
  if (!last_command_.has_lane_follow_command() ||
      !last_command_.lane_follow_command().has_routing_request()) {
    end_point = nullptr;
    return;
  }
  const auto &routing_request =
      last_command_.lane_follow_command().routing_request();
  if (routing_request.waypoint().size() < 1) {
    end_point = nullptr;
    return;
  }
  end_point = std::make_shared<routing::LaneWaypoint>();
  end_point->CopyFrom(*(routing_request.waypoint().rbegin()));
}

hdmap::LaneInfoConstPtr E2EMap::GetLaneById(const hdmap::Id &id) const {
  if (nullptr == hdmap_) {
    return nullptr;
  }
  return hdmap_->GetLaneById(id);
}

bool E2EMap::IsValid(const planning::PlanningCommand &command) const {
  if (!CanProcess(command)) {
    return false;
  }
  const auto &routing = command.lane_follow_command();
  const int num_road = routing.road_size();
  if (num_road == 0) {
    return false;
  }
  if (!routing.has_routing_request() ||
      routing.routing_request().waypoint_size() < 2) {
    AERROR << "Routing does not have request.";
    return false;
  }
  for (const auto &waypoint : routing.routing_request().waypoint()) {
    if (!waypoint.has_id() || !waypoint.has_s()) {
      AERROR << "Routing waypoint has no lane_id or s.";
      return false;
    }
  }
  return true;
}

void E2EMap::UpdateRoutingRange(int adc_index) {
  // Track routing range.
  range_lane_ids_.clear();
  range_start_ = std::max(0, adc_index - 1);
  range_end_ = range_start_;
  while (range_end_ < static_cast<int>(route_indices_.size())) {
    const auto &lane_id = route_indices_[range_end_].segment.lane->id().id();
    if (range_lane_ids_.count(lane_id) != 0) {
      break;
    }
    range_lane_ids_.insert(lane_id);
    ++range_end_;
  }
}

bool E2EMap::UpdateVehicleState(const VehicleState &vehicle_state) {
  if (!IsValid(last_command_)) {
    ADEBUG << "Skip vehicle-state update: no valid routing command.";
    route_segments_lane_ids_.clear();
    return false;
  }
  if (!adc_state_.has_x() ||
      (common::util::DistanceXY(adc_state_, vehicle_state) >
       replan_lateral_distance_threshold +
           replan_longitudinal_distance_threshold)) {
    // Position is reset, but not replan.
    next_routing_waypoint_index_ = 0;
    adc_route_index_ = -1;
    stop_for_destination_ = false;
  }

  adc_state_ = vehicle_state;
  if (!GetNearestPointFromRouting(vehicle_state, &adc_waypoint_)) {
    AERROR << "Failed to get waypoint from routing with point: " << "("
           << vehicle_state.x() << ", " << vehicle_state.y() << ", "
           << vehicle_state.z() << ").";
    route_segments_lane_ids_.clear();
    return false;
  }
  int route_index = GetWaypointIndex(adc_waypoint_);
  if (route_index < 0 ||
      route_index >= static_cast<int>(route_indices_.size())) {
    const bool past_route_end =
        stop_for_destination_ || IsWaypointPastLastRouteSegment(adc_waypoint_);
    if (!route_indices_.empty() && past_route_end) {
      const int last = static_cast<int>(route_indices_.size()) - 1;
      route_index = last;
      adc_route_index_ = last;
      adc_waypoint_.lane = route_indices_[last].segment.lane;
      const double seg_start = route_indices_[last].segment.start_s;
      const double seg_end = route_indices_[last].segment.end_s;
      adc_waypoint_.s = std::min(std::max(adc_waypoint_.s, seg_start), seg_end);
      AWARN << "Waypoint past route end; clamped adc to terminal segment "
            << route_indices_[last].segment.lane->id().id()
            << " s=" << adc_waypoint_.s;
    } else {
      AERROR << "Cannot find waypoint: " << adc_waypoint_.DebugString();
      return false;
    }
  }

  ADEBUG << "adc_waypoint_" << adc_waypoint_.DebugString() << "route_index"
         << route_index;
  // Track how many routing request waypoints the adc have passed.
  UpdateNextRoutingWaypointIndex(route_index);
  adc_route_index_ = route_index;
  UpdateRoutingRange(adc_route_index_);

  if (routing_waypoint_index_.empty()) {
    AERROR << "No routing waypoint index.";
    return false;
  }

  // A destination waypoint at the exact end of a lane segment may not be
  // included in routing_waypoint_index_. Use the routing distance instead of
  // treating the last indexed waypoint as the destination.
  const double distance_to_destination_m = GetDistanceToDestination();
  stop_for_destination_ =
      std::isfinite(distance_to_destination_m) &&
      distance_to_destination_m <= 1.0;
  return true;
}

bool E2EMap::UpdatePlanningCommand(
    const planning::PlanningCommand &command) {
  if (!CanProcess(command)) {
    AERROR << "Command cannot be processed by E2EMap!";
    return false;
  }
  if (hdmap_ == nullptr) {
    hdmap_ = hdmap::HDMapUtil::BaseMapPtr();
    if (hdmap_ == nullptr) {
      return false;
    }
  }
  if (!PncMapBase::UpdatePlanningCommand(command)) {
    return false;
  }
  const auto &routing = command.lane_follow_command();
  range_lane_ids_.clear();
  route_indices_.clear();
  all_lane_ids_.clear();
  route_segments_lane_ids_.clear();
  for (int road_index = 0; road_index < routing.road_size(); ++road_index) {
    const auto &road_segment = routing.road(road_index);
    for (int passage_index = 0; passage_index < road_segment.passage_size();
         ++passage_index) {
      const auto &passage = road_segment.passage(passage_index);
      for (int lane_index = 0; lane_index < passage.segment_size();
           ++lane_index) {
        all_lane_ids_.insert(passage.segment(lane_index).id());
        route_indices_.emplace_back();
        route_indices_.back().segment =
            ToLaneSegment(passage.segment(lane_index));
        if (route_indices_.back().segment.lane == nullptr) {
          AERROR << "Failed to get lane segment from passage.";
          return false;
        }
        route_indices_.back().index = {road_index, passage_index, lane_index};

        if (road_index == routing.road_size() - 1 &&
            lane_index == passage.segment_size() - 1 && passage.can_exit()) {
          dest_lane_segment_ = passage.segment(lane_index);
        }
      }
    }
  }

  range_start_ = 0;
  range_end_ = 0;
  adc_route_index_ = -1;
  next_routing_waypoint_index_ = 0;
  UpdateRoutingRange(adc_route_index_);

  routing_waypoint_index_.clear();
  const auto &request_waypoints = routing.routing_request().waypoint();
  if (request_waypoints.empty()) {
    AERROR << "Invalid routing: no request waypoints.";
    return false;
  }
  int i = 0;
  for (size_t j = 0; j < route_indices_.size(); ++j) {
    while (i < request_waypoints.size() &&
           hdmap::RouteSegments::WithinLaneSegment(route_indices_[j].segment,
                                                   request_waypoints.Get(i))) {
      routing_waypoint_index_.emplace_back(
          hdmap::LaneWaypoint(route_indices_[j].segment.lane,
                              request_waypoints.Get(i).s()),
          j);
      ++i;
    }
  }
  adc_waypoint_ = hdmap::LaneWaypoint();
  stop_for_destination_ = false;
  return true;
}

int E2EMap::SearchForwardWaypointIndex(
    int start, const hdmap::LaneWaypoint &waypoint) const {
  int i = std::max(start, 0);
  while (i < static_cast<int>(route_indices_.size()) &&
         !hdmap::RouteSegments::WithinLaneSegment(route_indices_[i].segment,
                                                  waypoint)) {
    ++i;
  }
  return i;
}

int E2EMap::SearchBackwardWaypointIndex(
    int start, const hdmap::LaneWaypoint &waypoint) const {
  int i = std::min(static_cast<int>(route_indices_.size() - 1), start);
  while (i >= 0 && !hdmap::RouteSegments::WithinLaneSegment(
                       route_indices_[i].segment, waypoint)) {
    --i;
  }
  return i;
}

int E2EMap::NextWaypointIndex(int index) const {
  if (index >= static_cast<int>(route_indices_.size() - 1)) {
    return static_cast<int>(route_indices_.size()) - 1;
  } else if (index < 0) {
    return 0;
  } else {
    return index + 1;
  }
}

int E2EMap::GetWaypointIndex(const hdmap::LaneWaypoint &waypoint) const {
  int forward_index = SearchForwardWaypointIndex(adc_route_index_, waypoint);
  if (forward_index >= static_cast<int>(route_indices_.size())) {
    return SearchBackwardWaypointIndex(adc_route_index_, waypoint);
  }
  if (forward_index == adc_route_index_ ||
      forward_index == adc_route_index_ + 1) {
    return forward_index;
  }
  auto backward_index = SearchBackwardWaypointIndex(adc_route_index_, waypoint);
  if (backward_index < 0) {
    return forward_index;
  }

  return (backward_index + 1 == adc_route_index_) ? backward_index
                                                  : forward_index;
}

bool E2EMap::IsWaypointPastLastRouteSegment(
    const hdmap::LaneWaypoint &waypoint) const {
  if (route_indices_.empty() || waypoint.lane == nullptr) {
    return false;
  }
  const auto &seg = route_indices_.back().segment;
  if (seg.lane == nullptr) {
    return false;
  }
  if (waypoint.lane->id().id() != seg.lane->id().id()) {
    return false;
  }
  static constexpr double kPastEndEps = 0.5;
  return waypoint.s > seg.end_s + kPastEndEps;
}

bool E2EMap::PassageToSegments(routing::Passage passage,
                                      hdmap::RouteSegments *segments) const {
  CHECK_NOTNULL(segments);
  segments->clear();
  for (const auto &lane : passage.segment()) {
    auto lane_ptr = hdmap_->GetLaneById(hdmap::MakeMapId(lane.id()));
    if (!lane_ptr) {
      AERROR << "Failed to find lane: " << lane.id();
      return false;
    }
    segments->emplace_back(lane_ptr, std::max(0.0, lane.start_s()),
                           std::min(lane_ptr->total_length(), lane.end_s()));
  }
  return !segments->empty();
}

std::vector<int> E2EMap::GetNeighborPassages(
    const routing::RoadSegment &road, int start_passage) const {
  CHECK_GE(start_passage, 0);
  CHECK_LE(start_passage, road.passage_size());
  std::vector<int> result;
  const auto &source_passage = road.passage(start_passage);
  result.emplace_back(start_passage);
  if (source_passage.change_lane_type() == routing::FORWARD) {
    return result;
  }
  if (source_passage.can_exit()) {  // No need to change lane
    return result;
  }
  hdmap::RouteSegments source_segments;
  if (!PassageToSegments(source_passage, &source_segments)) {
    AERROR << "Failed to convert passage to segments";
    return result;
  }
  if (next_routing_waypoint_index_ < routing_waypoint_index_.size() &&
      source_segments.IsWaypointOnSegment(
          routing_waypoint_index_[next_routing_waypoint_index_].waypoint)) {
    ADEBUG << "Need to pass next waypoint[" << next_routing_waypoint_index_
           << "] before change lane";
    return result;
  }
  std::unordered_set<std::string> neighbor_lanes;
  if (source_passage.change_lane_type() == routing::LEFT) {
    for (const auto &segment : source_segments) {
      for (const auto &left_id :
           segment.lane->lane().left_neighbor_forward_lane_id()) {
        neighbor_lanes.insert(left_id.id());
      }
    }
  } else if (source_passage.change_lane_type() == routing::RIGHT) {
    for (const auto &segment : source_segments) {
      for (const auto &right_id :
           segment.lane->lane().right_neighbor_forward_lane_id()) {
        neighbor_lanes.insert(right_id.id());
      }
    }
  }

  for (int i = 0; i < road.passage_size(); ++i) {
    if (i == start_passage) {
      continue;
    }
    const auto &target_passage = road.passage(i);
    for (const auto &segment : target_passage.segment()) {
      if (neighbor_lanes.count(segment.id())) {
        result.emplace_back(i);
        break;
      }
    }
  }
  return result;
}

bool E2EMap::GetNearestPointFromRouting(
    const common::VehicleState &state, hdmap::LaneWaypoint *waypoint) const {
  waypoint->lane = nullptr;
  std::vector<hdmap::LaneInfoConstPtr> lanes;
  const auto point = PointFactory::ToPointENU(state);
  std::vector<hdmap::LaneInfoConstPtr> valid_lanes;
  for (auto lane_id : all_lane_ids_) {
    hdmap::Id id = hdmap::MakeMapId(lane_id);
    auto lane = hdmap_->GetLaneById(id);
    if (nullptr != lane) {
      valid_lanes.emplace_back(lane);
    }
  }

  // Get nearest_waypoints for current position
  std::vector<hdmap::LaneWaypoint> valid_way_points;
  for (const auto &lane : valid_lanes) {
    if (range_lane_ids_.count(lane->id().id()) == 0) {
      ADEBUG << "not in range" << lane->id().id();
      continue;
    }
    if (route_segments_lane_ids_.size() > 0 &&
        route_segments_lane_ids_.count(lane->id().id()) == 0) {
      ADEBUG << "not in last frame route_segments: " << lane->id().id();
      continue;
    }
    double s = 0.0;
    double l = 0.0;
    {
      if (!lane->GetProjection({point.x(), point.y()}, &s, &l)) {
        continue;
      }
      ADEBUG << lane->id().id() << "," << s << "," << l;
      // Use large epsilon to allow projection diff
      static constexpr double kEpsilon = 0.5;
      if (s > (lane->total_length() + kEpsilon) || (s + kEpsilon) < 0.0) {
        continue;
      }
      double lane_heading = lane->Heading(s);
      if (std::fabs(common::math::AngleDiff(lane_heading, state.heading())) >
          M_PI_2 * 1.5) {
        continue;
      }
    }

    valid_way_points.emplace_back();
    auto &last = valid_way_points.back();
    last.lane = lane;
    last.s = s;
    last.l = l;
    ADEBUG << "distance:" << std::fabs(l);
  }
  if (valid_way_points.empty()) {
    AERROR << "Failed to find nearest point: " << point.ShortDebugString();
    return false;
  }

  // find closest lane that satisfy vehicle heading
  int closest_index = -1;
  double distance = std::numeric_limits<double>::max();
  double lane_heading = 0.0;
  double vehicle_heading = state.heading();
  for (size_t i = 0; i < valid_way_points.size(); i++) {
    lane_heading = valid_way_points[i].lane->Heading(valid_way_points[i].s);
    if (std::abs(common::math::AngleDiff(lane_heading, vehicle_heading)) >
        M_PI_2 * 1.5) {
      continue;
    }
    if (std::fabs(valid_way_points[i].l) < distance) {
      distance = std::fabs(valid_way_points[i].l);
      closest_index = i;
    }
  }
  if (closest_index == -1) {
    AERROR << "Can not find nearest waypoint. vehicle heading:"
           << vehicle_heading << "lane heading:" << lane_heading;
    return false;
  }
  waypoint->lane = valid_way_points[closest_index].lane;
  waypoint->s = valid_way_points[closest_index].s;
  waypoint->l = valid_way_points[closest_index].l;
  return true;
}

hdmap::LaneInfoConstPtr E2EMap::GetRouteSuccessor(
    hdmap::LaneInfoConstPtr lane) const {
  if (lane->lane().successor_id().empty()) {
    return nullptr;
  }
  hdmap::Id preferred_id = lane->lane().successor_id(0);
  for (const auto &lane_id : lane->lane().successor_id()) {
    if (range_lane_ids_.count(lane_id.id()) != 0) {
      preferred_id = lane_id;
      break;
    }
  }
  return hdmap_->GetLaneById(preferred_id);
}

hdmap::LaneInfoConstPtr E2EMap::GetRoutePredecessor(
    hdmap::LaneInfoConstPtr lane) const {
  if (lane->lane().predecessor_id().empty()) {
    return nullptr;
  }

  std::unordered_set<std::string> predecessor_ids;
  for (const auto &lane_id : lane->lane().predecessor_id()) {
    predecessor_ids.insert(lane_id.id());
  }

  hdmap::Id preferred_id = lane->lane().predecessor_id(0);
  for (const auto &route_index : route_indices_) {
    auto &lane = route_index.segment.lane->id();
    if (predecessor_ids.count(lane.id()) != 0) {
      preferred_id = lane;
      break;
    }
  }
  return hdmap_->GetLaneById(preferred_id);
}

bool E2EMap::ExtendSegments(const hdmap::RouteSegments &segments,
                                   const common::PointENU &point,
                                   double look_backward, double look_forward,
                                   hdmap::RouteSegments *extended_segments) {
  common::SLPoint sl;
  hdmap::LaneWaypoint waypoint;
  if (!segments.GetProjection(point, &sl, &waypoint)) {
    AERROR << "point: " << point.ShortDebugString() << " is not on segment";
    return false;
  }
  return ExtendSegments(segments, sl.s() - look_backward, sl.s() + look_forward,
                        extended_segments);
}

bool E2EMap::ExtendSegments(
    const hdmap::RouteSegments &segments, double start_s, double end_s,
    hdmap::RouteSegments *const truncated_segments) const {
  if (segments.empty()) {
    AERROR << "The input segments is empty";
    return false;
  }
  CHECK_NOTNULL(truncated_segments);
  truncated_segments->SetProperties(segments);

  if (start_s >= end_s) {
    AERROR << "start_s(" << start_s << " >= end_s(" << end_s << ")";
    return false;
  }
  std::unordered_set<std::string> unique_lanes;
  static constexpr double kRouteEpsilon = 1e-3;
  // Extend the trajectory towards the start of the trajectory.
  if (start_s < 0) {
    const auto &first_segment = *segments.begin();
    auto lane = first_segment.lane;
    double s = first_segment.start_s;
    double extend_s = -start_s;
    std::vector<hdmap::LaneSegment> extended_lane_segments;
    while (extend_s > kRouteEpsilon) {
      if (s <= kRouteEpsilon) {
        lane = GetRoutePredecessor(lane);
        if (lane == nullptr ||
            unique_lanes.find(lane->id().id()) != unique_lanes.end()) {
          break;
        }
        s = lane->total_length();
      } else {
        const double length = std::min(s, extend_s);
        extended_lane_segments.emplace_back(lane, s - length, s);
        extend_s -= length;
        s -= length;
        unique_lanes.insert(lane->id().id());
      }
    }
    truncated_segments->insert(truncated_segments->begin(),
                               extended_lane_segments.rbegin(),
                               extended_lane_segments.rend());
  }
  bool found_loop = false;
  double router_s = 0;
  for (const auto &lane_segment : segments) {
    const double adjusted_start_s = std::max(
        start_s - router_s + lane_segment.start_s, lane_segment.start_s);
    const double adjusted_end_s =
        std::min(end_s - router_s + lane_segment.start_s, lane_segment.end_s);
    if (adjusted_start_s < adjusted_end_s) {
      if (!truncated_segments->empty() &&
          truncated_segments->back().lane->id().id() ==
              lane_segment.lane->id().id()) {
        truncated_segments->back().end_s = adjusted_end_s;
      } else if (unique_lanes.find(lane_segment.lane->id().id()) ==
                 unique_lanes.end()) {
        truncated_segments->emplace_back(lane_segment.lane, adjusted_start_s,
                                         adjusted_end_s);
        unique_lanes.insert(lane_segment.lane->id().id());
      } else {
        found_loop = true;
        break;
      }
    }
    router_s += (lane_segment.end_s - lane_segment.start_s);
    if (router_s > end_s) {
      break;
    }
  }
  if (found_loop) {
    return true;
  }

  // adjust end_s to match reference_line_endpoint_extend_length
  double last_lane_segment_length =
      segments.back().end_s - segments.back().start_s;
  auto last_lane = segments.back().lane;
  bool last_lane_can_exit =
      last_lane->id().id() == dest_lane_segment_.id() &&
      (adc_waypoint_.lane->id().id() != dest_lane_segment_.id() ||
       (adc_waypoint_.lane->id().id() == dest_lane_segment_.id() &&
        adc_waypoint_.s < dest_lane_segment_.end_s() + 1.0));
  if (last_lane_can_exit) {
    end_s =
        std::max(router_s - kRouteEpsilon,
                 router_s - last_lane_segment_length +
                     dest_lane_segment_.end_s() - dest_lane_segment_.start_s() +
                     reference_line_endpoint_extend_length);
  }

  // Extend the trajectory towards the end of the trajectory.
  if (router_s < end_s && !truncated_segments->empty()) {
    auto &back = truncated_segments->back();
    if (back.lane->total_length() > back.end_s) {
      double origin_end_s = back.end_s;
      back.end_s =
          std::min(back.end_s + end_s - router_s, back.lane->total_length());
      router_s += back.end_s - origin_end_s;
    }
  }

  while (router_s < end_s - kRouteEpsilon) {
    last_lane = GetRouteSuccessor(last_lane);
    if (last_lane == nullptr ||
        unique_lanes.find(last_lane->id().id()) != unique_lanes.end()) {
      break;
    }

    bool last_lane_can_exit =
        last_lane->id().id() == dest_lane_segment_.id() &&
        (adc_waypoint_.lane->id().id() != dest_lane_segment_.id() ||
         (adc_waypoint_.lane->id().id() == dest_lane_segment_.id() &&
          adc_waypoint_.s < dest_lane_segment_.end_s() + 1.0));

    // adjust end_s to match reference_line_endpoint_extend_length
    if (last_lane_can_exit) {
      end_s = std::max(router_s + 1.0,
                       router_s + dest_lane_segment_.end_s() -
                           dest_lane_segment_.start_s() +
                           reference_line_endpoint_extend_length);
    }

    const double length = std::min(end_s - router_s, last_lane->total_length());
    truncated_segments->emplace_back(last_lane, 0, length);
    unique_lanes.insert(last_lane->id().id());
    router_s += length;
    AINFO << last_lane->id().id() << ", add length: " << length << ", router_s: " << router_s << ", end_s: " << end_s;
  }
  return true;
}

void E2EMap::AppendLaneToPoints(
    hdmap::LaneInfoConstPtr lane, const double start_s, const double end_s,
    std::vector<hdmap::MapPathPoint> *const points) {
  if (points == nullptr || start_s >= end_s) {
    return;
  }
  double accumulate_s = 0.0;
  for (size_t i = 0; i < lane->points().size(); ++i) {
    if (accumulate_s >= start_s && accumulate_s <= end_s) {
      points->emplace_back(lane->points()[i], lane->headings()[i],
                           hdmap::LaneWaypoint(lane, accumulate_s));
    }
    if (i < lane->segments().size()) {
      const auto &segment = lane->segments()[i];
      const double next_accumulate_s = accumulate_s + segment.length();
      if (start_s > accumulate_s && start_s < next_accumulate_s) {
        points->emplace_back(segment.start() + segment.unit_direction() *
                                                   (start_s - accumulate_s),
                             lane->headings()[i],
                             hdmap::LaneWaypoint(lane, start_s));
      }
      if (end_s > accumulate_s && end_s < next_accumulate_s) {
        points->emplace_back(
            segment.start() + segment.unit_direction() * (end_s - accumulate_s),
            lane->headings()[i], hdmap::LaneWaypoint(lane, end_s));
      }
      accumulate_s = next_accumulate_s;
    }
    if (accumulate_s > end_s) {
      break;
    }
  }
}

void E2EMap::UpdateRouteSegmentsLaneIds(
    const std::list<hdmap::RouteSegments> *route_segments) {
  route_segments_lane_ids_.clear();
  for (auto &route_seg : *route_segments) {
    for (auto &lane_seg : route_seg) {
      if (nullptr == lane_seg.lane) {
        continue;
      }
      route_segments_lane_ids_.insert(lane_seg.lane->id().id());
    }
  }
}

apollo::hdmap::LaneWaypoint E2EMap::GetAdcWaypoint() const {
  return adc_waypoint_;
}

hdmap::LaneSegment E2EMap::ObstacleBypassRouteSegment() const {
  if (adc_route_index_ < 0 ||
      adc_route_index_ >= static_cast<int>(route_indices_.size())) {
    return {};
  }
  const auto& route_index = route_indices_[adc_route_index_];
  const auto& passage = last_command_.lane_follow_command()
                            .road(route_index.index[0])
                            .passage(route_index.index[1]);
  return passage.can_exit() && passage.change_lane_type() == routing::FORWARD
             ? route_index.segment
             : hdmap::LaneSegment{};
}

hdmap::RouteSegments E2EMap::ObstacleBypassPassage() const {
  hdmap::RouteSegments result;
  if (!ObstacleBypassRouteSegment().lane) {
    return result;
  }
  const auto& current = route_indices_[adc_route_index_];
  const auto& index = current.index;
  const auto& routing = last_command_.lane_follow_command();
  double length_ahead = current.segment.start_s - adc_waypoint_.s;
  for (int r = index[0]; r < routing.road_size(); ++r) {
    const auto& road = routing.road(r);
    if (r != index[0] && road.passage_size() != 1) {
      break;
    }
    const auto& passage = road.passage(r == index[0] ? index[1] : 0);
    if (!passage.can_exit() || passage.change_lane_type() != routing::FORWARD) {
      break;
    }
    for (int i = r == index[0] ? index[2] : 0; i < passage.segment_size(); ++i) {
      if (!AppendConnectedLane(ToLaneSegment(passage.segment(i)), &result)) {
        return result;
      }
      length_ahead += result.back().Length();
      // Includes the 28 m obstacle search and the return to the original lane.
      if (length_ahead >= 80.0) {
        return result;
      }
    }
  }
  return result;
}

std::shared_ptr<const RouteLaneChange> E2EMap::GetRouteLaneChange() const {
  if (adc_route_index_ < 0 ||
      adc_route_index_ >= static_cast<int>(route_indices_.size())) {
    return {};
  }
  const auto& current = route_indices_[adc_route_index_];
  const auto& road = last_command_.lane_follow_command().road(current.index[0]);
  const int passage_index = current.index[1];
  const auto& passage = road.passage(passage_index);
  if (passage.can_exit() || passage.change_lane_type() == routing::FORWARD) {
    return {};
  }
  const bool left = passage.change_lane_type() == routing::LEFT;
  const auto& lane = current.segment.lane->lane();
  const auto& neighbors = left ? lane.left_neighbor_forward_lane_id()
                               : lane.right_neighbor_forward_lane_id();
  const auto connected_segments = [&](const routing::Passage& route, int first) {
    hdmap::RouteSegments segments;
    for (int i = first; i < route.segment_size(); ++i) {
      if (!AppendConnectedLane(ToLaneSegment(route.segment(i)), &segments)) {
        break;
      }
    }
    return segments;
  };
  for (const int candidate : GetNeighborPassages(road, passage_index)) {
    if (candidate == passage_index) {
      continue;
    }
    const auto& target = road.passage(candidate);
    for (int i = 0; i < target.segment_size(); ++i) {
      const auto& segment = target.segment(i);
      if (std::any_of(neighbors.begin(), neighbors.end(), [&](const auto& id) {
            return id.id() == segment.id();
          })) {
        auto change = std::make_shared<RouteLaneChange>();
        change->source = connected_segments(passage, current.index[2]);
        change->target = connected_segments(target, i);
        change->left = left;
        if (!change->source.empty() && !change->target.empty()) {
          return change;
        }
      }
    }
  }
  return {};
}

std::shared_ptr<const RouteLaneChange> E2EMap::GetManualLaneChange(
    bool left) const {
  if (adc_route_index_ < 0 ||
      adc_route_index_ >= static_cast<int>(route_indices_.size()) ||
      adc_waypoint_.lane == nullptr || hdmap_ == nullptr) {
    return {};
  }

  const auto& current = route_indices_[adc_route_index_];
  const auto& road =
      last_command_.lane_follow_command().road(current.index[0]);
  const auto& passage = road.passage(current.index[1]);
  const auto adjacent =
      left ? hdmap::LeftNeighborWaypoint(adc_waypoint_)
           : hdmap::RightNeighborWaypoint(adc_waypoint_);
  if (adjacent.lane == nullptr) {
    return {};
  }

  auto change = std::make_shared<RouteLaneChange>();
  change->left = left;

  // Keep the source on the routed passage. Starting at the measured station
  // avoids replaying the route behind the vehicle.
  for (int i = current.index[2]; i < passage.segment_size(); ++i) {
    auto segment = ToLaneSegment(passage.segment(i));
    if (i == current.index[2]) {
      segment.start_s = std::max(segment.start_s, adc_waypoint_.s);
    }
    if (!AppendConnectedLane(segment, &change->source)) {
      break;
    }
  }
  if (change->source.empty()) {
    return {};
  }

  // At a fork the target corridor ends before choosing an unrequested branch.
  auto target_lane = adjacent.lane;
  double target_start_s = adjacent.s;
  for (int hop = 0; hop < 8 && target_lane != nullptr; ++hop) {
    if (!AppendConnectedLane(
            {target_lane, target_start_s, target_lane->total_length()},
            &change->target)) {
      break;
    }
    if (hdmap::RouteSegments::Length(change->target) >= 80.0 ||
        target_lane->lane().successor_id_size() != 1) {
      break;
    }
    target_lane = hdmap_->GetLaneById(target_lane->lane().successor_id(0));
    target_start_s = 0.0;
  }
  if (change->target.empty()) {
    return {};
  }

  return change;
}

bool E2EMap::HasClearStraightRouteAhead(double distance_m,
                                      double heading) const {
  const auto segment = ObstacleBypassRouteSegment();
  const auto& lane = adc_waypoint_.lane;
  const double start_s = adc_waypoint_.s;
  const double end_s = start_s + distance_m;
  if (lane == nullptr || !segment.lane ||
      std::abs(adc_waypoint_.l) > 0.6 ||
      end_s > std::min(segment.end_s, lane->total_length())) {
    return false;
  }
  const int samples = static_cast<int>(std::ceil(distance_m / 0.5));
  for (int i = 0; i <= samples; ++i) {
    const double s = std::min(start_s + i * 0.5, end_s);
    if (std::abs(std::remainder(lane->Heading(s) - heading, 2.0 * M_PI)) >
        0.12) {
      return false;
    }
  }
  // Leave controlled areas to the model and the normal stop rules.
  for (const auto* overlaps : {&lane->signals(), &lane->stop_signs(),
                               &lane->yield_signs(), &lane->junctions(),
                               &lane->crosswalks(), &lane->barrier_gates()}) {
    for (const auto& overlap : *overlaps) {
      const auto* object = overlap->GetObjectOverlapInfo(lane->id());
      if (object != nullptr && object->has_lane_overlap_info() &&
          object->lane_overlap_info().end_s() >= start_s &&
          object->lane_overlap_info().start_s() <= end_s + vehicle_front_m_) {
        return false;
      }
    }
  }
  return true;
}

double E2EMap::GetDistanceToDestination() const {
  if (adc_route_index_ < 0 || adc_route_index_ >= route_indices_.size()) {
    AERROR << "adc_route_index error, can not get distance to destination.";
    return std::numeric_limits<double>::infinity();
  }
  const auto &routing = last_command_.lane_follow_command();
  int adc_road_index = route_indices_[adc_route_index_].index[0];
  int adc_passage_index = route_indices_[adc_route_index_].index[1];
  int adc_lane_index = route_indices_[adc_route_index_].index[2];

  bool get_adc_exit_waypoint =
      routing.road(adc_road_index).passage(adc_passage_index).can_exit();
  int start_passage_index = adc_passage_index;
  int start_lane_index = adc_lane_index;
  double start_lane_s = adc_waypoint_.s;

  double dis_to_destination = 0.0;

  for (int road_index = adc_road_index; road_index < routing.road_size();
       ++road_index) {
    const auto &road_segment = routing.road(road_index);
    for (int passage_index = 0; passage_index < road_segment.passage_size();
         ++passage_index) {
      const auto &passage = road_segment.passage(passage_index);
      if (!passage.can_exit()) {
        continue;
      }
      // check this passsage is can_exit
      if (!get_adc_exit_waypoint) {
        get_adc_exit_waypoint = true;
        // find adc waypoint in passage which can exit
        for (int index = 0; index < passage.segment_size(); ++index) {
          auto lane = hdmap_->GetLaneById(
              hdmap::MakeMapId(passage.segment(index).id()));
          double s = 0.0;
          double l = 0.0;
          if (!lane->GetProjection({adc_state_.x(), adc_state_.y()}, &s, &l)) {
            continue;
          }
          static constexpr double kEpsilon = 0.5;
          if (s > (lane->total_length() + kEpsilon) || (s + kEpsilon) < 0.0) {
            continue;
          }
          start_passage_index = passage_index;
          start_lane_index = index;
          start_lane_s = s;
        }
      }

      // add distance by lane in can_exit passage
      if (get_adc_exit_waypoint) {
        if (road_index == adc_road_index &&
            passage_index == start_passage_index) {
          for (int lane_index = start_lane_index;
               lane_index < passage.segment_size(); ++lane_index) {
            if (lane_index == start_lane_index) {
              dis_to_destination +=
                  passage.segment(lane_index).end_s() - start_lane_s;
            } else {
              dis_to_destination += passage.segment(lane_index).end_s() -
                                    passage.segment(lane_index).start_s();
            }
          }
        } else {
          for (int lane_index = 0; lane_index < passage.segment_size();
               ++lane_index) {
            dis_to_destination += passage.segment(lane_index).end_s() -
                                  passage.segment(lane_index).start_s();
          }
        }
        break;
      }
    }
  }
  return dis_to_destination;
}

std::vector<apollo::common::PathPoint> E2EMap::SampleForwardRoute(
    double distance_m) const {
  std::vector<apollo::common::PathPoint> path;
  if (adc_route_index_ < 0 ||
      adc_route_index_ >= static_cast<int>(route_indices_.size())) {
    return path;
  }
  constexpr double kStepM = 0.25;
  double route_s = 0.0;
  double sample_s = 0.0;
  const auto& routing = last_command_.lane_follow_command();
  const size_t adc_index = adc_route_index_;
  const auto& first = route_indices_[adc_index].index;
  const auto& current = routing.road(first[0]).passage(first[1]);
  const bool changing = !current.can_exit() &&
                        current.change_lane_type() != routing::FORWARD;
  for (size_t i = adc_index; i < route_indices_.size(); ++i) {
    const auto& index = route_indices_[i];
    const auto& segment = index.segment;
    const auto& passage = routing.road(index.index[0]).passage(index.index[1]);
    if (changing ? (index.index[0] != first[0] || index.index[1] != first[1])
                 : (!passage.can_exit() ||
                    passage.change_lane_type() != routing::FORWARD)) {
      break;
    }
    const double start = i == adc_index
                             ? std::clamp(adc_waypoint_.s, 0.0, segment.end_s)
                             : segment.start_s;
    if (i != adc_index) {
      const auto& previous = route_indices_[i - 1].segment;
      const auto& successors = previous.lane->lane().successor_id();
      if (std::none_of(successors.begin(), successors.end(), [&](const auto& id) {
            return id.id() == segment.lane->id().id();
          })) {
        break;
      }
      const auto from = previous.lane->GetSmoothPoint(previous.end_s);
      const auto to = segment.lane->GetSmoothPoint(start);
      if (std::hypot(from.x() - to.x(), from.y() - to.y()) > kStepM) {
        break;
      }
    }
    const double length = std::max(0.0, segment.end_s - start);
    while (sample_s <= std::min(distance_m, route_s + length)) {
      const auto center = segment.lane->GetSmoothPoint(start + sample_s - route_s);
      auto& point = path.emplace_back();
      point.set_x(center.x());
      point.set_y(center.y());
      point.set_s(sample_s);
      sample_s += kStepM;
    }
    route_s += length;
    if (sample_s > distance_m) {
      break;
    }
  }
  // Centered chords suppress the polyline heading jumps around lane seams.
  constexpr int kHalfWindow = 4;
  for (int i = 0; i < static_cast<int>(path.size()); ++i) {
    const auto& before = path[std::max(0, i - kHalfWindow)];
    const auto& after = path[std::min(static_cast<int>(path.size()) - 1,
                                     i + kHalfWindow)];
    path[i].set_theta(
        std::atan2(after.y() - before.y(), after.x() - before.x()));
  }
  return path;
}

bool E2EMap::GetForwardHeadingFromRouting(
    const hdmap::LaneWaypoint &check_waypoint, double extend_s,
    double &heading) const {
  LaneInfoConstPtr check_lane = check_waypoint.lane;
  double check_s = check_waypoint.s + extend_s;
  if (check_s < check_lane->total_length()) {
    heading = check_lane->Heading(check_s);
    return true;
  }

  for (int index = 0; index < route_indices_.size(); ++index) {
    std::string lane_id = route_indices_[index].segment.lane->id().id();
    if (lane_id == check_lane->id().id()) {
      if (index == route_indices_.size() - 1) {
        const double s_clamped =
            std::min(check_s, check_lane->total_length() - 1e-9);
        heading = check_lane->Heading(std::max(0.0, s_clamped));
        return true;
      }
      LaneInfoConstPtr next_lane = route_indices_[index + 1].segment.lane;
      // check_s = waypoint.s + extend_s; remainder on successor lane
      double s_on_next = check_s - check_lane->total_length();
      s_on_next = std::min(std::max(s_on_next, 0.0),
                           next_lane->total_length() - 1e-9);
      heading = next_lane->Heading(s_on_next);
      return true;
    }
  }
  return false;
}

bool E2EMap::GetForwardHeadingDiff(common::VehicleState vehicle_state,
                                   double lookahead_m,
                                   double &heading_diff) {
  const double forward_distance = (lookahead_m > 0.1) ? lookahead_m : 3.0;
  hdmap::LaneWaypoint adc_lane_waypoint;
  if (!GetNearestPointFromRouting(vehicle_state, &adc_lane_waypoint)) {
    AERROR << "GetNearestPointFromRouting failed";
    return false;
  }
  double route_heading = 0.0;
  if (!GetForwardHeadingFromRouting(adc_lane_waypoint, forward_distance,
                                    route_heading)) {
    AERROR << "GetForwardHeadingFromRouting failed";
    return false;
  }
  heading_diff = common::math::AngleDiff(vehicle_state.heading(), route_heading);
  return true;
}

bool E2EMap::GetForwardHeadingDiffUsingAdcWaypoint(
    common::VehicleState vehicle_state, double lookahead_m,
    double &heading_diff) {
  const double forward_distance = (lookahead_m > 0.1) ? lookahead_m : 3.0;
  double route_heading = 0.0;
  hdmap::LaneWaypoint adc_lane_waypoint = GetAdcWaypoint();
  if (!adc_lane_waypoint.lane) {
    return false;
  }
  if (!GetForwardHeadingFromRouting(adc_lane_waypoint, forward_distance,
                                    route_heading)) {
    return false;
  }
  heading_diff = common::math::AngleDiff(vehicle_state.heading(), route_heading);
  return true;
}

bool E2EMap::GetRouteSegments(
    const VehicleState &vehicle_state,
    std::list<hdmap::RouteSegments> *const route_segments) {
  double look_forward_distance =
      LookForwardDistance(vehicle_state.linear_velocity());
  return GetRouteSegments(vehicle_state, 10.0,
                          look_forward_distance, route_segments);
}

bool E2EMap::GetRouteSegments(
    const VehicleState &vehicle_state, const double backward_length,
    const double forward_length,
    std::list<hdmap::RouteSegments> *const route_segments) {
  if (!UpdateVehicleState(vehicle_state)) {
    AERROR << "Failed to update vehicle state in pnc_map.";
    return false;
  }
  // Vehicle has to be this close to lane center before considering change
  // lane
  if (!adc_waypoint_.lane || adc_route_index_ < 0 ||
      adc_route_index_ >= static_cast<int>(route_indices_.size())) {
    AERROR << "Invalid vehicle state in pnc_map, update vehicle state first.";
    return false;
  }
  const auto &route_index = route_indices_[adc_route_index_].index;
  const int road_index = route_index[0];
  const int passage_index = route_index[1];
  const auto &road = last_command_.lane_follow_command().road(road_index);
  // Raw filter to find all neighboring passages
  auto drive_passages = GetNeighborPassages(road, passage_index);
  for (const int index : drive_passages) {
    const auto &passage = road.passage(index);
    hdmap::RouteSegments segments;
    if (!PassageToSegments(passage, &segments)) {
      ADEBUG << "Failed to convert passage to lane segments.";
      continue;
    }
    const PointENU nearest_point =
        index == passage_index
            ? adc_waypoint_.lane->GetSmoothPoint(adc_waypoint_.s)
            : PointFactory::ToPointENU(adc_state_);
    common::SLPoint sl;
    hdmap::LaneWaypoint segment_waypoint;
    if (!segments.GetProjection(nearest_point, &sl, &segment_waypoint)) {
      ADEBUG << "Failed to get projection from point: "
             << nearest_point.ShortDebugString();
      continue;
    }
    if (index != passage_index) {
      if (!segments.CanDriveFrom(adc_waypoint_)) {
        ADEBUG << "You cannot drive from current waypoint to passage: "
               << index;
        continue;
      }
    }
    route_segments->emplace_back();
    const auto last_waypoint = segments.LastWaypoint();
    if (!ExtendSegments(segments, sl.s() - backward_length,
                        sl.s() + forward_length, &route_segments->back())) {
      AERROR << "Failed to extend segments with s=" << sl.s()
             << ", backward: " << backward_length
             << ", forward: " << forward_length;
      return false;
    }
    if (route_segments->back().IsWaypointOnSegment(last_waypoint)) {
      route_segments->back().SetRouteEndWaypoint(last_waypoint);
    }
    route_segments->back().SetCanExit(passage.can_exit());
    route_segments->back().SetNextAction(passage.change_lane_type());
    const std::string route_segment_id = absl::StrCat(road_index, "_", index);
    route_segments->back().SetId(route_segment_id);
    route_segments->back().SetStopForDestination(stop_for_destination_);
    if (index == passage_index) {
      route_segments->back().SetIsOnSegment(true);
      route_segments->back().SetPreviousAction(routing::FORWARD);
    } else if (sl.l() > 0) {
      route_segments->back().SetPreviousAction(routing::RIGHT);
    } else {
      route_segments->back().SetPreviousAction(routing::LEFT);
    }
  }
  UpdateRouteSegmentsLaneIds(route_segments);
  return !route_segments->empty();
}

}  // namespace planning
}  // namespace apollo
