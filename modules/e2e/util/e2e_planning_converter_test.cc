// Offline synthetic invariants, not a closed-loop vehicle qualification.
#include <algorithm>
#include <cmath>
#include <iostream>
#include <stdexcept>
#include <vector>

#include "cyber/cyber.h"
#include "modules/e2e/util/e2e_planning_converter.h"
#include "modules/map/hdmap/hdmap_util.h"

namespace apollo {
namespace perception {
namespace camera {
namespace {
void Require(bool ok, const char* message) {
  if (!ok) throw std::runtime_error(message);
}

planning::ADCTrajectory Convert(double speed, double step, double lateral,
    const std::vector<base::ObjectPtr>* objects = nullptr,
    const Eigen::Affine3d& pose = Eigen::Affine3d::Identity(),
    const std::unordered_set<std::string>* route_lanes = nullptr,
    const DestinationStopConstraint* destination_stop = nullptr,
    double route_departure_distance_m = 0.0,
    const std::vector<apollo::common::PathPoint>* route_curve = nullptr,
    PlanningObstacleStop* obstacle_stop = nullptr,
    LaneManeuverContext* bypass = nullptr) {
  PlanningConverterConfig cfg;
  cfg.speed_cfg.max_velocity_mps = 3.0;
  cfg.speed_cfg.max_acceleration_mps2 = 0.5;
  cfg.speed_cfg.min_acceleration_mps2 = -1.5;
  if (bypass != nullptr) {
    cfg.max_kappa = 0.16;
    cfg.vehicle_front_edge_m = 3.49;
    cfg.vehicle_back_edge_m = 0.69;
  }
  // Keep synthetic tests away from the real site's map.
  std::vector<std::pair<double, double>> points;
  for (int i = 1; i <= 6; ++i) points.emplace_back(step * i, lateral * i);
  planning::ADCTrajectory result;
  E2EPlanningConverter(cfg).Convert(points, 0.0, speed, pose, 100.0, 1,
      &result, TurnType::STRAIGHT, true, objects, route_lanes, destination_stop,
      route_departure_distance_m, route_curve, obstacle_stop, bypass);
  return result;
}

void Check(const planning::ADCTrajectory& tr, double v0) {
  Require(tr.trajectory_point_size() == 60, "missing trajectory");
  Require(std::fabs(tr.trajectory_point(0).v() - v0) < 1e-6,
          "initial speed changed");
  double s = 0.0;
  for (int i = 1; i < tr.trajectory_point_size(); ++i) {
    const auto& a = tr.trajectory_point(i - 1);
    const auto& b = tr.trajectory_point(i);
    const double dt = b.relative_time() - a.relative_time();
    const double ds = std::hypot(b.path_point().x() - a.path_point().x(),
                                b.path_point().y() - a.path_point().y());
    s += ds;
    Require(dt > 0.0, "non-increasing time");
    Require(std::isfinite(b.path_point().kappa()), "nonfinite curvature");
    const bool terminal_hold_transition =
        a.v() > 1e-6 && b.v() == 0.0 &&
        b.path_point().s() >= tr.total_path_length() - 1e-6;
    if (!terminal_hold_transition) {
      Require(std::fabs(ds - 0.5 * (a.v() + b.v()) * dt) < 0.003,
              "distance/time/speed inconsistent");
    }
    Require(std::fabs(b.path_point().s() - s) < 1e-6, "stale s after resample");
    Require(b.v() >= 0.0 && b.v() <= 3.0 + 1e-6, "speed bound");
    Require(b.a() <= 0.5 + 1e-5 && b.a() >= -1.5 - 1e-5,
            "acceleration bound");
    Require(std::fabs(b.da() - (b.a() - a.a()) / dt) < 1e-5,
            "jerk metadata not actual derivative");
  }
  Require(std::fabs(tr.total_path_length() - s) < 1e-6, "stale length metadata");
}

hdmap::Lane* AddTestLane(hdmap::Map* map, const char* id, double y0, double y1,
                         double end_x = 10.0, double start_x = -10.0) {
  auto* lane = map->add_lane();
  lane->mutable_id()->set_id(id);
  lane->set_type(hdmap::Lane::CITY_DRIVING);
  auto* line =
      lane->mutable_central_curve()->add_segment()->mutable_line_segment();
  auto* start = line->add_point();
  start->set_x(start_x);
  start->set_y(y0);
  auto* end = line->add_point();
  end->set_x(end_x);
  end->set_y(y1);
  lane->add_left_sample()->set_width(1.75);
  lane->add_right_sample()->set_width(1.75);
  return lane;
}

void TestObstacleBypass() {
  relative_map::MapMsg map_msg;
  map_msg.mutable_header()->set_sequence_num(2);
  auto* map = map_msg.mutable_hdmap();
  auto* original = AddTestLane(map, "bypass_route", 0.0, 0.0, 60.0);
  original->add_left_neighbor_forward_lane_id()->set_id("bypass_neighbor");
  original->mutable_left_boundary()->add_boundary_type()->add_types(
      hdmap::LaneBoundaryType::DOTTED_WHITE);
  auto* neighbor = AddTestLane(map, "bypass_neighbor", 3.5, 3.5, 60.0);
  neighbor->add_right_neighbor_forward_lane_id()->set_id("bypass_route");
  neighbor->mutable_right_boundary()->add_boundary_type()->add_types(
      hdmap::LaneBoundaryType::DOTTED_WHITE);
  auto* solid = AddTestLane(map, "solid_route", 12.0, 12.0, 60.0);
  solid->add_left_neighbor_forward_lane_id()->set_id("solid_neighbor");
  auto* marking = solid->mutable_left_boundary();
  marking->add_boundary_type()->add_types(hdmap::LaneBoundaryType::DOTTED_WHITE);
  auto* solid_marking = marking->add_boundary_type();
  solid_marking->set_s(26.0);
  solid_marking->add_types(hdmap::LaneBoundaryType::SOLID_WHITE);
  auto* solid_neighbor = AddTestLane(map, "solid_neighbor", 15.5, 15.5, 60.0);
  solid_neighbor->add_right_neighbor_forward_lane_id()->set_id("solid_route");
  solid_neighbor->mutable_right_boundary()->add_boundary_type()->add_types(
      hdmap::LaneBoundaryType::DOTTED_WHITE);
  const auto* hdmap = hdmap::HDMapUtil::BaseMapPtr(map_msg);
  Require(hdmap != nullptr, "failed to load obstacle-bypass test map");
  const auto lane = hdmap->GetLaneById(hdmap::MakeMapId("bypass_route"));
  const hdmap::LaneSegment segment(lane, 0.0, 65.0);
  const std::unordered_set<std::string> route_lanes{"bypass_route"};
  LaneManeuver maneuver;
  LaneManeuverContext bypass{segment, &maneuver};
  auto parked = std::make_shared<base::Object>();
  parked->center = Eigen::Vector3d(22.0, -0.35, 0.0);
  parked->size = Eigen::Vector3f(4.2f, 1.8f, 1.4f);
  parked->type = base::ObjectType::VEHICLE;
  parked->motion_state = base::MotionState::STATIONARY;
  parked->latest_tracked_time = 100.0;
  parked->confidence = 0.95f;
  Eigen::Affine3d pose = Eigen::Affine3d::Identity();
  PlanningObstacleStop stop;
  std::vector<base::ObjectPtr> objects{parked};
  auto run = [&](double speed) {
    return Convert(speed, 3.0, 0.0, &objects, pose, &route_lanes, nullptr,
                   0.0, nullptr, &stop, &bypass);
  };
  auto tr = run(1.5);
  Check(tr, 1.5);
  Require(bypass.selected && maneuver.neighbor && tr.target_lane_id_size() == 2 &&
              !stop.obstacle && tr.trajectory_point(59).path_point().y() > 0.35,
          "stationary center obstruction did not produce a legal lateral path");
  pose.translation() = Eigen::Vector3d(24.0, maneuver.passing_l, 0.0);
  objects.clear();
  tr = run(1.5);
  Check(tr, 1.5);
  Require(bypass.selected && tr.trajectory_point(59).path_point().y() > 1.5,
          "a missed detection abandoned the committed passing path");
  auto conflict = std::make_shared<base::Object>(*parked);
  conflict->center = Eigen::Vector3d(33.0, maneuver.passing_l, 0.0);
  objects = {conflict};
  tr = run(0.7);
  Check(tr, 0.7);
  Require(bypass.selected && stop.obstacle == conflict,
          "a new obstacle did not stop the active maneuver");

  auto short_maneuver = maneuver;
  short_maneuver.route.end_s = maneuver.return_end_s + 4.0;
  auto short_corridor = std::make_shared<RouteLaneChange>(*maneuver.corridor);
  short_corridor->source.front() = short_maneuver.route;
  short_maneuver.corridor = short_corridor;
  const auto terminal_segment = short_maneuver.route;
  LaneManeuverContext terminal_bypass{terminal_segment, &short_maneuver};
  pose.linear() = Eigen::AngleAxisd(0.135, Eigen::Vector3d::UnitZ()).matrix();
  pose.translation() =
      Eigen::Vector3d(maneuver.return_end_s - 10.75, 0.05, 0.0);
  objects = {parked};
  tr = Convert(0.2, 3.0, 0.0, &objects, pose, &route_lanes, nullptr,
               0.0, nullptr, &stop, &terminal_bypass);
  Check(tr, 0.2);
  Require(terminal_bypass.selected && !stop.obstacle,
          "return with a heading correction failed near the route endpoint");

  pose.linear().setIdentity();
  pose.translation() = Eigen::Vector3d(maneuver.return_end_s - 10.0, 0.0, 0.0);
  objects = {parked};
  tr = run(1.5);
  Check(tr, 1.5);
  Require(!bypass.selected && !maneuver.obstacle,
          "maneuver remained active after returning to the route");

  pose = Eigen::Affine3d::Identity();
  auto occupied = std::make_shared<base::Object>(*parked);
  occupied->center = Eigen::Vector3d(17.0, 3.5, 0.0);
  // Weak detections still count as occupancy while looking for a way around.
  occupied->confidence = 0.31f;
  objects = {parked};
  const std::vector<base::ObjectPtr> recent_occupancy{parked, occupied};
  bypass.occupancy = &recent_occupancy;
  tr = run(1.5);
  Check(tr, 1.5);
  Require(!bypass.selected && stop.obstacle == parked,
          "occupied adjacent lane was selected for bypass");
  bypass.occupancy = nullptr;

  parked->motion_state = base::MotionState::MOVING;
  parked->velocity = Eigen::Vector3f(1.2f, 0.0f, 0.0f);
  objects = {parked};
  tr = run(1.5);
  Check(tr, 1.5);
  Require(!bypass.selected && stop.obstacle == parked,
          "moving lead vehicle was selected for bypass");

  parked->motion_state = base::MotionState::STATIONARY;
  parked->velocity = Eigen::Vector3f::Zero();
  parked->center.x() = 8.0;
  tr = run(0.0);
  Check(tr, 0.0);
  Require(!bypass.selected && stop.obstacle == parked,
          "obstacle inside transition distance was selected for bypass");

  const auto solid_lane = hdmap->GetLaneById(hdmap::MakeMapId("solid_route"));
  const hdmap::LaneSegment solid_segment(solid_lane, 0.0, 65.0);
  const std::unordered_set<std::string> solid_route{"solid_route"};
  LaneManeuverContext solid_bypass{solid_segment, &maneuver};
  pose.translation() = Eigen::Vector3d(0.0, 12.0, 0.0);
  parked->center = Eigen::Vector3d(22.0, 12.0, 0.0);
  tr = Convert(1.5, 3.0, 0.0, &objects, pose, &solid_route, nullptr, 0.0,
               nullptr, &stop, &solid_bypass);
  Check(tr, 1.5);
  Require(!solid_bypass.selected && stop.obstacle == parked,
          "obstruction caused a bypass outside the marked lanes");

  parked->type = base::ObjectType::UNKNOWN_UNMOVABLE;
  parked->sub_type = base::ObjectSubType::TRAFFICCONE;
  parked->center.y() = 10.57;
  parked->size = Eigen::Vector3f(0.5f, 0.5f, 0.6f);
  tr = Convert(1.5, 3.0, 0.0, &objects, pose, &solid_route, nullptr, 0.0,
               nullptr, &stop, &solid_bypass);
  Check(tr, 1.5);
  Require(solid_bypass.selected && !maneuver.neighbor && !stop.obstacle,
          "edge obstacle with in-lane clearance was not bypassed");

  parked->type = base::ObjectType::PEDESTRIAN;
  parked->motion_state = base::MotionState::MOVING;
  parked->center = Eigen::Vector3d(7.0, 15.0, 0.0);
  parked->velocity = Eigen::Vector3f(0.0f, -1.7f, 0.0f);
  tr = Convert(1.5, 2.0, 0.0, &objects, pose, &solid_route, nullptr, 0.0,
               nullptr, &stop);
  Check(tr, 1.5);
  Require(stop.obstacle == parked && tr.trajectory_point(59).v() == 0.0,
          "a pedestrian crossing into the path did not trigger a stop");
}

void TestRouteLaneChange() {
  relative_map::MapMsg map_msg;
  map_msg.mutable_header()->set_sequence_num(3);
  auto* map = map_msg.mutable_hdmap();
  auto* source = AddTestLane(map, "change_source", 0.0, 0.0, 60.0);
  auto* target = AddTestLane(map, "change_target", 3.5, 3.5, 60.0);
  source->add_left_neighbor_forward_lane_id()->set_id("change_target");
  source->mutable_left_boundary()->add_boundary_type()->add_types(
      hdmap::LaneBoundaryType::DOTTED_WHITE);
  target->mutable_right_boundary()->add_boundary_type()->add_types(
      hdmap::LaneBoundaryType::DOTTED_WHITE);
  auto* solid = source->mutable_left_boundary()->add_boundary_type();
  solid->set_s(50.0);
  solid->add_types(hdmap::LaneBoundaryType::SOLID_WHITE);
  const auto* hdmap = hdmap::HDMapUtil::BaseMapPtr(map_msg);
  Require(hdmap != nullptr, "failed to load lane-change test map");
  const hdmap::LaneSegment from(
      hdmap->GetLaneById(hdmap::MakeMapId("change_source")), 0.0, 65.0);
  const hdmap::LaneSegment to(
      hdmap->GetLaneById(hdmap::MakeMapId("change_target")), 0.0, 65.0);
  const std::unordered_set<std::string> route_lanes{"change_source",
                                                    "change_target"};
  LaneManeuver maneuver;
  auto change = std::make_shared<RouteLaneChange>();
  change->left = true;
  Require(AppendConnectedLane(from, &change->source) &&
              AppendConnectedLane(to, &change->target), "invalid test route");
  LaneManeuverContext context{from, &maneuver, nullptr, false, change};
  PlanningObstacleStop stop;
  Eigen::Affine3d pose = Eigen::Affine3d::Identity();
  auto occupied = std::make_shared<base::Object>();
  occupied->center = Eigen::Vector3d(17.0, 3.5, 0.0);
  occupied->size = Eigen::Vector3f(4.2f, 1.8f, 1.4f);
  occupied->confidence = 0.31f;
  std::vector<base::ObjectPtr> objects{occupied};
  auto run = [&](double speed = 1.5, double step = 2.0) {
    stop = {};
    return Convert(speed, step, 0.0, &objects, pose, &route_lanes, nullptr, 0.0,
                   nullptr, &stop, &context);
  };
  auto trajectory = run();
  Check(trajectory, 1.5);
  Require(!stop.obstacle && !maneuver.IsActive() &&
              std::abs(trajectory.trajectory_point(59).path_point().y()) < 0.2,
          "blocked target lane did not keep a nominal current-lane path");
  auto blocked_with_lateral_bias =
      Convert(1.5, 2.0, 0.6, &objects, pose, &route_lanes, nullptr, 0.0,
              nullptr, &stop, &context);
  Check(blocked_with_lateral_bias, 1.5);
  Require(!context.selected && !maneuver.IsActive() &&
              std::abs(blocked_with_lateral_bias.trajectory_point(59)
                           .path_point()
                           .y()) < 0.2,
          "blocked target lane allowed model lateral drift into target lane");
  objects.clear();
  trajectory = run();
  Check(trajectory, 1.5);
  Require(context.selected && maneuver.IsActive() &&
              trajectory.target_lane_id(1).id() == "change_target" &&
              trajectory.trajectory_point(59).path_point().y() > 0.18,
          "route did not generate a lane change without a blocker");

  // The measured vehicle can lag the lateral reference by more than 0.5 m
  // as it goes into a curve. Recover from the measured pose after braking.
  pose.translation() = Eigen::Vector3d(14.0, 2.25, 0.0);
  pose.linear() = Eigen::AngleAxisd(0.14, Eigen::Vector3d::UnitZ()).matrix();
  const double initial_start_s = maneuver.start_s;
  occupied->center = Eigen::Vector3d(21.5, 3.5, 0.0);
  objects = {occupied};
  trajectory = run(0.0);
  Check(trajectory, 0.0);
  Require(context.selected && maneuver.start_s > initial_start_s &&
              stop.obstacle == occupied &&
              trajectory.trajectory_point(59).v() < 0.1,
          "replanned lane change did not yield to a new obstacle");
  // Routing may rebuild an equivalent corridor while the ego is mid-change.
  const double retained_start_s = maneuver.start_s;
  context.lane_change = std::make_shared<RouteLaneChange>(*change);
  objects.clear();
  trajectory = run(0.0);
  Check(trajectory, 0.0);
  Require(context.selected && !stop.obstacle &&
              trajectory.trajectory_point(59).v() > 0.5,
          "lane change did not resume from the measured pose");
  Require(maneuver.IsRouteLaneChange() &&
              std::fabs(maneuver.start_s - retained_start_s) < 1e-6,
          "equivalent route lane-change corridor restarted the maneuver");

  pose.linear().setIdentity();
  pose.translation() = Eigen::Vector3d(maneuver.shift_end_s - 10.0, 3.5, 0.0);
  trajectory = run(1.5, 0.01);
  Check(trajectory, 1.5);
  Require(context.selected && maneuver.IsActive() &&
              trajectory.trajectory_point(59).v() > 1.0,
          "short model output stopped the car during lane-change handoff");
  trajectory = run();
  Check(trajectory, 1.5);
  Require(!context.selected && !maneuver.IsActive(),
          "route lane change did not finish after reaching target lane");

  pose.translation() = Eigen::Vector3d(32.0, 0.0, 0.0);
  trajectory = run();
  Require(!context.selected && !maneuver.IsActive() &&
              trajectory.trajectory_point_size() == 0,
          "route lane change crossed a solid boundary during the transition");
}

void TestSegmentedRouteLaneChange() {
  relative_map::MapMsg msg;
  msg.mutable_header()->set_sequence_num(4);
  const char* source_ids[] = {"from_a", "from_b", "from_c"};
  const char* target_ids[] = {"to_a", "to_b", "to_c"};
  const double ends[] = {-16.0, 6.0, 17.0, 75.0};
  const double target_ends[] = {-16.0, 6.06, 16.94, 75.0};
  for (int i = 0; i < 3; ++i) {
    auto* from = AddTestLane(msg.mutable_hdmap(), source_ids[i], 0.0, 0.0,
                             ends[i + 1], ends[i]);
    auto* to = AddTestLane(msg.mutable_hdmap(), target_ids[i], 3.5, 3.5,
                           target_ends[i + 1], target_ends[i]);
    from->add_left_neighbor_forward_lane_id()->set_id(target_ids[i]);
    from->mutable_left_boundary()->add_boundary_type()->add_types(
        hdmap::LaneBoundaryType::DOTTED_WHITE);
    to->mutable_right_boundary()->add_boundary_type()->add_types(
        hdmap::LaneBoundaryType::DOTTED_WHITE);
    if (i < 2) {
      from->add_successor_id()->set_id(source_ids[i + 1]);
      to->add_successor_id()->set_id(target_ids[i + 1]);
    } else {
      auto* solid = to->mutable_right_boundary()->add_boundary_type();
      solid->set_s(14.0);
      solid->add_types(hdmap::LaneBoundaryType::SOLID_WHITE);
    }
  }
  const auto* map = hdmap::HDMapUtil::BaseMapPtr(msg);
  auto change = std::make_shared<RouteLaneChange>();
  change->left = true;
  std::unordered_set<std::string> ids;
  for (int i = 0; i < 3; ++i) {
    const auto from = map->GetLaneById(hdmap::MakeMapId(source_ids[i]));
    const auto to = map->GetLaneById(hdmap::MakeMapId(target_ids[i]));
    Require(AppendConnectedLane({from, i == 0 ? 15.0 : 0.0, from->total_length()},
                                &change->source) &&
            AppendConnectedLane({to, 0.0, to->total_length()}, &change->target),
            "connected lane-change route was truncated");
    ids.insert(source_ids[i]);
    ids.insert(target_ids[i]);
  }
  auto disconnected = std::make_shared<RouteLaneChange>(*change);
  disconnected->source.resize(1);
  Require(!AppendConnectedLane(change->source.back(), &disconnected->source),
          "skipped a required route successor");
  auto gap = change->source[1];
  gap.start_s = 1.0;
  Require(!AppendConnectedLane(gap, &disconnected->source),
          "bridged a gap in the routed interval");
  LaneManeuver active;
  LaneManeuverContext context{change->source.front(), &active, nullptr, false,
                              disconnected};
  Eigen::Affine3d pose = Eigen::Affine3d::Identity();
  std::vector<base::ObjectPtr> objects;
  PlanningObstacleStop stop;
  const auto run = [&](double speed, double model_step = 0.01) {
    stop = {};
    return Convert(speed, model_step, 0.0, &objects, pose, &ids, nullptr, 0.0,
                   nullptr, &stop, &context);
  };
  Require(run(0.0).trajectory_point_size() == 0 && !active.IsActive(),
          "committed to a disconnected source passage");
  context.lane_change = change;
  auto occupied = std::make_shared<base::Object>();
  occupied->center = Eigen::Vector3d(18.5, 3.5, 0.0);
  occupied->size = Eigen::Vector3f(4.2f, 1.8f, 1.4f);
  occupied->confidence = 0.31f;
  objects = {occupied};
  auto blocked = run(0.0);
  Check(blocked, 0.0);
  Require(!stop.obstacle && !active.IsActive() &&
              std::abs(blocked.trajectory_point(59).path_point().y()) < 0.2,
          "occupied target lane did not preserve the current-lane path");
  objects.clear();
  auto tr = run(0.0);
  Check(tr, 0.0);
  Require(active.IsActive() && tr.target_lane_id(1).id() == target_ids[0] &&
              tr.trajectory_point(59).v() > 0.5,
          "short first segment prevented departure");
  const double start_s = active.start_s;
  for (double x : {5.95, 6.05, 16.95, 17.05}) {
    const double u = x / 20.0;
    const double y = 3.5 * u * u * u * (10.0 - 15.0 * u + 6.0 * u * u);
    const double slope = 3.5 * 30.0 * u * u * (1.0 - u) * (1.0 - u) / 20.0;
    pose.translation() = Eigen::Vector3d(x, y, 0.0);
    pose.linear() = Eigen::AngleAxisd(std::atan(slope),
                                      Eigen::Vector3d::UnitZ()).matrix();
    tr = run(1.5);
    Check(tr, 1.5);
    const int section = x < target_ends[1] ? 0 : (x < target_ends[2] ? 1 : 2);
    Require(context.selected && active.start_s == start_s &&
                tr.target_lane_id(1).id() == target_ids[section],
            "lost or restarted a lane change at a map seam");
  }
  pose.linear().setIdentity();
  pose.translation() = Eigen::Vector3d(21.0, 3.5, 0.0);
  tr = run(1.5, 2.0);
  Check(tr, 1.5);
  Require(!active.IsActive() && !context.selected, "missed target-lane handoff");
  pose.translation() = Eigen::Vector3d(12.0, 0.0, 0.0);
  Require(run(0.0).trajectory_point_size() == 0 && !active.IsActive(),
          "crossed a solid marking on a successor lane");

  auto forward = change->source;
  forward.front().start_s = 0.0;
  LaneManeuverContext bypass{forward.front(), &active};
  pose.translation() = Eigen::Vector3d(-13.0, 0.0, 0.0);
  occupied->center = Eigen::Vector3d(10.0, -0.35, 0.0);
  occupied->type = base::ObjectType::VEHICLE;
  occupied->motion_state = base::MotionState::STATIONARY;
  occupied->latest_tracked_time = 100.0;
  occupied->confidence = 0.9f;
  objects = {occupied};
  auto try_bypass = [&] {
    return Convert(0.0, 2.0, 0.0, &objects, pose, &ids, nullptr, 0.0,
                   nullptr, &stop, &bypass);
  };
  try_bypass();
  Require(!active.IsActive(), "borrowed past the supplied route endpoint");
  bypass.bypass_passage = &forward;
  auto adjacent_car = std::make_shared<base::Object>(*occupied);
  adjacent_car->center.y() = 3.5;
  objects.push_back(adjacent_car);
  try_bypass();
  Require(!active.IsActive(), "ignored occupied neighboring successor");
  objects.pop_back();
  Check(try_bypass(), 0.0);
  Require(bypass.selected && active.obstacle == occupied &&
              active.return_end_s > forward.front().Length(),
          "failed to borrow and return across the route seam");
}
void TestFullModelHorizon() {
  PlanningConverterConfig cfg;
  cfg.num_output_points = 81;
  cfg.trajectory_time_step = 0.05;
  cfg.speed_cfg.max_velocity_mps = 2.0;
  // Only the last two of the eight half-second samples turn left.
  const std::vector<std::pair<double, double>> path{
      {0.5, 0.0}, {1.0, 0.0}, {1.5, 0.0}, {2.0, 0.0},
      {2.5, 0.0}, {3.0, 0.0}, {3.5, 0.15}, {4.0, 0.5}};
  Eigen::Affine3d ego_pose = Eigen::Affine3d::Identity();
  ego_pose.translation() << 1e6, 1e6, 0.0;
  planning::ADCTrajectory trajectory;
  E2EPlanningConverter(cfg).Convert(path, 0.0, 1.0, ego_pose, 100.0, 1,
                                    &trajectory, TurnType::TURN_LEFT, true);
  Require(trajectory.trajectory_point_size() == 81 &&
              std::abs(trajectory.total_path_time() - 4.0) < 1e-9,
          "missing four-second control trajectory");
  const auto& end = trajectory.trajectory_point(80).path_point();
  Require(end.x() > ego_pose.translation().x() + 3.5 &&
              end.y() > ego_pose.translation().y() + 0.05,
          "late turn beyond the first six model waypoints was lost");
}
}  // namespace

void RunConverterTests() {
  TestFullModelHorizon();
  // Short first B-spline segments plus pinned initial heading used to make
  // curvature hundreds of 1/m and v0 nearly zero.
  auto tr = Convert(1.3, 2.0, 0.1);
  Check(tr, 1.3);
  Require(std::fabs(tr.trajectory_point(0).path_point().kappa()) < 1.0,
          "first point curvature spike");
  tr = Convert(3.02, 2.0, 0.0);
  Check(tr, 3.02);
  Require(tr.trajectory_point(1).v() <= 3.0 + 1e-6,
          "straight overspeed did not recover to the velocity limit");
  const DestinationStopConstraint destination{3.9, 1.5};
  tr = Convert(3.0, 2.0, 0.0, nullptr, Eigen::Affine3d::Identity(), nullptr,
               &destination);
  Check(tr, 3.0);
  Require(std::fabs(tr.total_path_length() - destination.distance_m) < 1e-6 &&
              tr.trajectory_point(59).v() == 0.0 &&
              tr.trajectory_point(20).v() < 2.5,
          "speed profile failed to decelerate and stop at the route endpoint");
  const DestinationStopConstraint far_destination{30.0, 1.5};
  tr = Convert(3.0, 2.0, 0.0, nullptr, Eigen::Affine3d::Identity(), nullptr,
               &far_destination);
  Check(tr, 3.0);
  Require(tr.trajectory_point(59).v() > 2.99,
          "a distant endpoint slowed a straight path");
  // The endpoint is within the horizon: stop smoothly, never extend it.
  tr = Convert(0.4, 0.13, 0.0);
  Check(tr, 0.4);
  Require(tr.trajectory_point(59).v() == 0.0, "short path did not stop");
  Require(tr.trajectory_point(59).path_point().x() <= 0.78 + 1e-6,
          "unchecked endpoint extension");
  // Infeasible brake distance is rejected, not repaired by dropping v0.
  auto near_obj = std::make_shared<base::Object>();
  near_obj->center = Eigen::Vector3d(0.5, 0.0, 0.0);
  near_obj->size = Eigen::Vector3f(2.0f, 1.0f, 1.0f);
  near_obj->confidence = 0.9f;
  std::vector<base::ObjectPtr> near_objects{near_obj};
  Require(Convert(3.0, 0.01, 0.0, &near_objects).trajectory_point_size() == 0,
          "infeasible braking accepted");
  Check(Convert(0.0, 0.0, 0.0), 0.0);

  Eigen::Affine3d pose = Eigen::Translation3d(1000000.0, 1000000.0, 0.0) *
      Eigen::AngleAxisd(1.2, Eigen::Vector3d::UnitZ());
  auto obj = std::make_shared<base::Object>();
  obj->center = pose * Eigen::Vector3d(10.0, 0.0, 0.0);
  obj->size = Eigen::Vector3f(2.0f, 1.0f, 1.0f);
  obj->theta = 1.2;
  obj->confidence = 0.9f;
  std::vector<base::ObjectPtr> objects{obj};
  // The target is close enough for a full stop within the published horizon.
  PlanningObstacleStop obstacle_stop;
  tr = Convert(3.0, 2.0, 0.0, &objects, pose, nullptr, nullptr, 0.0,
               nullptr, &obstacle_stop);
  Check(tr, 3.0);
  constexpr double kExpectedObstacleStop = 10.0 - 1.0 - 2.151 - 2.0;
  Require(obstacle_stop.obstacle == obj &&
              std::abs(obstacle_stop.distance_m - kExpectedObstacleStop) < 1e-5 &&
              std::abs(tr.total_path_length() - kExpectedObstacleStop) < 1e-5 &&
              tr.trajectory_point(59).v() == 0.0,
          "plan did not stop at the box edge minus the front edge and buffer");
  // Publish/stop split: a weak box is still published but cannot truncate the
  // plan, and a box at the gate threshold does.
  obj->confidence = 0.2f;
  tr = Convert(3.0, 2.0, 0.0, &objects, pose);
  Check(tr, 3.0);
  Require(tr.total_path_length() > 8.0, "weak box stopped the plan");
  obj->confidence = 0.5f;
  tr = Convert(3.0, 2.0, 0.0, &objects, pose);
  Check(tr, 3.0);
  Require(std::abs(tr.total_path_length() - kExpectedObstacleStop) < 1e-5,
          "box at the stop-confidence gate ignored");
  obj->center = pose * Eigen::Vector3d(2.0, 0.0, 0.0);
  tr = Convert(0.0, 2.0, 0.0, &objects, pose);
  Check(tr, 0.0);
  Require(tr.total_path_length() < 1e-6, "bumper overlap was ignored");
  obj->center = pose * Eigen::Vector3d(-2.5, 0.0, 0.0);
  tr = Convert(0.0, 2.0, 0.0, &objects, pose);
  Check(tr, 0.0);
  Require(tr.total_path_length() < 1e-6, "rear corner overlap was ignored");
  obj->center = pose * Eigen::Vector3d(-3.3, 0.0, 0.0);
  tr = Convert(0.0, 2.0, 0.0, &objects, pose);
  Check(tr, 0.0);
  Require(tr.total_path_length() > 1.0, "box clear of the rear blocked departure");
  obj->center = pose * Eigen::Vector3d(8.0, 3.4, 0.0);
  tr = Convert(3.0, 2.0, 0.0, &objects, pose);
  Check(tr, 3.0);
  Require(tr.total_path_length() > 8.0, "adjacent lane vehicle stopped a straight plan");

  auto crossing_vehicle = std::make_shared<base::Object>();
  crossing_vehicle->center = Eigen::Vector3d(8.0, 3.2, 0.0);
  crossing_vehicle->size = Eigen::Vector3f(1.0f, 1.0f, 1.5f);
  crossing_vehicle->confidence = 0.9f;
  crossing_vehicle->type = base::ObjectType::VEHICLE;
  crossing_vehicle->motion_state = base::MotionState::MOVING;
  crossing_vehicle->velocity = Eigen::Vector3f(0.0f, -3.0f, 0.0f);
  crossing_vehicle->drop_num = 60;
  for (size_t i = 0; i < crossing_vehicle->drop_num; ++i) {
    const double t = 0.05 * static_cast<double>(i);
    crossing_vehicle->drops[i] =
        Eigen::Vector3d(8.0, std::max(0.0, 3.2 - 3.2 * t), 0.0);
  }
  const std::vector<base::ObjectPtr> crossing_objects{crossing_vehicle};
  tr = Convert(2.0, 2.0, 0.0, &crossing_objects,
               Eigen::Affine3d::Identity(), nullptr, nullptr, 0.0, nullptr,
               &obstacle_stop);
  Check(tr, 2.0);
  Require(obstacle_stop.obstacle == crossing_vehicle &&
              tr.trajectory_point(59).v() == 0.0,
          "predicted crossing vehicle did not stop the path");

  auto pedestrian = std::make_shared<base::Object>();
  pedestrian->center = Eigen::Vector3d(5.85, 0.0, 0.0);
  pedestrian->size = Eigen::Vector3f(0.6f, 0.6f, 1.6f);
  pedestrian->confidence = 0.9f;
  pedestrian->type = base::ObjectType::PEDESTRIAN;
  const std::vector<base::ObjectPtr> pedestrians{pedestrian};
  tr = Convert(0.0, 0.007, 0.0, &pedestrians, Eigen::Affine3d::Identity(),
               nullptr, nullptr, 0.0, nullptr, &obstacle_stop);
  Check(tr, 0.0);
  Require(obstacle_stop.obstacle == pedestrian && tr.total_path_length() == 0.0,
          "short model path released a pedestrian hold as box depth varied");
  tr = Convert(0.13, 0.22, 0.0, &pedestrians, Eigen::Affine3d::Identity(),
               nullptr, nullptr, 0.0, nullptr, &obstacle_stop);
  Require(obstacle_stop.obstacle == pedestrian &&
              obstacle_stop.distance_m == 0.0 &&
              tr.trajectory_point_size() == 0,
          "pedestrian hold allowed a slow roll to turn into a forward plan");
  pedestrian->center.y() = 2.0;
  tr = Convert(0.0, 0.007, 0.0, &pedestrians, Eigen::Affine3d::Identity(),
               nullptr, nullptr, 0.0, nullptr, &obstacle_stop);
  Check(tr, 0.0);
  Require(!obstacle_stop.obstacle, "pedestrian clear of the corridor blocked it");

  relative_map::MapMsg map_msg;
  map_msg.mutable_header()->set_sequence_num(1);
  AddTestLane(map_msg.mutable_hdmap(), "ego_lane", -0.4, 0.4);
  AddTestLane(map_msg.mutable_hdmap(), "parallel_lane", 5.0, 5.0);
  Require(hdmap::HDMapUtil::BaseMapPtr(map_msg) != nullptr,
          "failed to load lane matching test map");
  tr = Convert(0.0, 1.5, 0.0);
  Check(tr, 0.0);
  Require(tr.total_path_length() > 0.5,
          "distant parallel lane clipped an in-lane path");
  pose = Eigen::Affine3d::Identity();
  pose.translation().y() = -5.0;
  tr = Convert(0.0, 1.5, 0.0, nullptr, pose);
  Check(tr, 0.0);
  Require(tr.total_path_length() < 1e-6, "off-lane path was accepted");

  const std::unordered_set<std::string> route_lanes{"ego_lane"};
  const Eigen::Affine3d departure_pose = Eigen::Affine3d::Identity();
  const std::vector<base::ObjectPtr> clear_corridor;
  tr = Convert(0.0, 0.003, 0.0, &clear_corridor, departure_pose,
               &route_lanes, nullptr, 1.1);
  Check(tr, 0.0);
  Require(tr.trajectory_point(10).v() > 0.15 &&
              tr.total_path_length() <= 1.1 + 1e-6 &&
              tr.trajectory_point(59).v() == 0.0,
          "departure did not accelerate from rest and stop within its limit");
  for (const auto& point : tr.trajectory_point()) {
    Require(point.v() <= 0.8 + 1e-6, "departure exceeded its speed limit");
  }
  near_obj->center.x() = 6.0;
  tr = Convert(0.0, 0.003, 0.0, &near_objects, departure_pose,
               &route_lanes, nullptr, 3.0);
  Check(tr, 0.0);
  Require(tr.total_path_length() < 1e-6,
          "departure advanced toward an obstacle in its corridor");
  tr = Convert(0.0, 0.003, 0.0, &clear_corridor, departure_pose,
               &route_lanes);
  Check(tr, 0.0);
  Require(tr.total_path_length() < 0.03,
          "standstill path was extended without a route departure");

  std::vector<apollo::common::PathPoint> curve;
  constexpr double kRadius = 8.0;
  for (int i = 0; i <= 60; ++i) {
    const double s = 0.25 * i;
    const double theta = s / kRadius;
    auto& p = curve.emplace_back();
    p.set_s(s);
    p.set_x(kRadius * std::sin(theta));
    p.set_y(kRadius * (1.0 - std::cos(theta)));
    p.set_theta(theta);
  }
  tr = Convert(2.0, 1.5, 0.0, &clear_corridor, departure_pose,
               &route_lanes, nullptr, 0.0, &curve);
  Check(tr, 2.0);
  Require(tr.trajectory_point(59).path_point().y() > 2.0 &&
              tr.total_path_length() < 9.05,
          "moving plan did not follow the curve within its original horizon");
  const E2EPlanningConverter curve_converter{PlanningConverterConfig{}};
  std::vector<std::pair<double, double>> curve_waypoints{
      {-0.15, 0.0}, {-0.23, 0.0}, {-0.04, 0.0},
      {0.30, 0.0}, {0.85, 0.0}, {1.30, 0.0}};
  curve_converter.Convert(curve_waypoints, 0.0, 0.25, departure_pose, 100.0,
                          1, &tr, TurnType::STRAIGHT, true, &clear_corridor,
                          &route_lanes, nullptr, 0.0, &curve);
  Check(tr, 0.25);
  Require(tr.total_path_length() <= 1.31 &&
              tr.trajectory_point(59).path_point().y() > 0.05,
          "small backward prefix discarded a forward curve");
  curve_waypoints.front().first = -0.5;
  curve_converter.Convert(curve_waypoints, 0.0, 0.0, departure_pose, 100.0,
                          1, &tr, TurnType::STRAIGHT, true, &clear_corridor,
                          &route_lanes, nullptr, 0.0, &curve);
  Check(tr, 0.0);
  Require(tr.total_path_length() < 1e-6,
          "meaningful reverse path was extended forward on a curve");
  curve_waypoints = {{-0.15, 0.0}, {-0.23, 0.0}, {-0.24, 0.0},
                     {-0.18, 0.0}, {-0.12, 0.0}, {-0.03, 0.0}};
  curve_converter.Convert(curve_waypoints, 0.0, 0.6, departure_pose, 100.0,
                          1, &tr, TurnType::STRAIGHT, true, &clear_corridor,
                          &route_lanes, nullptr, 0.0, &curve);
  Check(tr, 0.6);
  Require(tr.total_path_length() >= 0.225 &&
              tr.total_path_length() <= 0.246 &&
              tr.trajectory_point(59).v() == 0.0 &&
              tr.trajectory_point(59).path_point().y() > 0.0,
          "short model path did not generate a bounded curve braking plan");
  for (const auto& point : tr.trajectory_point()) {
    Require(point.v() <= 0.6 + 1e-6, "braking plan accelerated");
  }
  near_obj->center = Eigen::Vector3d(1.5, 0.0, 0.0);
  curve_converter.Convert(curve_waypoints, 0.0, 0.6, departure_pose, 100.0,
                          1, &tr, TurnType::STRAIGHT, true, &near_objects,
                          &route_lanes, nullptr, 0.0, &curve, &obstacle_stop);
  Require(tr.trajectory_point_size() == 0 && obstacle_stop.obstacle == near_obj,
          "curve braking plan ignored an obstacle inside the stop distance");
  near_obj->center = Eigen::Vector3d(curve[34].x(), curve[34].y(), 0.0);
  near_obj->theta = curve[34].theta();
  tr = Convert(2.0, 1.5, 0.0, &near_objects, departure_pose,
               &route_lanes, nullptr, 0.0, &curve);
  Check(tr, 2.0);
  Require(tr.total_path_length() < 3.5 && tr.trajectory_point(59).v() == 0.0,
          "obstacle on the curved path failed to stop the plan");
  const auto& adjacent_on_curve = curve[32];
  constexpr double kAdjacentLaneOffset = 3.5;
  near_obj->center =
      Eigen::Vector3d(adjacent_on_curve.x() -
                          std::sin(adjacent_on_curve.theta()) * kAdjacentLaneOffset,
                      adjacent_on_curve.y() +
                          std::cos(adjacent_on_curve.theta()) * kAdjacentLaneOffset,
                      0.0);
  near_obj->theta = adjacent_on_curve.theta();
  tr = Convert(2.0, 1.5, 0.0, &near_objects, departure_pose,
               &route_lanes, nullptr, 0.0, &curve, &obstacle_stop);
  Check(tr, 2.0);
  Require(!obstacle_stop.obstacle,
          "adjacent lane on the inside of a bend stopped the plan");
  tr = Convert(0.0, 0.003, 0.0, &clear_corridor, departure_pose,
               &route_lanes, nullptr, 0.0, &curve);
  Check(tr, 0.0);
  Require(tr.total_path_length() < 0.03,
          "curve geometry extended a stationary model plan");

  pose.translation().y() = -0.65;
  const auto uncentered = Convert(1.0, 1.5, -0.12, nullptr, pose);
  Check(uncentered, 1.0);
  tr = Convert(1.0, 1.5, -0.12, nullptr, pose, &route_lanes);
  Check(tr, 1.0);
  const auto lane_offset = [](const planning::ADCTrajectory& trajectory) {
    const auto& last = trajectory.trajectory_point(59).path_point();
    return std::fabs(last.y() - 0.04 * last.x());
  };
  Require(lane_offset(tr) + 0.15 < lane_offset(uncentered),
          "routed straight path did not converge toward the center");

  pose.translation().y() = 5.0;
  tr = Convert(0.0, 1.5, 0.0, nullptr, pose);
  Require(tr.total_path_length() > 0.5, "parallel lane is not drivable");
  tr = Convert(0.0, 1.5, 0.0, nullptr, pose, &route_lanes);
  Check(tr, 0.0);
  Require(tr.total_path_length() < 1e-6, "non-route lane accepted");
  TestObstacleBypass();
  TestRouteLaneChange();
  TestSegmentedRouteLaneChange();
  std::cout << "converter: synthetic regression cases passed\n";
}
}  // namespace camera
}  // namespace perception
}  // namespace apollo

int main(int argc, char** argv) {
  apollo::cyber::Init(argv[0]);
  try {
    apollo::perception::camera::RunConverterTests();
  } catch (const std::exception& e) {
    std::cerr << "FAIL: " << e.what() << '\n';
    return 1;
  }
  return 0;
}
