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
#include "modules/e2e/util/e2e_planning_converter.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdlib>
#include <limits>
#include <numeric>
#include <tuple>

#include "cyber/common/log.h"
#include "modules/common/util/point_factory.h"
#include "modules/map/hdmap/hdmap_util.h"

namespace apollo {
namespace perception {
namespace camera {

namespace {
constexpr int kFallbackSegments = 6;
constexpr double kBootstrapLaunchSpeedMps = 0.5;
constexpr double kRouteDepartureSpeedMps = 0.8;
constexpr double kRouteCurveSpeedMps = 2.3;
constexpr double kObstacleBypassSpeedMps = 1.8;
constexpr double kBypassLookaheadM = 28.0;
constexpr double kLaneChangeHoldMinPathM = 5.0;
constexpr double kLaneChangeHoldMarginM = 0.75;
constexpr double kLaneChangeHoldStationarySpeedMps = 0.1;

bool BootstrapForwardEnabled() {
  const char *value = std::getenv("APOLLO_E2E_BOOTSTRAP_FORWARD");
  return value != nullptr && value[0] != '\0' && value[0] != '0';
}

struct OrientedBox {
  Eigen::Vector2d center;
  Eigen::Vector2d forward;
  Eigen::Vector2d left;
  double half_length;
  double half_width;

  double RadiusOn(const Eigen::Vector2d& axis) const {
    return half_length * std::abs(axis.dot(forward)) +
           half_width * std::abs(axis.dot(left));
  }
};

// Intersect the time intervals during which the translating ego box and
// obstacle overlap on all four separating axes.
double BoxEntryFraction(const OrientedBox& ego, const Eigen::Vector2d& delta,
                        const OrientedBox& obstacle) {
  double enter = 0.0;
  double exit = 1.0;
  const Eigen::Vector2d relative = obstacle.center - ego.center;
  for (const auto& axis : {ego.forward, ego.left, obstacle.forward, obstacle.left}) {
    const double gap = relative.dot(axis);
    const double radius = ego.RadiusOn(axis) + obstacle.RadiusOn(axis);
    const double travel = delta.dot(axis);
    if (std::abs(travel) < 1e-9) {
      if (std::abs(gap) > radius) {
        return std::numeric_limits<double>::infinity();
      }
      continue;
    }
    const double near = (gap - radius) / travel;
    const double far = (gap + radius) / travel;
    enter = std::max(enter, std::min(near, far));
    exit = std::min(exit, std::max(near, far));
    if (enter > exit) {
      return std::numeric_limits<double>::infinity();
    }
  }
  return enter;
}

// Zero lateral acceleration at the endpoints and zero final lateral speed.
// The second component is dl/ds.
std::pair<double, double> LateralTransition(double from, double slope,
                                           double to, double length,
                                           double traveled) {
  const double u = std::clamp(traveled / length, 0.0, 1.0);
  const double u2 = u * u;
  const double left = 1.0 - u;
  const double blend = u2 * u * (10.0 - 15.0 * u + 6.0 * u2);
  const double tangent = u * left * left * left * (1.0 + 3.0 * u);
  return {from + (to - from) * blend + length * slope * tangent,
          (to - from) * 30.0 * u2 * left * left / length +
              slope * left * left * (1.0 + 2.0 * u - 15.0 * u2)};
}

std::pair<double, double> ManeuverOffset(const LaneManeuver& maneuver,
                                      double station) {
  if (station < maneuver.shift_end_s) {
    return LateralTransition(
        maneuver.start_l, maneuver.start_slope, maneuver.passing_l,
        maneuver.shift_end_s - maneuver.start_s, station - maneuver.start_s);
  }
  if (maneuver.IsRouteLaneChange() || station < maneuver.return_start_s) {
    return {maneuver.passing_l, 0.0};
  }
  return LateralTransition(maneuver.passing_l, 0.0, 0.0,
                           maneuver.return_end_s - maneuver.return_start_s,
                           station - maneuver.return_start_s);
}

bool SameRoutePassage(const hdmap::RouteSegments& lhs,
                      const hdmap::RouteSegments& rhs) {
  constexpr double kStationToleranceM = 0.05;
  if (lhs.size() != rhs.size()) {
    return false;
  }
  for (size_t i = 0; i < lhs.size(); ++i) {
    if (lhs[i].lane == nullptr || rhs[i].lane == nullptr ||
        lhs[i].lane->id().id() != rhs[i].lane->id().id() ||
        std::fabs(lhs[i].start_s - rhs[i].start_s) > kStationToleranceM ||
        std::fabs(lhs[i].end_s - rhs[i].end_s) > kStationToleranceM) {
      return false;
    }
  }
  return true;
}

bool SameRouteLaneChange(const RouteLaneChange* lhs,
                         const RouteLaneChange* rhs) {
  return lhs != nullptr && rhs != nullptr && lhs->left == rhs->left &&
         SameRoutePassage(lhs->source, rhs->source) &&
         SameRoutePassage(lhs->target, rhs->target);
}

bool BypassLaneIsClear(const hdmap::LaneInfo& lane, double start, double end) {
  if (lane.lane().type() != hdmap::Lane::CITY_DRIVING ||
      lane.lane().has_junction_id() || start < 0.0 ||
      end > lane.total_length()) {
    return false;
  }
  for (const auto* overlaps : {&lane.signals(), &lane.stop_signs(),
                               &lane.yield_signs(), &lane.junctions(),
                               &lane.pnc_junctions(), &lane.crosswalks(),
                               &lane.barrier_gates(), &lane.clear_areas()}) {
    for (const auto& overlap : *overlaps) {
      const auto* object = overlap->GetObjectOverlapInfo(lane.id());
      if (object && object->has_lane_overlap_info() &&
          object->lane_overlap_info().end_s() >= start &&
          object->lane_overlap_info().start_s() <= end) {
        return false;
      }
    }
  }
  return true;
}

bool ManeuverRangeIsClear(const hdmap::RouteSegments& passage,
                          double start, double end) {
  double offset = 0.0;
  for (const auto& segment : passage) {
    const double next = offset + segment.Length();
    const double begin = &segment == &passage.front() ? start
                                                      : std::max(start, offset);
    const double finish = std::min(end, next);
    if (begin <= finish &&
        !BypassLaneIsClear(*segment.lane, segment.start_s + (begin - offset),
                           std::min(segment.end_s,
                                    segment.start_s + (finish - offset)))) {
      return false;
    }
    if (end <= next) {
      return true;
    }
    offset = next;
  }
  return false;
}

bool DottedWhiteBetween(const hdmap::LaneBoundary& boundary, double s,
                        double other_s) {
  const double begin = std::min(s, other_s);
  const double end = std::max(s, other_s);
  const auto dotted = [](const hdmap::LaneBoundaryType& type) {
    return type.types_size() == 1 &&
           type.types(0) == hdmap::LaneBoundaryType::DOTTED_WHITE;
  };
  const hdmap::LaneBoundaryType* marking = nullptr;
  for (const auto& entry : boundary.boundary_type()) {
    if (entry.s() <= begin && (!marking || entry.s() >= marking->s())) {
      marking = &entry;
    } else if (entry.s() > begin && entry.s() <= end && !dotted(entry)) {
      return false;
    }
  }
  return !boundary.virtual_() && marking && dotted(*marking);
}

bool CanCrossAdjacentLanes(const hdmap::LaneWaypoint& route,
                           const hdmap::LaneWaypoint& neighbor, bool left) {
  const auto& original_lane = route.lane->lane();
  const auto& adjacent_lane = neighbor.lane->lane();
  const auto& neighbors = left ? original_lane.left_neighbor_forward_lane_id()
                               : original_lane.right_neighbor_forward_lane_id();
  return std::any_of(neighbors.begin(), neighbors.end(), [&](const auto& id) {
           return id.id() == adjacent_lane.id().id();
         }) &&
         DottedWhiteBetween(left ? original_lane.left_boundary()
                                 : original_lane.right_boundary(), route.s, route.s) &&
         DottedWhiteBetween(left ? adjacent_lane.right_boundary()
                                 : adjacent_lane.left_boundary(), neighbor.s, neighbor.s);
}

hdmap::LaneWaypoint OtherSideOfJoin(const hdmap::RouteSegments& passage,
                                    const hdmap::LaneWaypoint& point,
                                    bool forward, bool left_boundary) {
  // The two lane centerlines can meet their successors at slightly different
  // longitudinal positions. Bound the interval checked on each side of a join.
  constexpr double kJoinWindowM = 0.10;
  for (size_t i = 1; i < passage.size(); ++i) {
    const auto& here = passage[forward ? i - 1 : i];
    const double joint = forward ? here.end_s : here.start_s;
    if (here.lane != point.lane || std::abs(joint - point.s) > kJoinWindowM) {
      continue;
    }
    const auto& lane = here.lane->lane();
    const auto& other = passage[forward ? i : i - 1];
    const double next_s = forward ? other.start_s : other.end_s;
    if (DottedWhiteBetween(left_boundary ? lane.left_boundary() : lane.right_boundary(),
                           point.s, joint) &&
        BypassLaneIsClear(*here.lane, std::min(point.s, joint), std::max(point.s, joint)) &&
        BypassLaneIsClear(*other.lane, next_s, next_s)) {
      return {other.lane, next_s};
    }
  }
  return {};
}

bool CanCrossLaneBoundary(const hdmap::LaneWaypoint& from,
                          const hdmap::LaneWaypoint& to, bool left,
                          const RouteLaneChange* change = nullptr) {
  if (CanCrossAdjacentLanes(from, to, left)) {
    return true;
  }
  if (change) {
    // A single corner can project just before the join on one passage and
    // just after it on the other. Both actual neighboring pairs must allow
    // the crossing, including the markings up to their connected endpoints.
    for (bool forward : {true, false}) {
      const auto source = OtherSideOfJoin(change->source, from, forward, left);
      const auto target = OtherSideOfJoin(change->target, to, !forward, !left);
      if (source.lane && target.lane &&
          CanCrossAdjacentLanes(from, target, left) &&
          CanCrossAdjacentLanes(source, to, left)) {
        return true;
      }
    }
  }
  return false;
}

}  // namespace

E2EPlanningConverter::E2EPlanningConverter(
    const PlanningConverterConfig &config)
    : config_(config) {}

double E2EPlanningConverter::NormalizeAngle(double angle) {
  while (angle > M_PI) angle -= 2.0 * M_PI;
  while (angle < -M_PI) angle += 2.0 * M_PI;
  return angle;
}

double E2EPlanningConverter::Clamp(double v, double lo, double hi) {
  return std::max(lo, std::min(v, hi));
}

void E2EPlanningConverter::SetWindowedKappa(
    apollo::planning::ADCTrajectory *traj) {
  constexpr double kHalfWindowM = 0.5;
  constexpr double kMinChordM = 0.1;
  const int n = traj->trajectory_point_size();
  std::vector<double> kappa(n, 0.0);
  std::vector<bool> valid(n, false);
  auto pt = [traj](int i) -> const apollo::common::PathPoint & {
    return traj->trajectory_point(i).path_point();
  };
  int j = 0;
  int k = 0;
  for (int i = 0; i < n; ++i) {
    while (j + 1 < i && pt(i).s() - pt(j + 1).s() >= kHalfWindowM) ++j;
    if (k < i) k = i;
    while (k + 1 < n && pt(k).s() - pt(i).s() < kHalfWindowM) ++k;
    const double ax = pt(i).x() - pt(j).x();
    const double ay = pt(i).y() - pt(j).y();
    const double bx = pt(k).x() - pt(i).x();
    const double by = pt(k).y() - pt(i).y();
    const double la = std::hypot(ax, ay);
    const double lb = std::hypot(bx, by);
    if (la < kMinChordM || lb < kMinChordM) continue;
    const double dth = NormalizeAngle(std::atan2(by, bx) - std::atan2(ay, ax));
    kappa[i] = dth / (0.5 * (la + lb));
    valid[i] = true;
  }
  // Ends lack a chord on one side; copy the nearest estimate inward-out.
  int first = -1;
  for (int i = 0; i < n; ++i) {
    if (valid[i]) {
      first = i;
      break;
    }
  }
  for (int i = 0; i < n; ++i) {
    double value = 0.0;
    if (valid[i]) {
      value = kappa[i];
    } else if (first >= 0 && i < first) {
      value = kappa[first];
    } else if (i > 0) {
      value = traj->trajectory_point(i - 1).path_point().kappa();
    }
    traj->mutable_trajectory_point(i)->mutable_path_point()->set_kappa(value);
  }
}

// ---------- Cubic B-spline (uniform, clamped) interpolation ----------
void E2EPlanningConverter::CubicBSplineInterpolate(
    const std::vector<double> &xs, const std::vector<double> &ys,
    int num_out,
    std::vector<double> *out_x, std::vector<double> *out_y) const {
  const int n = static_cast<int>(xs.size());
  if (n < 2 || num_out < 2) {
    out_x->assign(xs.begin(), xs.end());
    out_y->assign(ys.begin(), ys.end());
    return;
  }

  std::vector<double> cpx, cpy;
  cpx.push_back(xs.front()); cpx.push_back(xs.front());
  cpy.push_back(ys.front()); cpy.push_back(ys.front());
  for (int i = 0; i < n; ++i) {
    cpx.push_back(xs[i]);
    cpy.push_back(ys[i]);
  }
  cpx.push_back(xs.back()); cpx.push_back(xs.back());
  cpy.push_back(ys.back()); cpy.push_back(ys.back());

  const int m = static_cast<int>(cpx.size());
  const int num_segments = m - 3;
  if (num_segments < 1) {
    out_x->assign(xs.begin(), xs.end());
    out_y->assign(ys.begin(), ys.end());
    return;
  }

  out_x->resize(num_out);
  out_y->resize(num_out);
  for (int i = 0; i < num_out; ++i) {
    double t_global =
        static_cast<double>(i) / (num_out - 1) * num_segments;
    int seg = static_cast<int>(std::floor(t_global));
    if (seg >= num_segments) seg = num_segments - 1;
    double t = t_global - seg;

    double t2 = t * t;
    double t3 = t2 * t;
    double b0 = (-t3 + 3.0 * t2 - 3.0 * t + 1.0) / 6.0;
    double b1 = (3.0 * t3 - 6.0 * t2 + 4.0) / 6.0;
    double b2 = (-3.0 * t3 + 3.0 * t2 + 3.0 * t + 1.0) / 6.0;
    double b3 = t3 / 6.0;

    (*out_x)[i] = b0 * cpx[seg] + b1 * cpx[seg + 1] +
                  b2 * cpx[seg + 2] + b3 * cpx[seg + 3];
    (*out_y)[i] = b0 * cpy[seg] + b1 * cpy[seg + 1] +
                  b2 * cpy[seg + 2] + b3 * cpy[seg + 3];
  }
}

// Speed follows the path. v[i] is the speed at point i, and the distance to
// the next point is covered at the average of the two speeds.
void E2EPlanningConverter::PlanSpeed(
    double initial_speed,
    std::vector<apollo::common::TrajectoryPoint> *pts,
    bool stop_at_end,
    bool seed_launch_speed,
    double speed_limit,
    const DestinationStopConstraint *destination_stop) const {
  const auto &cfg = config_.speed_cfg;
  if (!cfg.enable || pts == nullptr || pts->empty()) return;

  const size_t n = pts->size();
  const size_t output_count = config_.num_output_points;
  const double a_acc = std::max(cfg.max_acceleration_mps2, 0.0);
  const double a_brake = std::max(-cfg.min_acceleration_mps2, 0.0);
  const double measured_speed = std::max(initial_speed, 0.0);
  std::vector<double> ds(n, 0.0);
  std::vector<double> v_upper(n, speed_limit);
  const double destination_decel =
      destination_stop == nullptr
          ? 0.0
          : std::max(0.1, destination_stop->max_deceleration_mps2);
  double distance_from_start = 0.0;
  for (size_t i = 1; i < n; ++i) {
    const auto &prev = pts->at(i - 1).path_point();
    const auto &curr = pts->at(i).path_point();
    ds[i] = std::hypot(curr.x() - prev.x(), curr.y() - prev.y());
    distance_from_start += ds[i];
    // Recover from measured overspeed at the configured deceleration. An
    // instantaneous global speed cap would reject even a clear straight path.
    if (measured_speed > speed_limit) {
      const double braking_speed_sq =
          measured_speed * measured_speed - 2.0 * a_brake * distance_from_start;
      v_upper[i] =
          std::sqrt(std::max(speed_limit * speed_limit, braking_speed_sq));
    }
    if (destination_stop != nullptr) {
      const double remaining =
          std::max(0.0, destination_stop->distance_m - distance_from_start);
      v_upper[i] =
          std::min(v_upper[i], std::sqrt(2.0 * destination_decel * remaining));
    }
  }

  // Curvature comes from path_point().kappa(), which Convert() estimates over
  // an arc window. A per-segment heading difference blows up on the short
  // first segment (theta[0] is pinned to the vehicle heading) and used to cap
  // v[0] near zero while the car was driving at 1-2 m/s.
  if (cfg.max_lateral_acceleration_mps2 > 0.0) {
    for (size_t i = 0; i < n; ++i) {
      const double kappa = std::fabs(pts->at(i).path_point().kappa());
      if (kappa > 1e-6) {
        v_upper[i] = std::min(
            v_upper[i], std::sqrt(cfg.max_lateral_acceleration_mps2 / kappa));
      }
    }
  }

  if (stop_at_end) {
    v_upper.back() = 0.0;
  }

  std::vector<double> v(n, 0.0);
  // The plan starts at the measured speed. Limits ahead are met by braking
  // from it, not by jumping the first point down.
  const double launch_speed = std::min(kBootstrapLaunchSpeedMps, speed_limit);
  v[0] = seed_launch_speed ? std::max(measured_speed, launch_speed)
                           : measured_speed;
  for (size_t i = 1; i < n; ++i) {
    const double reachable =
        std::sqrt(std::max(0.0, v[i - 1] * v[i - 1] + 2.0 * a_acc * ds[i]));
    v[i] = std::min(v_upper[i], reachable);
  }
  const auto propagate_braking_limits = [&] {
    for (size_t i = n - 1; i > 1; --i) {
      const double reachable = std::sqrt(std::max(
          0.0, v[i] * v[i] + 2.0 * a_brake * ds[i]));
      v[i - 1] = std::min(v[i - 1], reachable);
    }
  };
  propagate_braking_limits();

  const double dt_cfg = config_.trajectory_time_step > 0.0
                            ? config_.trajectory_time_step
                            : 0.05;
  if (!stop_at_end && v.back() > 0.0) {
    double path_time = 0.0;
    for (size_t i = 1; i < n; ++i) {
      path_time += ds[i] / std::max(0.5 * (v[i - 1] + v[i]), 1e-9);
    }
    if (path_time < dt_cfg * (output_count - 1)) {
      // The published grid extends past the checked geometry. Come to a
      // feasible stop before holding the endpoint for the rest of the grid.
      v.back() = 0.0;
      propagate_braking_limits();
    }
  }
  if (n < 2 || v[0] * v[0] > v[1] * v[1] +
                                     2.0 * a_brake * ds[1] + 1e-6) {
    // Not enough checked path to brake from the measured state. Signal a
    // degraded stop through Build(), rather than falsifying the initial speed.
    pts->clear();
    return;
  }

  pts->at(0).set_relative_time(0.0);
  pts->at(0).set_v(v[0]);
  pts->at(0).set_a(0.0);
  pts->at(0).set_da(0.0);
  for (size_t i = 1; i < n; ++i) {
    const double v_avg = 0.5 * (v[i - 1] + v[i]);
    if (v_avg < 1e-9 && ds[i] > 1e-9) {
      pts->clear();
      return;
    }
    // A 0.05 m/s denominator floor compressed slow braking segments and
    // violated the configured deceleration after resampling.
    const double dt = std::max(ds[i] / std::max(v_avg, 1e-9), 1e-8);
    pts->at(i).set_relative_time(pts->at(i - 1).relative_time() + dt);
    const double a = Clamp((v[i] - v[i - 1]) / dt, cfg.min_acceleration_mps2,
                           cfg.max_acceleration_mps2);
    double jerk = 0.0;
    if (i >= 2) {
      const double prev_dt =
          pts->at(i - 1).relative_time() - pts->at(i - 2).relative_time();
      if (prev_dt > 1e-3) {
        jerk = Clamp((a - pts->at(i - 1).a()) / prev_dt, -cfg.max_jerk_mps3,
                     cfg.max_jerk_mps3);
      }
    }
    pts->at(i).set_v(v[i]);
    pts->at(i).set_a(a);
    pts->at(i).set_da(jerk);
  }

  const std::vector<apollo::common::TrajectoryPoint> raw = *pts;
  const auto &raw_end = raw.back();
  pts->resize(output_count);
  size_t i = 0;
  for (size_t k = 0; k < output_count; ++k) {
    const double tk = dt_cfg * static_cast<double>(k);
    auto *dst = &pts->at(k);
    if (tk >= raw_end.relative_time()) {
      *dst = raw_end;
      dst->set_relative_time(tk);
      dst->set_v(0.0);
      dst->set_a(
          k == 0 ? 0.0
                 : Clamp(-pts->at(k - 1).v() / dt_cfg,
                         cfg.min_acceleration_mps2,
                         cfg.max_acceleration_mps2));
      dst->set_da(0.0);
      continue;
    }
    while (i + 1 < n && raw[i + 1].relative_time() < tk) {
      ++i;
    }
    const double t0 = raw[i].relative_time();
    const double t1 = raw[i + 1].relative_time();
    const double u = (t1 > t0) ? (tk - t0) / (t1 - t0) : 0.0;
    // Speeds are linear in time within this segment. Position is quadratic
    // in time, not a linear interpolation of its endpoints.
    const double elapsed = tk - t0;
    const double speed = raw[i].v() + u * (raw[i + 1].v() - raw[i].v());
    const double distance = 0.5 * (raw[i].v() + speed) * elapsed;
    const double alpha = ds[i + 1] > 1e-9
                             ? Clamp(distance / ds[i + 1], 0.0, 1.0)
                             : u;
    const auto &a_pt = raw[i].path_point();
    const auto &b_pt = raw[i + 1].path_point();
    auto *pp = dst->mutable_path_point();
    pp->set_x(a_pt.x() + alpha * (b_pt.x() - a_pt.x()));
    pp->set_y(a_pt.y() + alpha * (b_pt.y() - a_pt.y()));
    pp->set_z(a_pt.z() + alpha * (b_pt.z() - a_pt.z()));
    pp->set_theta(a_pt.theta() +
                  alpha * NormalizeAngle(b_pt.theta() - a_pt.theta()));
    pp->set_kappa(a_pt.kappa() + alpha * (b_pt.kappa() - a_pt.kappa()));
    dst->set_relative_time(tk);
    dst->set_v(speed);
    dst->set_a(k == 0 ? 0.0
                      : (dst->v() - pts->at(k - 1).v()) / dt_cfg);
    dst->set_da(0.0);
  }
  // Resampling moved the points in time; s must follow the new positions.
  double s = 0.0;
  for (size_t k = 0; k < output_count; ++k) {
    auto *pp = pts->at(k).mutable_path_point();
    if (k > 0) {
      const auto &prev = pts->at(k - 1).path_point();
      s += std::hypot(pp->x() - prev.x(), pp->y() - prev.y());
    }
    pp->set_s(s);
    if (k > 0) {
      const double jerk = (pts->at(k).a() - pts->at(k - 1).a()) / dt_cfg;
      // Report actual jerk; clamping only da does not constrain motion.
      pts->at(k).set_da(jerk);
    }
  }
}

bool E2EPlanningConverter::ApplyRoadRules(
    std::vector<double> *abs_x, std::vector<double> *abs_y,
    const Eigen::Affine3d &lidar2world,
    const std::unordered_set<std::string> *route_lanes,
    TurnType turn_type) const {
  if (abs_x == nullptr || abs_y == nullptr || abs_x->size() < 2 ||
      abs_x->size() != abs_y->size()) {
    return false;
  }
  const auto *hdmap = hdmap::HDMapUtil::BaseMapPtr();
  if (route_lanes != nullptr && hdmap == nullptr) {
    abs_x->resize(2, abs_x->front());
    abs_y->resize(2, abs_y->front());
    (*abs_x)[1] = (*abs_x)[0];
    (*abs_y)[1] = (*abs_y)[0];
    return true;
  }
  const Eigen::Affine3d world2ego = lidar2world.inverse();
  const double kMaxKappa = std::max(config_.max_kappa, 0.05);
  const double kMaxStepM = std::max(config_.max_step_m, 0.5);
  constexpr double kMaxLaneHeadingDiff = 1.2;  // about 69 deg
  constexpr double kMaxOutsideLaneM = 1.0;
  constexpr double kLanePullRampM = 2.0;
  const double lane_pull =
      route_lanes != nullptr && turn_type == TurnType::STRAIGHT
          ? Clamp(config_.lane_pull, 0.0, 1.0)
          : 0.0;

  double prev_heading = 0.0;
  double path_progress = 0.0;
  int last_ok = 0;
  bool left_map = false;
  for (int i = 1; i < static_cast<int>(abs_x->size()); ++i) {
    double x = (*abs_x)[i];
    double y = (*abs_y)[i];
    const double dx0 = x - (*abs_x)[i - 1];
    const double dy0 = y - (*abs_y)[i - 1];
    const double step = std::hypot(dx0, dy0);
    const double forward = dx0 * std::cos(prev_heading) + dy0 * std::sin(prev_heading);
    if (forward < -0.05) {
      left_map = true;
      break;
    }
    double heading = prev_heading;
    if (step > 1e-3) {
      const double raw = std::atan2(dy0, dx0);
      double dth = NormalizeAngle(raw - prev_heading);
      const double max_dth = kMaxKappa * std::min(step, kMaxStepM);
      dth = Clamp(dth, -max_dth, max_dth);
      heading = NormalizeAngle(prev_heading + dth);
    }
    const double dist = Clamp(std::max(forward, 0.0), 0.0, kMaxStepM);
    path_progress += dist;
    x = (*abs_x)[i - 1] + dist * std::cos(heading);
    y = (*abs_y)[i - 1] + dist * std::sin(heading);

    if (hdmap != nullptr) {
      Eigen::Vector3d world = lidar2world * Eigen::Vector3d(x, y, 0.0);
      auto point = apollo::common::util::PointFactory::ToPointENU(
          world.x(), world.y(), world.z());
      const Eigen::Vector3d dir_w =
          lidar2world.linear() *
          Eigen::Vector3d(std::cos(heading), std::sin(heading), 0.0);
      const double path_yaw = std::atan2(dir_w.y(), dir_w.x());
      // Filter by direction, then match the point to the nearest lane
      // boundary. Parallel lanes can have nearly identical headings.
      hdmap::LaneInfoConstPtr lane;
      double l = 0.0;
      double left_w = 0.0;
      double right_w = 0.0;
      double lane_heading = 0.0;
      std::tuple<double, double, double> best_match;
      std::vector<hdmap::LaneInfoConstPtr> lanes;
      if (hdmap->GetLanes(point, 8.0, &lanes) == 0) {
        for (const auto &cand : lanes) {
          if (cand == nullptr ||
              (route_lanes != nullptr && route_lanes->count(cand->id().id()) == 0)) {
            continue;
          }
          double cs = 0.0;
          double cl = 0.0;
          if (!cand->GetProjection({point.x(), point.y()}, &cs, &cl)) {
            continue;
          }
          if (cs < -0.5 || cs > cand->total_length() + 0.5) {
            continue;
          }
          const double candidate_heading = cand->Heading(cs);
          const double dh =
              std::fabs(NormalizeAngle(candidate_heading - path_yaw));
          if (dh >= kMaxLaneHeadingDiff) {
            continue;
          }
          double candidate_left_w = 0.0;
          double candidate_right_w = 0.0;
          cand->GetWidth(cs, &candidate_left_w, &candidate_right_w);
          const double outside = std::max(
              {0.0, cl - candidate_left_w, -candidate_right_w - cl});
          const auto match = std::make_tuple(outside, std::fabs(cl), dh);
          if (lane == nullptr || match < best_match) {
            best_match = match;
            lane = cand;
            l = cl;
            left_w = candidate_left_w;
            right_w = candidate_right_w;
            lane_heading = candidate_heading;
          }
        }
      }
      if (lane == nullptr && route_lanes != nullptr) {
        left_map = true;
        break;
      }
      if (lane != nullptr) {
        if (std::get<0>(best_match) > kMaxOutsideLaneM) {
          left_map = true;
          break;
        }
        // Ease in from the measured ego pose so lane centering does not
        // introduce an abrupt sideways jump at the front of the path.
        const double weight =
            lane_pull * std::min(1.0, path_progress / kLanePullRampM);
        const double target_l = Clamp(l * (1.0 - weight), -right_w, left_w);
        const double pull = l - target_l;
        if (pull != 0.0) {
          world.x() += std::sin(lane_heading) * pull;
          world.y() -= std::cos(lane_heading) * pull;
          const Eigen::Vector3d ego = world2ego * world;
          x = ego.x();
          y = ego.y();
        }
      }
    }

    (*abs_x)[i] = x;
    (*abs_y)[i] = y;
    prev_heading = heading;
    last_ok = i;
  }
  if (last_ok < static_cast<int>(abs_x->size()) - 1) {
    abs_x->resize(std::max(last_ok + 1, 1));
    abs_y->resize(abs_x->size());
    left_map = true;
  }
  if (abs_x->size() < 2) {
    abs_x->push_back(abs_x->front());
    abs_y->push_back(abs_y->front());
  }
  return left_map;
}

bool E2EPlanningConverter::GuidePathOnCurve(
    const std::vector<apollo::common::PathPoint>& route_curve,
    const Eigen::Affine3d& lidar2world, double min_braking_path_m,
    std::vector<double>* xs, std::vector<double>* ys, bool* braking_only) const {
  if (route_curve.size() < 2 || xs->size() < 2) {
    return false;
  }
  constexpr double kReverseToleranceM = 0.05;
  constexpr double kMaxBackwardPrefixM = 0.30;
  constexpr double kMinForwardPathM = 0.30;
  double model_length = 0.0;
  Eigen::Vector2d previous = Eigen::Vector2d::Zero();
  bool skipped_backward_prefix = false;
  for (size_t i = 1; i < xs->size(); ++i) {
    const double forward = (*xs)[i];
    if (forward < -kReverseToleranceM) {
      if (forward < -kMaxBackwardPrefixM || model_length > kReverseToleranceM) {
        return false;
      }
      // Low-speed VAD can start with one or two points behind the origin
      // before advancing. Use only its forward geometry to size the curve.
      skipped_backward_prefix = true;
      continue;
    }
    const Eigen::Vector2d point(std::max(0.0, forward), (*ys)[i]);
    model_length += std::min((point - previous).norm(), config_.max_step_m);
    previous = point;
  }
  const bool has_forward_path =
      model_length >= kMinForwardPathM &&
      std::hypot(xs->back(), ys->back()) >= kMinForwardPathM &&
      (!skipped_backward_prefix || xs->back() >= kMinForwardPathM);
  if (!has_forward_path) {
    if (min_braking_path_m <= 0.0) {
      return false;
    }
    // Keep a low-speed stop on the matched curve when VAD emits a short
    // forward tail after a bounded backward prefix. Limit the extension to
    // the space needed to brake from the measured speed.
    model_length = std::max(min_braking_path_m,
                            Clamp(xs->back(), 0.0, kMinForwardPathM));
    *braking_only = true;
  } else if (model_length < min_braking_path_m) {
    model_length = min_braking_path_m;
    *braking_only = true;
  }
  const Eigen::Affine3d world2ego = lidar2world.inverse();
  const auto& entry = route_curve.front();
  const Eigen::Vector3d center =
      world2ego * Eigen::Vector3d(entry.x(), entry.y(), lidar2world.translation().z());
  const Eigen::Vector3d tangent =
      world2ego.linear() * Eigen::Vector3d(std::cos(entry.theta()),
                                           std::sin(entry.theta()), 0.0);
  const double entry_yaw = std::atan2(tangent.y(), tangent.x());
  constexpr double kBlendDistanceM = 4.0;
  const double lateral_offset =
      center.x() * std::sin(entry_yaw) - center.y() * std::cos(entry_yaw);
  const double lateral_slope = -std::tan(entry_yaw);
  xs->assign(1, 0.0);
  ys->assign(1, 0.0);
  for (size_t i = 1; i < route_curve.size(); ++i) {
    const auto& before = route_curve[i - 1];
    const auto& after = route_curve[i];
    const double s = std::min(model_length, after.s());
    const double ratio = (s - before.s()) / (after.s() - before.s());
    const double heading = NormalizeAngle(
        before.theta() + ratio * NormalizeAngle(after.theta() - before.theta()));
    const double blend = std::min(1.0, s / kBlendDistanceM);
    const double remaining = 1.0 - blend;
    // Match the measured pose and heading at the origin, then settle to
    // the route centerline with zero lateral offset and slope.
    const double offset = remaining * remaining *
        ((1.0 + 2.0 * blend) * lateral_offset + s * lateral_slope);
    const double x = before.x() + ratio * (after.x() - before.x());
    const double y = before.y() + ratio * (after.y() - before.y());
    const Eigen::Vector3d ego =
        world2ego * Eigen::Vector3d(x - std::sin(heading) * offset,
                                    y + std::cos(heading) * offset,
                                    lidar2world.translation().z());
    xs->push_back(ego.x());
    ys->push_back(ego.y());
    if (s >= model_length) {
      break;
    }
  }
  return true;
}

PlanningObstacleStop E2EPlanningConverter::FindObstacleStop(
    const std::vector<double>& xs, const std::vector<double>& ys,
    const std::vector<double>& headings, const Eigen::Affine3d& lidar2world,
    const std::vector<base::ObjectPtr>& objects, bool checking_bypass) const {
  const Eigen::Affine3d world2ego = lidar2world.inverse();
  const double yaw = std::atan2(lidar2world.linear()(1, 0),
                                lidar2world.linear()(0, 0));
  std::vector<std::pair<OrientedBox, base::ObjectPtr>> boxes;
  boxes.reserve(objects.size());
  for (const auto& obj : objects) {
    // A passing path must have clearance even from weak decoded detections.
    const double min_confidence =
        checking_bypass ? 0.0 : config_.obstacle_stop_min_confidence;
    if (obj == nullptr || !(obj->confidence >= min_confidence) ||
        !obj->center.allFinite() || !obj->size.allFinite() ||
        !std::isfinite(obj->theta)) {
      continue;
    }
    const Eigen::Vector3d center = world2ego * obj->center.cast<double>();
    const double box_heading = obj->theta - yaw;
    const Eigen::Vector2d box_direction(std::cos(box_heading),
                                        std::sin(box_heading));
    const Eigen::Vector2d box_left(-box_direction.y(), box_direction.x());
    const double half_length = 0.5 * std::max(0.5f, obj->size.x());
    const double half_width = 0.5 * std::max(0.5f, obj->size.y());
    const double horizon_s = checking_bypass ? 3.0 : 1.2;
    const double future_dt =
        std::isfinite(config_.trajectory_time_step) &&
                config_.trajectory_time_step > 1e-3
            ? config_.trajectory_time_step
            : 0.05;
    const int max_future_index = std::min(
        static_cast<int>(obj->drop_num), static_cast<int>(
            std::floor(horizon_s / future_dt + 1e-6)) + 1);
    bool future_valid = max_future_index >= 2;
    if (future_valid) {
      for (int i = 0; i < max_future_index; ++i) {
        if (!obj->drops[i].allFinite()) {
          future_valid = false;
          break;
        }
      }
    }
    if (future_valid) {
      // Future points are absolute world positions in the same frame as the
      // object center. Check each predicted position so a crossing vehicle or
      // pedestrian can block a lane-change corridor before its current box
      // reaches that corridor.
      for (int i = 0; i < max_future_index; ++i) {
        const Eigen::Vector3d future_center =
            world2ego * obj->drops[i];
        boxes.push_back({{future_center.head<2>(), box_direction, box_left,
                          half_length, half_width},
                         obj});
      }
      continue;
    }
    Eigen::Vector2d half_travel = Eigen::Vector2d::Zero();
    if (obj->motion_state == base::MotionState::MOVING &&
        obj->velocity.allFinite()) {
      const Eigen::Vector3d velocity =
          world2ego.linear() * obj->velocity.cast<double>();
      half_travel = velocity.head<2>() * (0.5 * horizon_s);
    }
    boxes.push_back({{center.head<2>() + half_travel, box_direction, box_left,
                      half_length + std::abs(half_travel.dot(box_direction)),
                      half_width + std::abs(half_travel.dot(box_left))},
                     obj});
  }
  if (boxes.empty() || xs.size() < 2) {
    return {};
  }

  // Measure stopping clearance along the sampled maneuver. Extending the
  // physical nose through a changing heading can put it on the shoulder
  // even when the vehicle turns back into its lane before that point.
  const double path_buffer = checking_bypass ? config_.obstacle_stop_buffer_m : 0.0;
  const double front = config_.vehicle_front_edge_m +
                       (checking_bypass ? 0.0 : config_.obstacle_stop_buffer_m);
  const double rear = config_.vehicle_back_edge_m;
  const double half_length = 0.5 * (front + rear);
  const double center_offset = 0.5 * (front - rear);
  const double half_width = config_.obstacle_corridor_half_width_m;
  const double corner_radius = std::hypot(std::max(front, rear), half_width);
  constexpr double kMaxSweepAngleRad = 0.05;
  double progress = 0.0;
  // At the last sample the continuation is unknown. Retain the original
  // forward clearance there by checking the tangent out to the stop buffer.
  const size_t end = xs.size() + (path_buffer > 0.0 ? 1 : 0);
  for (size_t i = 1; i < end; ++i) {
    const Eigen::Vector2d start(xs[i - 1], ys[i - 1]);
    const double initial_heading = headings[i - 1];
    const bool extension = i == xs.size();
    const Eigen::Vector2d delta = extension
        ? Eigen::Vector2d(path_buffer * std::cos(initial_heading),
                          path_buffer * std::sin(initial_heading))
        : Eigen::Vector2d(xs[i] - start.x(), ys[i] - start.y());
    const double length = delta.norm();
    const double turn = extension ? 0.0 : NormalizeAngle(headings[i] - initial_heading);
    const int steps = std::max(1, static_cast<int>(
                                      std::ceil(std::abs(turn) / kMaxSweepAngleRad)));
    const double step_turn = turn / steps;
    // At every point in the subsegment, the varying heading can displace a
    // corner by at most this much from the box at the midpoint heading.
    const double padding = corner_radius * std::abs(step_turn) * 0.5;
    for (int j = 0; j < steps; ++j) {
      const double heading = headings[i - 1] + (j + 0.5) * step_turn;
      const Eigen::Vector2d forward(std::cos(heading), std::sin(heading));
      const OrientedBox ego{
          start + delta * (static_cast<double>(j) / steps) +
              center_offset * forward,
          forward, {-forward.y(), forward.x()},
          half_length + padding, half_width + padding};
      double entry = std::numeric_limits<double>::infinity();
      base::ObjectPtr blocker;
      for (const auto& [box, object] : boxes) {
        const double hit = BoxEntryFraction(ego, delta / steps, box);
        if (hit < entry) {
          entry = hit;
          blocker = object;
        }
      }
      if (blocker) {
        const double contact = progress + length * (j + entry) / steps;
        return {std::max(0.0, contact - path_buffer), blocker};
      }
    }
    progress += length;
  }
  return {};
}

bool E2EPlanningConverter::SampleLaneManeuver(
    const LaneManeuver& maneuver, const Eigen::Affine3d& lidar2world,
    double start_s, double start_l, double heading_error,
    std::vector<double>* xs, std::vector<double>* ys,
    std::vector<double>* headings, double correction_length) const {
  const auto& source = maneuver.corridor->source;
  const auto& target = maneuver.corridor->target;
  const double front = config_.vehicle_front_edge_m;
  const double rear = config_.vehicle_back_edge_m;
  const double margin = config_.lane_boundary_margin_m;
  const double half_width = config_.obstacle_corridor_half_width_m;
  // Tracking corrections can leave a nonzero heading at the last sample.
  // A front corner then projects farther down the lane than the bumper center.
  constexpr double kStationRoundoffM = 1e-4;
  const double front_corner_reach = std::hypot(front, half_width);
  const double end_station = maneuver.EndStation();
  const double stop_s = std::min(
      hdmap::RouteSegments::Length(source) - front_corner_reach -
          kStationRoundoffM,
      std::max(end_station, start_s + 9.0));
  if (stop_s < end_station || stop_s <= start_s ||
      !ManeuverRangeIsClear(source, start_s - rear,
                            stop_s + front_corner_reach)) {
    ADEBUG << "Lane maneuver station range: " << start_s << " to " << stop_s
           << ", transition ends at " << end_station;
    return false;
  }
  const auto [reference_l, reference_slope] = ManeuverOffset(maneuver, start_s);
  const double error_l = start_l - reference_l;
  const double error_slope = std::tan(heading_error) - reference_slope;
  if (std::abs(heading_error) > 0.45 || std::abs(error_l) > 0.5 ||
      std::abs(error_slope) > 0.26) {
    ADEBUG << "Lane maneuver tracking error at s=" << start_s
           << ", lateral_m=" << error_l << ", slope=" << error_slope
           << ", heading_rad=" << heading_error;
    return false;
  }

  const bool left = maneuver.corridor->left;
  const auto world2ego = lidar2world.inverse();
  const double ego_yaw = std::atan2(lidar2world.linear()(1, 0),
                                    lidar2world.linear()(0, 0));
  double neighbor_min_s = std::numeric_limits<double>::infinity();
  double neighbor_max_s = -std::numeric_limits<double>::infinity();
  const auto inside_corridor = [&](const Eigen::Vector2d& point) {
    const common::math::Vec2d world_point(point.x(), point.y());
    double route_s = 0.0;
    hdmap::LaneWaypoint from;
    if (!ProjectOnPassage(source, world_point, &from, &route_s)) {
      return false;
    }
    const double route_l = from.l;
    double lane_left = 0.0;
    double lane_right = 0.0;
    from.lane->GetWidth(from.s, &lane_left, &lane_right);
    if (route_l < -lane_right + margin || route_l > lane_left - margin) {
      hdmap::LaneWaypoint to;
      double neighbor_s = 0.0;
      if ((left ? route_l < 0.0 : route_l > 0.0) ||
          !ProjectOnPassage(target, world_point, &to, &neighbor_s) ||
          neighbor_s < 0.0 ||
          std::abs(NormalizeAngle(from.lane->Heading(from.s) -
                                  to.lane->Heading(to.s))) > 0.18 ||
          !CanCrossLaneBoundary(from, to, left, maneuver.corridor.get())) {
        ADEBUG << "Lane maneuver boundary at (" << point.x() << ", " << point.y()
               << "), from=" << from.DebugString() << " to=" << to.DebugString();
        return false;
      }
      const double neighbor_l = to.l;
      double neighbor_left = 0.0;
      double neighbor_right = 0.0;
      to.lane->GetWidth(to.s, &neighbor_left, &neighbor_right);
      // The inner edges of the lanes must touch before using their union.
      if ((left ? route_l - neighbor_l - lane_left - neighbor_right
                : neighbor_l - route_l - lane_right - neighbor_left) > 0.18 ||
          (left ? neighbor_l > neighbor_left - margin
                : neighbor_l < -neighbor_right + margin)) {
        ADEBUG << "Lane maneuver clearance at (" << point.x() << ", " << point.y()
               << "), source_l=" << route_l << " target_l=" << neighbor_l
               << " target_widths=" << neighbor_left << "," << neighbor_right;
        return false;
      }
      neighbor_min_s = std::min(neighbor_min_s, neighbor_s);
      neighbor_max_s = std::max(neighbor_max_s, neighbor_s);
    }
    return true;
  };

  const int count = std::max(
      config_.num_output_points,
      static_cast<int>(std::ceil((stop_s - start_s) / 0.25)) + 1);
  xs->resize(count);
  ys->resize(count);
  headings->resize(count);
  for (int i = 0; i < count; ++i) {
    const double station = start_s + (stop_s - start_s) * i / (count - 1);
    const auto [offset, slope] = ManeuverOffset(maneuver, station);
    const auto [correction, correction_slope] = LateralTransition(
        error_l, error_slope, 0.0, correction_length, station - start_s);
    const auto from = PassageWaypoint(source, station);
    if (!from.lane) {
      return false;
    }
    const auto center = from.lane->GetSmoothPoint(from.s);
    const double road_heading = from.lane->Heading(from.s);
    const Eigen::Vector2d route_normal(-std::sin(road_heading),
                                       std::cos(road_heading));
    const Eigen::Vector2d position =
        Eigen::Vector2d(center.x(), center.y()) +
        (offset + correction) * route_normal;
    if (maneuver.IsRouteLaneChange() && station >= maneuver.shift_end_s) {
      double target_s = 0.0;
      hdmap::LaneWaypoint to;
      if (!ProjectOnPassage(target, {position.x(), position.y()}, &to,
                            &target_s) ||
          target_s < 0.0) {
        return false;
      }
    }
    const double yaw = road_heading + std::atan(slope + correction_slope);
    const Eigen::Vector2d forward(std::cos(yaw), std::sin(yaw));
    const Eigen::Vector2d normal(-forward.y(), forward.x());
    for (const double edge : {-rear, front}) {
      for (const double side : {-half_width, half_width}) {
        if (!inside_corridor(position + edge * forward + side * normal)) {
          ADEBUG << "Bypass foot outside corridor at " << station;
          return false;
        }
      }
    }
    const Eigen::Vector3d local = world2ego * Eigen::Vector3d(
        position.x(), position.y(), lidar2world.translation().z());
    (*xs)[i] = local.x();
    (*ys)[i] = local.y();
    (*headings)[i] = NormalizeAngle(yaw - ego_yaw);
    if (i > 0) {
      const double step = std::hypot((*xs)[i] - (*xs)[i - 1],
                                     (*ys)[i] - (*ys)[i - 1]);
      if (i == 1 && (*xs)[i] < 0.0) {
        return false;
      }
      if (step < 1e-6 ||
          std::abs(NormalizeAngle((*headings)[i] - (*headings)[i - 1])) >
              config_.max_kappa * step) {
        ADEBUG << "Bypass curvature exceeds limit at " << station;
        return false;
      }
    }
  }
  if (std::isfinite(neighbor_min_s) &&
      !ManeuverRangeIsClear(target, neighbor_min_s, neighbor_max_s)) {
    return false;
  }
  // Lane projection reconstructs the measured pose to numerical precision.
  (*xs)[0] = 0.0;
  (*ys)[0] = 0.0;
  (*headings)[0] = 0.0;
  return true;
}

bool E2EPlanningConverter::SampleRouteCenterline(
    const hdmap::RouteSegments& passage,
    const Eigen::Affine3d& lidar2world, double start_s, double start_l,
    double heading_error, std::vector<double>* xs, std::vector<double>* ys,
    std::vector<double>* headings) const {
  if (passage.empty() || xs == nullptr || ys == nullptr ||
      headings == nullptr || start_s < -0.2 || !std::isfinite(start_s) ||
      !std::isfinite(start_l) || !std::isfinite(heading_error)) {
    return false;
  }

  constexpr double kStationRoundoffM = 1e-4;
  const double front = config_.vehicle_front_edge_m;
  const double rear = config_.vehicle_back_edge_m;
  const double half_width = config_.obstacle_corridor_half_width_m;
  const double margin = config_.lane_boundary_margin_m;
  const double front_corner_reach = std::hypot(front, half_width);
  const double begin_s = std::max(0.0, start_s);
  const double end_s = std::min(
      hdmap::RouteSegments::Length(passage) - front_corner_reach -
          kStationRoundoffM,
      begin_s + 9.0);
  if (end_s <= begin_s + 0.5) {
    return false;
  }

  const auto world2ego = lidar2world.inverse();
  const double ego_yaw = std::atan2(lidar2world.linear()(1, 0),
                                    lidar2world.linear()(0, 0));
  const double correction_length = std::max(4.0, end_s - begin_s);
  const int count = std::max(
      config_.num_output_points,
      static_cast<int>(std::ceil((end_s - begin_s) / 0.25)) + 1);
  xs->resize(count);
  ys->resize(count);
  headings->resize(count);

  const auto inside_source_lane = [&](const Eigen::Vector2d& point) {
    hdmap::LaneWaypoint waypoint;
    double station = 0.0;
    if (!ProjectOnPassage(passage, {point.x(), point.y()}, &waypoint,
                          &station) ||
        waypoint.lane == nullptr || station < -0.05 ||
        station > hdmap::RouteSegments::Length(passage) + 0.05) {
      return false;
    }
    double left_width = 0.0;
    double right_width = 0.0;
    waypoint.lane->GetWidth(waypoint.s, &left_width, &right_width);
    return waypoint.l >= -right_width + margin &&
           waypoint.l <= left_width - margin;
  };

  for (int i = 0; i < count; ++i) {
    const double station =
        begin_s + (end_s - begin_s) * i / (count - 1);
    const auto waypoint = PassageWaypoint(passage, station);
    if (!waypoint.lane) {
      return false;
    }
    const auto center = waypoint.lane->GetSmoothPoint(waypoint.s);
    const double road_heading = waypoint.lane->Heading(waypoint.s);
    const Eigen::Vector2d route_normal(-std::sin(road_heading),
                                       std::cos(road_heading));
    const auto [correction, correction_slope] = LateralTransition(
        start_l, std::tan(heading_error), 0.0, correction_length,
        station - begin_s);
    const Eigen::Vector2d position =
        Eigen::Vector2d(center.x(), center.y()) + correction * route_normal;
    const double yaw = NormalizeAngle(
        road_heading + std::atan(correction_slope));
    const Eigen::Vector2d forward(std::cos(yaw), std::sin(yaw));
    const Eigen::Vector2d normal(-forward.y(), forward.x());
    for (const double edge : {-rear, front}) {
      for (const double side : {-half_width, half_width}) {
        if (!inside_source_lane(position + edge * forward + side * normal)) {
          return false;
        }
      }
    }

    const Eigen::Vector3d local = world2ego * Eigen::Vector3d(
        position.x(), position.y(), lidar2world.translation().z());
    (*xs)[i] = local.x();
    (*ys)[i] = local.y();
    (*headings)[i] = NormalizeAngle(yaw - ego_yaw);
    if (i > 0) {
      const double step = std::hypot((*xs)[i] - (*xs)[i - 1],
                                     (*ys)[i] - (*ys)[i - 1]);
      if (step < 1e-6 ||
          std::abs(NormalizeAngle((*headings)[i] - (*headings)[i - 1])) >
              config_.max_kappa * step) {
        return false;
      }
    }
  }
  (*xs)[0] = 0.0;
  (*ys)[0] = 0.0;
  (*headings)[0] = 0.0;
  return true;
}

bool E2EPlanningConverter::SelectRouteLaneChange(
    const Eigen::Affine3d& lidar2world, double ego_speed,
    const std::vector<base::ObjectPtr>& objects, LaneManeuverContext* context,
    std::vector<double>* xs, std::vector<double>* ys,
    std::vector<double>* headings, PlanningObstacleStop* stop,
    bool* ready_to_finish) const {
  const auto& change = context->lane_change;
  const auto& route = change->source;
  const auto& target = change->target;
  auto& active = *context->maneuver;
  context->path_override = false;
  const bool continuing =
      active.IsRouteLaneChange() &&
      SameRouteLaneChange(active.corridor.get(), change.get());
  if (!continuing) {
    active = {};
  }
  const auto& origin = lidar2world.translation();
  const common::math::Vec2d ego(origin.x(), origin.y());
  hdmap::LaneWaypoint from;
  double ego_s = 0.0;
  if (!ProjectOnPassage(route, ego, &from, &ego_s) || ego_s < -0.2) {
    return false;
  }
  const double ego_l = from.l;
  const double yaw = std::atan2(lidar2world.linear()(1, 0),
                                lidar2world.linear()(0, 0));
  const double heading_error = NormalizeAngle(yaw - from.lane->Heading(from.s));
  hdmap::LaneWaypoint adjacent;
  double adjacent_s = 0.0;
  const bool on_target_passage =
      ProjectOnPassage(target, ego, &adjacent, &adjacent_s) && adjacent_s >= 0.0;
  if (ready_to_finish && continuing && ego_s >= active.shift_end_s - 0.25) {
    if (on_target_passage && std::abs(adjacent.l) < 0.35 &&
        std::abs(NormalizeAngle(yaw - adjacent.lane->Heading(adjacent.s))) < 0.18) {
      *ready_to_finish = true;
      return true;
    }
  }

  const auto make_candidate = [&](double shift_end_s, LaneManeuver* candidate) {
    const auto end = PassageWaypoint(route, shift_end_s);
    if (!end.lane) {
      return false;
    }
    const auto at_end = end.lane->GetSmoothPoint(end.s);
    hdmap::LaneWaypoint to;
    double target_s = 0.0;
    if (!ProjectOnPassage(target, {at_end.x(), at_end.y()}, &to, &target_s) ||
        target_s < 0.0 || !CanCrossLaneBoundary(end, to, change->left, change.get())) {
      return false;
    }
    const auto target_center = to.lane->GetSmoothPoint(to.s);
    hdmap::LaneWaypoint center;
    double center_s = 0.0;
    if (!ProjectOnPassage(route, {target_center.x(), target_center.y()},
                          &center, &center_s) ||
        (change->left ? center.l : -center.l) < 1.0) {
      return false;
    }
    candidate->start_s = ego_s;
    candidate->start_l = ego_l;
    candidate->start_slope = std::tan(heading_error);
    candidate->shift_end_s = shift_end_s;
    candidate->passing_l = center.l;
    candidate->corridor = change;
    return true;
  };

  LaneManeuver candidate = active;
  const auto sample = [&] {
    return SampleLaneManeuver(candidate, lidar2world, ego_s, ego_l,
                              heading_error, xs, ys, headings, 8.0);
  };
  bool replanned = false;
  if (!continuing) {
    constexpr double kTransitionLengthM = 20.0;
    if (ego_speed > 3.2 || std::abs(ego_l) > 1.0 ||
        std::abs(heading_error) > 0.20 ||
        !make_candidate(ego_s + kTransitionLengthM, &candidate) || !sample()) {
      return false;
    }
  } else if (!sample()) {
    // Tracking lag can outgrow the correction to the previous curve. Start
    // the remaining transition at the measured pose and check it in full.
    for (const double recovery_length : {8.0, 12.0, 16.0}) {
      const double end_s =
          std::max(active.shift_end_s, ego_s + recovery_length);
      if (make_candidate(end_s, &candidate) && sample()) {
        replanned = true;
        break;
      }
    }
    if (!replanned) {
      AWARN_EVERY(20) << "E2E route lane change cannot continue, source_s="
                      << ego_s << " lateral_m=" << ego_l
                      << " heading_rad=" << heading_error;
      return false;
    }
  }
  const auto& occupancy = context->occupancy ? *context->occupancy : objects;
  *stop = FindObstacleStop(*xs, *ys, *headings, lidar2world, occupancy, true);
  if (!continuing) {
    if (stop->obstacle) {
      std::vector<double> source_x;
      std::vector<double> source_y;
      std::vector<double> source_headings;
      PlanningObstacleStop source_stop;
      if (SampleRouteCenterline(route, lidar2world, ego_s, ego_l,
                                heading_error, &source_x, &source_y,
                                &source_headings)) {
        source_stop = FindObstacleStop(source_x, source_y, source_headings,
                                       lidar2world, occupancy);
        *xs = std::move(source_x);
        *ys = std::move(source_y);
        *headings = std::move(source_headings);
        *stop = std::move(source_stop);
        context->path_override = true;
        AINFO_EVERY(20)
            << "E2E route lane change waiting on source lane, target="
            << target.front().lane->id().id();
        return true;
      }
      AINFO_EVERY(20) << "E2E route lane change waiting for clearance, lane="
                      << target.front().lane->id().id()
                      << " track=" << stop->obstacle->track_id;
      return false;
    }
    AINFO << "E2E route lane change started, from=" << from.lane->id().id()
          << " to=" << target.front().lane->id().id();
  } else if (replanned) {
    AINFO << "E2E route lane change replanned, target="
          << target.front().lane->id().id() << " source_s=" << ego_s
          << " transition_end_s=" << candidate.shift_end_s;
  }
  if (!continuing || replanned) {
    active = std::move(candidate);
  }
  active.route = {from.lane, 0.0, from.lane->total_length()};
  active.neighbor = adjacent.lane ? adjacent.lane : target.front().lane;
  context->selected = true;
  return true;
}

bool E2EPlanningConverter::ReplanBypassReturn(
    const Eigen::Affine3d& ego_pose, double ego_s, double ego_l,
    double heading_error, const base::Object& conflict,
    const std::vector<base::ObjectPtr>& occupancy, LaneManeuver* active,
    std::vector<double>* xs, std::vector<double>* ys,
    std::vector<double>* headings) const {
  if (!active->neighbor || conflict.type != base::ObjectType::VEHICLE) {
    return false;
  }
  const auto& corridor = *active->corridor;
  hdmap::LaneWaypoint original;
  double blocker_s = 0.0;
  const auto& blocker = *active->obstacle;
  if (!ProjectOnPassage(corridor.source, {blocker.center.x(), blocker.center.y()},
                        &original, &blocker_s) ||
      ego_s <= blocker_s + 0.5 * blocker.size.head<2>().norm() +
                   config_.vehicle_back_edge_m) {
    return false;
  }
  hdmap::LaneWaypoint curb;
  double curb_s = 0.0;
  if (!ProjectOnPassage(corridor.source, {conflict.center.x(), conflict.center.y()},
                        &curb, &curb_s) || curb_s <= ego_s) {
    return false;
  }
  double left = 0.0;
  double right = 0.0;
  curb.lane->GetWidth(curb.s, &left, &right);
  const double side = corridor.left ? 1.0 : -1.0;
  if (side * curb.l >= -(corridor.left ? right : left)) {
    return false;
  }
  // The original blocker is behind us. A vehicle at the opposite curb can
  // obstruct the turning nose while leaving room to align inside our lane.
  const double inset = std::clamp((corridor.left ? left : right) -
      config_.obstacle_corridor_half_width_m - config_.lane_boundary_margin_m,
      0.0, 0.5);
  const double past_curb = curb_s + 0.5 * conflict.size.head<2>().norm() +
                           config_.vehicle_back_edge_m + 1.0;
  const auto at_ego = PassageWaypoint(corridor.source, ego_s);
  const auto borrowed = corridor.left ? hdmap::LeftNeighborWaypoint(at_ego)
                                      : hdmap::RightNeighborWaypoint(at_ego);
  double borrowed_l = ego_l;
  if (borrowed.lane) {
    const auto center = borrowed.lane->GetSmoothPoint(borrowed.s);
    hdmap::LaneWaypoint projected;
    double station = 0.0;
    if (ProjectOnPassage(corridor.source, {center.x(), center.y()},
                         &projected, &station)) {
      borrowed_l = projected.l;
    }
  }
  for (double offset : {side * inset, 0.0, borrowed_l}) {
    for (double length : {8.0, 12.0, 16.0}) {
      LaneManeuver candidate = *active;
      candidate.start_s = ego_s;
      candidate.start_l = ego_l;
      candidate.start_slope = std::tan(heading_error);
      candidate.shift_end_s = ego_s + length;
      candidate.passing_l = offset;
      candidate.return_start_s = std::max(candidate.shift_end_s, past_curb);
      candidate.return_end_s = candidate.return_start_s + 8.0;
      std::vector<double> x, y, yaw;
      if (SampleLaneManeuver(candidate, ego_pose, ego_s, ego_l, heading_error,
                             &x, &y, &yaw) &&
          !FindObstacleStop(x, y, yaw, ego_pose, occupancy, true).obstacle) {
        *active = std::move(candidate);
        *xs = std::move(x);
        *ys = std::move(y);
        *headings = std::move(yaw);
        AINFO << "E2E obstacle bypass return replanned at s=" << ego_s
              << " for curb vehicle " << conflict.track_id;
        return true;
      }
    }
  }
  return false;
}

bool E2EPlanningConverter::SelectObstacleBypass(
    const Eigen::Affine3d& lidar2world, double timestamp, double ego_speed,
    const std::vector<base::ObjectPtr>& objects,
    const PlanningObstacleStop& normal_stop, LaneManeuverContext* bypass,
    std::vector<double>* xs, std::vector<double>* ys,
    std::vector<double>* headings, PlanningObstacleStop* stop) const {
  auto& active = *bypass->maneuver;
  const auto& route = bypass->route;
  if (!route.lane) {
    return !active.obstacle;
  }
  hdmap::RouteSegments single_segment;
  if (!bypass->bypass_passage) {
    single_segment.push_back(route);
  }
  const auto held_corridor = active.corridor;
  const auto& source = active.obstacle && held_corridor
                           ? held_corridor->source
                           : (bypass->bypass_passage ? *bypass->bypass_passage
                                                     : single_segment);
  const auto& origin = lidar2world.translation();
  double ego_s = 0.0;
  hdmap::LaneWaypoint from;
  if (!ProjectOnPassage(source, {origin.x(), origin.y()}, &from, &ego_s) ||
      ego_s < -0.2) {
    return !active.obstacle;
  }
  const double ego_l = from.l;
  const auto& lane = *from.lane;
  const double yaw = std::atan2(lidar2world.linear()(1, 0),
                                lidar2world.linear()(0, 0));
  const double heading_error = NormalizeAngle(yaw - lane.Heading(from.s));
  const auto& occupancy = bypass->occupancy ? *bypass->occupancy : objects;
  if (active.obstacle) {
    if (std::none_of(source.begin(), source.end(), [&](const auto& seg) {
          return seg.lane == route.lane && seg.start_s == route.start_s &&
                 seg.end_s == route.end_s;
        }) ||
        ego_s + 0.5 < active.start_s) {
      active = {};
      return false;
    }
    if (ego_s >= active.return_end_s - 0.2 && std::abs(ego_l) < 0.25 &&
        std::abs(heading_error) < 0.12) {
      AINFO << "E2E obstacle bypass finished, lane=" << lane.id().id();
      active = {};
      return true;
    } else {
      const bool valid = SampleLaneManeuver(
          active, lidar2world, ego_s, ego_l, heading_error, xs, ys, headings);
      // On the return leg, a longer correction can keep the nose inside the
      // corridor when the nominal correction would cut across the far edge.
      if (!valid &&
          (ego_s < active.return_start_s ||
           !SampleLaneManeuver(active, lidar2world, ego_s, ego_l,
                                 heading_error, xs, ys, headings, 8.0))) {
        return false;
      }
      auto checked_objects = occupancy;
      checked_objects.push_back(active.obstacle);
      *stop = FindObstacleStop(*xs, *ys, *headings, lidar2world,
                                checked_objects, true);
      if (stop->obstacle &&
          ReplanBypassReturn(lidar2world, ego_s, ego_l, heading_error,
                             *stop->obstacle, checked_objects, &active, xs, ys, headings)) {
        *stop = {};
      }
      if (stop->obstacle && ego_speed < 0.1) {
        const auto& object = *stop->obstacle;
        ADEBUG << "Bypass yielding, track=" << object.track_id
               << " center=" << object.center.transpose()
               << " box_heading=" << object.theta
               << " velocity=" << object.velocity.transpose()
               << " motion=" << static_cast<int>(object.motion_state)
               << " age_s=" << timestamp - object.latest_tracked_time
               << " distance_m=" << stop->distance_m << " ego_s=" << ego_s
               << " return_end_s=" << active.return_end_s;
      }
      active.route = route;
      hdmap::LaneWaypoint adjacent;
      double adjacent_s = 0.0;
      if (ProjectOnPassage(active.corridor->target, {origin.x(), origin.y()},
                           &adjacent, &adjacent_s)) {
        active.neighbor = adjacent.lane;
      }
      bypass->selected = true;
      return true;
    }
  }

  if (ego_speed > 3.2 || std::abs(ego_l) > 0.6 ||
      std::abs(heading_error) > 0.18) {
    return true;
  }
  // Look beyond the model's short output horizon so there is enough room to
  // change lateral position before reaching the stopping buffer.
  double obstacle_l = 0.0;
  double obstacle_half_width = 0.0;
  double leading_edge = std::numeric_limits<double>::infinity();
  double trailing_edge = 0.0;
  base::ObjectPtr blocker;
  for (const auto& object : objects) {
    if (!object || !(object->confidence >= config_.obstacle_stop_min_confidence) ||
        !object->center.allFinite() || !object->size.allFinite() ||
        !std::isfinite(object->theta)) {
      continue;
    }
    double s = 0.0;
    hdmap::LaneWaypoint at_object;
    if (!ProjectOnPassage(source, {object->center.x(), object->center.y()},
                          &at_object, &s) ||
        s <= ego_s || s > ego_s + kBypassLookaheadM) {
      continue;
    }
    const double l = at_object.l;
    const double angle = object->theta - at_object.lane->Heading(at_object.s);
    const double half_length = 0.5 * std::max(0.5f, object->size.x());
    const double half_width = 0.5 * std::max(0.5f, object->size.y());
    const double radius_s =
        half_length * std::abs(std::cos(angle)) +
        half_width * std::abs(std::sin(angle));
    const double radius_l =
        half_width * std::abs(std::cos(angle)) +
        half_length * std::abs(std::sin(angle));
    if (std::abs(l) <= config_.obstacle_corridor_half_width_m + radius_l &&
        s - radius_s < leading_edge) {
      blocker = object;
      leading_edge = s - radius_s;
      trailing_edge = s + radius_s;
      obstacle_l = l;
      obstacle_half_width = radius_l;
    }
  }
  if (!blocker || blocker->motion_state != base::MotionState::STATIONARY ||
      blocker->latest_tracked_time < timestamp - 1e-6 ||
      (normal_stop.obstacle && normal_stop.obstacle != blocker) ||
      (blocker->type != base::ObjectType::VEHICLE &&
       blocker->sub_type != base::ObjectSubType::TRAFFICCONE &&
       blocker->sub_type != base::ObjectSubType::UNKNOWN_UNMOVABLE)) {
    if (blocker) {
      ADEBUG << "Bypass candidate " << blocker->track_id << " rejected, state="
             << static_cast<int>(blocker->motion_state)
             << ", type=" << static_cast<int>(blocker->type)
             << ", age=" << timestamp - blocker->latest_tracked_time;
    }
    return true;
  }

  const double side_clearance = obstacle_half_width +
      config_.obstacle_corridor_half_width_m + 0.25;
  const double shift_end_s = leading_edge - config_.vehicle_front_edge_m -
      config_.obstacle_stop_buffer_m - 0.4;
  if (shift_end_s - ego_s < 3.0) {
    return true;
  }
  const auto edge = PassageWaypoint(source, shift_end_s);
  if (!edge.lane) {
    return true;
  }
  const double return_start_s =
      trailing_edge + config_.vehicle_back_edge_m + 1.0;
  const double curvature_budget = std::max(0.03, config_.max_kappa * 0.85);
  std::array<double, 2> passing_offsets{
      obstacle_l + side_clearance, obstacle_l - side_clearance};
  if (std::abs(passing_offsets[1]) < std::abs(passing_offsets[0])) {
    std::swap(passing_offsets[0], passing_offsets[1]);
  }
  for (double offset : passing_offsets) {
    double left_width = 0.0;
    double right_width = 0.0;
    edge.lane->GetWidth(edge.s, &left_width, &right_width);
    const bool left = offset > 0.0;
    const double lane_width = left ? left_width : right_width;
    hdmap::LaneInfoConstPtr neighbor;
    auto corridor = std::make_shared<RouteLaneChange>();
    corridor->source = source;
    corridor->left = left;
    if (std::abs(offset) + config_.obstacle_corridor_half_width_m +
            config_.lane_boundary_margin_m > lane_width) {
      const auto next = left ? hdmap::LeftNeighborWaypoint(edge)
                             : hdmap::RightNeighborWaypoint(edge);
      if (!next.lane || !CanCrossLaneBoundary(edge, next, left)) {
        ADEBUG << "Bypass lane crossing unavailable at " << shift_end_s;
        continue;
      }
      const auto neighbor_center = next.lane->GetSmoothPoint(next.s);
      double center_s = 0.0;
      hdmap::LaneWaypoint center;
      if (!ProjectOnPassage(source, {neighbor_center.x(), neighbor_center.y()},
                            &center, &center_s) ||
          (left ? center.l <= lane_width : center.l >= -lane_width)) {
        continue;
      }
      // Aim near the adjacent centerline while leaving room for the front
      // corner to swing toward the outer boundary during the shift.
      constexpr double kAdjacentCenterInsetM = 0.45;
      offset = left ? std::max(offset, center.l - kAdjacentCenterInsetM)
                    : std::min(offset, center.l + kAdjacentCenterInsetM);
      neighbor = next.lane;
      for (const auto& seg : source) {
        const hdmap::LaneWaypoint middle{seg.lane, (seg.start_s + seg.end_s) * 0.5};
        const auto adjacent = left ? hdmap::LeftNeighborWaypoint(middle)
                                   : hdmap::RightNeighborWaypoint(middle);
        if (adjacent.lane && !corridor->target.empty() &&
            adjacent.lane == corridor->target.back().lane) {
          continue;
        }
        if (!adjacent.lane ||
            !AppendConnectedLane({adjacent.lane, 0.0, adjacent.lane->total_length()},
                                 &corridor->target)) {
          break;
        }
      }
    }
    const double shift_length =
        std::max(3.0, std::sqrt(6.0 * std::abs(offset - ego_l) /
                               curvature_budget));
    if (shift_end_s - ego_s < shift_length) {
      ADEBUG << "Bypass transition too short: " << shift_end_s - ego_s
             << " m, need " << shift_length << " m";
      continue;
    }
    // The front corners lead the rear axle through the lateral transition.
    // Give them room at the return so the nose stays inside the route lane.
    const double return_length =
        std::max(4.0, std::sqrt(6.0 * std::abs(offset) / curvature_budget)) +
        1.5 * config_.vehicle_front_edge_m;
    LaneManeuver candidate{
        route, neighbor, blocker, ego_s, ego_l, std::tan(heading_error),
        shift_end_s, offset, return_start_s, return_start_s + return_length,
        std::move(corridor)};
    std::vector<double> candidate_x, candidate_y, candidate_headings;
    if (!SampleLaneManeuver(candidate, lidar2world, ego_s, ego_l,
                              heading_error, &candidate_x, &candidate_y,
                              &candidate_headings)) {
      continue;
    }
    const auto conflict = FindObstacleStop(
        candidate_x, candidate_y, candidate_headings, lidar2world, occupancy, true);
    if (conflict.obstacle) {
      ADEBUG << "Bypass path blocked by " << conflict.obstacle->track_id
             << " at " << conflict.distance_m << " m";
      continue;
    }
    AINFO << "E2E obstacle bypass started, lane=" << lane.id().id()
          << " track=" << blocker->track_id << " offset_m=" << offset;
    active = std::move(candidate);
    *xs = std::move(candidate_x);
    *ys = std::move(candidate_y);
    *headings = std::move(candidate_headings);
    *stop = {};
    bypass->selected = true;
    break;
  }
  return true;
}

bool E2EPlanningConverter::BuildTrajectory(
    const std::vector<double>& xs, const std::vector<double>& ys,
    const std::vector<double>& headings, const Eigen::Affine3d& lidar2world,
    double ego_speed, double speed_limit, bool stop_at_end,
    bool seed_launch_speed, const DestinationStopConstraint* destination_stop,
    apollo::planning::ADCTrajectory* adc_traj) const {
  adc_traj->clear_trajectory_point();
  Eigen::Matrix3d rot = lidar2world.rotation();
  const double lidar_yaw = std::atan2(rot(1, 0), rot(0, 0));

  double cumulative_s = 0.0;
  Eigen::Vector3d previous_world_pt = Eigen::Vector3d::Zero();
  double previous_heading = lidar_yaw;

  for (size_t i = 0; i < xs.size(); ++i) {
    Eigen::Vector3d ego_pt(xs[i], ys[i], 0.0);
    Eigen::Vector3d world_pt = lidar2world * ego_pt;
    double world_theta = NormalizeAngle(lidar_yaw + headings[i]);
    if (i > 0) {
      const Eigen::Vector3d segment = world_pt - previous_world_pt;
      const double length = segment.head<2>().norm();
      const double remaining = destination_stop == nullptr
                                   ? length
                                   : destination_stop->distance_m - cumulative_s;
      if (config_.speed_cfg.enable && destination_stop != nullptr &&
          length >= remaining) {
        // Keep the time grid and pin the spatial tail to the route endpoint.
        // The backward speed pass propagates zero through the repeated points.
        const double fraction =
            length > 0.0 ? Clamp(remaining / length, 0.0, 1.0) : 0.0;
        world_pt = previous_world_pt + fraction * segment;
        world_theta = NormalizeAngle(
            previous_heading +
            fraction * NormalizeAngle(world_theta - previous_heading));
        cumulative_s = destination_stop->distance_m;
        stop_at_end = true;
      } else {
        cumulative_s += length;
      }
    }

    auto *tp = adc_traj->add_trajectory_point();
    auto *pp = tp->mutable_path_point();
    pp->set_x(world_pt.x());
    pp->set_y(world_pt.y());
    pp->set_z(world_pt.z());
    pp->set_theta(world_theta);

    pp->set_s(cumulative_s);
    previous_world_pt = world_pt;
    previous_heading = world_theta;
  }
  SetWindowedKappa(adc_traj);

  std::vector<apollo::common::TrajectoryPoint> points(
      adc_traj->trajectory_point().begin(), adc_traj->trajectory_point().end());
  if (!points.empty()) {
    points.front().set_v(std::max(ego_speed, 0.0));
  }
  PlanSpeed(std::max(ego_speed, 0.0), &points, stop_at_end, seed_launch_speed,
            speed_limit, destination_stop);
  adc_traj->clear_trajectory_point();
  for (auto& point : points) {
    *adc_traj->add_trajectory_point() = std::move(point);
  }
  return !points.empty();
}

void E2EPlanningConverter::Convert(
    const std::vector<std::pair<double, double>> &ego_deltas,
    double ego_heading,
    double ego_speed,
    const Eigen::Affine3d &lidar2world,
    double timestamp,
    uint32_t seq_num,
    apollo::planning::ADCTrajectory *adc_traj,
    TurnType turn_type, bool waypoints_are_absolute,
    const std::vector<base::ObjectPtr> *objects,
    const std::unordered_set<std::string> *route_lanes,
    const DestinationStopConstraint *destination_stop,
    double route_departure_distance_m,
    const std::vector<apollo::common::PathPoint>* route_curve,
    PlanningObstacleStop* obstacle_stop,
    LaneManeuverContext* bypass) const {
  if (obstacle_stop != nullptr) {
    *obstacle_stop = {};
  }
  if (bypass != nullptr) {
    bypass->selected = false;
    bypass->path_override = false;
  }
  if (!adc_traj) return;
  adc_traj->Clear();
  if (!std::isfinite(ego_speed) || !lidar2world.matrix().allFinite() ||
      config_.num_output_points < 2) {
    AWARN << "E2E converter early return: ego_speed=" << ego_speed
          << " lidar2world_finite=" << lidar2world.matrix().allFinite()
          << " num_output_points=" << config_.num_output_points;
    return;
  }
  for (const auto& point : ego_deltas) {
    if (!std::isfinite(point.first) || !std::isfinite(point.second)) return;
  }

  // Anchor the planner's full path at the current ego pose.
  const size_t num_model_points = ego_deltas.size();
  std::vector<double> abs_x(num_model_points + 1, 0.0);
  std::vector<double> abs_y(num_model_points + 1, 0.0);

  if (num_model_points > 0) {
    for (size_t i = 0; i < num_model_points; ++i) {
      if (waypoints_are_absolute) {
        abs_x[i + 1] = ego_deltas[i].first;
        abs_y[i + 1] = ego_deltas[i].second;
      } else {
        abs_x[i + 1] = abs_x[i] + ego_deltas[i].first;
        abs_y[i + 1] = abs_y[i] + ego_deltas[i].second;
      }
    }
  } else {
    abs_x.assign(kFallbackSegments + 1, 0.0);
    abs_y.assign(kFallbackSegments + 1, 0.0);
    const double step = std::max(ego_speed * 0.5, 0.5);
    for (int i = 1; i <= kFallbackSegments; ++i) {
      abs_x[i] = step * i;
      abs_y[i] = 0.0;
    }
  }
  // FlowAD can emit a nearly pinned trajectory while the vehicle is fully
  // stationary. That is valid model output for a stopped scene, but it
  // cannot bootstrap a CARLA vehicle from rest because the longitudinal
  // controller never receives a forward speed reference. Keep this fallback
  // opt-in and only use it for a sub-half-metre model path. The generated
  // path continues through the normal map, obstacle, and stop-line checks
  // below, while its step grows with the measured speed so the existing
  // braking feasibility check remains valid after the vehicle is rolling.
  const bool short_model_path =
      num_model_points > 0 && std::hypot(abs_x.back(), abs_y.back()) < 0.3 &&
      std::all_of(abs_x.begin(), abs_x.end(),
                  [](double x) { return x >= -0.1 && x < 0.5; }) &&
      std::all_of(abs_y.begin(), abs_y.end(),
                  [](double y) { return std::abs(y) < 0.3; });
  const bool route_departure =
      short_model_path && turn_type == TurnType::STRAIGHT && ego_speed < 1.0 &&
      config_.speed_cfg.enable && route_departure_distance_m > 0.0 &&
      route_lanes != nullptr && objects != nullptr;
  if (route_departure ||
      (BootstrapForwardEnabled() && num_model_points > 0 &&
       std::hypot(abs_x.back(), abs_y.back()) < 0.5)) {
    abs_x.assign(kFallbackSegments + 1, 0.0);
    abs_y.assign(kFallbackSegments + 1, 0.0);
    const double step = route_departure
                            ? route_departure_distance_m / kFallbackSegments
                            : std::max(ego_speed * 0.5, 0.5);
    for (int i = 1; i <= kFallbackSegments; ++i) {
      abs_x[i] = step * i;
    }
    if (route_departure) {
      AINFO_EVERY(10) << "[E2E_ROUTE] low-speed departure, remaining_m="
                      << route_departure_distance_m << " speed_mps=" << ego_speed;
    } else {
      AINFO_EVERY(30) << "E2E converter: bootstrap forward path for a "
                         "near-zero low-speed model trajectory";
    }
  }
  constexpr double kCurveBrakingMaxSpeedMps = 1.5;
  constexpr double kCurveBrakingChordMarginM = 0.02;
  const double max_decel = -config_.speed_cfg.min_acceleration_mps2;
  const double curve_braking_path_m =
      config_.speed_cfg.enable && objects != nullptr && ego_speed > 0.05 &&
              ego_speed <= kCurveBrakingMaxSpeedMps && max_decel > 0.0
          ? ego_speed * ego_speed / (2.0 * max_decel) + kCurveBrakingChordMarginM
          : 0.0;
  bool curve_braking_only = false;
  const bool guided_curve =
      !route_departure && num_model_points > 0 && route_curve != nullptr &&
      route_lanes != nullptr &&
      GuidePathOnCurve(*route_curve, lidar2world, curve_braking_path_m,
                       &abs_x, &abs_y, &curve_braking_only);
  bool stop_at_end = route_departure || curve_braking_only;
  const DestinationStopConstraint* route_destination = destination_stop;
  DestinationStopConstraint departure_stop;
  if (route_departure &&
      (destination_stop == nullptr ||
       route_departure_distance_m < destination_stop->distance_m)) {
    departure_stop.distance_m = route_departure_distance_m;
    departure_stop.max_deceleration_mps2 =
        -config_.speed_cfg.min_acceleration_mps2;
    destination_stop = &departure_stop;
  }
  // Flatten model bias before map rules. Lane pull then runs on a path that
  // already points along the vehicle, so a matched lane can still bend it.
  if (!guided_curve && config_.straight_debias_enable &&
      turn_type == TurnType::STRAIGHT && num_model_points > 0) {
    const double k = 1.0 - Clamp(config_.straight_debias_strength, 0.0, 1.0);
    for (int i = 1; i < static_cast<int>(abs_y.size()); ++i) {
      abs_y[i] *= k;
    }
  }
  if (!guided_curve) {
    stop_at_end = ApplyRoadRules(&abs_x, &abs_y, lidar2world, route_lanes,
                                turn_type) || stop_at_end;
  }
  const bool seed_launch_speed =
      !route_departure && BootstrapForwardEnabled() && ego_speed < 0.1 &&
      abs_x.back() > 0.75;
  // ---- Step 2: cubic B-spline interpolation ------------------------------
  const int num_out = config_.num_output_points;
  std::vector<double> interp_x, interp_y;
  CubicBSplineInterpolate(abs_x, abs_y, num_out, &interp_x, &interp_y);

  // ---- Step 3: light path smoothing --------------------------------------
  // Smooth the interpolated path to reduce model noise.
  // Simple 3-point average: keep endpoints, smooth interior.
  {
    std::vector<double> sx(interp_x), sy(interp_y);
    for (int i = 1; i < num_out - 1; ++i) {
      sx[i] = 0.25 * interp_x[i - 1] + 0.5 * interp_x[i] + 0.25 * interp_x[i + 1];
      sy[i] = 0.25 * interp_y[i - 1] + 0.5 * interp_y[i] + 0.25 * interp_y[i + 1];
    }
    interp_x = sx;
    interp_y = sy;
  }

  // ---- Step 4: compute heading at each interpolated point ----------------
  std::vector<double> theta(num_out, 0.0);
  for (int i = 0; i < num_out; ++i) {
    double dx, dy;
    if (i == 0) {
      dx = interp_x[1] - interp_x[0];
      dy = interp_y[1] - interp_y[0];
    } else if (i == num_out - 1) {
      dx = interp_x[i] - interp_x[i - 1];
      dy = interp_y[i] - interp_y[i - 1];
    } else {
      dx = interp_x[i + 1] - interp_x[i - 1];
      dy = interp_y[i + 1] - interp_y[i - 1];
    }
    if (std::hypot(dx, dy) < 1e-9) {
      theta[i] = (i > 0) ? theta[i - 1] : 0.0;
    } else {
      theta[i] = std::atan2(dy, dx);
    }
  }
  theta[0] = 0.0;

  DestinationStopConstraint obstacle_speed_limit;
  DestinationStopConstraint lane_change_hold_stop;
  PlanningObstacleStop lane_change_wait_obstacle;
  bool lane_change_waiting = false;
  bool bypassing = false;
  bool ready_to_finish = false;
  const auto build_lane_change_hold_path =
      [&](std::vector<double>* xs, std::vector<double>* ys,
          std::vector<double>* headings) {
        if (ego_speed < kLaneChangeHoldStationarySpeedMps) {
          xs->assign(num_out, 0.0);
          ys->assign(num_out, 0.0);
          headings->assign(num_out, 0.0);
          return 0.0;
        }
        const double max_decel =
            std::max(-config_.speed_cfg.min_acceleration_mps2, 0.1);
        const double braking_distance =
            ego_speed * ego_speed / (2.0 * max_decel);
        const double hold_length =
            std::max(kLaneChangeHoldMinPathM,
                     braking_distance + kLaneChangeHoldMarginM);
        const int count = std::max(
            num_out, static_cast<int>(std::ceil(hold_length / 0.25)) + 1);
        xs->resize(count);
        ys->assign(count, 0.0);
        headings->assign(count, 0.0);
        for (int i = 0; i < count; ++i) {
          (*xs)[i] =
              hold_length * static_cast<double>(i) / (count - 1);
        }
        return hold_length;
      };
  const auto apply_obstacle_stop = [&](PlanningObstacleStop stop) {
    if (stop.obstacle &&
        (destination_stop == nullptr ||
         stop.distance_m < destination_stop->distance_m)) {
      constexpr double kObstacleHoldDistanceM = 0.25;
      if ((route_departure && !bypassing) ||
          stop.distance_m <= kObstacleHoldDistanceM) {
        stop.distance_m = 0.0;
      }
      obstacle_speed_limit.distance_m = stop.distance_m;
      obstacle_speed_limit.max_deceleration_mps2 =
          -config_.speed_cfg.min_acceleration_mps2;
      destination_stop = &obstacle_speed_limit;
      if (obstacle_stop != nullptr) {
        *obstacle_stop = std::move(stop);
      }
    }
  };
  if (objects != nullptr && config_.speed_cfg.enable) {
    auto stop = FindObstacleStop(interp_x, interp_y, theta, lidar2world,
                                 *objects);
    PlanningObstacleStop pedestrian_hold;
    constexpr double kPedestrianHoldMaxSpeedMps = 0.2;
    if (ego_speed <= kPedestrianHoldMaxSpeedMps) {
      std::vector<base::ObjectPtr> pedestrians;
      for (const auto& object : *objects) {
        if (object && object->type == base::ObjectType::PEDESTRIAN) {
          pedestrians.push_back(object);
        }
      }
      if (!pedestrians.empty()) {
        // Check beyond the stop buffer while yielding. A short model path
        // and longitudinal box jitter must not cause the car to creep.
        constexpr double kStoppedPedestrianReleaseMarginM = 2.0;
        pedestrian_hold = FindObstacleStop(
            {0.0, kStoppedPedestrianReleaseMarginM}, {0.0, 0.0}, {0.0, 0.0},
            lidar2world, pedestrians);
      }
    }
    if (pedestrian_hold.obstacle) {
      stop = std::move(pedestrian_hold);
      stop.distance_m = 0.0;
    } else if (bypass != nullptr) {
      if (bypass->lane_change) {
        // Keep the nominal path until the full transition is checked.
        std::vector<double> xs, ys, headings;
        PlanningObstacleStop lane_change_stop;
        if (!SelectRouteLaneChange(lidar2world, ego_speed, *objects, bypass,
                                   &xs, &ys, &headings, &lane_change_stop,
                                   &ready_to_finish)) {
          if (lane_change_stop.obstacle) {
            // A blocked target lane is a normal wait state. If the
            // checked source-lane centerline is unavailable, never reuse
            // the model path because its lateral component may already
            // point into the occupied target lane.
            const double hold_length =
                build_lane_change_hold_path(&interp_x, &interp_y, &theta);
            const auto source_stop = FindObstacleStop(
                interp_x, interp_y, theta, lidar2world, *objects);
            if (source_stop.obstacle) {
              stop = source_stop;
            } else {
              lane_change_hold_stop.distance_m = hold_length;
              lane_change_hold_stop.max_deceleration_mps2 =
                  -config_.speed_cfg.min_acceleration_mps2;
              destination_stop = &lane_change_hold_stop;
              stop_at_end = true;
              stop = {};
            }
            lane_change_wait_obstacle = lane_change_stop;
            lane_change_wait_obstacle.distance_m =
                  source_stop.obstacle
                      ? source_stop.distance_m
                      : std::max(0.1, hold_length);
            lane_change_waiting = true;
            AINFO_EVERY(20)
                << "E2E route lane change holding on source heading, "
                << "target_track=" << lane_change_stop.obstacle->track_id
                << " hold_distance_m="
                << lane_change_wait_obstacle.distance_m;
          } else {
            // Invalid route geometry still requires the caller's degraded
            // hold-stop path.
            return;
          }
        } else if (bypass->selected || bypass->path_override) {
          interp_x = std::move(xs);
          interp_y = std::move(ys);
          theta = std::move(headings);
          stop = std::move(lane_change_stop);
        }
      } else if (bypass->maneuver->obstacle ||
                 turn_type == TurnType::STRAIGHT) {
        const auto normal_stop = stop;
        if (!SelectObstacleBypass(lidar2world, timestamp, ego_speed, *objects,
                                   normal_stop, bypass, &interp_x, &interp_y,
                                   &theta, &stop)) {
          return;
        }
      }
      bypassing = bypass->selected;
      if (bypassing) {
        stop_at_end = false;
        destination_stop = route_destination;
      }
    }
    apply_obstacle_stop(std::move(stop));
    if (lane_change_waiting && obstacle_stop != nullptr &&
        !obstacle_stop->obstacle) {
      *obstacle_stop = lane_change_wait_obstacle;
    }
  }

  const auto build_trajectory = [&] {
    double speed_limit = std::max(config_.speed_cfg.max_velocity_mps, 0.0);
    if (bypassing) {
      speed_limit = std::min(kObstacleBypassSpeedMps, speed_limit);
    } else if (route_departure) {
      speed_limit = std::min(kRouteDepartureSpeedMps, speed_limit);
    } else if (guided_curve) {
      // Leave speed margin for tracking error and curvature changes near the
      // entry to the bend. The lateral acceleration bound can cap speed further.
      speed_limit = std::min(kRouteCurveSpeedMps, speed_limit);
      if (curve_braking_only) {
        speed_limit = std::min(ego_speed, speed_limit);
      }
    }
    return BuildTrajectory(interp_x, interp_y, theta, lidar2world, ego_speed,
                           speed_limit, stop_at_end,
                           seed_launch_speed && !bypassing, destination_stop,
                           adc_traj);
  };
  bool built = build_trajectory();
  if (ready_to_finish && destination_stop != &obstacle_speed_limit) {
    const auto& points = adc_traj->trajectory_point();
    const bool moving = built && points.rbegin()->v() > 0.1;
    const bool reached_destination =
        built && route_destination &&
        points.rbegin()->path_point().s() >= route_destination->distance_m - 0.1;
    if (moving || reached_destination) {
      AINFO << "E2E route lane change finished, lane="
            << bypass->maneuver->neighbor->id().id();
      *bypass->maneuver = {};
    } else {
      // Keep following the checked target lane when the model path cannot
      // carry the current speed or stops short. Try the handoff next frame.
      PlanningObstacleStop stop;
      built = SelectRouteLaneChange(lidar2world, ego_speed, *objects, bypass,
                                    &interp_x, &interp_y, &theta, &stop,
                                    nullptr);
      if (built && (bypass->selected || bypass->path_override)) {
        bypassing = bypass->selected;
        stop_at_end = false;
        destination_stop = route_destination;
        apply_obstacle_stop(std::move(stop));
        built = build_trajectory();
      }
    }
  }
  if (!built) {
    AWARN << "E2E converter: speed plan produced no points (stop_at_end="
          << stop_at_end << " ego_speed=" << ego_speed
          << " model_points=" << num_model_points << ")";
    adc_traj->Clear();
    return;
  }
  const auto& last = *adc_traj->trajectory_point().rbegin();
  auto *header = adc_traj->mutable_header();
  header->set_timestamp_sec(timestamp);
  header->set_module_name("planning_e2e");
  header->set_sequence_num(seq_num);
  adc_traj->set_gear(apollo::canbus::Chassis::GEAR_DRIVE);
  adc_traj->set_total_path_length(last.path_point().s());
  adc_traj->set_total_path_time(last.relative_time());
  adc_traj->set_is_replan(false);
  if (bypassing) {
    *adc_traj->add_target_lane_id() = bypass->maneuver->route.lane->id();
    if (bypass->maneuver->neighbor) {
      *adc_traj->add_target_lane_id() = bypass->maneuver->neighbor->id();
    }
  }
}

}  // namespace camera
}  // namespace perception
}  // namespace apollo
