#include "modules/e2e/util/route_lane_change.h"

#include <algorithm>
#include <cmath>
#include <limits>

namespace apollo {
namespace perception {

bool AppendConnectedLane(const hdmap::LaneSegment& segment,
                         hdmap::RouteSegments* passage) {
  constexpr double kSeamToleranceM = 0.02;
  if (!segment.lane || !(segment.start_s >= 0.0) ||
      !(segment.end_s > segment.start_s) ||
      !(segment.start_s < segment.lane->total_length()) ||
      !(segment.end_s <= segment.lane->total_length() + kSeamToleranceM)) {
    return false;
  }
  if (!passage->empty()) {
    const auto& prev = passage->back();
    const auto& successors = prev.lane->lane().successor_id();
    const auto from = prev.lane->GetSmoothPoint(prev.end_s);
    const auto to = segment.lane->GetSmoothPoint(segment.start_s);
    if (std::none_of(successors.begin(), successors.end(), [&](const auto& id) {
          return id.id() == segment.lane->id().id();
        }) ||
        prev.end_s < prev.lane->total_length() - kSeamToleranceM ||
        segment.start_s > kSeamToleranceM ||
        std::hypot(from.x() - to.x(), from.y() - to.y()) > kSeamToleranceM ||
        std::abs(std::remainder(prev.lane->Heading(prev.end_s) -
                                segment.lane->Heading(segment.start_s),
                                2.0 * M_PI)) > 0.18) {
      return false;
    }
  }
  passage->emplace_back(segment.lane, segment.start_s,
                        std::min(segment.end_s, segment.lane->total_length()));
  return true;
}

hdmap::LaneWaypoint PassageWaypoint(const hdmap::RouteSegments& passage,
                                    double station) {
  // RouteSegments::GetWaypoint snaps points within 0.5 m of a join to the
  // preceding endpoint. Trajectory samples need distinct points on both sides.
  for (const auto& segment : passage) {
    if (station <= segment.Length()) {
      const double lane_s = segment.start_s + station;
      return lane_s >= 0.0 ? hdmap::LaneWaypoint(segment.lane, lane_s)
                           : hdmap::LaneWaypoint{};
    }
    station -= segment.Length();
  }
  return {};
}

bool ProjectOnPassage(const hdmap::RouteSegments& passage,
                      const apollo::common::math::Vec2d& point,
                      hdmap::LaneWaypoint* waypoint, double* station) {
  constexpr double kEpsilonM = 1e-5;
  constexpr double kJoinProjectionM = 0.25;
  double offset = 0.0;
  double nearest = std::numeric_limits<double>::infinity();
  for (const auto& segment : passage) {
    const double origin = offset - segment.start_s;
    offset += segment.Length();
    double s = 0.0;
    double l = 0.0;
    if (!segment.lane->GetProjection(point, &s, &l)) {
      continue;
    }
    const double begin = &segment == &passage.front() ? 0.0 : segment.start_s;
    s = std::clamp(s, begin, segment.end_s);
    const auto center = segment.lane->GetSmoothPoint(s);
    const apollo::common::math::Vec2d delta(point.x() - center.x(),
                                            point.y() - center.y());
    if (s == begin || s == segment.end_s) {
      const auto tangent =
          apollo::common::math::Vec2d::CreateUnitVec2d(segment.lane->Heading(s));
      const double along = delta.InnerProd(tangent);
      // LaneInfo can clamp a projection to the end of a two-point polyline.
      // Never treat a point beyond the physical passage as a lateral offset.
      const double before =
          &segment == &passage.front() ? kEpsilonM : kJoinProjectionM;
      const double after =
          &segment == &passage.back() ? kEpsilonM : kJoinProjectionM;
      if ((s == begin && along < -before) ||
          (s == segment.end_s && along > after)) {
        continue;
      }
      l = tangent.CrossProd(delta);
    }
    const double distance = delta.LengthSquare();
    if (distance < nearest) {
      nearest = distance;
      *waypoint = hdmap::LaneWaypoint(segment.lane, s, l);
      *station = origin + s;
    }
  }
  return std::isfinite(nearest);
}

}  // namespace perception
}  // namespace apollo
