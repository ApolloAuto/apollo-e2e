#pragma once

#include "modules/map/pnc_map/route_segments.h"

namespace apollo {
namespace perception {

struct RouteLaneChange {
  hdmap::RouteSegments source;
  hdmap::RouteSegments target;
  bool left = false;
};

// Stops a passage at the first break in routed bounds, topology or geometry.
bool AppendConnectedLane(const hdmap::LaneSegment& segment,
                         hdmap::RouteSegments* passage);

// Stations are measured from the routing start. A rear corner on the first
// physical lane can have a negative station when the route starts at the ego.
hdmap::LaneWaypoint PassageWaypoint(const hdmap::RouteSegments& passage,
                                    double station);
bool ProjectOnPassage(const hdmap::RouteSegments& passage,
                      const apollo::common::math::Vec2d& point,
                      hdmap::LaneWaypoint* waypoint, double* station);

}  // namespace perception
}  // namespace apollo
