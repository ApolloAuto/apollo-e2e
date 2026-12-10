#pragma once

#include <memory>
#include <string>

#include "modules/e2e/e2e_interface_base/base_e2e_pipeline.h"
#include "modules/e2e/util/e2e_planning_converter.h"

namespace apollo {
namespace perception {
namespace camera {

// Converts the model's decoded ego path into an Apollo ADCTrajectory. Model
// inference and raw tensor decoding stay outside this shared output stage.
class EgoTrajectoryOutput : public BaseE2EOutput {
 public:
  bool Init(const E2EOutputInitOptions& options) override;
  bool Build(const E2EObservation& observation, TurnType command,
             double ego_heading, double ego_speed,
             const Eigen::Affine3d& lidar2world, double timestamp,
             uint32_t seq_num,
             apollo::planning::ADCTrajectory* trajectory) override;
  bool BuildWithRoute(const E2EObservation& observation, TurnType command,
                      double ego_heading, double ego_speed,
                      const Eigen::Affine3d& lidar2world, double timestamp,
                      uint32_t seq_num,
                      apollo::planning::ADCTrajectory* trajectory,
                      const std::unordered_set<std::string>* route_lanes,
                      const DestinationStopConstraint* destination_stop = nullptr,
                      double route_departure_distance_m = 0.0,
                      const std::vector<apollo::common::PathPoint>* route_curve = nullptr,
                      PlanningObstacleStop* obstacle_stop = nullptr,
                      const hdmap::LaneSegment* bypass_route = nullptr,
                      const std::vector<base::ObjectPtr>* bypass_occupancy = nullptr,
                      std::shared_ptr<const RouteLaneChange> lane_change = nullptr,
                      const hdmap::RouteSegments* bypass_passage = nullptr);
  bool ObstacleBypassEnabled() const { return enable_obstacle_bypass_; }
  const LaneManeuver* ActiveLaneManeuver() const {
    return lane_maneuver_.IsActive() ? &lane_maneuver_ : nullptr;
  }
  void ResetLaneManeuver() { lane_maneuver_ = {}; }
  std::string Name() const override { return "EgoTrajectoryOutput"; }

 private:
  std::unique_ptr<E2EPlanningConverter> converter_;
  bool enable_obstacle_bypass_ = false;
  bool enable_postprocessing_ = true;
  LaneManeuver lane_maneuver_;
};

}  // namespace camera
}  // namespace perception
}  // namespace apollo
