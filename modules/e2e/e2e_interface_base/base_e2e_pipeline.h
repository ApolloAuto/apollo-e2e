#pragma once

#include <string>

#include "Eigen/Core"
#include "Eigen/Geometry"

#include "modules/common_msgs/planning_msgs/planning.pb.h"
#include "modules/e2e/e2e_interface_base/base_e2e_model.h"

namespace apollo {
namespace perception {
namespace camera {

// Deprecated compatibility interfaces. A planner now owns one complete
// lifecycle through BaseE2EModel::Step(); these classes remain only so old
// plugin names/configuration and focused converter tests can coexist during
// the migration.

struct E2EOutputInitOptions {
  int num_output_points = 60;
  double trajectory_time_step = 0.05;
  double max_velocity_mps = 30.0;
  double max_acceleration_mps2 = 2.5;
  double min_acceleration_mps2 = -4.0;
  double max_jerk_mps3 = 4.0;
  double max_lateral_acceleration_mps2 = 2.0;
  bool straight_debias_enable = false;
  double straight_debias_strength = 0.0;
  double lane_boundary_margin_m = 0.2;
  double lane_pull = 0.65;
  double max_kappa = 0.4;
  double max_step_m = 4.0;
  double obstacle_corridor_half_width_m = 1.2;
  double obstacle_stop_buffer_m = 2.0;
  double obstacle_stop_min_confidence = 0.5;
  double vehicle_front_edge_m = 2.151;
  double vehicle_back_edge_m = 2.151;
  bool enable_obstacle_bypass = false;
  bool enable_postprocessing = true;
};

class BaseE2EInput {
 public:
  virtual ~BaseE2EInput() = default;
  virtual bool Init(const E2ERuntimeOptions& /*runtime*/) { return true; }
  virtual void AttachModel(BaseE2EModel* model) { model_ = model; }
  // Compatibility validation only. The live runtime calls planner Step();
  // this interface cannot invoke model-specific tensor packing.
  virtual bool Process(E2EObservation* observation) = 0;
  virtual std::string Name() const = 0;

 protected:
  BaseE2EModel* model_ = nullptr;
};

class BaseE2EOutput {
 public:
  virtual ~BaseE2EOutput() = default;
  virtual bool Init(const E2EOutputInitOptions& options) = 0;
  // Read the model path on observation.frame and write an ADCTrajectory.
  virtual bool Build(const E2EObservation& observation, TurnType command,
                     double ego_heading, double ego_speed,
                     const Eigen::Affine3d& lidar2world, double timestamp,
                     uint32_t seq_num,
                     apollo::planning::ADCTrajectory* trajectory) = 0;
  virtual std::string Name() const = 0;
};

}  // namespace camera
}  // namespace perception
}  // namespace apollo
