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

// A planner package owns one complete model lifecycle: tensor packing,
// temporal state, inference, decode, and coordinate conversion.  The runtime
// supplies a frame observation and consumes a decoded result; it must not
// know whether a planner uses VAD's prev_bev or FlowAD's bank/queue state.
//
// A planner package ships plugins.xml and registers with
// CYBER_PLUGIN_MANAGER_REGISTER_PLUGIN(YourPlanner, BaseE2EModel).
// E2EConfig.model_plugin is the class name, for example "E2EPlanner".

#include <memory>
#include <string>

#include "modules/common_msgs/chassis_msgs/chassis.pb.h"
#include "modules/common_msgs/localization_msgs/localization.pb.h"
#include "modules/common_msgs/routing_msgs/routing.pb.h"
#include "modules/e2e/e2e_interface_base/e2e_frame.h"

namespace apollo {
namespace perception {
namespace camera {

struct E2EOfflineVisInput;

struct PlanTimingInfo {
  double preprocess_ms = 0.0;
  double infer_ms = 0.0;
  double postprocess_ms = 0.0;
  // Wall times include scheduling/transfer/wait, not CPU compute time. GPU
  // event spans are diagnostic (-1 when not measured), not pure kernel sums.
  double image_pack_wall_ms = 0.0;
  double image_pack_gpu_ms = -1.0;
  double metadata_pack_wall_ms = 0.0;
  double engine_enqueue_wall_ms = 0.0;
  double gpu_completion_wait_ms = 0.0;
  double inference_gpu_span_ms = -1.0;
  double output_fetch_wall_ms = 0.0;
  double decode_wall_ms = 0.0;
};

struct E2EObservation {
  CameraFrame* frame = nullptr;
  std::shared_ptr<apollo::routing::RoutingResponse> routing;
  std::shared_ptr<localization::LocalizationEstimate> localization;
  std::shared_ptr<canbus::Chassis> chassis;
  const E2EOfflineVisInput* vis = nullptr;
  // Filled by the runtime from the routing heading. Models only consume it.
  TurnType command = TurnType::STRAIGHT;
};

struct E2EPlanOutput {
  // Decoded results, not network tensors. Objects are absolute Apollo sensor
  // FLU; ego waypoints are absolute Apollo ego FLU, with increasing times.
  // An optional t=0 point gives the current local origin (zero heading)
  // with explicit velocity and acceleration before the positive-time poses.
  // The two origins intentionally differ by the calibrated sensor mount.
  std::vector<base::ObjectPtr> objects;
  apollo::common::Trajectory ego_plan;
  PlanTimingInfo timing;
  TurnType command = TurnType::STRAIGHT;
  // drops[k] is an absolute sensor-FLU position at k * agent_future_dt_s.
  // Every planner must declare its grid; no VAD-shaped implicit default.
  double agent_future_dt_s = 0.0;
  int agent_future_points = 0;
};

// Internal VAD/FlowAD helpers still use the old name for timing metadata.
using E2EModelOutput = E2EPlanOutput;

struct E2ERuntimeOptions {
  std::string debug_stats_log_path;
  std::string io_dump_default_path;
  bool enable_debug_log = false;
  bool enable_routing_debug_log = false;
  std::string routing_debug_log_path;
  double turn_heading_diff_thr_deg = 45.0;
  double turn_heading_lookahead_m = 3.0;
  bool enable_off_map_stop = true;
  double off_map_lane_boundary_margin_m = 0.2;
  double off_map_hdmap_search_radius_m = 5.0;
  bool enable_no_routing_hold_stop = true;
  // True when the runtime will fit the model path to a trajectory for Control.
  bool enable_postprocessing = true;
};

// Source-image geometry and content ROI shared with DataProvider/visualization.
// Valid after model Init(). This is NOT the tensor shape: VAD's model packer
// pads 640x360 content to 640x384, while FlowAD packs a 704x256 source crop.
struct E2EModelInputSpec {
  int num_cameras = 0;
  int resize_w = 0;
  int resize_h = 0;
  int crop_x = 0;
  int crop_y = 0;
  int crop_w = 0;
  int crop_h = 0;

  bool IsValid() const {
    if (num_cameras <= 0 || resize_w <= 0 || resize_h <= 0 ||
        crop_x < 0 || crop_y < 0 || crop_w <= 0 || crop_h <= 0 ||
        crop_x >= resize_w || crop_y >= resize_h) {
      return false;
    }
    return crop_w <= resize_w - crop_x && crop_h <= resize_h - crop_y;
  }
};

class BaseE2EModel {
 public:
  virtual ~BaseE2EModel() = default;

  virtual bool Init(const E2EInitOptions& options,
                    const E2ERuntimeOptions& runtime) = 0;

  // One complete planner step. Tensor packing, execution, decode and temporal
  // state handling are private to each implementation, not runtime stages.
  // On false, callers must discard output and publish a degraded hold-stop.
  virtual bool Step(const E2EObservation& observation,
                    E2EPlanOutput* output) = 0;

  virtual std::string Name() const = 0;

  // The model owns camera count, resize, crop and padding semantics. The
  // component must not infer these from a concrete plugin's name.
  virtual E2EModelInputSpec InputSpec() const = 0;
};

}  // namespace camera
}  // namespace perception
}  // namespace apollo
