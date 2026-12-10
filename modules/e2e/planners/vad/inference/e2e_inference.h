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
 * distributed under the License is distributed on an AS IS BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 *****************************************************************************/
#pragma once

#include <array>
#include <string>
#include <vector>

#include "modules/common/vehicle_state/vehicle_state_provider.h"
#include "modules/common_msgs/chassis_msgs/chassis.pb.h"
#include "modules/common_msgs/localization_msgs/localization.pb.h"
#include "modules/common_msgs/routing_msgs/routing.pb.h"
#include "modules/e2e/proto/model_param.pb.h"
#include "modules/perception/common/proto/model_info.pb.h"

#include "Eigen/Core"
#include "opencv2/opencv.hpp"

#if USE_GPU == 1
#include <cuda_runtime_api.h>
#endif

#include "modules/perception/common/base/blob.h"
#include "modules/perception/common/base/object.h"
#include "modules/perception/common/base/object_types.h"
#include "modules/perception/common/inference/inference.h"
#include "modules/perception/common/lib/interface/base_init_options.h"
#include "cyber/plugin_manager/plugin_manager.h"
#include "modules/e2e/planners/vad/e2e_base/e2e.h"
#include "modules/e2e/e2e_interface_base/base_e2e_model.h"
#include "modules/e2e/util/e2e_map.h"
#include "modules/e2e/util/e2e_training_style_vis.h"
#include "modules/e2e/util/e2e_util.h"

namespace apollo {
namespace perception {
namespace camera {

// VAD backend. Tensor layout, can_bus encoding and prev_bev stay in this class.
class E2EPlanner : public BaseE2EModel, public E2E {
 public:
  E2EPlanner() = default;
  ~E2EPlanner() override;

  bool Init(const E2EInitOptions &options,
            const E2ERuntimeOptions &runtime) override;

  bool Step(const E2EObservation &observation,
            E2EPlanOutput *output) override;

  E2EModelInputSpec InputSpec() const override;

  std::string Name() const override { return "E2EPlanner"; }

 private:
  bool PackInputs(const E2EObservation &observation);
  bool Infer(const E2EObservation &observation, E2EModelOutput *output);
  void InvalidateTemporalState();
  bool Plan(CameraFrame *frame,
            std::shared_ptr<apollo::routing::RoutingResponse> routing_response,
            std::shared_ptr<localization::LocalizationEstimate> localization,
            std::shared_ptr<canbus::Chassis> chassis,
            const E2EOfflineVisInput *offline_vis,
            PlanTimingInfo *timing_out);

  void ConfigureLogPaths(const std::string &debug_stats_log_path,
                         const std::string &io_dump_default_path);
  void ConfigureRoutingDebugLog(bool enable, const std::string &path);
  void SetOffMapGuardParams(bool enable, double lane_boundary_margin_m,
                            double hdmap_search_radius_m);
  void SetNoRoutingHoldStopEnabled(bool enable);
  void RefreshOffMapGuardFromLocalization(
      const localization::LocalizationEstimate &localization,
      const canbus::Chassis *chassis);

  bool CanbusPreprocess(
    base::BlobPtr<float> canbus_blob,
    std::shared_ptr<canbus::Chassis> chassis,
    std::shared_ptr<localization::LocalizationEstimate> localization);

  bool ImagePreprocess(const CameraFrame *frame,
                       base::BlobPtr<float> input_img_blob);

  bool InitProjection();
  bool ImageExtrinsicPreprocess(base::BlobPtr<float> input_lidar2img_blob);

  bool Nuscenes2Apollo(std::vector<base::ObjectPtr> *objects);

  void Mat2Vec(const cv::Mat &im, float *data);

  bool RoutingResponsePreprocess(
      std::shared_ptr<apollo::routing::RoutingResponse> routing_response,
      std::shared_ptr<localization::LocalizationEstimate> localization,
      std::shared_ptr<canbus::Chassis> chassis);

  /** Same routing/heading logic as RoutingResponsePreprocess but uses a chassis
   *  synthesized from localization when real /apollo/canbus/chassis is absent. */
  bool RoutingResponsePreprocessCommandOnly(
      std::shared_ptr<apollo::routing::RoutingResponse> routing_response,
      std::shared_ptr<localization::LocalizationEstimate> localization);

  bool ApplyRoutingHeadingTurn(
      std::shared_ptr<apollo::routing::RoutingResponse> routing_response,
      const localization::LocalizationEstimate &localization,
      const canbus::Chassis &chassis);

  void BevEmbedding(base::BlobPtr<float> prev_bev_blob);

  int img_height_crop_ = 384;
  int img_width_crop_ = 640;

  // Vendor calibration at 768x432, with the original export's camera order.
  static constexpr std::array<float, 96> kLegacyLidar2Img{
    400.8668212890625 ,  380.622802734375 ,  -13.44038200378418 ,  -348.0638427734375 , 
    -10.85035228729248 ,  212.3594207763672 ,  -406.9686584472656 ,  -255.59625244140625 , 
    -0.009233647026121616 ,  0.9998844861984253 ,  -0.012073907069861889 ,  -0.9050569534301758 , 
    0.0 ,  0.0 ,  0.0 ,  1.0 , 
    -408.2877502441406 ,  -389.39208984375 ,  1.1050652265548706 ,  -338.16961669921875 , 
    -3.5250751972198486 ,  -223.89540100097656 ,  -399.971435546875 ,  -255.68345642089844 , 
    -0.018585659563541412 ,  -0.9998176693916321 ,  0.004388665314763784 ,  -0.8826736211776733 , 
    0.0 ,  0.0 ,  0.0 ,  1.0 , 
    515.0108642578125 ,  -171.93045043945312 ,  -2.6212363243103027 ,  -223.96929931640625 , 
    203.36294555664062 ,  136.5624542236328 ,  -394.0667724609375 ,  -166.38182067871094 , 
    0.8684353232383728 ,  0.4939478039741516 ,  0.04284505918622017 ,  -0.32805702090263367 , 
    0.0 ,  0.0 ,  0.0 ,  1.0 , 
    -141.45445251464844 ,  546.5304565429688 ,  -4.763431072235107 ,  -10.465352058410645 , 
    -182.5726318359375 ,  104.67902374267578 ,  -409.0395812988281 ,  -142.44369506835938 , 
    -0.8700531125068665 ,  0.49273017048835754 ,  -0.014985207468271255 ,  -0.31036385893821716 , 
    0.0 ,  0.0 ,  0.0 ,  1.0 , 
    -521.9811401367188 ,  170.34765625 ,  9.152503967285156 ,  -239.76353454589844 , 
    -191.33843994140625 ,  -111.0438461303711 ,  -400.593505859375 ,  -129.91238403320312 , 
    -0.868045449256897 ,  -0.495635449886322 ,  0.029026882722973824 ,  -0.22185376286506653 , 
    0.0 ,  0.0 ,  0.0 ,  1.0 , 
    126.77102661132812 ,  -534.3173217773438 ,  0.710126519203186 ,  81.8160171508789 , 
    203.05357360839844 ,  -97.01018524169922 ,  -398.46527099609375 ,  -151.0589141845703 , 
    0.8748877644538879 ,  -0.48286208510398865 ,  0.037624042481184006 ,  -0.24274633824825287 , 
    0.0 ,  0.0 ,  0.0 ,  1.0};
  std::array<float, kLegacyLidar2Img.size()> lidar2img_{};

  bool first_frame_ = true;
  PlanTimingInfo pack_timing_;
#if USE_GPU == 1
  // prev_bev tensor kept on GPU between frames (no 10MB CPU round-trip).
  float *prev_bev_gpu_ = nullptr;
  bool prev_bev_gpu_ready_ = false;
  // Sleep on the host until inference finishes instead of polling CUDA.
  cudaEvent_t inference_done_ = nullptr;
  bool gpu_timing_enabled_ = false;
  bool image_timing_recorded_ = false;
  cudaEvent_t image_preprocess_start_ = nullptr;
  cudaEvent_t image_preprocess_stop_ = nullptr;
  cudaEvent_t inference_start_ = nullptr;
  cudaEvent_t inference_stop_ = nullptr;
#else
  std::vector<float> prev_bev_;
#endif
  std::string debug_stats_log_path_ =
      "e2e_log/e2e_debug_stats.log";
  std::string io_dump_default_path_ =
      "e2e_log/e2e_io_dump.jsonl";
  bool enable_debug_log_ = true;
  bool enable_routing_debug_log_ = false;
  std::string routing_debug_log_path_;
  TurnType last_routing_debug_turn_ = TurnType::STRAIGHT;
  double turn_heading_diff_thr_deg_ = 45.0;
  double turn_heading_lookahead_m_ = 8.0;
  // Legacy debug path (APOLLO_E2E_DEBUG_LOCAL_CANBUS): dy/-dx vs first map pose.
  bool has_canbus_origin_ = false;
  float canbus_origin_x_ = 0.0f;
  float canbus_origin_y_ = 0.0f;
  // VAD-aligned temporal can_bus (nuscenes_vad_dataset union2one + get_data_info).
  bool has_prev_canbus_pose_ = false;
  double prev_canbus_pos_x_ = 0.0;
  double prev_canbus_pos_y_ = 0.0;
  double prev_canbus_pos_z_ = 0.0;
  // Untransformed localization position, used by the delta_world A/B mode.
  double prev_canbus_world_x_ = 0.0;
  double prev_canbus_world_y_ = 0.0;
  double prev_canbus_world_z_ = 0.0;
  double prev_canbus_patch_deg_ = 0.0;
  double prev_canbus_raw_yaw_rad_ = 0.0;
  TurnType turn_type_ = TurnType::STRAIGHT;
  bool enable_no_routing_hold_stop_ = true;
  bool bev_nan_reported_ = false;
  apollo::common::VehicleStateProvider vehicle_state_;
};

}  // namespace camera
}  // namespace perception
}  // namespace apollo
