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

#include <atomic>
#include <cmath>
#include <cstddef>
#include <deque>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

#include "Eigen/Core"

#include "modules/common_msgs/perception_msgs/perception_obstacle.pb.h"
#include "modules/common_msgs/prediction_msgs/prediction_obstacle.pb.h"
#include "modules/common_msgs/planning_msgs/planning.pb.h"
#include "modules/common_msgs/planning_msgs/planning_command.pb.h"
#include "modules/common_msgs/planning_msgs/pad_msg.pb.h"
#include "modules/common_msgs/routing_msgs/routing.pb.h"
#include "modules/e2e/proto/e2e_planner.pb.h"
#include "modules/common_msgs/sensor_msgs/sensor_image.pb.h"

#include "cyber/cyber.h"
#include "modules/perception/common/onboard/transform_wrapper/transform_wrapper.h"
#include "modules/e2e/e2e_interface_base/base_e2e_model.h"
#include "modules/e2e/pipeline/ego_trajectory_output.h"
#include "modules/e2e/pipeline/plan_contract.h"
#include "modules/e2e/pipeline/pipeline_config.h"
#include "modules/e2e/scene/e2e_scene_guard.h"
#include "modules/e2e/util/e2e_planning_converter.h"
#include "modules/e2e/util/e2e_object_tracker.h"
#include "modules/e2e/util/e2e_safety_terminal_log.h"

namespace apollo {
namespace perception {
namespace camera {

class E2EComponent final : public cyber::Component<> {
 public:
  using PerceptionObstacle = apollo::perception::PerceptionObstacle;
  using PerceptionObstacles = apollo::perception::PerceptionObstacles;

 public:
  E2EComponent() : timestamp_offset_(0) {}
  /**
   * @brief Init for camera detection 2d compoment
   *
   * @return true
   * @return false
   */
  bool Init() override;

 private:
  void Clear() override;
  bool InitTransformWrapper(const e2e::CameraDetectionBEV& detection_param);
  bool InitCameraFrame(const e2e::CameraDetectionBEV& detection_param);
  bool InitListeners(const e2e::E2EConfig &e2e_config);
  void StoreRoutingResponse(const routing::RoutingResponse& routing);
  void StorePlanningCommand(const planning::PlanningCommand& command);
  void StorePadMessage(const planning::PadMessage& message);
  bool InitDetector(const e2e::CameraDetectionBEV& detection_param,
                    const std::string& model_plugin);

  bool OnReceiveImage(const std::shared_ptr<drivers::Image>& msg);

  // Latest observed frame of every camera, taken on the calling thread
  // (Cyber readers are not thread-safe). Each camera contributes the frame
  // closest to the trigger frame's measurement time among the last
  // camera_history_depth_ frames. With camera sync waiting enabled it also
  // polls until every frame is within camera_sync_tolerance_ms_ of the trigger
  // or camera_sync_wait_timeout_ms_ expires.
  struct CameraSnapshotResult {
    std::vector<std::shared_ptr<const drivers::Image>> msg;
    // First camera with no frame at all, or one stale by more than
    // kCamStaleSeconds. -1 when all six are usable.
    int missing_index = -1;
    bool missing_is_stale = false;
    double missing_skew_ms = 0.0;
    double observe_ms = 0.0;  // time spent in Observe()/GetLatestObserved()
    double wait_ms = 0.0;     // wall time of the whole snapshot step
    double skew_ms = 0.0;     // max |dt| of the selected frames
    int skew_index = -1;
    // Per camera, signed: selected/latest frame time minus trigger frame time.
    std::vector<double> selected_dt_ms;
    std::vector<double> latest_dt_ms;
    bool sync_ok = true;      // every camera within tolerance, no waiting left
    int polls = 0;
  };
  CameraSnapshotResult SnapshotCameraFrames(
      const std::shared_ptr<drivers::Image>& trigger);

  void CameraToWorldCoor(const Eigen::Affine3d& camera2world,
                         std::vector<base::ObjectPtr>* objs);
  void RetainBlockingObstacle(double timestamp,
                              const Eigen::Vector3d& ego_pose,
                              bool stationary_pose,
                              bool clear_evidence_allowed,
                              std::vector<base::ObjectPtr>* objects);
  int ConvertObjectToPb(const base::ObjectPtr &object_ptr,
                        PerceptionObstacle *pb_msg,
                        prediction::PredictionObstacle *prediction_msg);
  int MakePerceptionProtobufMsg(double msg_timestamp, int seq_num,
                                const std::vector<base::ObjectPtr> &objects,
                                PerceptionObstacles *obstacles,
                                prediction::PredictionObstacles *prediction_obstacles);

 private:
  int image_height_ = 0;
  int image_width_ = 0;
  E2EModelInputSpec model_input_spec_;
  uint32_t seq_num_ = 0;
  double timestamp_offset_ = 0;
  bool has_last_hold_pose_ = false;
  double last_hold_x_ = 0.0;
  double last_hold_y_ = 0.0;
  double last_hold_z_ = 0.0;
  double last_hold_heading_ = 0.0;

  std::shared_ptr<CameraFrame> frame_ptr_;
  std::shared_ptr<BaseE2EModel> planner_ptr_;
  // Shared conversion/safety utility, not part of any model's lifecycle.
  EgoTrajectoryOutput output_;
  E2ESceneGuard scene_guard_;
  E2EObjectTracker object_tracker_;
  base::ObjectPtr blocking_obstacle_;
  double obstacle_stop_clear_after_s_ = 0.0;
  std::optional<Eigen::Vector3d> blocking_obstacle_stopped_pose_;
  struct ObstacleClearEvidence {
    double first_timestamp = 0.0;
    double last_timestamp = 0.0;
    int frames = 0;
  } obstacle_clear_evidence_;
  E2ERuntimeOptions runtime_options_;
  std::shared_ptr<onboard::TransformWrapper> trans_wrapper_;
  // Static sensor->novatel extrinsics cached as a reference-pose-relative
  // transform. transform_wrapper's QueryTrans blocks up to
  // obs_tf2_buff_size (10 ms) every time a lookup fails, so a record without
  // /tf_static used to burn ~13 ms per frame; the cached offset keeps the
  // mount lever arm while a failed retry costs nothing on most frames.
  // Camera callbacks may run concurrently, so the cache is mutex-guarded.
  std::mutex sensor_pose_mutex_;
  bool has_sensor_pose_offset_ = false;
  Eigen::Affine3d sensor_from_reference_ = Eigen::Affine3d::Identity();
  double last_sensor_pose_attempt_s_ = -1.0;
  double sensor_pose_retry_interval_s_ = 1.0;
  bool sensor_pose_attempt_failed_ = false;
  std::atomic<bool> sensor_pose_missing_logged_{false};
  std::atomic<bool> sensor_pose_offset_logged_{false};

  std::vector<std::shared_ptr<cyber::Reader<drivers::Image>>> readers_;
  // Reader index that carries the trigger callback; its frame is taken from
  // the message that fired the callback, not from the reader queue.
  int trigger_cam_index_ = -1;
  std::shared_ptr<cyber::Writer<PerceptionObstacles>> perception_writer_;
  std::shared_ptr<cyber::Writer<prediction::PredictionObstacles>> prediction_writer_;
  std::shared_ptr<cyber::Writer<apollo::planning::ADCTrajectory>> planning_writer_;
  std::shared_ptr<cyber::Reader<localization::LocalizationEstimate>> localization_reader_;
  std::shared_ptr<cyber::Reader<canbus::Chassis>> chassis_reader_;
  std::shared_ptr<cyber::Reader<apollo::routing::RoutingResponse>>
      routing_response_reader_;
  std::shared_ptr<cyber::Reader<planning::PlanningCommand>>
      planning_command_reader_;
  std::shared_ptr<cyber::Reader<planning::PadMessage>> pad_message_reader_;

  std::mutex mutex_;
  apollo::routing::RoutingResponse routing_response_;
  bool has_routing_response_ = false;
  planning::PadMessage pad_message_;
  bool has_pad_message_ = false;
  localization::LocalizationEstimate localization_;
  std::deque<localization::LocalizationEstimate> localization_buffer_;
  canbus::Chassis chassis_;
  // Only process an image when its measurement time is monotonic and paired
  // with a localization sample. Mixed live/replay camera topics otherwise
  // feed stale poses into can_bus and reset the tracker on time reversal.
  double last_processed_image_timestamp_ = 0.0;

  bool ego_traj_cumulative_ = true;
  // Class-aware duplicate NMS on the published list (APOLLO_E2E_NO_NMS off).
  bool publish_nms_enabled_ = true;

  bool online_save_vis_ = false;
  std::string online_vis_root_;
  std::string debug_stats_log_path_ =
      "e2e_log/e2e_debug_stats.log";
  std::string module_perf_log_path_ =
      "e2e_log/e2e_module_perf.log";
  std::string io_dump_default_path_ =
      "e2e_log/e2e_io_dump.jsonl";
  bool enable_perf_log_ = true;
  bool enable_debug_log_ = false;
  bool enable_postprocessing_ = true;
  bool enable_destination_stop_ = true;
  double destination_stop_hold_distance_m_ = 0.5;
  double destination_stop_max_decel_mps2_ = 1.5;
  double stop_line_hold_distance_m_ = 2.0;
  int prediction_points_ = 60;
  double prediction_dt_ = 0.05;
  bool enable_off_map_stop_ = true;
  double off_map_lane_boundary_margin_m_ = 0.2;
  double off_map_hdmap_search_radius_m_ = 5.0;
  bool enable_no_routing_hold_stop_ = true;
  // Multi-camera frame alignment (bounds camera skew, costs latency).
  int camera_history_depth_ = 3;
  bool enable_camera_sync_wait_ = false;
  double camera_sync_tolerance_ms_ = 15.0;
  double camera_sync_wait_timeout_ms_ = 60.0;

  // The bags carry no gear. Motion opposite to the heading means reverse,
  // which the forward-only model cannot plan.
  bool reversing_ = false;
  int reverse_hits_ = 0;
  PlanningConverterConfig planning_converter_cfg_;
  E2ESafetyTerminalReporter safety_terminal_;

  // Consecutive camera fault frames before publishing degraded hold-stop.
  static constexpr int kCamDegradeStreakThreshold = 3;
  int cam_miss_streak_ = 0;
  int cam_fill_fail_streak_ = 0;

  bool PublishDegradedHoldStopTrajectory(double msg_timestamp,
                                         const std::string &detail,
                                         E2ESafetyStopReason reason);
  /** Returns true if the frame should end early (skip Plan / planning publish). */
  bool HandleTransientCameraFault(const std::string &detail, double msg_timestamp,
                                  E2ESafetyStopReason reason, int *streak);
};

CYBER_REGISTER_COMPONENT(E2EComponent);

}  // namespace camera
}  // namespace perception
}  // namespace apollo
