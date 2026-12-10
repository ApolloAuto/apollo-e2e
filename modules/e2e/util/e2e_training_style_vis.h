/******************************************************************************
 * Copyright 2025 The Apollo Authors. All Rights Reserved.
 *
 * Licensed under the Apache License, Version 2.0 (the License);
 * you may not use this file except in compliance with the License.
 *****************************************************************************/
#pragma once

#include <string>
#include <vector>

#include "modules/common_msgs/basic_msgs/pnc_point.pb.h"
#include "modules/perception/common/base/blob.h"
#include "modules/perception/common/base/object.h"
#include "modules/e2e/e2e_interface_base/e2e_frame.h"
#include "modules/e2e/util/e2e_util.h"

#include "opencv2/core.hpp"

namespace apollo {
namespace perception {
namespace camera {

// Matches VAD tools/visualize_local_data.py layout / filenames where possible.
struct E2EOfflineVisInput {
  bool save_visualization = false;
  std::string output_dir;
  int frame_index = 0;
  // BGR uint8, deployment order: front, right_front, left_front, rear,
  // left_rear, right_rear (same as e2e_config channel list).
  std::vector<cv::Mat> display_bgr;
  // If true, apply delta+cumsum like Python process_traj() on ego polyline.
  bool ego_traj_use_cumulative = true;
};

class E2ETrainingStyleVisualizer {
 public:
  // Saves bev_pred.png, CAMERA_*_PRED.png, and <frame_index>.png under
  // vis_input.output_dir (created if missing).
  static bool SaveAll(const E2EOfflineVisInput& vis_input,
                        const std::vector<base::ObjectPtr>& objects_lidar,
                        const apollo::common::Trajectory& ego_traj,
                        const base::BlobPtr<float>& map_class_blob,
                        const base::BlobPtr<float>& map_pts_blob,
                        int num_map_query, int num_map_classes, int map_pts_per_vec,
                        float map_score_threshold, float agent_score_threshold,
                        const float* lidar2img_6x16, TurnType turn_type);

  // After FillImageData on each data_provider (subscription path), build BGR crops
  // with the same resize+crop as E2EPlanner::ImagePreprocess (no normalize).
  static bool BuildDisplayBgrFromCameraFrame(
      const CameraFrame* frame, int resize_w, int resize_h, int crop_x,
      int crop_y, int crop_w, int crop_h, std::vector<cv::Mat>* display_bgr);
};

}  // namespace camera
}  // namespace perception
}  // namespace apollo
