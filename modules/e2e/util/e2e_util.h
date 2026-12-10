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

#include <vector>

#include "modules/common/math/math_utils.h"
#include "modules/common_msgs/basic_msgs/pnc_point.pb.h"
#include "modules/perception/common/base/blob.h"
#include "modules/perception/common/base/object.h"

#include "modules/e2e/e2e_interface_base/e2e_frame.h"

#include "opencv2/opencv.hpp"

namespace apollo {
namespace perception {
namespace camera {

// TurnType lives in e2e_frame.h. VAD branch order is [straight, left, right],
// which matches TurnType values 0, 1, 2. Do not reorder that enum.

class E2EUtil {
 public:
  E2EUtil() = delete;
  ~E2EUtil() = delete;

  static void Crop(cv::Mat *img, cv::Mat *img_n, int x, int y, int width, int height);

  static void Resize(cv::Mat *img, cv::Mat *img_n, int width, int height);

  static void Normalize(const std::vector<float> &mean, const std::vector<float> &std,
              float scale, cv::Mat *img);

  static void GetTrajectory(const float *in,
                     std::array<Eigen::Vector3d, 100> &out);

  static void GetObjects(const base::BlobPtr<float> &box3ds,
                const base::BlobPtr<float> &labels,
                const base::BlobPtr<float> &traj_class,
                const base::BlobPtr<float> &traj,
                const base::BlobPtr<float> &ego_trajectory,
                const std::vector<base::ObjectSubType> &types,
                std::vector<base::ObjectPtr> *objects,
                apollo::common::Trajectory *planning_msg,
                const int &obj_nums,
                const float &score_threshold,
                TurnType turn_type);

  static base::ObjectSubType GetSubtype(int cls,
                              const std::vector<base::ObjectSubType> &types);

  static void FillBBox3d(const float *bbox, base::ObjectPtr obj);

  static std::vector<float> Softmax(const float *in, const int &feature_size);
};

}  // namespace camera
}  // namespace perception
}  // namespace apollo