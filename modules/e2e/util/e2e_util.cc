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

#include "modules/e2e/util/e2e_util.h"

#include <cmath>
#include <limits>

namespace apollo {
namespace perception {
namespace camera {

void E2EUtil::Resize(cv::Mat *img, cv::Mat *img_n, int width, int height) {
  cv::resize(*img, *img_n, cv::Size(width, height));
}

void E2EUtil::Crop(cv::Mat *img, cv::Mat *img_n, int x, int y, int width, int height) {
  cv::Rect roi(x, y, width, height);
  *img_n = (*img)(roi);
}

void E2EUtil::Normalize(const std::vector<float> &mean, const std::vector<float> &std,
              float scale, cv::Mat *img) {
  ACHECK(std.size() == 3);
  for (const auto std_value : std) {
    ACHECK(std_value != 0.0);
  }
  if (scale) {
    (*img).convertTo(*img, CV_32FC3, scale);
  }
  for (int h = 0; h < img->rows; ++h) {
    for (int w = 0; w < img->cols; ++w) {
      img->at<cv::Vec3f>(h, w)[0] =
          (img->at<cv::Vec3f>(h, w)[0] - mean[0]) / std[0];
      img->at<cv::Vec3f>(h, w)[1] =
          (img->at<cv::Vec3f>(h, w)[1] - mean[1]) / std[1];
      img->at<cv::Vec3f>(h, w)[2] =
          (img->at<cv::Vec3f>(h, w)[2] - mean[2]) / std[2];
    }
  }
}

void E2EUtil::GetObjects(const base::BlobPtr<float> &box3ds,
                const base::BlobPtr<float> &labels,
                const base::BlobPtr<float> &traj_class,
                const base::BlobPtr<float> &traj,
                const base::BlobPtr<float> &ego_trajectory,
                const std::vector<base::ObjectSubType> &types,
                std::vector<base::ObjectPtr> *objects,
                apollo::common::Trajectory *planning_msg,
                const int &obj_nums,
                const float &score_threshold,
                TurnType turn_type) {
  const auto bbox_ptr = box3ds->cpu_data();
  const auto label_ptr = labels->cpu_data();
  const auto traj_ptr = traj->cpu_data();
  const auto score_ptr = traj_class->cpu_data();
  const auto ego_traj_ptr = ego_trajectory->cpu_data();

  int feature_size = 10;
  int prediction_feature_size = 6;
  objects->clear();
  for (int i = 0; i < obj_nums; ++i) {
    std::vector<float> lable_softmax = Softmax(label_ptr + i * feature_size, feature_size);
    auto shreshold_lable = std::max_element(lable_softmax.begin(), lable_softmax.end());
    if (shreshold_lable == lable_softmax.end() ||
        !std::isfinite(*shreshold_lable)) {
      continue;
    }
    if (*shreshold_lable < score_threshold) {
      continue;
    }
    base::ObjectPtr obj;
    obj.reset(new base::Object());

    size_t index = std::distance(lable_softmax.begin(), shreshold_lable);
    obj->sub_type = types[index];
    obj->type = base::kSubType2TypeMap.at(obj->sub_type);
    obj->type_probs.assign(static_cast<int>(base::ObjectType::MAX_OBJECT_TYPE),
                          0);
    obj->sub_type_probs.assign(
        static_cast<int>(base::ObjectSubType::MAX_OBJECT_TYPE), 0);
    obj->type_probs[static_cast<int>(obj->type)] = *shreshold_lable;
    obj->sub_type_probs[static_cast<int>(obj->sub_type)] = *shreshold_lable;
    obj->confidence = *shreshold_lable;

    FillBBox3d(bbox_ptr + i * feature_size, obj);

    // get prediciton result
    std::vector<float> pred_lable_softmax = Softmax(score_ptr + i * prediction_feature_size, prediction_feature_size);
    auto max_index = std::max_element(pred_lable_softmax.begin(), pred_lable_softmax.end());
    size_t index_prediction = std::distance(pred_lable_softmax.begin(), max_index);
    GetTrajectory(traj_ptr + i * 6 * 6 * 2 + index_prediction * 6 * 2, obj->drops);

    objects->push_back(obj);
  }
  // get planning result. TurnType value = ego branch index in this model:
  // 0=STRAIGHT, 1=LEFT, 2=RIGHT (see TurnType in e2e_util.h).
  int start_index = (int)turn_type * 6 * 2;
  for (int i = 0; i < 6; i++) {
    auto* temp_point = planning_msg->add_trajectory_point();
    temp_point->mutable_path_point()->set_x(ego_traj_ptr[start_index + i * 2]);
    temp_point->mutable_path_point()->set_y(ego_traj_ptr[start_index + i * 2 + 1]);
  }
}

void E2EUtil::FillBBox3d(const float *bbox, base::ObjectPtr obj) {
  obj->camera_supplement.local_center[0] = bbox[0];
  obj->camera_supplement.local_center[1] = bbox[1];
  obj->camera_supplement.local_center[2] = bbox[4];
  // VAD reg head stores log(w), log(l), log(h) at indices 2,3,5 (see
  // projects/mmdet3d_plugin/core/bbox/util.py denormalize_bbox).
  auto exp_size = [](float logv) -> float {
    if (!std::isfinite(logv)) {
      return 0.0f;
    }
    const float capped = std::min(logv, 20.0f);
    const float e = std::exp(capped);
    return std::min(e, 200.0f);
  };
  // size: length, width, height (Apollo: size[0]=length, size[1]=width)
  obj->size[0] = exp_size(bbox[3]);
  obj->size[1] = exp_size(bbox[2]);
  obj->size[2] = exp_size(bbox[5]);

  // yaw
  float yaw = atan2(bbox[6], bbox[7]);
  yaw = -common::math::NormalizeAngle(yaw) - M_PI / 2;
  obj->theta = yaw;

  obj->center(0) = static_cast<double>(obj->camera_supplement.local_center[0]);
  obj->center(1) = static_cast<double>(obj->camera_supplement.local_center[1]);
  obj->center(2) = static_cast<double>(obj->camera_supplement.local_center[2]);
}

std::vector<float> E2EUtil::Softmax(const float *in, const int &feature_size) {
  std::vector<float> out(feature_size, 0.0f);
  if (in == nullptr || feature_size <= 0) {
    return out;
  }
  float max_v = -std::numeric_limits<float>::infinity();
  for (int i = 0; i < feature_size; ++i) {
    if (std::isfinite(in[i])) {
      max_v = std::max(max_v, in[i]);
    }
  }
  if (!std::isfinite(max_v)) {
    return out;
  }
  float sum = 0.0f;
  for (int i = 0; i < feature_size; ++i) {
    if (!std::isfinite(in[i])) {
      continue;
    }
    const float e = std::exp(in[i] - max_v);
    sum += e;
    out[i] = e;
  }
  if (!(sum > 0.0f) || !std::isfinite(sum)) {
    std::fill(out.begin(), out.end(), 0.0f);
    return out;
  }
  for (int i = 0; i < feature_size; ++i) {
    out[i] = out[i] / sum;
  }
  return out;
}

void E2EUtil::GetTrajectory(const float *in,
              std::array<Eigen::Vector3d, 100> &out) {
  for (int i = 0; i < 6; ++i) {
    out[i](0) = in[i * 2];
    out[i](1) = in[i * 2 + 1];
    out[i](2) = 0;
  }
}
}  // namespace camera
}  // namespace perception
}  // namespace apollo