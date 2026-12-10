/******************************************************************************
 * Copyright 2026 The Apollo Authors. All Rights Reserved.
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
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

#include <algorithm>
#include <cmath>
#include <tuple>
#include <vector>

#include "Eigen/Geometry"

#include "modules/perception/common/base/object.h"

namespace apollo {
namespace perception {
namespace camera {

/**
 * Maps one frame's detections from the sensor frame into the world frame.
 *
 * The detector writes `local_center`, `direction` and `velocity` in the sensor
 * frame. Positions are rotated and translated; directions, headings and
 * velocities are rotated only. A velocity left in the sensor frame would make
 * a constant-velocity association and the published obstacle velocity wrong by
 * the ego yaw, which is the dominant error whenever the vehicle is not facing
 * +x of the world frame.
 *
 * `camera_supplement.local_center` deliberately stays in the sensor frame: it
 * is the raw measurement, while `center` is its world position. `drops` are
 * future positions, so they get the full transform. Fields the detector did not
 * model (acceleration, anchor point) are not invented here.
 */
inline void TransformObjectsToWorld(const Eigen::Affine3d& sensor_to_world,
                                    std::vector<base::ObjectPtr>* objects,
                                    int prediction_points) {
  if (objects == nullptr) return;
  const Eigen::Matrix3f rotation = sensor_to_world.linear().cast<float>();
  const int points = std::min(
      prediction_points,
      static_cast<int>(std::tuple_size<decltype(base::Object::drops)>::value));
  for (auto& obj : *objects) {
    if (!obj) continue;
    obj->center = sensor_to_world * obj->camera_supplement.local_center.cast<double>();

    obj->direction = rotation * obj->direction;
    obj->theta = std::atan2(obj->direction(1), obj->direction(0));
    obj->velocity = rotation * obj->velocity;

    for (int i = 0; i < points; ++i) {
      obj->drops[i] = sensor_to_world * obj->drops[i];
    }
  }
}

}  // namespace camera
}  // namespace perception
}  // namespace apollo
