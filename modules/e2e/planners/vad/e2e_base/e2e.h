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

#include <memory>
#include <string>

#include "Eigen/Core"

#include "modules/perception/common/proto/model_info.pb.h"
#include "modules/e2e/proto/model_param.pb.h"

#include "cyber/common/file.h"
#include "cyber/common/macros.h"
#include "modules/common_msgs/basic_msgs/pnc_point.pb.h"
#include "modules/perception/common/lib/interface/base_init_options.h"
#include "modules/perception/common/lib/registerer/registerer.h"
#include "modules/perception/common/base/object.h"
#include "modules/perception/common/camera/common/data_provider.h"
#include "modules/perception/common/interface/base_obstacle_detector.h"
#include "modules/perception/common/util.h"


#include "modules/e2e/e2e_interface_base/e2e_frame.h"
#include "modules/e2e/engine/inference_engine.h"
#include "modules/e2e/util/e2e_map.h"

namespace apollo {
namespace perception {
namespace camera {

const std::map<std::string, base::ObjectSubType> kNuScenesName2SubTypeMap = {
    {"car", base::ObjectSubType::CAR},
    {"truck", base::ObjectSubType::TRUCK},
    {"construction_vehicle", base::ObjectSubType::CAR},
    {"bus", base::ObjectSubType::BUS},
    {"trailer", base::ObjectSubType::CAR},
    {"barrier", base::ObjectSubType::UNKNOWN_UNMOVABLE},
    {"motorcycle", base::ObjectSubType::MOTORCYCLIST},
    {"bicycle", base::ObjectSubType::CYCLIST},
    {"pedestrian", base::ObjectSubType::PEDESTRIAN},
    {"traffic_cone", base::ObjectSubType::TRAFFICCONE},
    {"MAX_OBJECT_TYPE", base::ObjectSubType::MAX_OBJECT_TYPE},
};

class E2E {
 public:
  E2E() = default;
  virtual ~E2E() = default;

  virtual bool Init(const E2EInitOptions &options);

  void InitImageSize(const e2e::ModelParam &model_param);

  bool InitTypes(const e2e::ModelParam &model_param);

  bool InitNetwork(const common::ModelInfo& model_info,
                        const std::string& model_root);

  std::shared_ptr<base::Blob<float>> Blob(const std::string& name);
  bool RunEngine();
  
  /**
   * @brief Interface for obstacle detector name
   *
   * @return std::string
   */
  virtual std::string Name() const = 0;

 protected:
  E2EInitOptions options_;
  int height_ = 0;
  int width_ = 0;
  std::vector<base::ObjectSubType> types_;
  e2e::ModelParam model_param_;
  std::shared_ptr<E2EMap> e2e_map_;
  int gpu_id_ = 0;
  std::shared_ptr<InferenceEngine> engine_;

};  // class BaseObstacleDetector

}  // namespace camera
}  // namespace perception
}  // namespace apollo
