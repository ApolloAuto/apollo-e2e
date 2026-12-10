/******************************************************************************
 * Copyright 2023 The Apollo Authors. All Rights Reserved.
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
#include "modules/e2e/planners/vad/e2e_base/e2e.h"

#include <map>
#include <vector>

#include "cyber/common/file.h"
#include "cyber/common/log.h"

namespace apollo {
namespace perception {
namespace camera {

void E2E::InitImageSize(const e2e::ModelParam &model_param) {
  // resize
  auto resize = model_param.resize();
  if (resize.width() == 0 && resize.height() == 0) {
    width_ = options_.image_width * resize.fx();
    height_ = options_.image_height * resize.fy();
  } else {
    width_ = resize.width();
    height_ = resize.height();
  }

  AINFO << "height=" << height_ << ", "
        << "width=" << width_;
}

bool E2E::InitTypes(const e2e::ModelParam &model_param) {
  for (const auto &class_name : model_param.info().class_names()) {
    if (kNuScenesName2SubTypeMap.find(class_name) !=
        kNuScenesName2SubTypeMap.end()) {
      types_.push_back(kNuScenesName2SubTypeMap.at(class_name));
    } else {
      AERROR << "Unsupported subtype type!" << class_name;
      return false;
    }
  }
  return true;
}

bool E2E::InitNetwork(const common::ModelInfo& model_info,
                                       const std::string& model_root) {
  engine_ = CreateInferenceEngine(model_info, model_root, gpu_id_);
  return engine_ != nullptr;
}

std::shared_ptr<base::Blob<float>> E2E::Blob(const std::string& name) {
  return engine_ == nullptr ? nullptr : engine_->Blob(name);
}

bool E2E::RunEngine() {
  return engine_ != nullptr && engine_->Infer();
}

bool E2E::Init(const E2EInitOptions &options) {
  options_ = options;

  std::string config_file =
      GetConfigFile(options_.config_path, options_.config_file);
  AERROR << "config_file: " << config_file;
  if (!cyber::common::GetProtoFromFile(config_file, &model_param_)) {
    AERROR << "Read model param failed!";
    return false;
  }

  if (!InitTypes(model_param_)) {
    return false;
  }
  InitImageSize(model_param_);
  if (width_ <= 0 || height_ <= 0) {
    AERROR << "VAD requires positive resize dimensions in its model config";
    return false;
  }
  e2e_map_ = std::make_shared<E2EMap>();

  const auto &model_info = model_param_.info();
  // Weights live with the plugin, not under perception/data/models.
  const std::string local_model = "modules/e2e/planners/vad/model";
  const std::string local_file = cyber::common::GetAbsolutePath(
      local_model, model_info.proto_file().file());
  std::string model_path = local_model;
  if (!cyber::common::PathExists(local_file)) {
    model_path = GetModelPath(model_info.name());
    AINFO << "Local VAD onnx missing, fallback model path: " << model_path;
  } else {
    AINFO << "VAD onnx directory: " << local_model;
  }
  if (!InitNetwork(model_param_.info(), model_path)) {
    AERROR << "Init network failed!";
    return false;
  }
  return true;
}

}  // namespace camera
}  // namespace perception
}  // namespace apollo
