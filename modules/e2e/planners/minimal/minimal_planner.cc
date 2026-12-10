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

#include <cmath>
#include <filesystem>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "cyber/common/file.h"
#include "cyber/common/log.h"
#include "cyber/plugin_manager/plugin_manager.h"
#include "modules/e2e/e2e_interface_base/base_e2e_model.h"
#include "modules/e2e/engine/inference_engine.h"
#include "modules/e2e/pipeline/plan_contract.h"
#include "modules/e2e/proto/model_param.pb.h"
#include "modules/perception/common/util.h"

namespace apollo {
namespace perception {
namespace camera {
namespace {

constexpr char kSpeedInput[] = "ego_speed";
constexpr char kWaypointsOutput[] = "ego_waypoints";
constexpr int kWaypointCount = 2;
constexpr double kWaypointDt = 0.5;

}  // namespace

class MinimalPlanner final : public BaseE2EModel {
 public:
  bool Init(const E2EInitOptions& options, const E2ERuntimeOptions&) override;
  E2EModelInputSpec InputSpec() const override;
  bool Step(const E2EObservation& observation, E2EPlanOutput* output) override;
  std::string Name() const override { return "MinimalPlanner"; }

 private:
  std::shared_ptr<InferenceEngine> engine_;
  std::shared_ptr<base::Blob<float>> speed_;
  std::shared_ptr<base::Blob<float>> waypoints_;
};

bool MinimalPlanner::Init(const E2EInitOptions& options,
                          const E2ERuntimeOptions&) {
  const auto config_file =
      GetConfigFile(options.config_path, options.config_file);
  e2e::ModelParam config;
  if (!cyber::common::GetProtoFromFile(config_file, &config) ||
      !config.has_info()) {
    AERROR << Name() << ": cannot read ModelParam from " << config_file;
    return false;
  }
  const auto& info = config.info();
  if (info.framework() != common::Onnx || info.proto_file().file().empty() ||
      info.inputs_size() != 1 || info.outputs_size() != 1) {
    AERROR << Name() << ": expected one ONNX file, one input and one output";
    return false;
  }

  // Resolve the ONNX relative to ModelParam, so the pair can move together.
  const auto model_root = std::filesystem::path(config_file).parent_path();
  const auto onnx_path =
      cyber::common::GetAbsolutePath(model_root.string(),
                                    info.proto_file().file());
  if (!cyber::common::PathExists(onnx_path)) {
    AERROR << Name() << ": ONNX file is missing: " << onnx_path;
    return false;
  }
  auto engine =
      CreateInferenceEngine(info, model_root.string(), options.gpu_id);
  if (!engine) {
    AERROR << Name() << ": engine init failed for " << onnx_path;
    return false;
  }
  auto speed = engine->Blob(kSpeedInput);
  auto waypoints = engine->Blob(kWaypointsOutput);
  const std::vector<int> output_shape{1, kWaypointCount, 2};
  if (!speed || speed->shape() != std::vector<int>{1, 1, 1} ||
      !waypoints || waypoints->shape() != output_shape) {
    AERROR << Name()
           << ": expected ego_speed [1,1,1] and ego_waypoints [1,2,2]";
    return false;
  }
  engine_ = std::move(engine);
  speed_ = std::move(speed);
  waypoints_ = std::move(waypoints);
  return true;
}

E2EModelInputSpec MinimalPlanner::InputSpec() const {
  // E2EComponent still needs a camera trigger. The demo ONNX uses only speed.
  E2EModelInputSpec spec;
  spec.num_cameras = 1;
  spec.resize_w = spec.crop_w = 640;
  spec.resize_h = spec.crop_h = 360;
  return spec;
}

bool MinimalPlanner::Step(const E2EObservation& observation,
                          E2EPlanOutput* output) {
  if (!engine_ || !output || !observation.chassis ||
      !observation.chassis->has_speed_mps() ||
      !std::isfinite(observation.chassis->speed_mps())) {
    AERROR << Name()
           << ": Step requires an initialized engine and chassis speed";
    return false;
  }

  // Pack E2EObservation -> named ONNX input.
  speed_->mutable_cpu_data()[0] = observation.chassis->speed_mps();
  if (!engine_->Infer() || !engine_->Synchronize()) {
    AERROR << Name() << ": inference or synchronization failed";
    return false;
  }

  // Decode the [1, 2, 2] output. Each row is an absolute ego FLU (x, y)
  // position in meters. A model that outputs offsets must accumulate them.
  E2EPlanOutput decoded;
  decoded.command = observation.command;
  decoded.agent_future_dt_s = kWaypointDt;
  decoded.agent_future_points = kWaypointCount;
  const float* xy = waypoints_->cpu_data();
  for (int i = 0; i < kWaypointCount; ++i) {
    auto* point = decoded.ego_plan.add_trajectory_point();
    point->mutable_path_point()->set_x(xy[2 * i]);
    point->mutable_path_point()->set_y(xy[2 * i + 1]);
    point->set_relative_time((i + 1) * kWaypointDt);
  }
  if (!ValidE2EPlanOutput(decoded)) {
    AERROR << Name() << ": invalid decoded plan";
    return false;
  }
  *output = std::move(decoded);
  return true;
}

}  // namespace camera
}  // namespace perception
}  // namespace apollo

CYBER_PLUGIN_MANAGER_REGISTER_PLUGIN(apollo::perception::camera::MinimalPlanner,
                                     apollo::perception::camera::BaseE2EModel)
