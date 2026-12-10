/******************************************************************************
 * Copyright 2026 The Apollo Authors. All Rights Reserved.
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 *****************************************************************************/
#include "modules/e2e/planners/flowad/inference/flowad_model_config.h"

#include <cmath>
#include <cstdlib>
#include <string>

#include "cyber/common/file.h"
#include "cyber/common/log.h"
#include "modules/e2e/planners/flowad/inference/flowad_spec.h"
#include "modules/perception/common/util.h"

namespace apollo {
namespace perception {
namespace camera {
namespace {

const char* EnvOrNull(const char* name) {
  const char* value = std::getenv(name);
  return value == nullptr || value[0] == '\0' ? nullptr : value;
}

std::string DirName(const std::string& path) {
  const size_t slash = path.find_last_of('/');
  return slash == std::string::npos ? std::string(".")
                                    : path.substr(0, slash);
}

std::string BaseName(const std::string& path) {
  const size_t slash = path.find_last_of('/');
  return slash == std::string::npos ? path : path.substr(slash + 1);
}

}  // namespace

bool FlowADModelConfig::Load(const E2EInitOptions& options, int gpu_id) {
  if (!LoadProto(options) || !LoadClasses()) {
    return false;
  }
  LoadScoreThreshold();
  if (!ResolveModelPath()) {
    return false;
  }
  auto* info = model_param_.mutable_info();
  const std::string model_root = DirName(model_path_);
  const std::string model_file = BaseName(model_path_);
  info->mutable_proto_file()->set_file(model_file);
  info->mutable_weight_file()->set_file(model_file);
  // FlowAD reuses the same device bindings on each frame. Keep the backend
  // override for debugging capture failures and comparing enqueue latency.
  if (EnvOrNull("APOLLO_ONNX_TRT_CUDA_GRAPH") == nullptr) {
    setenv("APOLLO_ONNX_TRT_CUDA_GRAPH", "1", 1);
  }
  engine_ = CreateInferenceEngine(*info, model_root, gpu_id);
  if (engine_ == nullptr) {
    AERROR << "FlowAD: TensorRT engine initialization failed for "
           << model_path_;
    return false;
  }
  return true;
}

bool FlowADModelConfig::LoadProto(const E2EInitOptions& options) {
  const std::string config_file = apollo::perception::GetConfigFile(
      options.config_path, options.config_file);
  if (config_file.empty() ||
      !cyber::common::GetProtoFromFile(config_file, &model_param_)) {
    AERROR << "FlowAD: failed to read model config " << config_file;
    return false;
  }
  if (!model_param_.has_info()) {
    AERROR << "FlowAD: model config has no info";
    return false;
  }
  return true;
}

bool FlowADModelConfig::LoadClasses() {
  types_.clear();
  for (const std::string& name : model_param_.info().class_names()) {
    if (name == "car") {
      types_.push_back(base::ObjectSubType::CAR);
    } else if (name == "truck" || name == "construction_vehicle" ||
               name == "trailer") {
      // Apollo has no construction-vehicle/trailer subtype; both are rigid
      // large vehicles, so they share TRUCK and stay in the vehicle group.
      types_.push_back(base::ObjectSubType::TRUCK);
    } else if (name == "bus") {
      types_.push_back(base::ObjectSubType::BUS);
    } else if (name == "barrier") {
      types_.push_back(base::ObjectSubType::UNKNOWN_UNMOVABLE);
    } else if (name == "motorcycle") {
      types_.push_back(base::ObjectSubType::MOTORCYCLIST);
    } else if (name == "bicycle") {
      types_.push_back(base::ObjectSubType::CYCLIST);
    } else if (name == "pedestrian") {
      types_.push_back(base::ObjectSubType::PEDESTRIAN);
    } else if (name == "traffic_cone") {
      types_.push_back(base::ObjectSubType::TRAFFICCONE);
    } else {
      AERROR << "FlowAD: unsupported class name " << name;
      return false;
    }
  }
  if (static_cast<int>(types_.size()) != flowad::kNumClasses) {
    AERROR << "FlowAD: expected " << flowad::kNumClasses << " classes, got "
           << types_.size();
    return false;
  }
  return true;
}

void FlowADModelConfig::LoadScoreThreshold() {
  score_threshold_ = model_param_.has_score_threshold()
                         ? model_param_.score_threshold()
                         : 0.3f;
  if (const char* env = EnvOrNull("APOLLO_E2E_SCORE_THR")) {
    char* end = nullptr;
    const float value = std::strtof(env, &end);
    if (end != env && std::isfinite(value) && value >= 0.0f && value <= 1.0f) {
      score_threshold_ = value;
    }
  }
}

bool FlowADModelConfig::ResolveModelPath() {
  model_path_.clear();
  if (const char* env = EnvOrNull("APOLLO_FLOWAD_ONNX")) {
    model_path_ = env;
    AWARN << "FlowAD: explicit experimental model override: " << model_path_;
  } else {
    const std::string& model_file = model_param_.info().proto_file().file();
    if (model_file.empty()) {
      AERROR << "FlowAD: model config has no ONNX filename";
      return false;
    }
    const std::string model_rel = cyber::common::GetAbsolutePath(
        "modules/e2e/planners/flowad/model", model_file);
    const char* distribution = EnvOrNull("APOLLO_DISTRIBUTION_HOME");
    model_path_ = cyber::common::GetAbsolutePath(
        std::string(distribution == nullptr ? "/opt/apollo/neo" : distribution) +
            "/share", model_rel);
    if (!cyber::common::PathExists(model_path_)) {
      const char* workspace = EnvOrNull("APOLLO_ENV_WORKROOT");
      const char* apollo_home = EnvOrNull("APOLLO_HOME");
      const std::string root = workspace != nullptr   ? workspace
                               : apollo_home != nullptr ? apollo_home
                                                        : ".";
      const auto source_model = cyber::common::GetAbsolutePath(root, model_rel);
      if (cyber::common::PathExists(source_model)) {
        model_path_ = source_model;
      }
    }
  }
  if (!cyber::common::PathExists(model_path_)) {
    AERROR << "FlowAD ONNX is missing: " << model_path_
           << "; install the configured model or set APOLLO_FLOWAD_ONNX.";
    return false;
  }
  // Keep the workspace limit used by the verified standalone build. This is
  // a deployment default, not proof that earlier ForeignNode failures were OOM.
  if (EnvOrNull("APOLLO_ONNX_TRT_WORKSPACE_MB") == nullptr) {
    setenv("APOLLO_ONNX_TRT_WORKSPACE_MB", "8192", 0);
  }
  return true;
}

}  // namespace camera
}  // namespace perception
}  // namespace apollo
