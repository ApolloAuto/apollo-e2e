/******************************************************************************
 * Copyright 2026 The Apollo Authors. All Rights Reserved.
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 *****************************************************************************/
#pragma once

#include <memory>
#include <string>
#include <vector>

#include "modules/e2e/e2e_interface_base/base_e2e_model.h"
#include "modules/e2e/engine/inference_engine.h"
#include "modules/e2e/proto/model_param.pb.h"
#include "modules/perception/common/base/object_types.h"

namespace apollo {
namespace perception {
namespace camera {

// What the model package supplies: class order and threshold from
// flowad.pb.txt, the folded ONNX location, and the inference engine. Tensor
// layout, temporal state and decode semantics stay in the other FlowAD units.
class FlowADModelConfig {
 public:
  FlowADModelConfig() = default;
  ~FlowADModelConfig() = default;

  bool Load(const E2EInitOptions& options, int gpu_id);

  const std::vector<base::ObjectSubType>& types() const { return types_; }
  float score_threshold() const { return score_threshold_; }
  const std::string& model_path() const { return model_path_; }
  std::shared_ptr<InferenceEngine> engine() const { return engine_; }

 private:
  bool LoadProto(const E2EInitOptions& options);
  bool LoadClasses();
  void LoadScoreThreshold();
  bool ResolveModelPath();

  e2e::ModelParam model_param_;
  std::vector<base::ObjectSubType> types_;
  std::string model_path_;
  float score_threshold_ = 0.3f;
  std::shared_ptr<InferenceEngine> engine_;
};

}  // namespace camera
}  // namespace perception
}  // namespace apollo
