/******************************************************************************
 * Copyright 2026 The Apollo Authors. All Rights Reserved.
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 *****************************************************************************/
#include "modules/e2e/planners/flowad/e2e_base/flowad_planner.h"

#include <chrono>
#include <cstdlib>

#include "cyber/common/log.h"
#include "cyber/plugin_manager/plugin_manager.h"
#include "modules/e2e/planners/flowad/inference/flowad_spec.h"

namespace apollo {
namespace perception {
namespace camera {
namespace {

const char* EnvOrNull(const char* name) {
  const char* value = std::getenv(name);
  return value == nullptr || value[0] == '\0' ? nullptr : value;
}

}  // namespace

FlowADPlanner::~FlowADPlanner() = default;

bool FlowADPlanner::Init(const E2EInitOptions& options,
                         const E2ERuntimeOptions&) {
  gpu_id_ = options.gpu_id;
  if (!model_config_.Load(options, gpu_id_)) {
    return false;
  }
  engine_ = model_config_.engine();
  const char* gpu_timing = EnvOrNull("APOLLO_E2E_GPU_TIMING");
  const bool gpu_timing_enabled = gpu_timing != nullptr && gpu_timing[0] != '0';
  if (!input_.Init(gpu_timing_enabled)) {
    return false;
  }
  decoder_.Init(model_config_.types(), model_config_.score_threshold());
  initialized_ = true;
  AINFO << "FlowAD stage2 adapter initialized; model="
        << model_config_.model_path() << " input=" << flowad::kModelWidth
        << "x" << flowad::kModelHeight << " crop_y=" << flowad::kCropY
        << " score_threshold=" << model_config_.score_threshold();
  return true;
}

E2EModelInputSpec FlowADPlanner::InputSpec() const {
  E2EModelInputSpec spec;
  spec.num_cameras = flowad::kNumCameras;
  spec.resize_w = flowad::kModelWidth;
  spec.resize_h = flowad::kResizedHeight;
  spec.crop_y = flowad::kCropY;
  spec.crop_w = flowad::kModelWidth;
  spec.crop_h = flowad::kModelHeight;
  return spec;
}

bool FlowADPlanner::Step(const E2EObservation& observation,
                         E2EPlanOutput* output) {
  if (output == nullptr) return false;
  *output = E2EPlanOutput();
  if (!initialized_ || engine_ == nullptr || observation.frame == nullptr ||
      observation.localization == nullptr) {
    temporal_state_.Invalidate();
    return false;
  }
  const auto pack_start = std::chrono::steady_clock::now();
  base::Blob<float>* image = engine_->Blob("img").get();
  if (!input_.PackImages(*observation.frame, image)) {
    temporal_state_.Invalidate();
    return false;
  }
  const auto image_end = std::chrono::steady_clock::now();
  if (!temporal_state_.PackMetadata(observation, input_.lidar2img(),
                                    engine_.get())) {
    temporal_state_.Invalidate();
    return false;
  }
  const auto metadata_end = std::chrono::steady_clock::now();
  pack_timing_ = PlanTimingInfo();
  pack_timing_.image_pack_wall_ms =
      std::chrono::duration<double, std::milli>(image_end - pack_start).count();
  pack_timing_.metadata_pack_wall_ms =
      std::chrono::duration<double, std::milli>(metadata_end - image_end)
          .count();

  if (!RunInference(observation, output)) {
    // A failed state copy may have updated only part of the bank. The next
    // metadata pack clears the entire state rather than reusing a mixture.
    temporal_state_.Invalidate();
    return false;
  }
  temporal_state_.CommitFrame(observation);
  output->agent_future_dt_s = flowad::kAgentFutureDtS;
  output->agent_future_points = flowad::kAgentFuturePoints;
  return true;
}

bool FlowADPlanner::RunInference(const E2EObservation& observation,
                                 E2EPlanOutput* output) {
  const auto t0 = std::chrono::steady_clock::now();
  if (!engine_->Infer()) {
    AERROR << "FlowAD: inference enqueue failed";
    return false;
  }
  const auto t_enqueue = std::chrono::steady_clock::now();
  if (!engine_->Synchronize()) {
    AERROR << "FlowAD: inference completion failed on backend stream";
    return false;
  }
  const auto t_sync = std::chrono::steady_clock::now();
  decoder_.SetDiagnosticTimestamp(observation.frame->timestamp);
  if (!decoder_.Decode(engine_.get(), observation.command,
                       temporal_state_.reset_for_frame(), output)) {
    AERROR << "FlowAD: output decode failed";
    return false;
  }
  const auto t_decode = std::chrono::steady_clock::now();
  if (!temporal_state_.CopyStateToInputs(engine_.get())) {
    return false;
  }
  output->command = observation.command;
  output->timing = pack_timing_;
  output->timing.preprocess_ms =
      pack_timing_.image_pack_wall_ms + pack_timing_.metadata_pack_wall_ms;
  output->timing.engine_enqueue_wall_ms =
      std::chrono::duration<double, std::milli>(t_enqueue - t0).count();
  output->timing.gpu_completion_wait_ms =
      std::chrono::duration<double, std::milli>(t_sync - t_enqueue).count();
  output->timing.output_fetch_wall_ms =
      std::chrono::duration<double, std::milli>(t_decode - t_sync).count();
  output->timing.decode_wall_ms = output->timing.output_fetch_wall_ms;
  output->timing.infer_ms =
      std::chrono::duration<double, std::milli>(t_sync - t0).count();
  output->timing.postprocess_ms = output->timing.output_fetch_wall_ms;
#if USE_GPU == 1
  if (input_.timing_enabled()) {
    float elapsed = 0.0f;
    if (input_.PackElapsedMs(&elapsed)) {
      output->timing.image_pack_gpu_ms = elapsed;
    }
  }
#endif
  return true;
}

}  // namespace camera
}  // namespace perception
}  // namespace apollo

CYBER_PLUGIN_MANAGER_REGISTER_PLUGIN(apollo::perception::camera::FlowADPlanner,
                                     apollo::perception::camera::BaseE2EModel)
