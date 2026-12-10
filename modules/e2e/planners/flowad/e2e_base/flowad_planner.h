/******************************************************************************
 * Copyright 2026 The Apollo Authors. All Rights Reserved.
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 *****************************************************************************/
#pragma once

#include <memory>
#include <string>

#include "modules/e2e/e2e_interface_base/base_e2e_model.h"
#include "modules/e2e/engine/inference_engine.h"
#include "modules/e2e/planners/flowad/decoder/flowad_decoder.h"
#include "modules/e2e/planners/flowad/input/flowad_input.h"
#include "modules/e2e/planners/flowad/inference/flowad_model_config.h"
#include "modules/e2e/planners/flowad/state/flowad_temporal_state.h"

namespace apollo {
namespace perception {
namespace camera {

// FlowAD stage2 adapter. Unlike the legacy VAD adapter, this model owns an
// explicit SparseDrive instance bank/queue state and emits FlowAD's absolute
// sparse boxes and six-step ego plan.
//
// The planner is only orchestration: model/config (FlowADModelConfig),
// camera input and rig calibration (FlowADInput), pose/timestamp + bank
// state (FlowADTemporalState), and decode (FlowADDecoder). Each is
// FlowAD-specific and replaces nothing in VAD; this class must stay readable
// as the frame order in Step().
class FlowADPlanner : public BaseE2EModel {
 public:
  FlowADPlanner() = default;
  ~FlowADPlanner() override;

  bool Init(const E2EInitOptions& options,
            const E2ERuntimeOptions& runtime) override;
  bool Step(const E2EObservation& observation,
            E2EPlanOutput* output) override;
  E2EModelInputSpec InputSpec() const override;
  std::string Name() const override { return "FlowADPlanner"; }

 private:
  // Enqueue, wait for completion, decode, and feed the bank back. Does not
  // pack inputs and does not commit the temporal anchor.
  bool RunInference(const E2EObservation& observation, E2EPlanOutput* output);

  FlowADModelConfig model_config_;
  FlowADInput input_;
  FlowADTemporalState temporal_state_;
  FlowADDecoder decoder_;
  std::shared_ptr<InferenceEngine> engine_;
  int gpu_id_ = 0;
  bool initialized_ = false;
  PlanTimingInfo pack_timing_;
};

}  // namespace camera
}  // namespace perception
}  // namespace apollo
