/******************************************************************************
 * Copyright 2026 The Apollo Authors. All Rights Reserved.
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 *****************************************************************************/
#pragma once

#include <array>
#include <string>
#include <vector>

#include "modules/e2e/e2e_interface_base/base_e2e_model.h"
#include "modules/e2e/engine/inference_engine.h"
#include "modules/perception/common/base/object_types.h"

namespace apollo {
namespace perception {
namespace camera {

// Turns FlowAD's sparse query tensors into the decoded result contract:
// Apollo sensor-FLU objects with absolute futures, and an absolute ego plan.
// Reads the network output only; it owns no input packing and no state.
class FlowADDecoder {
 public:
  FlowADDecoder() = default;
  ~FlowADDecoder() = default;

  void Init(const std::vector<base::ObjectSubType>& types,
            float score_threshold);

  // Diagnostics only: tags the optional decode dump with the camera frame
  // timestamp so a frame can be compared with the recorded image.
  void SetDiagnosticTimestamp(double timestamp) {
    diagnostic_timestamp_ = timestamp;
  }

  bool Decode(InferenceEngine* engine, TurnType command, bool state_reset,
              E2EPlanOutput* output);

 private:
  bool DecodeObjects(InferenceEngine* engine, E2EPlanOutput* output);
  bool DecodePlan(InferenceEngine* engine, TurnType command,
                  E2EPlanOutput* output) const;

  // Last-frame proposal statistics are diagnostics only; they do not alter
  // publication or safety filtering.
  std::array<int, 6> last_score_bins_{};
  std::array<int, 6> last_class_score_bins_{};
  std::array<int, 10> last_class_counts_{};
  int last_finite_boxes_ = 0;
  int last_class_pass_ = 0;
  int last_fused_pass_ = 0;
  std::string decode_dump_path_;
  double diagnostic_timestamp_ = -1.0;

  std::vector<base::ObjectSubType> types_;
  float score_threshold_ = 0.3f;
  int decoded_frames_ = 0;
};

}  // namespace camera
}  // namespace perception
}  // namespace apollo
