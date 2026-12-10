/******************************************************************************
 * Copyright 2026 The Apollo Authors. All Rights Reserved.
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 *****************************************************************************/
#pragma once

#include <array>

#if USE_GPU == 1
#include <cuda_runtime_api.h>
#endif

#include "modules/e2e/e2e_interface_base/e2e_frame.h"
#include "modules/perception/common/base/blob.h"

namespace apollo {
namespace perception {
namespace camera {

// FlowAD camera input owns the rig-specific calibration and the image path.
// The calibration comes from the generated flowad_rig_calibration.h
// (tools/rig_from_nuscenes.py) and is transformed into the same 704x256 crop
// consumed by img, so projection_mat and pixels cannot silently drift apart.
class FlowADInput {
 public:
  FlowADInput() = default;
  ~FlowADInput();

  bool Init(bool timing_enabled);
  bool PackImages(const CameraFrame& frame, base::Blob<float>* image);

  const std::array<float, 96>& lidar2img() const { return lidar2img_; }
  bool timing_enabled() const { return timing_enabled_; }
  // Returns false when timing was not enabled or the events are unavailable.
  bool PackElapsedMs(float* elapsed_ms) const;

 private:
  void LoadCalibration();

  std::array<float, 96> lidar2img_{};
#if USE_GPU == 1
  cudaEvent_t image_start_ = nullptr;
  cudaEvent_t image_stop_ = nullptr;
#endif
  bool timing_enabled_ = false;
};

}  // namespace camera
}  // namespace perception
}  // namespace apollo
