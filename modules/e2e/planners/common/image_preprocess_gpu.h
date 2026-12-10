// Copyright 2026 The Apollo Authors. All Rights Reserved.
// Licensed under the Apache License, Version 2.0.
#pragma once

#include <cstddef>
#include <cstdint>

#include <cuda_runtime_api.h>

namespace apollo {
namespace perception {
namespace camera {

// RGB/BGR uint8 HWC -> normalized float32 CHW directly on the device. Padding
// is zero AFTER normalization, matching the model's existing CPU packing path.
// Passing bgr_input=true avoids DataProvider's full-frame BGR->RGB scratch copy.
// Pointers must belong to the current CUDA device. The caller owns ordering
// with image production and inference; this launch uses the legacy default
// stream, as do DataProvider's image operations.
cudaError_t NormalizeImageGpu(const uint8_t* pixels, int height, int width,
                              std::size_t row_stride, int pad_height,
                              int pad_width, const float mean[3],
                              const float inv_std[3], float* chw,
                              bool bgr_input = false);

}  // namespace camera
}  // namespace perception
}  // namespace apollo
