// Copyright 2026 The Apollo Authors. All Rights Reserved.
// Licensed under the Apache License, Version 2.0.
#include "modules/e2e/planners/common/image_preprocess_gpu.h"

namespace apollo {
namespace perception {
namespace camera {
namespace {

__global__ void NormalizeRgbKernel(const uint8_t* pixels, int height, int width,
                                   std::size_t row_stride, int pad_height,
                                   int pad_width, float3 mean, float3 inv_std,
                                   float* chw, bool bgr_input) {
  const int plane = pad_height * pad_width;
  const int i = blockIdx.x * blockDim.x + threadIdx.x;
  if (i >= plane) {
    return;
  }
  const int row = i / pad_width;
  const int col = i % pad_width;
  if (row >= height || col >= width) {
    chw[i] = 0.0f;
    chw[plane + i] = 0.0f;
    chw[2 * plane + i] = 0.0f;
    return;
  }
  const uint8_t* pixel = pixels + row * row_stride + col * 3;
  // Explicit round-to-nearest operations preserve the CPU reference's two
  // float32 rounding steps even when the CUDA toolchain enables fast math.
  const int red = bgr_input ? 2 : 0;
  const int blue = bgr_input ? 0 : 2;
  chw[i] = __fmul_rn(__fsub_rn(static_cast<float>(pixel[red]), mean.x), inv_std.x);
  chw[plane + i] =
      __fmul_rn(__fsub_rn(static_cast<float>(pixel[1]), mean.y), inv_std.y);
  chw[2 * plane + i] =
      __fmul_rn(__fsub_rn(static_cast<float>(pixel[blue]), mean.z), inv_std.z);
}

}  // namespace

cudaError_t NormalizeImageGpu(const uint8_t* pixels, int height, int width,
                              std::size_t row_stride, int pad_height,
                              int pad_width, const float mean[3],
                              const float inv_std[3], float* chw,
                              bool bgr_input) {
  if (pixels == nullptr || chw == nullptr || mean == nullptr || inv_std == nullptr ||
      height <= 0 || width <= 0 || pad_height < height || pad_width < width ||
      row_stride < static_cast<std::size_t>(width) * 3) {
    return cudaErrorInvalidValue;
  }
  const int pixel_count = pad_height * pad_width;
  NormalizeRgbKernel<<<(pixel_count + 255) / 256, 256>>>(
      pixels, height, width, row_stride, pad_height, pad_width,
      make_float3(mean[0], mean[1], mean[2]),
      make_float3(inv_std[0], inv_std[1], inv_std[2]), chw, bgr_input);
  return cudaGetLastError();
}

}  // namespace camera
}  // namespace perception
}  // namespace apollo
