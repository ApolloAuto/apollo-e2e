// Numerical regression only; this does not validate detection recall.
#include <cstdint>
#include <cstring>
#include <iostream>
#include <stdexcept>
#include <vector>

#include "modules/e2e/planners/common/image_preprocess_gpu.h"

namespace {
void Check(cudaError_t status) {
  if (status != cudaSuccess) {
    throw std::runtime_error(cudaGetErrorString(status));
  }
}

template <typename T>
struct DeviceBuffer {
  explicit DeviceBuffer(std::size_t count) {
    Check(cudaMalloc(reinterpret_cast<void**>(&ptr), count * sizeof(T)));
  }
  ~DeviceBuffer() { cudaFree(ptr); }
  T* ptr = nullptr;
};

void Compare(int height, int width, int pad_height, int pad_width,
             int stride_extra, int seed) {
  const std::size_t stride = width * 3 + stride_extra;
  std::vector<uint8_t> rgb(height * stride);
  for (std::size_t i = 0; i < rgb.size(); ++i) {
    rgb[i] = static_cast<uint8_t>(i * 37 + seed * 19);
  }
  const int plane = pad_height * pad_width;
  // Guard region detects writes past the CHW tensor.
  std::vector<float> expected(3 * plane + 32, 1234.0f);
  const float means[3] = {123.675f, 116.28f, 103.53f};
  const float inv_std[3] = {1.0f / 58.395f, 1.0f / 57.12f, 1.0f / 57.375f};
  for (int c = 0; c < 3; ++c) {
    for (int y = 0; y < pad_height; ++y) {
      for (int x = 0; x < pad_width; ++x) {
        float value = 0.0f;
        if (y < height && x < width) {
          // Separate rounding steps of the original float32 CPU expression.
          volatile float shifted =
              static_cast<float>(rgb[y * stride + x * 3 + c]) - means[c];
          value = shifted * inv_std[c];
        }
        expected[c * plane + y * pad_width + x] = value;
      }
    }
  }
  DeviceBuffer<uint8_t> src(rgb.size());
  DeviceBuffer<float> dst(expected.size());
  std::vector<float> actual(expected.size(), 1234.0f);
  Check(cudaMemcpy(src.ptr, rgb.data(), rgb.size(), cudaMemcpyHostToDevice));
  Check(cudaMemcpy(dst.ptr, actual.data(), actual.size() * sizeof(float),
                   cudaMemcpyHostToDevice));
  Check(apollo::perception::camera::NormalizeImageGpu(
      src.ptr, height, width, stride, pad_height, pad_width, means, inv_std,
      dst.ptr));
  Check(cudaMemcpy(actual.data(), dst.ptr, actual.size() * sizeof(float),
                   cudaMemcpyDeviceToHost));
  if (std::memcmp(actual.data(), expected.data(),
                  expected.size() * sizeof(float)) != 0) {
    throw std::runtime_error("GPU normalization/padding differs from CPU");
  }
  if (apollo::perception::camera::NormalizeImageGpu(
          src.ptr, height, width, width * 3 - 1, pad_height, pad_width,
          means, inv_std, dst.ptr) != cudaErrorInvalidValue ||
      apollo::perception::camera::NormalizeImageGpu(
          src.ptr, height, width, stride, height - 1, pad_width,
          means, inv_std, dst.ptr) != cudaErrorInvalidValue) {
    throw std::runtime_error("invalid image geometry accepted");
  }
}
}  // namespace

int main() {
  try {
    Check(cudaSetDevice(0));
    for (int camera = 0; camera < 6; ++camera) {
      Compare(360, 640, 384, 640, 0, camera);  // deployed input geometry
    }
    Compare(31, 35, 32, 64, 7, 9);  // row stride, right and bottom padding
    Compare(32, 64, 32, 64, 0, 3);  // no padding
    Compare(1, 1, 32, 32, 5, 0);    // mostly padding, launch boundary
  } catch (const std::exception& e) {
    std::cerr << "FAIL: " << e.what() << '\n';
    return 1;
  }
  std::cout << "PASS: GPU image preprocessing is bit-identical to CPU; "
               "padding, stride, guard and invalid-geometry cases passed\n";
  return 0;
}
