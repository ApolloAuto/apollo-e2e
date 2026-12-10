#include <NvInfer.h>
#include <NvInferPlugin.h>
#include <cuda_runtime.h>

#include <new>

namespace flowad_sampling {
using namespace nvinfer1;
constexpr char kPluginName[] = "FlowADProjectSampleAggregate";
constexpr int kLevels = 4;
constexpr int kCameras = 6;
constexpr int kGroups = 8;
constexpr int kChannelsPerGroup = 32;
constexpr int kChannels = kGroups * kChannelsPerGroup;
constexpr int kWarps = 8;
constexpr int kInputCount = kLevels + 4;

struct FeatureLevel {
  const float* data;
  int height;
  int width;
};

struct FeaturePyramid {
  FeatureLevel levels[kLevels];
};

__device__ float ReadPixel(FeatureLevel feat, int camera, int channel,
                           int x, int y) {
  if (static_cast<unsigned>(x) >= static_cast<unsigned>(feat.width) ||
      static_cast<unsigned>(y) >= static_cast<unsigned>(feat.height)) {
    return 0.0F;
  }
  return feat.data[((camera * feat.height + y) * feat.width + x) * kChannels +
                   channel];
}

__device__ float Bilinear(FeatureLevel feat, int camera, int channel,
                          float normalized_x, float normalized_y) {
  // Same pixel-center convention as GridSample(align_corners=0, padding=zeros).
  const float x = ((normalized_x + 1.0F) * feat.width - 1.0F) * 0.5F;
  const float y = ((normalized_y + 1.0F) * feat.height - 1.0F) * 0.5F;
  if (!(x > -1.0F && x < feat.width && y > -1.0F && y < feat.height)) {
    return 0.0F;
  }
  const int x0 = __float2int_rd(x);
  const int y0 = __float2int_rd(y);
  const float left = x0 + 1 - x;
  const float top = y0 + 1 - y;
  const float right = x - x0;
  const float bottom = y - y0;
  return ReadPixel(feat, camera, channel, x0, y0) * left * top +
         ReadPixel(feat, camera, channel, x0 + 1, y0) * right * top +
         ReadPixel(feat, camera, channel, x0, y0 + 1) * left * bottom +
         ReadPixel(feat, camera, channel, x0 + 1, y0 + 1) * right * bottom;
}

// Project homogeneous keypoints into each of the six camera grids.
__global__ void Project(const float* keypoints, const float* projection,
                        const float* image_wh, int samples, float* grid) {
  const int index = blockIdx.x * blockDim.x + threadIdx.x;
  if (index >= kCameras * samples) return;
  const int camera = index / samples;
  const float* point = keypoints + (index % samples) * 3;
  const float* mat = projection + camera * 16;
  float projected[3];
  for (int row = 0; row < 3; ++row) {
    const float* coeff = mat + row * 4;
    projected[row] = coeff[0] * point[0] + coeff[1] * point[1] +
                     coeff[2] * point[2] + coeff[3];
  }
  const float depth = fmaxf(projected[2], 1e-5F);
  grid[index * 2] = (projected[0] / depth / image_wh[camera * 2]) * 2.0F - 1.0F;
  grid[index * 2 + 1] = (projected[1] / depth / image_wh[camera * 2 + 1]) * 2.0F - 1.0F;
}

__global__ void SampleAggregate(FeaturePyramid pyramid, const float* grid,
                                const float* weights, int queries, int points,
                                float* output) {
  const int query = blockIdx.x;
  const int group = blockIdx.y;
  const int channel = group * kChannelsPerGroup + threadIdx.x;
  // A warp reads contiguous channels at the same sample. Its partial sum
  // stays in registers until all of its points have been accumulated.
  float point_sum = 0.0F;
  for (int point = threadIdx.y; point < points; point += kWarps) {
    float level_sum = 0.0F;
    for (int level = 0; level < kLevels; ++level) {
      float camera_sum = 0.0F;
      for (int camera = 0; camera < kCameras; ++camera) {
        const int grid_offset = ((camera * queries + query) * points + point) * 2;
        const int weight_offset =
            ((((query * kCameras + camera) * kLevels + level) * points + point) *
             kGroups) + group;
        const float value = Bilinear(pyramid.levels[level], camera, channel,
                                     grid[grid_offset], grid[grid_offset + 1]);
        camera_sum += value * weights[weight_offset];
      }
      level_sum += camera_sum;
    }
    point_sum += level_sum;
  }
  __shared__ float partial[kWarps][kChannelsPerGroup];
  partial[threadIdx.y][threadIdx.x] = point_sum;
  __syncthreads();
  if (threadIdx.y == 0) {
    for (int warp = 1; warp < kWarps; ++warp) {
      point_sum += partial[warp][threadIdx.x];
    }
    output[query * kChannels + channel] = point_sum;
  }
}

bool ValidLayout(const PluginTensorDesc* input) {
  for (int level = 0; level < kLevels; ++level) {
    const auto& dims = input[level].dims;
    if (dims.nbDims != 4 || dims.d[0] != kCameras || dims.d[1] <= 0 ||
        dims.d[2] <= 0 || dims.d[3] != kChannels) {
      return false;
    }
  }
  const auto& keypoints = input[kLevels].dims;
  const auto& weights = input[kLevels + 1].dims;
  const auto& projection = input[kLevels + 2].dims;
  const auto& image_wh = input[kLevels + 3].dims;
  return keypoints.nbDims == 4 && keypoints.d[0] == 1 && keypoints.d[1] > 0 &&
         keypoints.d[2] > 0 && keypoints.d[3] == 3 && weights.nbDims == 6 &&
         weights.d[0] == 1 && weights.d[1] == keypoints.d[1] &&
         weights.d[2] == kCameras && weights.d[3] == kLevels &&
         weights.d[4] == keypoints.d[2] && weights.d[5] == kGroups &&
         projection.nbDims == 4 && projection.d[0] == 1 && projection.d[1] == kCameras &&
         projection.d[2] == 4 && projection.d[3] == 4 &&
         image_wh.nbDims == 3 && image_wh.d[0] == 1 &&
         image_wh.d[1] == kCameras && image_wh.d[2] == 2;
}

class SamplingPlugin final : public IPluginV2DynamicExt {
 public:
  DimsExprs getOutputDimensions(int, const DimsExprs* inputs, int,
                              IExprBuilder& expr) noexcept override {
    DimsExprs output{};
    output.nbDims = 3;
    output.d[0] = expr.constant(1);
    output.d[1] = inputs[kLevels].d[1];
    output.d[2] = expr.constant(kChannels);
    return output;
  }

  bool supportsFormatCombination(int pos, const PluginTensorDesc* tensors,
                                 int inputs, int outputs) noexcept override {
    return inputs == kInputCount && outputs == 1 &&
           tensors[pos].type == DataType::kFLOAT &&
           tensors[pos].format == TensorFormat::kLINEAR;
  }

  int enqueue(const PluginTensorDesc* desc, const PluginTensorDesc*,
              const void* const* input, void* const* output, void* workspace,
              cudaStream_t stream) noexcept override {
    if (!ValidLayout(desc)) {
      return 1;
    }
    FeaturePyramid pyramid{};
    for (int level = 0; level < kLevels; ++level) {
      pyramid.levels[level] = {static_cast<const float*>(input[level]),
                               desc[level].dims.d[1], desc[level].dims.d[2]};
    }
    const int queries = desc[kLevels].dims.d[1];
    const int points = desc[kLevels].dims.d[2];
    auto* grid = static_cast<float*>(workspace);
    constexpr int kThreads = 256;
    const int blocks = (kCameras * queries * points + kThreads - 1) / kThreads;
    Project<<<blocks, kThreads, 0, stream>>>(
        static_cast<const float*>(input[kLevels]),
        static_cast<const float*>(input[kLevels + 2]),
        static_cast<const float*>(input[kLevels + 3]), queries * points, grid);
    if (cudaPeekAtLastError() != cudaSuccess) return 1;
    SampleAggregate<<<dim3(queries, kGroups), dim3(kChannelsPerGroup, kWarps), 0,
                      stream>>>(pyramid, grid, static_cast<const float*>(input[kLevels + 1]),
                                queries, points, static_cast<float*>(output[0]));
    return cudaPeekAtLastError() == cudaSuccess ? 0 : 1;
  }

  void configurePlugin(const DynamicPluginTensorDesc*, int,
                       const DynamicPluginTensorDesc*, int) noexcept override {}
  size_t getWorkspaceSize(const PluginTensorDesc* desc, int,
                          const PluginTensorDesc*, int) const noexcept override {
    return sizeof(float) * 2 * kCameras * desc[kLevels].dims.d[1] * desc[kLevels].dims.d[2];
  }
  DataType getOutputDataType(int, const DataType*, int) const noexcept override {
    return DataType::kFLOAT;
  }
  IPluginV2DynamicExt* clone() const noexcept override {
    return new (std::nothrow) SamplingPlugin;
  }
  int getNbOutputs() const noexcept override { return 1; }
  int initialize() noexcept override { return 0; }
  void terminate() noexcept override {}
  size_t getSerializationSize() const noexcept override { return 0; }
  void serialize(void*) const noexcept override {}
  void destroy() noexcept override { delete this; }
  const char* getPluginType() const noexcept override { return kPluginName; }
  const char* getPluginVersion() const noexcept override { return "1"; }
  const char* getPluginNamespace() const noexcept override { return ""; }
  void setPluginNamespace(const char*) noexcept override {}
};

class SamplingCreator final : public IPluginCreator {
 public:
  const char* getPluginName() const noexcept override { return kPluginName; }
  const char* getPluginVersion() const noexcept override { return "1"; }
  const PluginFieldCollection* getFieldNames() noexcept override { return &fields_; }
  IPluginV2* createPlugin(const char*, const PluginFieldCollection*) noexcept override {
    return new (std::nothrow) SamplingPlugin;
  }
  IPluginV2* deserializePlugin(const char*, const void*, size_t length) noexcept override {
    return length == 0 ? new (std::nothrow) SamplingPlugin : nullptr;
  }
  const char* getPluginNamespace() const noexcept override { return ""; }
  void setPluginNamespace(const char*) noexcept override {}

 private:
  PluginFieldCollection fields_{0, nullptr};
};

}  // namespace flowad_sampling

using flowad_sampling::SamplingCreator;
REGISTER_TENSORRT_PLUGIN(SamplingCreator);
