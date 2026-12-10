#include <NvInfer.h>
#include <NvInferPlugin.h>
#include <NvOnnxParser.h>
#include <cuda_runtime_api.h>

#include <fstream>
#include <iostream>
#include <memory>

namespace {
using namespace nvinfer1;

class Logger final : public ILogger {
 public:
  void log(Severity severity, const char* message) noexcept override {
    if (severity <= Severity::kWARNING) {
      std::cerr << message << '\n';
    }
  }
};
}  // namespace

int main(int argc, char** argv) {
  if (argc != 3) {
    std::cerr << "Usage: build_engine MODEL.onnx ENGINE\n";
    return 2;
  }
  Logger logger;
  if (const auto error = cudaSetDevice(0); error != cudaSuccess) {
    std::cerr << cudaGetErrorString(error) << '\n';
    return 1;
  }
  initLibNvInferPlugins(&logger, "");
  std::unique_ptr<IBuilder> builder(createInferBuilder(logger));
  if (!builder) return 1;
  std::unique_ptr<INetworkDefinition> network(builder->createNetworkV2(
      1U << static_cast<unsigned>(NetworkDefinitionCreationFlag::kEXPLICIT_BATCH)));
  std::unique_ptr<IBuilderConfig> config(builder->createBuilderConfig());
  if (!network || !config) return 1;
  std::unique_ptr<nvonnxparser::IParser> parser(
      nvonnxparser::createParser(*network, logger));
  if (!parser || !parser->parseFromFile(
                     argv[1], static_cast<int>(ILogger::Severity::kWARNING))) {
    std::cerr << "Failed to parse " << argv[1] << '\n';
    return 1;
  }
  config->clearFlag(BuilderFlag::kTF32);
  config->setMemoryPoolLimit(MemoryPoolType::kWORKSPACE, 4ULL << 30);
  config->setBuilderOptimizationLevel(2);
  config->setProfilingVerbosity(ProfilingVerbosity::kDETAILED);
  std::unique_ptr<IHostMemory> plan(builder->buildSerializedNetwork(*network, *config));
  if (!plan) {
    std::cerr << "Failed to build FlowAD TensorRT engine\n";
    return 1;
  }
  std::ofstream output(argv[2], std::ios::binary);
  output.write(static_cast<const char*>(plan->data()), plan->size());
  return output.good() ? 0 : 1;
}
