/******************************************************************************
 * Copyright 2020 The Apollo Authors. All Rights Reserved.
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 * http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 *****************************************************************************/
#ifdef NV_TENSORRT_MAJOR
#if NV_TENSORRT_MAJOR == 8
#include "modules/perception/common/inference/tensorrt/rt_legacy.h"
#endif
#endif

#include <sys/stat.h>

#include <cstdlib>
#include <fstream>
#include <sstream>

#include <cuda_runtime_api.h>

#include "absl/strings/str_cat.h"

#include "cyber/common/log.h"
#include "modules/perception/common/inference/onnx/onnx_single_batch_infer.h"

#if GPU_PLATFORM == NVIDIA
// Logger for TensorRT info/warning/errors
class OnnxLogger : public nvinfer1::ILogger {
  void log(Severity severity, const char* msg) noexcept override {
    switch (severity) {
      case Severity::kINTERNAL_ERROR:
      case Severity::kERROR:
        AERROR << msg;
        break;
      case Severity::kWARNING:
        AWARN << msg;
        break;
      case Severity::kINFO:
      case Severity::kVERBOSE:
        if (std::getenv("APOLLO_ONNX_TRT_VERBOSE") != nullptr) {
          AINFO << msg;
        } else {
          ADEBUG << msg;
        }
        break;
      default:
        break;
    }
  }
} onnx_gLogger;
#elif GPU_PLATFORM == AMD
class OnnxLogger : {
} onnx_gLogger;
namespace nvinfer1 {
class ICudaEngine {};
class IExecutionContext {};
}  // namespace nvinfer1
#endif

namespace apollo {
namespace perception {
namespace inference {

namespace {

bool ForceTrtFp32() {
  // export APOLLO_ONNX_TRT_FORCE_FP32=1
  const char* v = std::getenv("APOLLO_ONNX_TRT_FORCE_FP32");
  return v != nullptr && std::string(v) == "1";
}

}  // namespace

using apollo::perception::base::Blob;

#define GPU_CHECK(ans) \
  { GPUAssert((ans), __FILE__, __LINE__); }
inline void GPUAssert(cudaError_t code, const char* file, int line,
                      bool abort = true) {
  if (code != cudaSuccess) {
    fprintf(stderr, "GPUassert: %s %s %d\n", cudaGetErrorString(code), file,
            line);
    if (abort) exit(code);
  }
}

base::BlobPtr<float> SingleBatchInference::get_blob(const std::string& name) {
  auto iter = blobs_.find(name);
  if (iter == blobs_.end()) {
    return nullptr;
  }
  return iter->second;
}

SingleBatchInference::SingleBatchInference(
    const std::string& model_file, const float score_threshold,
    const std::vector<std::string>& outputs,
    const std::vector<std::string>& inputs)
    : model_file_(model_file),
      score_threshold_(score_threshold),
      output_names_(outputs),
      input_names_(inputs) {}

SingleBatchInference::SingleBatchInference(
    const std::string& model_file, const std::vector<std::string>& outputs,
    const std::vector<std::string>& inputs)
    : model_file_(model_file), output_names_(outputs), input_names_(inputs) {}

SingleBatchInference::~SingleBatchInference() {
#if GPU_PLATFORM == NVIDIA
  if (stream_ != nullptr) {
    cudaSetDevice(gpu_id_);
    cudaStreamSynchronize(stream_);
  }
  if (cuda_graph_exec_ != nullptr) {
    cudaGraphExecDestroy(cuda_graph_exec_);
    cuda_graph_exec_ = nullptr;
  }
  if (cuda_graph_ != nullptr) {
    cudaGraphDestroy(cuda_graph_);
    cuda_graph_ = nullptr;
  }
  if (context_ != nullptr) {
    context_->destroy();
    context_ = nullptr;
  }
  if (engine_ != nullptr) {
    engine_->destroy();
    engine_ = nullptr;
  }
  if (runtime_ != nullptr) {
    runtime_->destroy();
    runtime_ = nullptr;
  }
  if (stream_ != nullptr) {
    cudaStreamDestroy(stream_);
    stream_ = nullptr;
  }
#endif
}

bool SingleBatchInference::LoadCache(const std::string& path) {
  struct stat buffer;
  if (stat(path.c_str(), &buffer) != 0) {
    AERROR << "[INFO] cannot find model cache : " << path
           << ", it will take minutes to generate...";
    return false;
  }
  return true;
}

bool SingleBatchInference::Init(
    const std::map<std::string, std::vector<int>>& shapes) {
  BASE_GPU_CHECK(cudaSetDevice(gpu_id_));
  BASE_GPU_CHECK(cudaStreamCreate(&stream_));
  const char* cuda_graph_env = std::getenv("APOLLO_ONNX_TRT_CUDA_GRAPH");
  cuda_graph_enabled_ =
      cuda_graph_env != nullptr && std::string(cuda_graph_env) != "0";
  if (cuda_graph_enabled_) {
    AINFO << "ONNX TRT CUDA Graph enabled (one warmup frame before capture)";
  }

  // create a TensorRT model from the onnx model and load it into an engine
  OnnxToTRTModel(model_file_);

  if (engine_ == nullptr) {
    AERROR << "Fail to load obstacle ONNX model";
    return false;
  }

  // create execution context from the engine
#if GPU_PLATFORM == NVIDIA
  context_ = engine_->createExecutionContext();
  if (context_ == nullptr) {
    AERROR << "Fail to create Exceution Context";
    return false;
  }

  for (const auto& name : output_names_) {
    auto iter = shapes.find(name);
    if (iter != shapes.end()) {
      auto blob = std::make_shared<Blob<float>>(iter->second);
      blobs_.emplace(name, blob);
    }
  }

  for (const auto& name : input_names_) {
    auto iter = shapes.find(name);
    if (iter != shapes.end()) {
      auto blob = std::make_shared<Blob<float>>(iter->second);
      blobs_.emplace(name, blob);
    }
  }
  buffers_.resize(engine_->getNbBindings(), nullptr);

  init_blob(&input_names_);
  init_blob(&output_names_);

  // Validate every declared blob against the engine binding: a missing name or
  // a size mismatch (e.g. an INT64 tensor that the parser cast down to INT32,
  // or a half-precision IO binding) otherwise shows up only as silent garbage.
  auto check_binding = [&](const std::string& name, bool is_input) {
    const int32_t index = engine_->getBindingIndex(name.c_str());
    if (index < 0) {
      AERROR << "FlowAD/TensorRT binding missing: " << (is_input ? "input "
                                                                : "output ")
             << name;
      return false;
    }
    if (engine_->bindingIsInput(index) != is_input) {
      AERROR << "binding " << name << " direction mismatch";
      return false;
    }
    const auto dims = engine_->getBindingDimensions(index);
    size_t elems = 1;
    for (int di = 0; di < dims.nbDims; ++di) {
      if (dims.d[di] < 0) {
        AERROR << "binding " << name << " has dynamic dimension";
        return false;
      }
      elems *= static_cast<size_t>(dims.d[di]);
    }
    const auto dtype = engine_->getBindingDataType(index);
    size_t esize = 4;
    if (dtype == nvinfer1::DataType::kHALF) {
      esize = 2;
    } else if (dtype == nvinfer1::DataType::kINT8) {
      esize = 1;
    } else if (dtype == nvinfer1::DataType::kBOOL) {
      esize = 1;
    }
    const auto blob = get_blob(name);
    if (blob == nullptr) {
      AERROR << "blob missing for binding " << name;
      return false;
    }
    const size_t blob_bytes =
        static_cast<size_t>(blob->count()) * sizeof(float);
    if (esize != sizeof(float) || blob_bytes != elems * esize) {
      AERROR << "binding " << name << " expects " << elems << " x "
             << esize << " bytes, blob provides " << blob_bytes;
      return false;
    }
    return true;
  };
  bool bindings_ok = true;
  for (const auto& name : input_names_) {
    bindings_ok = check_binding(name, true) && bindings_ok;
  }
  for (const auto& name : output_names_) {
    bindings_ok = check_binding(name, false) && bindings_ok;
  }
  if (!bindings_ok) {
    AERROR << "TensorRT binding validation failed";
    return false;
  }

#elif GPU_PLATFORM == AMD
  assert(0 && "OnnxObstacleDetector::Init() is not implemented yet");
#endif
  return true;
}

bool SingleBatchInference::OnnxToTRTModel(const std::string& model_file) {
#if GPU_PLATFORM == NVIDIA
  kBatchSize = 1;

  if (gpu_id_ < 0) {
    AERROR << "must use gpu mode";
    return false;
  }

  const std::string trt_cache_path =
      model_file + (ForceTrtFp32() ? ".fp32" : ".fp16") + ".trt.engine";

  struct stat model_stat;
  struct stat cache_stat;
  if (stat(model_file.c_str(), &model_stat) == 0 &&
      stat(trt_cache_path.c_str(), &cache_stat) == 0 &&
      cache_stat.st_mtime < model_stat.st_mtime) {
    AWARN << "ONNX model is newer than TensorRT cache; rebuilding: "
          << trt_cache_path;
    std::remove(trt_cache_path.c_str());
  }

  if (LoadCache(trt_cache_path)) {
    AINFO << "Loading TensorRT engine from serialized model file...";
    std::ifstream planFile(trt_cache_path, std::ios::binary);

    if (!planFile.is_open()) {
      AERROR << "Could not open serialized model";
      return false;
    }
    initLibNvInferPlugins(&onnx_gLogger, "");

    AINFO << "success open serialized model";
    std::stringstream planBuffer;
    planBuffer << planFile.rdbuf();
    std::string plan = planBuffer.str();
    runtime_ = nvinfer1::createInferRuntime(onnx_gLogger);

    engine_ = runtime_->deserializeCudaEngine(
        static_cast<const void*>(plan.data()), plan.size(), nullptr);

    if (engine_ == nullptr) {
      AWARN << "Cached engine deserialization failed (precision mismatch?), "
               "removing cache and rebuilding: " << trt_cache_path;
      std::remove(trt_cache_path.c_str());
    }
  }

  if (engine_ == nullptr) {
    nvinfer1::IBuilder* builder = nvinfer1::createInferBuilder(onnx_gLogger);
    nvinfer1::INetworkDefinition* network = builder->createNetworkV2(
        1U << static_cast<int>(
            nvinfer1::NetworkDefinitionCreationFlag::kEXPLICIT_BATCH));

    nvonnxparser::IParser* parser =
        nvonnxparser::createParser(*network, onnx_gLogger);
    const char* verbose_env = std::getenv("APOLLO_ONNX_TRT_VERBOSE");
    const int parser_verbosity =
        verbose_env != nullptr && std::string(verbose_env) != "0"
            ? static_cast<int>(nvinfer1::ILogger::Severity::kVERBOSE)
            : static_cast<int>(nvinfer1::ILogger::Severity::kWARNING);
    const bool parsed = parser->parseFromFile(model_file.c_str(),
                                               parser_verbosity);
    if (!parsed || parser->getNbErrors() > 0) {
      // Report every parser error: without this the only symptom is a null
      // engine, which is indistinguishable from a builder OOM.
      for (int ei = 0; ei < parser->getNbErrors(); ++ei) {
        AERROR << "ONNX parse error[" << ei << "]: "
               << parser->getError(ei)->desc();
      }
      AERROR << "ONNX parse failed for " << model_file;
      parser->destroy();
      network->destroy();
      builder->destroy();
      return false;
    }
    // The parser owns imported weights/constants referenced by the network.
    // Keep it alive until buildEngineWithConfig has consumed those buffers.

    builder->setMaxBatchSize(kBatchSize);
    nvinfer1::IBuilderConfig* config = builder->createBuilderConfig();
    bool use_fp16 = builder->platformHasFastFp16() && !ForceTrtFp32();
    if (use_fp16) {
      config->setFlag(nvinfer1::BuilderFlag::kFP16);
    }
    AINFO << "ONNX TRT precision: " << (use_fp16 ? "FP16" : "FP32")
          << " (platformHasFastFp16=" << builder->platformHasFastFp16()
          << ", force_fp32=" << ForceTrtFp32() << ")";
    // Some exported graphs contain a Div fusion that TensorRT 8.6 cannot
    // implement in half precision. Keep the normal FP32 path unchanged, but
    // allow an explicit mixed-precision experiment that leaves every Div
    // layer in FP32 while the rest of the graph can use FP16.
    int fp32_div_count = 0;
    const char* fp32_div_env =
        std::getenv("APOLLO_ONNX_TRT_FP32_DIVISIONS");
    const bool force_fp32_divisions =
        use_fp16 && fp32_div_env != nullptr && std::string(fp32_div_env) != "0";
    if (force_fp32_divisions) {
      for (int li = 0; li < network->getNbLayers(); ++li) {
        auto* layer = network->getLayer(li);
        auto* elementwise =
            dynamic_cast<nvinfer1::IElementWiseLayer*>(layer);
        if (elementwise == nullptr ||
            elementwise->getOperation() != nvinfer1::ElementWiseOperation::kDIV) {
          continue;
        }
        layer->setPrecision(nvinfer1::DataType::kFLOAT);
        layer->setOutputType(0, nvinfer1::DataType::kFLOAT);
        ++fp32_div_count;
      }
      config->setFlag(nvinfer1::BuilderFlag::kPREFER_PRECISION_CONSTRAINTS);
      AINFO << "ONNX TRT FP32 Divisions enabled, layers=" << fp32_div_count;
    }
    // Builder workspace is tunable for large networks. A ForeignNode/CUDA
    // failure alone does not establish that the workspace limit was exceeded.
    size_t workspace_bytes = 1ULL << 30;
    if (const char* ws_env = std::getenv("APOLLO_ONNX_TRT_WORKSPACE_MB")) {
      const long long ws_mb = std::atoll(ws_env);
      if (ws_mb > 0) {
        workspace_bytes = static_cast<size_t>(ws_mb) << 20;
      }
    }
    config->setMaxWorkspaceSize(workspace_bytes);
    AINFO << "ONNX TRT workspace MB: " << (workspace_bytes >> 20);
    // Optional builder tuning for diagnostics; lower levels do not guarantee
    // that Myelin fusion is disabled.
    if (const char* opt_env = std::getenv("APOLLO_ONNX_TRT_OPT_LEVEL")) {
      const int opt_level = std::atoi(opt_env);
      config->setBuilderOptimizationLevel(opt_level);
      AINFO << "ONNX TRT builder optimization level: " << opt_level;
    }
    // Optional TF32 opt-out for numerical/compatibility diagnostics.
    if (const char* tf32_env = std::getenv("APOLLO_ONNX_TRT_NO_TF32")) {
      if (std::string(tf32_env) != "0") {
        config->clearFlag(nvinfer1::BuilderFlag::kTF32);
        AINFO << "ONNX TRT TF32 disabled";
      }
    }

    engine_ = builder->buildEngineWithConfig(*network, *config);
    if (engine_ == nullptr) {
      int dev = -1;
      size_t free_mem = 0;
      size_t total_mem = 0;
      cudaGetDevice(&dev);
      cudaMemGetInfo(&free_mem, &total_mem);
      AERROR << "TRT build failed: network layers=" << network->getNbLayers()
             << " device=" << dev << " free_gpu_mb=" << (free_mem >> 20)
             << " total_gpu_mb=" << (total_mem >> 20)
             << " workspace_mb=" << (workspace_bytes >> 20);
    }

    if (engine_) {
      nvinfer1::IHostMemory* serialized_model = engine_->serialize();
      if (serialized_model) {
        std::ofstream f(trt_cache_path, std::ios::binary);
        f.write(reinterpret_cast<char*>(serialized_model->data()),
                serialized_model->size());
        serialized_model->destroy();
        AINFO << "Saved serialized engine to " << trt_cache_path;
      }
    }

    parser->destroy();
    config->destroy();
    network->destroy();
    builder->destroy();
  }
  if (engine_ == nullptr) {
    AERROR << "Failed to build/load TensorRT engine.";
    return false;
  }
  AINFO << "TensorRT bindings summary, nbBindings=" << engine_->getNbBindings();
  for (int bi = 0; bi < engine_->getNbBindings(); ++bi) {
    auto dims = engine_->getBindingDimensions(bi);
    std::ostringstream dss;
    dss << "[";
    for (int di = 0; di < dims.nbDims; ++di) {
      if (di > 0) {
        dss << ",";
      }
      dss << dims.d[di];
    }
    dss << "]";
    AINFO << "binding[" << bi << "] name=" << engine_->getBindingName(bi)
          << " isInput=" << engine_->bindingIsInput(bi)
          << " dims=" << dss.str();
  }
  for (const auto& name : input_names_) {
    AINFO << "expected input name=" << name
          << " bindingIndex=" << engine_->getBindingIndex(name.c_str());
  }
  for (const auto& name : output_names_) {
    AINFO << "expected output name=" << name
          << " bindingIndex=" << engine_->getBindingIndex(name.c_str());
  }
  return true;
#elif GPU_PLATFORM == AMD
  assert(0 && "OnnxObstacleDetector::OnnxToTRTModel() is not implemented yet");
#endif
}

void SingleBatchInference::init_blob(std::vector<std::string>* names) {
  for (auto name : *names) {
    auto blob = get_blob(name);
    if (blob == nullptr) {
      continue;
    }
    std::vector<int> shape(blob->shape().begin(), blob->shape().end());

    const int32_t index = engine_->getBindingIndex(name.c_str());
    if (index < 0 || index >= static_cast<int32_t>(buffers_.size())) {
      AERROR << "binding not found for blob " << name;
      continue;
    }
    buffers_[index] = blob->mutable_gpu_data();
  }
}

void SingleBatchInference::Infer() {
  BASE_GPU_CHECK(cudaSetDevice(gpu_id_));
  // The FlowAD planner synchronizes the backend before reading outputs and
  // before reusing any input/state buffers. Keep this guard for callers that
  // use the legacy Inference interface directly.
  BASE_GPU_CHECK(cudaStreamSynchronize(stream_));

  for (auto name : input_names_) {
    auto blob = get_blob(name);
    if (blob != nullptr) {
      int32_t index = engine_->getBindingIndex(name.c_str());
      buffers_[index] = const_cast<float*>(blob->gpu_data());
    }
  }
  // If `out_blob->mutable_cpu_data()` is invoked outside,
  // HEAD will be set to CPU, and `out_blob->mutable_gpu_data()`
  // after `enqueue` will copy data from CPU to GPU,
  // which would overwrite the inference results. Mark every output as GPU
  // resident before enqueue so TensorRT writes into the existing allocation.
  for (auto name : output_names_) {
    auto blob = get_blob(name);
    if (blob != nullptr) {
      int32_t index = engine_->getBindingIndex(name.c_str());
      buffers_[index] = blob->mutable_gpu_data();
    }
  }

  std::lock_guard<std::mutex> lock(mutex_);
  const auto enqueue = [this]() {
    // The network is explicit-batch (kEXPLICIT_BATCH), so enqueueV2 is the
    // supported entry point; the legacy enqueue() call is kept as a fallback
    // for older implicit-batch engines.
    if (engine_->hasImplicitBatchDimension()) {
      return context_->enqueue(max_batch_size_, buffers_.data(), stream_,
                               nullptr);
    }
    return context_->enqueueV2(buffers_.data(), stream_, nullptr);
  };

  bool ok = false;
#if GPU_PLATFORM == NVIDIA
  if (cuda_graph_enabled_ && !cuda_graph_warmup_done_) {
    // TensorRT allocates persistent execution resources on the first enqueue.
    // Do one ordinary frame before capturing so the graph contains only the
    // stable execution path.
    ok = enqueue();
    cuda_graph_warmup_done_ = true;
  } else if (cuda_graph_enabled_ && !cuda_graph_captured_) {
    const cudaError_t begin_status =
        cudaStreamBeginCapture(stream_, cudaStreamCaptureModeGlobal);
    if (begin_status == cudaSuccess) {
      const bool captured_enqueue = enqueue();
      cudaError_t end_status = cudaStreamEndCapture(stream_, &cuda_graph_);
      if (captured_enqueue && end_status == cudaSuccess && cuda_graph_ != nullptr) {
        const cudaError_t instantiate_status = cudaGraphInstantiate(
            &cuda_graph_exec_, cuda_graph_, nullptr, nullptr, 0);
        if (instantiate_status == cudaSuccess && cuda_graph_exec_ != nullptr) {
          cuda_graph_captured_ = true;
          ok = cudaGraphLaunch(cuda_graph_exec_, stream_) == cudaSuccess;
          AINFO << "ONNX TRT CUDA Graph capture "
                << (ok ? "succeeded" : "launch failed");
        } else {
          AERROR << "ONNX TRT CUDA Graph instantiate failed: "
                 << cudaGetErrorString(instantiate_status);
        }
      } else {
        if (end_status != cudaSuccess) {
          AERROR << "ONNX TRT CUDA Graph capture failed: "
                 << cudaGetErrorString(end_status);
        } else {
          AERROR << "ONNX TRT CUDA Graph capture enqueue failed";
        }
      }
      if (!ok) {
        if (cuda_graph_exec_ != nullptr) {
          cudaGraphExecDestroy(cuda_graph_exec_);
          cuda_graph_exec_ = nullptr;
        }
        if (cuda_graph_ != nullptr) {
          cudaGraphDestroy(cuda_graph_);
          cuda_graph_ = nullptr;
        }
        cuda_graph_enabled_ = false;
        cuda_graph_captured_ = false;
        // A failed optional capture must leave the normal inference path
        // usable for this frame and every later frame.
        ok = enqueue();
      }
    } else {
      AERROR << "ONNX TRT CUDA Graph begin capture failed: "
             << cudaGetErrorString(begin_status);
      cuda_graph_enabled_ = false;
      ok = enqueue();
    }
  } else if (cuda_graph_enabled_ && cuda_graph_captured_) {
    const cudaError_t launch_status = cudaGraphLaunch(cuda_graph_exec_, stream_);
    ok = launch_status == cudaSuccess;
    if (!ok) {
      AERROR << "ONNX TRT CUDA Graph launch failed: "
             << cudaGetErrorString(launch_status);
      cuda_graph_enabled_ = false;
      cuda_graph_captured_ = false;
      ok = enqueue();
    }
  } else {
    ok = enqueue();
  }
#else
  ok = enqueue();
#endif
  if (!ok) {
    AERROR << "TensorRT enqueue failed";
  }

  for (auto name : output_names_) {
    auto blob = get_blob(name);
    if (blob != nullptr) {
      blob->mutable_gpu_data();
    }
  }
}

bool SingleBatchInference::Synchronize() {
  BASE_GPU_CHECK(cudaSetDevice(gpu_id_));
  return cudaStreamSynchronize(stream_) == cudaSuccess;
}

}  // namespace inference
}  // namespace perception
}  // namespace apollo
