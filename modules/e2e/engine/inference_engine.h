#pragma once

// Goal: a driving model and the runtime that executes it are different objects.
// The algorithm fills named tensors and reads them back. The engine owns ONNX
// or TensorRT, GPU id, and shapes. A new model does not open a network file.

#include <map>
#include <memory>
#include <string>
#include <vector>

#include "modules/perception/common/base/blob.h"
#include "modules/perception/common/proto/model_info.pb.h"

namespace apollo {
namespace perception {
namespace camera {

class InferenceEngine {
 public:
  virtual ~InferenceEngine() = default;

  virtual bool Init(const common::ModelInfo& model_info,
                    const std::string& model_root, int gpu_id) = 0;

  virtual bool Infer() = 0;

  // Wait for asynchronous backend work before reading output blobs.
  virtual bool Synchronize() { return true; }

  virtual std::shared_ptr<base::Blob<float>> Blob(const std::string& name) = 0;

  virtual std::string Name() const = 0;
};

// Backend construction is centralized here. Algorithms hold only the engine
// interface; framework/infer_plugin in ModelInfo selects the implementation.
std::shared_ptr<InferenceEngine> CreateInferenceEngine(
    const common::ModelInfo& model_info, const std::string& model_root, int gpu_id);

}  // namespace camera
}  // namespace perception
}  // namespace apollo
