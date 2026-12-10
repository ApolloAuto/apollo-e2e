#include "modules/e2e/engine/inference_engine.h"

#include "cyber/common/file.h"
#include "cyber/common/log.h"
#include "cyber/plugin_manager/plugin_manager.h"
#include "modules/perception/common/inference/inference.h"
#include "modules/perception/common/inference/inference_factory.h"
#include "modules/perception/common/inference/model_util.h"

namespace apollo {
namespace perception {
namespace camera {
namespace {

class ApolloInferenceEngine final : public InferenceEngine {
 public:
  bool Init(const common::ModelInfo& model_info, const std::string& model_root,
            int gpu_id) override;
  bool Infer() override;
  bool Synchronize() override;
  std::shared_ptr<base::Blob<float>> Blob(const std::string& name) override;
  std::string Name() const override { return "ApolloInferenceEngine"; }

 private:
  std::shared_ptr<inference::Inference> net_;
};

bool ApolloInferenceEngine::Init(const common::ModelInfo& model_info,
                                 const std::string& model_root, int gpu_id) {
  const std::string proto_file = cyber::common::GetAbsolutePath(
      model_root, model_info.proto_file().file());
  const std::string weight_file = cyber::common::GetAbsolutePath(
      model_root, model_info.weight_file().file());
  const std::vector<std::string> input_names =
      inference::GetBlobNames(model_info.inputs());
  const std::vector<std::string> output_names =
      inference::GetBlobNames(model_info.outputs());

  const auto framework = model_info.framework();
  std::string plugin_name = model_info.infer_plugin();
  if (model_info.has_infer_plugin() && !plugin_name.empty()) {
    plugin_name = "apollo::perception::inference::" + plugin_name;
    net_ = cyber::plugin_manager::PluginManager::Instance()
               ->CreateInstance<inference::Inference>(plugin_name);
    if (net_ == nullptr) {
      AERROR << "Inference plugin not found: " << plugin_name;
      return false;
    }
    net_->set_model_info(proto_file, input_names, output_names);
  } else {
    net_.reset(inference::CreateInferenceByName(
        framework, proto_file, weight_file, output_names, input_names,
        model_root));
  }
  if (net_ == nullptr) {
    AERROR << "Create inference engine failed, framework=" << framework;
    return false;
  }
  net_->set_gpu_id(gpu_id);
  std::map<std::string, std::vector<int>> shape_map;
  inference::AddShape(&shape_map, model_info.inputs());
  inference::AddShape(&shape_map, model_info.outputs());
  if (!net_->Init(shape_map)) {
    AERROR << model_info.name() << " engine init failed";
    return false;
  }
  AINFO << "Inference engine ready: " << Name()
        << " framework=" << common::Framework_Name(framework)
        << " model=" << proto_file;
  return true;
}

bool ApolloInferenceEngine::Infer() {
  if (net_ == nullptr) {
    return false;
  }
  net_->Infer();
  return true;
}

bool ApolloInferenceEngine::Synchronize() {
  return net_ != nullptr && net_->Synchronize();
}

std::shared_ptr<base::Blob<float>> ApolloInferenceEngine::Blob(
    const std::string& name) {
  if (net_ == nullptr) {
    return nullptr;
  }
  return net_->get_blob(name);
}

}  // namespace

std::shared_ptr<InferenceEngine> CreateInferenceEngine(
    const common::ModelInfo& model_info, const std::string& model_root,
    int gpu_id) {
  auto engine = std::make_shared<ApolloInferenceEngine>();
  return engine->Init(model_info, model_root, gpu_id) ? engine : nullptr;
}

}  // namespace camera
}  // namespace perception
}  // namespace apollo
