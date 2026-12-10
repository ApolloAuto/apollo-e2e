// FlowAD decode contract only: no model, replay or control.
#include <algorithm>
#include <cmath>
#include <iostream>
#include <limits>
#include <map>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include "cyber/cyber.h"
#include "modules/e2e/planners/flowad/decoder/flowad_decoder.h"
#include "modules/e2e/planners/flowad/inference/flowad_spec.h"
#include "modules/perception/common/base/blob.h"
#include "modules/perception/common/base/object_types.h"

namespace apollo {
namespace perception {
namespace camera {
namespace {

using apollo::perception::base::ObjectSubType;

void Check(bool ok, const std::string& message) {
  if (!ok) throw std::runtime_error(message);
}

void CheckNear(float actual, float expected, const char* what) {
  if (!std::isfinite(actual) || std::abs(actual - expected) > 1e-4f) {
    throw std::runtime_error(what);
  }
}

class FakeEngine : public InferenceEngine {
 public:
  bool Init(const common::ModelInfo&, const std::string&, int) override {
    return true;
  }
  bool Infer() override { return true; }
  std::string Name() const override { return "fake"; }

  std::shared_ptr<base::Blob<float>> Blob(const std::string& name) override {
    const auto it = blobs_.find(name);
    return it == blobs_.end() ? nullptr : it->second;
  }

  std::shared_ptr<base::Blob<float>> Add(const std::string& name,
                                         const std::vector<int>& shape) {
    auto blob = std::make_shared<base::Blob<float>>(shape);
    std::fill(blob->mutable_cpu_data(),
              blob->mutable_cpu_data() + blob->count(), 0.0f);
    blobs_[name] = blob;
    return blob;
  }

 private:
  std::map<std::string, std::shared_ptr<base::Blob<float>>> blobs_;
};

// SparseBox3DDecoder masks the class probability, then multiplies by
// centerness for confidence and ranking. A class-qualified pedestrian with a
// low centerness must still be published; a high-centerness query whose class
// probability is below the threshold must not be.
void TestClassGateAndFusedConfidence() {
  FakeEngine engine;
  auto det_cls =
      engine.Add("det_cls", {flowad::kNumQueries, flowad::kNumClasses});
  auto det_reg = engine.Add("det_reg", {flowad::kNumQueries, 11});
  auto det_quality = engine.Add("det_quality", {flowad::kNumQueries, 2});
  engine.Add("motion_cls", {flowad::kNumQueries, flowad::kMotionModes});
  engine.Add("motion_reg", {flowad::kNumQueries, flowad::kMotionModes,
                            flowad::kMotionSteps, 2});
  engine.Add("plan_cls", {3, flowad::kNumPlanModes});
  engine.Add("plan_reg", {3, flowad::kNumPlanModes, flowad::kPlanSteps, 2});

  float* cls = det_cls->mutable_cpu_data();
  // Raw logits are zero for every class the model does not predict; sigmoid(0)
  // is 0.5, so fill the grid with a low logit before planting proposals.
  std::fill(cls, cls + det_cls->count(), -10.0f);
  float* reg = det_reg->mutable_cpu_data();
  float* quality = det_quality->mutable_cpu_data();
  const auto set_class = [&](int q, int label, float logit) {
    cls[q * flowad::kNumClasses + label] = logit;
  };
  const auto set_quality = [&](int q, float logit) {
    quality[q * 2] = logit;
  };
  // q0: class 0.881, quality 0.119 -> fused 0.105. Published by class gate.
  set_class(0, 0, 2.0f);
  set_quality(0, -2.0f);
  reg[0 * 11 + 0] = 3.0f;   // model x-right
  reg[0 * 11 + 1] = 20.0f;  // model y-forward
  reg[0 * 11 + 2] = 1.2f;
  reg[0 * 11 + 3] = std::log(1.8f);
  reg[0 * 11 + 4] = std::log(4.5f);
  reg[0 * 11 + 5] = std::log(1.6f);
  reg[0 * 11 + 6] = 1.0f;
  reg[0 * 11 + 7] = 0.0f;
  // q1: class 0.550, quality 0.5 -> fused 0.275. Pedestrian, still published.
  set_class(1, 8, 0.2f);
  set_quality(1, 0.0f);
  reg[1 * 11 + 0] = 0.0f;
  reg[1 * 11 + 1] = 10.0f;
  // q2: class 0.119 below the gate despite quality 0.982. Not published.
  set_class(2, 0, -2.0f);
  set_quality(2, 4.0f);
  reg[2 * 11 + 1] = 8.0f;

  std::vector<ObjectSubType> types(flowad::kNumClasses,
                                   ObjectSubType::UNKNOWN);
  types[0] = ObjectSubType::CAR;
  types[8] = ObjectSubType::PEDESTRIAN;
  FlowADDecoder decoder;
  decoder.Init(types, 0.3f);
  E2EPlanOutput output;
  Check(decoder.Decode(&engine, TurnType::STRAIGHT, false, &output),
        "decode failed");
  Check(output.objects.size() == 2,
        "class-qualified proposals must be published even when the fused "
        "confidence is below the class threshold");
  // Ranked by fused confidence: q1 (0.275) before q0 (0.105).
  Check(output.objects[0]->sub_type == ObjectSubType::PEDESTRIAN,
        "ranking must use the fused confidence");
  CheckNear(output.objects[0]->confidence, 0.549834f * 0.5f,
            "pedestrian confidence is not class x centerness");
  Check(output.objects[1]->sub_type == ObjectSubType::CAR,
        "car proposal missing");
  CheckNear(output.objects[1]->confidence, 0.880797f * 0.119203f,
            "car confidence is not class x centerness");
  // Model x-right/y-forward -> Apollo forward/left.
  CheckNear(output.objects[1]->center.x(), 20.0f, "forward position");
  CheckNear(output.objects[1]->center.y(), -3.0f, "lateral position");
  CheckNear(output.objects[1]->size[0], 1.8f, "length decode");
  CheckNear(output.objects[1]->size[1], 4.5f, "width decode");
  CheckNear(output.objects[1]->size[2], 1.6f, "height decode");
  CheckNear(output.objects[1]->theta, 0.0f, "theta decode");
  Check(output.ego_plan.trajectory_point_size() == flowad::kPlanSteps,
        "plan points");
}

// A non-finite box must be rejected even when its class probability qualifies.
void TestRejectsNonFiniteBox() {
  FakeEngine engine;
  auto det_cls =
      engine.Add("det_cls", {flowad::kNumQueries, flowad::kNumClasses});
  auto det_reg = engine.Add("det_reg", {flowad::kNumQueries, 11});
  engine.Add("det_quality", {flowad::kNumQueries, 2});
  engine.Add("motion_cls", {flowad::kNumQueries, flowad::kMotionModes});
  engine.Add("motion_reg", {flowad::kNumQueries, flowad::kMotionModes,
                            flowad::kMotionSteps, 2});
  engine.Add("plan_cls", {3, flowad::kNumPlanModes});
  engine.Add("plan_reg", {3, flowad::kNumPlanModes, flowad::kPlanSteps, 2});
  float* cls = det_cls->mutable_cpu_data();
  std::fill(cls, cls + det_cls->count(), -10.0f);
  cls[0] = 5.0f;  // class 0.993
  float* reg = det_reg->mutable_cpu_data();
  reg[1] = std::numeric_limits<float>::quiet_NaN();
  std::vector<ObjectSubType> types(flowad::kNumClasses,
                                   ObjectSubType::UNKNOWN);
  FlowADDecoder decoder;
  decoder.Init(types, 0.3f);
  E2EPlanOutput output;
  Check(decoder.Decode(&engine, TurnType::STRAIGHT, false, &output),
        "decode failed");
  Check(output.objects.empty(), "non-finite box was published");
}

}  // namespace
}  // namespace camera
}  // namespace perception
}  // namespace apollo

int main(int argc, char** argv) {
  apollo::cyber::Init(argv[0]);
  try {
    apollo::perception::camera::TestClassGateAndFusedConfidence();
    apollo::perception::camera::TestRejectsNonFiniteBox();
  } catch (const std::exception& e) {
    std::cerr << "FAIL: " << e.what() << '\n';
    return 1;
  }
  std::cout << "PASS: FlowAD decoder class gate and confidence contract\n";
  return 0;
}
