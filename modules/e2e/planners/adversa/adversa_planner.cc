#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <deque>
#include <filesystem>
#include <iomanip>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "cyber/common/file.h"
#include "cyber/plugin_manager/plugin_manager.h"
#include "modules/common/configs/vehicle_config_helper.h"
#include "modules/e2e/e2e_interface_base/base_e2e_model.h"
#include "modules/e2e/engine/inference_engine.h"
#include "modules/e2e/pipeline/plan_contract.h"
#include "modules/e2e/planners/adversa/carla_trajectory.h"
#include "modules/e2e/proto/model_param.pb.h"
#include "modules/perception/common/util.h"
#include "opencv2/imgproc.hpp"

namespace apollo {
namespace perception {
namespace camera {
namespace {
constexpr int kWidth = 512;
constexpr int kHeight = 256;
constexpr int kPixels = kWidth * kHeight;
constexpr double kInterval = 0.5;
constexpr int kPoses = 8;

bool PackStatus(const E2EObservation& obs, bool hugsim, float* status) {
  if (!obs.localization || !obs.localization->has_pose()) {
    return false;
  }
  const auto& pose = obs.localization->pose();
  if (!pose.has_linear_velocity() || !pose.has_heading() ||
      (!pose.has_linear_acceleration_vrf() && !pose.has_linear_acceleration())) {
    return false;
  }
  std::fill_n(status, 4, 0.f);
  switch (obs.command) {
    case TurnType::TURN_LEFT:
      status[0] = 1.f;
      break;
    case TurnType::STRAIGHT:
      status[1] = 1.f;
      break;
    case TurnType::TURN_RIGHT:
      status[2] = 1.f;
      break;
    default:
      return false;
  }
  const double c = std::cos(pose.heading()), s = std::sin(pose.heading());
  const auto& v = pose.linear_velocity();
  if (hugsim) {
    // rcp_hugsim_planner._status consumes scalar speed and longitudinal
    // acceleration. The bridge measures forward speed at the rear axle.
    if (!obs.chassis || !obs.chassis->has_speed_mps()) return false;
    status[4] = obs.chassis->speed_mps();
    status[5] = 0.0f;
  } else {
    status[4] = c * v.x() + s * v.y();
    status[5] = -s * v.x() + c * v.y();
  }
  if (pose.has_linear_acceleration_vrf()) {
    // Apollo vehicle RFU -> model FLU.
    // HUGSIM reports the acceleration actually applied by its simulator.
    // CARLA has an independent Control loop, so use its measured acceleration.
    status[6] = pose.linear_acceleration_vrf().y();
    status[7] = hugsim ? 0.0f : -pose.linear_acceleration_vrf().x();
  } else {
    const auto& a = pose.linear_acceleration();
    status[6] = c * a.x() + s * a.y();
    status[7] = hugsim ? 0.0f : -s * a.x() + c * a.y();
  }
  return std::all_of(status + 4, status + 8, [](float x) { return std::isfinite(x); });
}

struct Sample {
  double time;
  cv::Mat rgb;
};
}  // namespace

class AdversaPlanner : public BaseE2EModel {
 public:
  AdversaPlanner() = default;
  std::string Name() const override { return "AdversaPlanner"; }
  E2EModelInputSpec InputSpec() const override {
    E2EModelInputSpec spec;
    spec.num_cameras = 1;
    // HUGSIM crops a proportion of the native render before resizing once.
    // Use the CARLA nuScenes front rig's native resolution on that entry.
    spec.crop_w = spec.resize_w = hugsim_ ? 704 : 1920;
    spec.resize_h = hugsim_ ? 396 : 1080;
    spec.crop_y = std::lround(spec.resize_h * (28.0 / 1080.0));
    spec.crop_h = spec.resize_h - 2 * spec.crop_y;
    return spec;
  }
  bool Init(const E2EInitOptions& options, const E2ERuntimeOptions&) override {
    const auto file = GetConfigFile(options.config_path, options.config_file);
    const auto root = std::filesystem::path(file).parent_path();
    auto load =
        [&](const std::filesystem::path& path) -> std::shared_ptr<InferenceEngine> {
      e2e::ModelParam cfg;
      if (!cyber::common::GetProtoFromFile(path.string(), &cfg) || !cfg.has_info()) {
        AERROR << "AdversaPlanner: cannot read model config " << path;
        return nullptr;
      }
      return CreateInferenceEngine(cfg.info(), root.string(), options.gpu_id);
    };
    encoder_ = load(file);
    if (!encoder_) {
      return false;
    }
    step_ = load(root / "adversa_step.pb.txt");
    if (!step_) {
      return false;
    }
    camera_ = encoder_->Blob("camera");
    status_ = encoder_->Blob("status");
    actions_ = step_->Blob("actions");
    index_ = step_->Blob("index");
    auto seed = step_->Blob("use_cuda_seed");
    poses_ = step_->Blob("result");
    auto matches = [](const std::shared_ptr<base::Blob<float>>& blob,
                      std::vector<int> shape) { return blob && blob->shape() == shape; };
    if (!matches(camera_, {1, 3, 2, kHeight, kWidth}) || !matches(status_, {1, 8}) ||
        !matches(actions_, {1, kPoses, 3}) || !matches(index_, {1}) ||
        !matches(poses_, {1, kPoses, 3}) || !matches(seed, {1})) {
      AERROR << "ADVersa: unexpected encoder or DDIM binding/shape";
      return false;
    }
    seed->mutable_cpu_data()[0] = hugsim_ ? 1.f : 0.f;
    for (const std::string name : {"context", "condition"}) {
      auto src = encoder_->Blob(name);
      auto dst = step_->Blob(name);
      if (!src || !dst || src->shape() != dst->shape()) {
        return false;
      }
      dst->ShareData(*src);
    }
    history_.clear();
    return true;
  }
  bool Step(const E2EObservation& obs, E2EPlanOutput* out) override {
    using Clock = std::chrono::steady_clock;
    const auto start = Clock::now();
    if (!out || !camera_ || !status_ || !poses_ || !obs.frame ||
        obs.frame->data_provider.size() != 1 || !obs.frame->data_provider.front() ||
        !PackStatus(obs, hugsim_, status_->mutable_cpu_data())) {
      return false;
    }
    const double now = obs.frame->timestamp;
    if (!std::isfinite(now) || now <= 0) {
      return false;
    }
    const auto spec = InputSpec();
    auto& provider = obs.frame->data_provider.front();
    if (provider->src_height() != spec.resize_h ||
        provider->src_width() != spec.resize_w) {
      return false;
    }
    DataProvider::ImageOptions options;
    options.target_color = base::Color::RGB;
    options.do_crop = true;
    options.crop_roi = base::RectI(0, spec.crop_y, spec.crop_w, spec.crop_h);
    base::Image8U image;
    if (!provider->GetImage(options, &image)) {
      return false;
    }
    cv::Mat cropped(image.rows(), image.cols(), CV_8UC3, image.mutable_cpu_data(),
                    image.width_step());
    cv::Mat current;
    cv::resize(cropped, current, cv::Size(kWidth, kHeight));
    // Retain the samples on either side of t-0.5. Warm-up repeats the oldest
    // available image, as in the release. Never bridge a time jump or replay.
    if (!history_.empty() &&
        (now <= history_.back().time || now - history_.back().time > 2 * kInterval)) {
      history_.clear();
    }
    history_.push_back({now, std::move(current)});
    const double target = now - kInterval;
    while (history_.size() > 1 && history_[1].time <= target) {
      history_.pop_front();
    }
    const Sample* previous = &history_.front();
    if (history_.size() > 1 &&
        std::abs(history_[1].time - target) < std::abs(previous->time - target)) {
      previous = &history_[1];
    }
    const std::array<const cv::Mat*, 2> frames{&previous->rgb, &history_.back().rgb};
    float* tensor = camera_->mutable_cpu_data();
    for (int t = 0; t < 2; ++t) {
      // cv::resize allocated a contiguous HWC RGB image. ONNX expects NCTHW.
      const auto* rgb = frames[t]->ptr<uint8_t>();
      for (int ch = 0; ch < 3; ++ch) {
        float* plane = tensor + (ch * 2 + t) * kPixels;
        for (int i = 0; i < kPixels; ++i) {
          plane[i] = rgb[3 * i + ch] / 255.f;
        }
      }
    }
    const auto packed = Clock::now();
    if (!encoder_->Infer() || !encoder_->Synchronize()) {
      return false;
    }
    // The encoder outputs stay on the GPU across steps. Feed back only the
    // 24 action values. Step zero draws its fixed initial action in the graph.
    std::fill_n(actions_->mutable_cpu_data(), kPoses * 3, 0.f);
    for (int i = 0; i < 5; ++i) {
      if (i > 0) {
        std::copy_n(poses_->cpu_data(), kPoses * 3, actions_->mutable_cpu_data());
      }
      index_->mutable_cpu_data()[0] = static_cast<float>(i);
      if (!step_->Infer() || !step_->Synchronize()) {
        return false;
      }
    }
    const auto inferred = Clock::now();
    E2EPlanOutput decoded;
    decoded.command = obs.command;
    decoded.agent_future_dt_s = kInterval;
    decoded.agent_future_points = kPoses;
    const float* values = poses_->cpu_data();
    for (int i = 0; i < kPoses; ++i) {
      auto* point = decoded.ego_plan.add_trajectory_point();
      auto* pose = point->mutable_path_point();
      pose->set_x(values[3 * i]);
      pose->set_y(values[3 * i + 1]);
      pose->set_theta(values[3 * i + 2]);
      if (!std::isfinite(pose->theta())) {
        return false;
      }
      point->set_relative_time((i + 1) * kInterval);
    }
    if (!ValidE2EPlanOutput(decoded)) {
      return false;
    }
    ADEBUG << "ADVersa Null t=" << std::setprecision(17) << now
           << " cmd_lsr=" << static_cast<int>(status_->cpu_data()[0])
           << static_cast<int>(status_->cpu_data()[1])
           << static_cast<int>(status_->cpu_data()[2])
           << " vx=" << status_->cpu_data()[4] << " ax=" << status_->cpu_data()[6]
           << " raw_flu="
           << decoded.ego_plan.ShortDebugString();
    using Milliseconds = std::chrono::duration<double, std::milli>;
    decoded.timing.preprocess_ms = Milliseconds(packed - start).count();
    decoded.timing.infer_ms = Milliseconds(inferred - packed).count();
    decoded.timing.postprocess_ms = Milliseconds(Clock::now() - inferred).count();
    *out = std::move(decoded);
    return true;
  }

 protected:
  explicit AdversaPlanner(bool hugsim) : hugsim_(hugsim) {}

 private:
  const bool hugsim_ = false;
  std::shared_ptr<InferenceEngine> encoder_, step_;
  std::shared_ptr<base::Blob<float>> camera_, status_, actions_, index_, poses_;
  std::deque<Sample> history_;
};

// The closed-loop release feeds all eight XY predictions to its tracker.
// The shared Apollo converter, when selected, consumes forward geometry.
class AdversaCarlaPlanner final : public AdversaPlanner {
 public:
  AdversaCarlaPlanner() : AdversaPlanner(true) {}
  std::string Name() const override { return "AdversaCarlaPlanner"; }

  bool Init(const E2EInitOptions& options,
            const E2ERuntimeOptions& runtime) override {
    use_model_tracker_ = !runtime.enable_postprocessing;
    if (use_model_tracker_) {
      const auto& vehicle = apollo::common::VehicleConfigHelper::GetConfig().vehicle_param();
      if (!(vehicle.steer_ratio() > 0)) return false;
      wheelbase_ = vehicle.wheel_base();
      max_wheel_angle_ = vehicle.max_steer_angle() / vehicle.steer_ratio();
      if (!std::isfinite(wheelbase_) || wheelbase_ <= 0 ||
          !(max_wheel_angle_ > 0 && max_wheel_angle_ < M_PI_2)) {
        AERROR << "ADVersa CARLA: invalid wheelbase or front wheel angle";
        return false;
      }
      AINFO << "ADVersa CARLA: HUGSIM reference tracking, dt=0.25 wheelbase="
            << wheelbase_ << " max_wheel_angle=" << max_wheel_angle_;
    }
    return AdversaPlanner::Init(options, runtime);
  }

  bool Step(const E2EObservation& obs, E2EPlanOutput* out) override {
    if (!AdversaPlanner::Step(obs, out)) {
      return false;
    }
    if (use_model_tracker_) {
      const auto start = Clock::now();
      if (!obs.chassis || !obs.chassis->has_speed_mps() ||
          !obs.chassis->has_steering_percentage() ||
          obs.chassis->gear_location() == canbus::Chassis::GEAR_REVERSE ||
          !BuildAdversaCarlaTrajectory(out->ego_plan, obs.chassis->speed_mps(),
              obs.chassis->steering_percentage() * 0.01 * max_wheel_angle_,
              wheelbase_, max_wheel_angle_, &out->ego_plan)) {
        return false;
      }
      out->timing.postprocess_ms +=
          std::chrono::duration<double, std::milli>(Clock::now() - start).count();
      return true;
    }
    if (!obs.routing || obs.routing->road_size() == 0 || !obs.chassis ||
        obs.chassis->gear_location() != canbus::Chassis::GEAR_DRIVE ||
        !obs.chassis->has_speed_mps() || !(obs.chassis->speed_mps() < 1.5)) {
      return true;
    }
    auto* points = out->ego_plan.mutable_trajectory_point();
    if (points->Get(0).path_point().x() >= -0.05) {
      return true;
    }
    int first = 0;
    while (first < points->size() && points->Get(first).path_point().x() <= 0.05) {
      const auto& p = points->Get(first).path_point();
      if (p.x() < -1.6 || std::abs(p.y()) > 0.6 || std::abs(p.theta()) > 0.35) {
        return true;
      }
      ++first;
    }
    // Require at least half of the horizon to progress forward and a nearby
    // re-entry point. Keep the original model coordinates and timestamps.
    if (first > kPoses / 2 || points->Get(first).path_point().x() > 2.5 ||
        std::abs(points->Get(first).path_point().y()) > 0.7 ||
        points->Get(kPoses - 1).path_point().x() < 2.0) {
      return true;
    }
    for (int i = first + 1; i < kPoses; ++i) {
      if (points->Get(i).path_point().x() <= points->Get(i - 1).path_point().x()) {
        return true;
      }
    }
    points->DeleteSubrange(0, first);
    AINFO_EVERY(100) << "ADVersa CARLA: using " << points->size()
                     << " forward model poses after " << first << " start poses";
    return true;
  }

 private:
  using Clock = std::chrono::steady_clock;
  bool use_model_tracker_ = false;
  double wheelbase_ = 0.0;
  double max_wheel_angle_ = 0.0;
};
}  // namespace camera
}  // namespace perception
}  // namespace apollo

CYBER_PLUGIN_MANAGER_REGISTER_PLUGIN(apollo::perception::camera::AdversaPlanner,
                                     apollo::perception::camera::BaseE2EModel)
CYBER_PLUGIN_MANAGER_REGISTER_PLUGIN(apollo::perception::camera::AdversaCarlaPlanner,
                                     apollo::perception::camera::BaseE2EModel)
