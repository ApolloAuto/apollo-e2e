// Framework contracts only: no model weights, CUDA inference or control.
#include <cmath>
#include <iostream>
#include <memory>
#include <limits>
#include <stdexcept>

#include "cyber/cyber.h"
#include "modules/e2e/pipeline/ego_trajectory_output.h"
#include "modules/e2e/pipeline/multi_camera_input.h"
#include "modules/e2e/pipeline/pipeline_config.h"
#include "modules/e2e/pipeline/plan_contract.h"

namespace apollo {
namespace perception {
namespace camera {
namespace {

void Check(bool ok, const char* message) {
  if (!ok) throw std::runtime_error(message);
}

class FakeModel final : public BaseE2EModel {
 public:
  FakeModel() {
    spec.num_cameras = 2;
    spec.resize_w = spec.crop_w = 8;
    spec.resize_h = spec.crop_h = 4;
  }
  bool Init(const E2EInitOptions&, const E2ERuntimeOptions&) override {
    return true;
  }
  bool Step(const E2EObservation&, E2EPlanOutput* output) override {
    ++step_calls;
    if (!step_ok || output == nullptr) return false;
    *output = E2EPlanOutput();
    output->agent_future_dt_s = 0.05;
    output->agent_future_points = 100;
    for (int i = 0; i < 6; ++i) {
      auto* point = output->ego_plan.add_trajectory_point();
      point->mutable_path_point()->set_x(i + 1);
      point->set_relative_time(0.5 * (i + 1));
    }
    return true;
  }
  std::string Name() const override { return "FakeModel"; }
  E2EModelInputSpec InputSpec() const override { return spec; }
  E2EModelInputSpec spec;
  int step_calls = 0;
  bool step_ok = true;
};

void TestGeometry() {
  E2EModelInputSpec spec;
  Check(!spec.IsValid(), "empty input spec accepted");
  spec.num_cameras = 6;
  spec.resize_w = spec.crop_w = 704;
  spec.resize_h = 396;
  spec.crop_y = 140;
  spec.crop_h = 256;
  Check(spec.IsValid(), "FlowAD crop rejected");
  ++spec.crop_y;
  Check(!spec.IsValid(), "crop outside resized image accepted");
  spec.crop_y = 0;
  spec.resize_w = spec.crop_w = 640;
  spec.resize_h = 360;
  spec.crop_h = 384;
  Check(!spec.IsValid(), "tensor padding confused with source content ROI");
  spec.crop_h = 360;
  Check(spec.IsValid(), "VAD source content ROI rejected");
  spec.crop_x = -1;
  Check(!spec.IsValid(), "negative crop origin accepted");
  spec.crop_x = 0;
  spec.num_cameras = 0;
  Check(!spec.IsValid(), "zero camera count accepted");
}

void TestConfig() {
  e2e::E2EConfig config;
  Check(config.enable_postprocessing(),
        "existing configs must keep postprocessing enabled");
  config.set_enable_postprocessing(false);
  e2e::E2EConfig decoded;
  Check(decoded.ParseFromString(config.SerializeAsString()) &&
            !decoded.enable_postprocessing(),
        "postprocessing switch did not survive serialization");
  E2EPipelineTypes types;
  std::string error;
  Check(ResolveE2EPipelineTypes(config, &types, &error), "legacy default rejected");
  Check(types.input == "MultiCameraInput" && types.model == "E2EPlanner" &&
            types.output == "EgoTrajectoryOutput", "generic defaults wrong");
  config.mutable_pipeline()->mutable_model()->set_type("FlowADPlanner");
  Check(ResolveE2EPipelineTypes(config, &types, &error), "pipeline model rejected");
  Check(types.model == "FlowADPlanner", "pipeline did not select FlowAD");
  config.set_model_plugin("E2EPlanner");
  Check(!ResolveE2EPipelineTypes(config, &types, &error) && !error.empty(),
        "conflicting model selections silently accepted");
  config.set_model_plugin("apollo::perception::camera::FlowADPlanner");
  Check(ResolveE2EPipelineTypes(config, &types, &error),
        "qualified and short names treated as conflicting");
  config.mutable_pipeline()->mutable_input()->set_type("VadInput");
  config.mutable_pipeline()->mutable_output()->set_type("VadTrajectoryOutput");
  Check(ResolveE2EPipelineTypes(config, &types, &error) &&
            types.input == "VadInput" && types.output == "VadTrajectoryOutput",
        "legacy explicit pipeline names not preserved");
  config.mutable_pipeline()->mutable_input()->set_type("CustomInput");
  Check(!ResolveE2EPipelineTypes(config, &types, &error),
        "custom input silently ignored");
  config.mutable_pipeline()->mutable_input()->set_type("VadInput");
  config.mutable_pipeline()->mutable_output()->set_type("CustomOutput");
  Check(!ResolveE2EPipelineTypes(config, &types, &error),
        "custom output silently ignored");
}

void TestInput() {
  MultiCameraInput input;
  FakeModel model;
  CameraFrame frame;
  E2EObservation observation;
  Check(!input.Process(nullptr), "null observation accepted");
  observation.frame = &frame;
  Check(!input.Process(&observation), "unattached model accepted");
  input.AttachModel(&model);
  observation.localization =
      std::make_shared<localization::LocalizationEstimate>();
  Check(!input.Process(&observation), "wrong camera count accepted");
  frame.data_provider.resize(2);
  Check(!input.Process(&observation), "null camera provider accepted");
  for (auto& provider : frame.data_provider) {
    provider = std::make_shared<DataProvider>();
  }
  Check(input.Process(&observation) && model.step_calls == 0,
        "compatibility input executed planner");
  E2EPlanOutput output;
  Check(model.Step(observation, &output) && model.step_calls == 1 &&
            ValidE2EPlanOutput(output), "complete planner step rejected");
  Check(frame.trajectory.trajectory_point_size() == 0,
        "planner result leaked through input frame");
  model.step_ok = false;
  Check(!model.Step(observation, &output), "planner failure swallowed");
  observation.localization.reset();
  Check(!input.Process(&observation), "missing localization accepted");
  observation.localization =
      std::make_shared<localization::LocalizationEstimate>();
  model.spec.crop_y = -1;
  Check(!input.Process(&observation), "invalid geometry accepted");
}

void TestPlanContract() {
  FakeModel model;
  E2EPlanOutput output;
  Check(!ValidE2EPlanOutput(output), "empty result accepted");
  Check(model.Step(E2EObservation(), &output), "fake planner failed");
  output.ego_plan.mutable_trajectory_point(1)->set_relative_time(0.5);
  Check(!ValidE2EPlanOutput(output), "duplicate waypoint time accepted");
  output.ego_plan.mutable_trajectory_point(1)->set_relative_time(1.0);
  output.agent_future_dt_s = std::numeric_limits<double>::quiet_NaN();
  Check(!ValidE2EPlanOutput(output), "NaN future time step accepted");
  output.agent_future_dt_s = 0.05;
  output.agent_future_points = 101;
  Check(!ValidE2EPlanOutput(output), "future buffer overflow accepted");
  output.agent_future_points = 100;
  output.ego_plan.mutable_trajectory_point(0)->mutable_path_point()->set_x(
      std::numeric_limits<double>::infinity());
  Check(!ValidE2EPlanOutput(output), "nonfinite path accepted");

  auto* start = output.ego_plan.mutable_trajectory_point(0);
  start->set_relative_time(0);
  start->mutable_path_point()->set_x(0);
  start->mutable_path_point()->set_y(0);
  start->mutable_path_point()->set_theta(0);
  start->set_v(1.2);
  Check(!ValidE2EPlanOutput(output), "incomplete initial dynamics accepted");
  start->set_a(0.4);
  Check(ValidE2EPlanOutput(output), "measured initial state rejected");
  start->mutable_path_point()->set_x(-0.5);
  Check(!ValidE2EPlanOutput(output), "future XY accepted at time zero");
  start->mutable_path_point()->set_x(0);
  start->mutable_path_point()->set_theta(0.2);
  Check(!ValidE2EPlanOutput(output), "nonlocal heading accepted at time zero");

  std::vector<base::ObjectPtr> objects{std::make_shared<base::Object>()};
  for (const auto grid : {std::make_pair(6, 0.5),
                          std::make_pair(100, 0.05)}) {
    for (int i = 0; i < grid.first; ++i) {
      objects[0]->drops[i] = Eigen::Vector3d(i * grid.second, 2.0, 0.0);
    }
    ResampleAgentFutures(&objects, grid.first, grid.second, 60, 0.05);
    Check(std::fabs(objects[0]->drops[20].x() - 1.0) < 1e-9,
          "one second of motion was stretched by another model's grid");
    const double expected_end = std::min(2.95, (grid.first - 1) * grid.second);
    Check(std::fabs(objects[0]->drops[59].x() - expected_end) < 1e-9,
          "future endpoint was extrapolated instead of held");
  }
}

void TestOutput() {
  EgoTrajectoryOutput output;
  E2EOutputInitOptions options;
  Check(output.Init(options), "output init failed");
  E2EObservation observation;
  apollo::planning::ADCTrajectory trajectory;
  const Eigen::Affine3d pose = Eigen::Affine3d::Identity();
  Check(!output.Build(observation, TurnType::STRAIGHT, 0, 0, pose, 1, 1,
                      &trajectory), "missing frame accepted");
  CameraFrame frame;
  observation.frame = &frame;
  frame.ego_waypoints_are_absolute = true;
  Check(!output.Build(observation, TurnType::STRAIGHT, 0, 1.0, pose, 1, 1,
                      &trajectory), "empty plan synthesized a forward path");
  for (int i = 0; i < 6; ++i) {
    auto* point = frame.trajectory.add_trajectory_point();
    point->mutable_path_point()->set_x(0.5 * (i + 1));
    point->mutable_path_point()->set_y(0.0);
  }
  Check(output.Build(observation, TurnType::STRAIGHT, 0, 0.3, pose, 1, 1,
                     &trajectory), "finite absolute plan rejected");
  Check(trajectory.trajectory_point_size() == 60,
        "output resampling contract changed");
  const std::string absolute = trajectory.SerializeAsString();
  frame.ego_waypoints_are_absolute = false;
  for (auto& point : *frame.trajectory.mutable_trajectory_point()) {
    point.mutable_path_point()->set_x(0.0);
    point.mutable_path_point()->set_y(0.5);
  }
  Check(output.Build(observation, TurnType::STRAIGHT, 0, 0.3, pose, 1, 1,
                     &trajectory), "legacy delta plan rejected");
  Check(trajectory.SerializeAsString() == absolute,
        "legacy delta and equivalent absolute plans differ");
  frame.ego_waypoints_are_absolute = true;
  for (auto& point : *frame.trajectory.mutable_trajectory_point()) {
    point.mutable_path_point()->set_x(0.001);
    point.mutable_path_point()->set_y(0.0);
  }
  Check(!output.Build(observation, TurnType::STRAIGHT, 0, 3.0, pose, 1, 1,
                      &trajectory), "infeasible braking no longer rejected");
}

void TestOutputWithoutPostprocessing() {
  EgoTrajectoryOutput output;
  E2EOutputInitOptions options;
  options.enable_postprocessing = false;
  options.max_velocity_mps = 0.1;
  options.max_kappa = 0.001;
  options.enable_obstacle_bypass = true;
  Check(output.Init(options) && !output.ObstacleBypassEnabled(),
        "raw output init did not disable maneuvers");
  CameraFrame frame;
  frame.ego_waypoints_are_absolute = true;
  E2EObservation observation;
  observation.frame = &frame;
  constexpr double kPi = 3.14159265358979323846;
  const Eigen::Affine3d pose = Eigen::Translation3d(100.0, -20.0, 5.0) *
      Eigen::AngleAxisd(kPi / 2, Eigen::Vector3d::UnitZ());
  apollo::planning::ADCTrajectory trajectory;
  for (int i = 0; i < 8; ++i) {
    auto* point = frame.trajectory.add_trajectory_point();
    point->mutable_path_point()->set_x(3.0 * (i + 1));
    point->mutable_path_point()->set_y(0.25 * i);
    point->mutable_path_point()->set_theta(0.1 * (i + 1));
    point->set_relative_time(0.5 * (i + 1));
  }
  const std::string original = frame.trajectory.SerializeAsString();
  DestinationStopConstraint destination;
  destination.distance_m = 0.0;
  Check(output.BuildWithRoute(observation, TurnType::STRAIGHT, kPi / 2,
                             0.0, pose, 123.0, 7, &trajectory, nullptr,
                             &destination),
        "raw model trajectory rejected");
  Check(trajectory.trajectory_point_size() == 8 &&
            trajectory.header().timestamp_sec() == 123.0 &&
            trajectory.header().sequence_num() == 7 &&
            trajectory.gear() == canbus::Chassis::GEAR_DRIVE &&
            trajectory.total_path_time() == 4.0 &&
            !trajectory.estop().is_estop(),
        "raw output metadata, point count or horizon changed");
  for (int i = 0; i < 8; ++i) {
    const auto& point = trajectory.trajectory_point(i);
    const auto& p = point.path_point();
    Check(std::abs(p.x() - (100.0 - 0.25 * i)) < 1e-9 &&
              std::abs(p.y() - (-20.0 + 3.0 * (i + 1))) < 1e-9 &&
              std::abs(p.z() - 5.0) < 1e-9 &&
              std::abs(p.theta() - (kPi / 2 + 0.1 * (i + 1))) < 1e-9 &&
              point.relative_time() == 0.5 * (i + 1),
          "raw model pose/time was shifted or resampled");
    Check(std::abs(point.v() - std::hypot(3.0, 0.25) / 0.5) < 1e-9 &&
              std::abs(point.a()) < 1e-9 && std::abs(point.da()) < 1e-9 &&
              p.kappa() > options.max_kappa,
          "raw dynamics were speed planned or clamped");
  }
  Check(frame.trajectory.SerializeAsString() == original,
        "raw conversion mutated model output");
  Check(std::abs(trajectory.total_path_length() -
                 (3.0 + 7.0 * std::hypot(3.0, 0.25))) < 1e-9,
        "raw path length is inconsistent");
  auto* point = frame.trajectory.mutable_trajectory_point(0);
  point->set_v(17.0);
  point->set_a(-3.0);
  point->set_da(0.7);
  point->set_steer(0.5);
  point->mutable_path_point()->set_kappa(0.8);
  point->mutable_path_point()->set_dkappa(0.2);
  point->mutable_path_point()->set_ddkappa(0.3);
  Check(output.Build(observation, TurnType::TURN_LEFT, 0, 0, pose, 123, 7,
                     &trajectory), "provided model dynamics rejected");
  const auto& supplied = trajectory.trajectory_point(0);
  Check(supplied.v() == 17.0 && supplied.a() == -3.0 &&
            supplied.da() == 0.7 && supplied.steer() == 0.5 &&
            supplied.path_point().kappa() == 0.8 &&
            supplied.path_point().dkappa() == 0.2 &&
            supplied.path_point().ddkappa() == 0.3,
        "provided model dynamics were overwritten");
  point->set_relative_time(0);
  Check(!output.Build(observation, TurnType::STRAIGHT, 0, 0, pose, 123, 7,
                      &trajectory), "zero-time future waypoint published");
  point->mutable_path_point()->set_x(0);
  point->mutable_path_point()->set_y(0);
  point->mutable_path_point()->set_theta(0);
  Check(output.Build(observation, TurnType::STRAIGHT, 0, 0, pose, 123, 7,
                     &trajectory), "measured initial state not published");
  const auto& initial = trajectory.trajectory_point(0);
  Check(initial.relative_time() == 0 && initial.path_point().s() == 0 &&
            initial.path_point().x() == 100 && initial.path_point().y() == -20 &&
            initial.v() == 17.0 && initial.a() == -3.0,
        "initial state no longer matches the measured ego origin and dynamics");

  // Missing headings, nonuniform sample times and a stationary path.
  frame.trajectory.Clear();
  for (double time : {0.5, 1.25, 2.0}) {
    auto* p = frame.trajectory.add_trajectory_point();
    p->mutable_path_point()->set_x(4.0 * time);
    p->mutable_path_point()->set_y(0.0);
    p->set_relative_time(time);
  }
  Check(output.Build(observation, TurnType::STRAIGHT, 0, 0, pose, 1, 1,
                     &trajectory), "nonuniform model times rejected");
  for (const auto& p : trajectory.trajectory_point()) {
    Check(std::abs(p.path_point().theta() - kPi / 2) < 1e-9 &&
              std::abs(p.v() - 4.0) < 1e-9,
          "missing heading/speed not derived from model samples");
  }
  for (auto& p : *frame.trajectory.mutable_trajectory_point()) {
    p.mutable_path_point()->set_x(0.0);
  }
  Check(output.Build(observation, TurnType::STRAIGHT, 0, 0, pose, 1, 1,
                     &trajectory), "stationary raw path rejected");
  for (const auto& p : trajectory.trajectory_point()) {
    Check(p.v() == 0.0 && p.a() == 0.0 && p.da() == 0.0 &&
              p.path_point().kappa() == 0.0,
          "stationary raw path produced nonzero dynamics");
  }

  const auto valid = frame.trajectory;
  const double nan = std::numeric_limits<double>::quiet_NaN();
  for (int fault = 0; fault < 9; ++fault) {
    frame.trajectory = valid;
    auto* p = frame.trajectory.mutable_trajectory_point(1);
    switch (fault) {
      case 0: p->set_relative_time(0.5); break;
      case 1: p->set_relative_time(0.0); break;
      case 2: p->mutable_path_point()->set_theta(nan); break;
      case 3: p->mutable_path_point()->set_z(nan); break;
      case 4: p->mutable_path_point()->set_kappa(nan); break;
      case 5: p->set_v(nan); break;
      case 6: p->set_a(nan); break;
      case 7: p->set_da(nan); break;
      case 8: p->mutable_path_point()->set_x(nan); break;
    }
    Check(!output.Build(observation, TurnType::STRAIGHT, 0, 0, pose, 1, 1,
                        &trajectory), "invalid raw trajectory accepted");
  }
  frame.trajectory = valid;
  Check(!output.Build(observation, TurnType::STRAIGHT, 0, 0, pose, nan, 1,
                      &trajectory), "nonfinite raw timestamp accepted");
  Eigen::Affine3d bad_pose = pose;
  bad_pose.translation().x() = nan;
  Check(!output.Build(observation, TurnType::STRAIGHT, 0, 0, bad_pose, 1, 1,
                      &trajectory), "nonfinite raw pose accepted");
  frame.ego_waypoints_are_absolute = false;
  Check(!output.Build(observation, TurnType::STRAIGHT, 0, 0, pose, 1, 1,
                      &trajectory), "legacy deltas silently used as raw poses");
  frame.ego_waypoints_are_absolute = true;
  frame.trajectory.Clear();
  for (int i = 0; i < 2; ++i) {
    auto* p = frame.trajectory.add_trajectory_point();
    p->mutable_path_point()->set_x(i + 1.0);
    p->mutable_path_point()->set_theta(i == 0 ? kPi - 0.01 : -kPi + 0.01);
    p->set_relative_time(0.5 * (i + 1));
  }
  Check(output.Build(observation, TurnType::STRAIGHT, 0, 0, pose, 1, 1,
                     &trajectory) &&
            std::abs(trajectory.trajectory_point(0).path_point().kappa() -
                     0.02) < 1e-9,
        "heading wrap produced a curvature spike");
  frame.trajectory.mutable_trajectory_point()->RemoveLast();
  Check(!output.Build(observation, TurnType::STRAIGHT, 0, 0, pose, 1, 1,
                      &trajectory), "single raw point accepted");
}

}  // namespace
}  // namespace camera
}  // namespace perception
}  // namespace apollo

int main(int argc, char** argv) {
  apollo::cyber::Init(argv[0]);
  try {
    using namespace apollo::perception::camera;
    TestGeometry();
    TestConfig();
    TestInput();
    TestPlanContract();
    TestOutput();
    TestOutputWithoutPostprocessing();
  } catch (const std::exception& e) {
    std::cerr << "FAIL: " << e.what() << '\n';
    return 1;
  }
  std::cout << "PASS: planner step, decoded result, future grids, legacy config "
               "and optional trajectory postprocessing contracts\n";
  return 0;
}
