/******************************************************************************
 * Copyright 2026 The Apollo Authors. All Rights Reserved.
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

#include <array>
#include <cmath>
#include <iostream>
#include <memory>

#include "cyber/init.h"
#include "cyber/plugin_manager/plugin_manager.h"
#include "modules/e2e/e2e_interface_base/base_e2e_model.h"
#include "modules/e2e/pipeline/plan_contract.h"

namespace {

namespace camera = apollo::perception::camera;

struct Sample {
  float speed_mps;
  std::array<double, 4> expected_xy;
};

int Run(const char* config_dir) {
  auto* plugins = apollo::cyber::plugin_manager::PluginManager::Instance();
  plugins->LoadInstalledPlugins();
  auto planner = plugins->CreateInstance<camera::BaseE2EModel>(
      "apollo::perception::camera::MinimalPlanner");
  if (!planner) {
    std::cerr << "FAIL: Cyber could not create MinimalPlanner. Check the "
                 "plugin index, plugins.xml and libminimal_model.so.\n";
    return 1;
  }
  camera::E2EInitOptions options;
  options.config_path = config_dir;
  options.config_file = "minimal.pb.txt";
  if (!planner->Init(options, {}) || !planner->InputSpec().IsValid()) {
    std::cerr << "FAIL: MinimalPlanner init, model directory " << config_dir
              << '\n';
    return 1;
  }

  // Run a second input through the same engine to catch stale output buffers.
  const Sample samples[] = {{2.0f, {1.0, 0.25, 2.0, 0.5}},
                            {4.0f, {2.0, 0.5, 4.0, 1.0}}};
  camera::E2EObservation observation;
  observation.chassis = std::make_shared<apollo::canbus::Chassis>();
  for (const auto& sample : samples) {
    observation.chassis->set_speed_mps(sample.speed_mps);
    camera::E2EPlanOutput output;
    if (!planner->Step(observation, &output) ||
        !camera::ValidE2EPlanOutput(output) ||
        output.ego_plan.trajectory_point_size() != 2 ||
        !output.objects.empty()) {
      std::cerr << "FAIL: decoded E2EPlanOutput for speed " << sample.speed_mps
                << '\n';
      return 1;
    }
    std::cout << "speed=" << sample.speed_mps << " m/s";
    for (int i = 0; i < 2; ++i) {
      const auto& point = output.ego_plan.trajectory_point(i);
      const auto& path = point.path_point();
      if (std::abs(path.x() - sample.expected_xy[2 * i]) > 1e-5 ||
          std::abs(path.y() - sample.expected_xy[2 * i + 1]) > 1e-5 ||
          point.relative_time() != (i + 1) * 0.5) {
        std::cerr << "\nFAIL: unexpected point " << i << " (" << path.x()
                  << ", " << path.y() << ") at " << point.relative_time()
                  << " s\n";
        return 1;
      }
      std::cout << " (" << path.x() << ", " << path.y() << ")@"
                << point.relative_time() << "s";
    }
    std::cout << '\n';
  }
  std::cout << "PASS: Cyber -> TensorRT -> E2EPlanOutput\n";
  return 0;
}

}  // namespace

int main(int argc, char** argv) {
  if (argc != 2) {
    std::cerr << "Usage: " << argv[0] << " ABSOLUTE_MODEL_DIR\n";
    return 2;
  }
  if (!apollo::cyber::Init(argv[0])) {
    std::cerr << "FAIL: Cyber init\n";
    return 1;
  }
  return Run(argv[1]);
}
