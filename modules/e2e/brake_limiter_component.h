/******************************************************************************
 * Copyright 2024 The Apollo Authors. All Rights Reserved.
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
#pragma once

#include <memory>

#include "modules/common_msgs/control_msgs/control_cmd.pb.h"

#include "cyber/cyber.h"

namespace apollo {
namespace perception {
namespace camera {

// Clamps ControlCommand.brake (% [0,100]) to <= kMaxBrakePercent and forwards
// to a separate output channel that canbus subscribes to.
class BrakeLimiterComponent final
    : public cyber::Component<apollo::control::ControlCommand> {
 public:
  bool Init() override;
  bool Proc(const std::shared_ptr<apollo::control::ControlCommand>& msg) override;

 private:
  static constexpr double kMaxBrakePercent = 10.0;
  std::shared_ptr<cyber::Writer<apollo::control::ControlCommand>> writer_;
};

CYBER_REGISTER_COMPONENT(BrakeLimiterComponent);

}  // namespace camera
}  // namespace perception
}  // namespace apollo
