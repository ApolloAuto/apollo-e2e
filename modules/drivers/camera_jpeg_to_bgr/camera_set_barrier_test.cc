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

#include "modules/drivers/camera_jpeg_to_bgr/camera_set_barrier.h"

#include <chrono>
#include <memory>
#include <string>
#include <vector>

#include "gtest/gtest.h"

namespace apollo {
namespace drivers {
namespace camera_jpeg_to_bgr {

namespace {

using Clock = CameraSetBarrier::Clock;

CameraSetBarrier::Frame MakeFrame(
    const std::string& camera, double t_s, int arrived_ms,
    const std::shared_ptr<std::vector<std::string>>& log) {
  CameraSetBarrier::Frame frame;
  frame.camera = camera;
  frame.measurement_s = t_s;
  frame.arrived = Clock::time_point(std::chrono::milliseconds(arrived_ms));
  frame.publish = [log, camera]() {
    log->push_back(camera);
    return true;
  };
  return frame;
}

std::vector<std::string> PushFrame(
    CameraSetBarrier* barrier, const std::string& camera, double t_s,
    int arrived_ms, const std::shared_ptr<std::vector<std::string>>& log) {
  const std::size_t before = log->size();
  auto ready = barrier->Add(
      MakeFrame(camera, t_s, arrived_ms, log),
      Clock::time_point(std::chrono::milliseconds(arrived_ms)));
  for (auto& publish : ready) {
    publish();
  }
  return std::vector<std::string>(log->begin() + static_cast<std::ptrdiff_t>(before),
                                  log->end());
}

}  // namespace

TEST(CameraSetBarrierTest, PublishesTheSetWhenTheLastCameraArrives) {
  CameraSetBarrier barrier(6, 0.030, 0.120);
  auto log = std::make_shared<std::vector<std::string>>();
  const std::vector<std::string> cameras = {
      "front", "right_front", "left_front", "rear", "left_rear", "right_rear"};
  for (int i = 0; i < 5; ++i) {
    EXPECT_TRUE(
        PushFrame(&barrier, cameras[i], 10.0 + i * 0.001, 1000 + i * 10, log)
            .empty());
  }
  auto published = PushFrame(&barrier, cameras[5], 10.012, 1070, log);
  EXPECT_EQ(published.size(), 6u);
}

TEST(CameraSetBarrierTest, ReleasesAStaleHeadBeforeMatchingTheNextSet) {
  CameraSetBarrier barrier(2, 0.030, 0.120);
  auto log = std::make_shared<std::vector<std::string>>();
  EXPECT_TRUE(PushFrame(&barrier, "front", 10.0, 1000, log).empty());
  EXPECT_TRUE(PushFrame(&barrier, "front", 10.1, 1100, log).empty());
  auto published = PushFrame(&barrier, "rear", 10.1, 1110, log);
  ASSERT_EQ(published.size(), 3u);
  EXPECT_EQ(published[0], "front");
  EXPECT_EQ(published[1], "front");
  EXPECT_EQ(published[2], "rear");
}

TEST(CameraSetBarrierTest, HoldTimeoutReleasesAPartialSet) {
  CameraSetBarrier barrier(6, 0.030, 0.120);
  auto log = std::make_shared<std::vector<std::string>>();
  EXPECT_TRUE(PushFrame(&barrier, "rear", 10.0, 1000, log).empty());
  EXPECT_TRUE(PushFrame(&barrier, "front", 10.005, 1020, log).empty());
  auto published = PushFrame(&barrier, "front", 10.105, 1130, log);
  bool released_rear = false;
  for (const auto& camera : published) {
    released_rear = released_rear || camera == "rear";
  }
  EXPECT_TRUE(released_rear);
}

TEST(CameraSetBarrierTest, ZeroTimestampPublishesImmediately) {
  CameraSetBarrier barrier(6, 0.030, 0.120);
  auto log = std::make_shared<std::vector<std::string>>();
  auto published = PushFrame(&barrier, "rear", 0.0, 1000, log);
  ASSERT_EQ(published.size(), 1u);
  EXPECT_EQ(published[0], "rear");
}

}  // namespace camera_jpeg_to_bgr
}  // namespace drivers
}  // namespace apollo
