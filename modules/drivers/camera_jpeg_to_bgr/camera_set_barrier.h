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

#pragma once

#include <chrono>
#include <cstddef>
#include <deque>
#include <functional>
#include <map>
#include <mutex>
#include <string>
#include <utility>
#include <vector>

namespace apollo {
namespace drivers {
namespace camera_jpeg_to_bgr {

// Holds per-camera frames until one frame from each camera shares a
// measurement time, then returns those publish callbacks together. Early
// cameras are decoded by the caller before Add(); only the publish waits.
class CameraSetBarrier {
 public:
  using Clock = std::chrono::steady_clock;
  using PublishFn = std::function<bool()>;

  struct Frame {
    std::string camera;
    double measurement_s = 0.0;
    Clock::time_point arrived{};
    PublishFn publish;
  };

  CameraSetBarrier(int expected_cameras, double tolerance_s, double hold_s)
      : expected_(expected_cameras),
        tolerance_s_(tolerance_s),
        hold_s_(hold_s) {}

  void Configure(int expected_cameras, double tolerance_s, double hold_s) {
    std::lock_guard<std::mutex> lock(mu_);
    expected_ = expected_cameras;
    tolerance_s_ = tolerance_s;
    hold_s_ = hold_s;
  }

  // `now` is the caller's clock so tests can advance time without sleeping.
  // A frame with measurement_s <= 0, or a barrier expecting fewer than 2
  // cameras, is returned immediately.
  std::vector<PublishFn> Add(Frame frame, Clock::time_point now) {
    std::vector<PublishFn> ready;
    if (!frame.publish) {
      return ready;
    }
    std::lock_guard<std::mutex> lock(mu_);
    if (expected_ < 2 || frame.measurement_s <= 0.0) {
      ready.push_back(std::move(frame.publish));
      return ready;
    }
    auto& queue = queues_[frame.camera];
    queue.push_back(std::move(frame));
    while (queue.size() > kMaxQueuedPerCamera) {
      ready.push_back(std::move(queue.front().publish));
      queue.pop_front();
    }
    CollectLocked(now, &ready);
    return ready;
  }

 private:
  static constexpr std::size_t kMaxQueuedPerCamera = 3;

  void CollectLocked(Clock::time_point now, std::vector<PublishFn>* ready) {
    while (true) {
      std::vector<std::string> cameras;
      cameras.reserve(queues_.size());
      for (const auto& item : queues_) {
        if (!item.second.empty()) {
          cameras.push_back(item.first);
        }
      }
      if (cameras.empty()) {
        return;
      }

      double oldest = queues_[cameras.front()].front().measurement_s;
      double newest = oldest;
      std::string oldest_cam = cameras.front();
      std::string oldest_arrival_cam = cameras.front();
      Clock::time_point oldest_arrival =
          queues_[cameras.front()].front().arrived;
      for (const auto& camera : cameras) {
        const Frame& head = queues_[camera].front();
        if (head.measurement_s < oldest) {
          oldest = head.measurement_s;
          oldest_cam = camera;
        }
        if (head.measurement_s > newest) {
          newest = head.measurement_s;
        }
        if (head.arrived < oldest_arrival) {
          oldest_arrival = head.arrived;
          oldest_arrival_cam = camera;
        }
      }

      if (static_cast<int>(cameras.size()) >= expected_ &&
          newest - oldest <= tolerance_s_) {
        for (const auto& camera : cameras) {
          ready->push_back(std::move(queues_[camera].front().publish));
          queues_[camera].pop_front();
        }
        continue;
      }
      if (static_cast<int>(cameras.size()) >= expected_ &&
          newest - oldest > tolerance_s_) {
        ready->push_back(std::move(queues_[oldest_cam].front().publish));
        queues_[oldest_cam].pop_front();
        continue;
      }
      const double waited =
          std::chrono::duration<double>(now - oldest_arrival).count();
      if (waited >= hold_s_) {
        ready->push_back(
            std::move(queues_[oldest_arrival_cam].front().publish));
        queues_[oldest_arrival_cam].pop_front();
        continue;
      }
      return;
    }
  }

  std::mutex mu_;
  int expected_ = 0;
  double tolerance_s_ = 0.0;
  double hold_s_ = 0.0;
  std::map<std::string, std::deque<Frame>> queues_;
};

}  // namespace camera_jpeg_to_bgr
}  // namespace drivers
}  // namespace apollo
