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

#include <functional>
#include <memory>
#include <string>

#include "cyber/component/component.h"
#include "cyber/base/concurrent_object_pool.h"
#include "cyber/cyber.h"
#include "modules/drivers/camera_jpeg_to_bgr/proto/config.pb.h"
#include "modules/common_msgs/sensor_msgs/sensor_image.pb.h"

namespace cv {
class Mat;
}  // namespace cv

using apollo::cyber::base::CCObjectPool;
using apollo::cyber::Component;
using apollo::cyber::Reader;
using apollo::cyber::Writer;
using apollo::drivers::CompressedImage;
using apollo::drivers::Image;
using Config = apollo::drivers::camera_jpeg_to_bgr::config::Config;

namespace apollo {
namespace drivers {
namespace camera_jpeg_to_bgr {

class JpegToBgrComponent : public Component<CompressedImage> {
 public:
  JpegToBgrComponent() = default;
  ~JpegToBgrComponent();

  bool Init() override;
  bool Proc(const std::shared_ptr<CompressedImage>& compressed_image) override;

 private:
  bool InitJpegDecoder();
  void CleanupJpegDecoder();
  // Decodes into a loaned shm block and publishes it. Returns false when the
  // frame must go through the copying path instead; nothing was published.
  bool PublishZeroCopy(const CompressedImage& compressed, const cv::Mat& jpeg);
  // Runs `publish` immediately, or holds it until the other cameras in this
  // process have a frame at the same measurement time.
  bool PublishWhenSetReady(double measurement_time,
                           std::function<bool()> publish);
  void SaveImage(const cv::Mat& bgr_image);

 private:
  std::shared_ptr<CCObjectPool<Image>> image_pool_;
  std::shared_ptr<Writer<Image>> writer_;

  Config config_;
  uint32_t width_ = 0;
  uint32_t height_ = 0;

  // Image saving
  bool save_images_ = false;
  std::string save_path_;
  uint32_t save_interval_ = 30;
  uint32_t frame_counter_ = 0;

  bool zero_copy_publish_ = true;
  bool sync_publish_ = true;
  int sync_camera_count_ = 6;
  double sync_tolerance_s_ = 0.030;
  double sync_hold_s_ = 0.200;
  uint64_t zero_copy_frames_ = 0;
  uint64_t copy_frames_ = 0;
};

CYBER_REGISTER_COMPONENT(JpegToBgrComponent)

}  // namespace camera_jpeg_to_bgr
}  // namespace drivers
}  // namespace apollo
