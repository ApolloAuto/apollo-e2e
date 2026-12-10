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

#include "modules/drivers/camera_jpeg_to_bgr/jpeg_to_bgr_component.h"

#include <cstdlib>
#include <exception>
#include <iostream>

#include "cyber/time/time.h"
#include "modules/drivers/camera_jpeg_to_bgr/camera_set_barrier.h"
#include "modules/drivers/camera_jpeg_to_bgr/image_wire.h"
#include "opencv2/opencv.hpp"

namespace apollo {
namespace drivers {
namespace camera_jpeg_to_bgr {

namespace {

CameraSetBarrier& SharedCameraSetBarrier() {
  static CameraSetBarrier barrier(6, 0.030, 0.200);
  return barrier;
}

}  // namespace

bool JpegToBgrComponent::Init() {
  if (!GetProtoConfig(&config_)) {
    AERROR << "Parse config file failed: " << ConfigFilePath();
    return false;
  }
  AINFO << "JPEG to BGR config: \n" << config_.DebugString();

  try {
    image_pool_.reset(new CCObjectPool<Image>(
        config_.image_pool_size()));
    image_pool_->ConstructAll();
  } catch (const std::bad_alloc& e) {
    AERROR << e.what();
    return false;
  }

  width_ = config_.width();
  height_ = config_.height();

  writer_ = node_->CreateWriter<Image>(
      config_.output_channel());

  // Initialize image saving parameters
  save_images_ = config_.save_images();
  save_path_ = config_.save_path().empty() ? "/tmp/jpeg_images/" : config_.save_path();
  save_interval_ = config_.save_interval() == 0 ? 30 : config_.save_interval();
  frame_counter_ = 0;
  zero_copy_publish_ = config_.zero_copy_publish();
  sync_publish_ = config_.sync_publish();
  sync_camera_count_ = static_cast<int>(config_.sync_camera_count());
  sync_tolerance_s_ = static_cast<double>(config_.sync_tolerance_ms()) / 1000.0;
  sync_hold_s_ = static_cast<double>(config_.sync_hold_ms()) / 1000.0;
  if (const char* env = std::getenv("APOLLO_JPEG_SYNC")) {
    sync_publish_ = std::string(env) != "0";
  }
  if (const char* env = std::getenv("APOLLO_JPEG_SYNC_TOL_MS")) {
    sync_tolerance_s_ = std::atof(env) / 1000.0;
  }
  if (const char* env = std::getenv("APOLLO_JPEG_SYNC_HOLD_MS")) {
    sync_hold_s_ = std::atof(env) / 1000.0;
  }
  if (sync_publish_) {
    SharedCameraSetBarrier().Configure(sync_camera_count_, sync_tolerance_s_,
                                       sync_hold_s_);
  }
  AINFO << "zero_copy_publish: " << zero_copy_publish_
        << " sync_publish: " << sync_publish_
        << " cameras: " << sync_camera_count_
        << " tolerance_ms: " << sync_tolerance_s_ * 1000.0
        << " hold_ms: " << sync_hold_s_ * 1000.0;

  // Create save directory
  if (save_images_) {
    std::string mkdir_cmd = "mkdir -p " + save_path_;
    system(mkdir_cmd.c_str());
    AINFO << "Image saving enabled, path: " << save_path_ << ", interval: " << save_interval_;
  }

  return true;
}

bool JpegToBgrComponent::Proc(const std::shared_ptr<CompressedImage>& compressed_image) {
  static int frame_count = 0;
  static int success_count = 0;
  frame_count++;

  if (!compressed_image || compressed_image->data().empty()) {
    AWARN << "Empty compressed image data";
    return false;
  }

  // Wrap the JPEG bytes in place; imdecode only reads them.
  const std::string& jpeg_bytes = compressed_image->data();
  const cv::Mat jpeg(1, static_cast<int>(jpeg_bytes.size()), CV_8UC1,
                     const_cast<char*>(jpeg_bytes.data()));

  if (zero_copy_publish_) {
    try {
      if (PublishZeroCopy(*compressed_image, jpeg)) {
        ++zero_copy_frames_;
        success_count++;
        AINFO_IF(frame_count % 100 == 0)
            << "Decoded " << success_count << "/" << frame_count
            << " frames, zero-copy " << zero_copy_frames_ << ", copied "
            << copy_frames_;
        return true;
      }
    } catch (std::exception& e) {
      AERROR << "Zero-copy JPEG decode exception: " << e.what();
      return false;
    }
  }

  auto image = image_pool_->GetObject();
  image->mutable_header()->CopyFrom(compressed_image->header());
  image->set_frame_id(compressed_image->frame_id());
  image->set_measurement_time(compressed_image->measurement_time());

  try {
    cv::Mat img = cv::imdecode(jpeg, cv::IMREAD_COLOR);

    if (img.empty()) {
      AWARN << "Failed to decode JPEG image";
      return false;
    }

    // If config width/height is specified, resize the image
    uint32_t output_width = img.cols;
    uint32_t output_height = img.rows;

    if (width_ > 0 && height_ > 0) {
      cv::Mat img_resized;
      cv::resize(img, img_resized, cv::Size(width_, height_));
      img = img_resized;
      output_width = width_;
      output_height = height_;
    }

    image->set_width(output_width);
    image->set_height(output_height);
    image->set_encoding("bgr8");
    image->set_step(output_width * 3);

    if (!img.isContinuous()) {
      img = img.clone();
    }
    image->mutable_data()->assign(img.datastart, img.dataend);

    success_count++;
    ++copy_frames_;
    AINFO_IF(frame_count % 100 == 0)
        << "Decoded " << success_count << "/" << frame_count
        << " frames, zero-copy " << zero_copy_frames_ << ", copied "
        << copy_frames_;

    if (save_images_ && frame_counter_ % save_interval_ == 0) {
      SaveImage(img);
    }
    frame_counter_++;
  } catch (std::exception& e) {
    AERROR << "JPEG to BGR conversion exception: " << e.what();
    return false;
  }

  return PublishWhenSetReady(
      compressed_image->measurement_time(),
      [this, image]() { return writer_->Write(image); });
}

bool JpegToBgrComponent::PublishWhenSetReady(double measurement_time,
                                            std::function<bool()> publish) {
  if (!sync_publish_) {
    return publish();
  }
  auto ready = SharedCameraSetBarrier().Add(
      CameraSetBarrier::Frame{config_.output_channel(), measurement_time,
                              CameraSetBarrier::Clock::now(),
                              std::move(publish)},
      CameraSetBarrier::Clock::now());
  bool ok = true;
  for (auto& fn : ready) {
    if (fn) {
      ok = fn() && ok;
    }
  }
  (void)ok;
  // Held frames stay in the barrier. Returning false would make the caller
  // publish the same pixels a second time on the copying path.
  return true;
}

bool JpegToBgrComponent::PublishZeroCopy(const CompressedImage& compressed,
                                         const cv::Mat& jpeg) {
  uint32_t src_width = 0;
  uint32_t src_height = 0;
  if (!ReadJpegSize(jpeg.ptr<uint8_t>(), jpeg.total(), &src_width,
                    &src_height)) {
    return false;
  }
  const bool resize = width_ > 0 && height_ > 0 &&
                      (width_ != src_width || height_ != src_height);
  const uint32_t out_width = resize ? width_ : src_width;
  const uint32_t out_height = resize ? height_ : src_height;

  Image meta;
  meta.mutable_header()->CopyFrom(compressed.header());
  meta.set_frame_id(compressed.frame_id());
  meta.set_measurement_time(compressed.measurement_time());
  meta.set_width(out_width);
  meta.set_height(out_height);
  meta.set_encoding("bgr8");
  meta.set_step(out_width * 3);

  const std::size_t data_size =
      static_cast<std::size_t>(out_width) * out_height * 3;
  const std::size_t prefix_size = ImageWirePrefixSize(meta, data_size);

  // Loan fails when this channel has no shm reader; Write() then reaches the
  // intra/RTPS readers, so that is not an error.
  Writer<Image>::LoanedMessage loan;
  if (!writer_->Loan(prefix_size + data_size, &loan)) {
    return false;
  }
  if (!WriteImageWirePrefix(meta, data_size, loan.data(), prefix_size)) {
    return false;  // dropping the loan releases the block unpublished
  }

  uint8_t* pixels = loan.data() + prefix_size;
  cv::Mat dst(static_cast<int>(out_height), static_cast<int>(out_width),
              CV_8UC3, pixels);
  if (resize) {
    cv::Mat decoded = cv::imdecode(jpeg, cv::IMREAD_COLOR);
    if (decoded.empty()) {
      return false;
    }
    cv::resize(decoded, dst, dst.size());
  } else {
    cv::imdecode(jpeg, cv::IMREAD_COLOR, &dst);
  }
  // imdecode/resize reallocate when the result does not fit (e.g. an EXIF
  // rotation swaps width and height); then the bytes are not in the block.
  if (dst.data != pixels || dst.cols != static_cast<int>(out_width) ||
      dst.rows != static_cast<int>(out_height) || dst.type() != CV_8UC3) {
    AWARN_EVERY(100) << "JPEG decoded to " << dst.cols << "x" << dst.rows
                     << " instead of " << out_width << "x" << out_height
                     << ", using the copying path";
    return false;
  }

  if (!loan.set_size(prefix_size + data_size)) {
    return false;
  }
  if (save_images_ && frame_counter_ % save_interval_ == 0) {
    SaveImage(dst);
  }
  auto held =
      std::make_shared<Writer<Image>::LoanedMessage>(std::move(loan));
  auto writer = writer_;
  const std::string channel = config_.output_channel();
  if (!PublishWhenSetReady(
          compressed.measurement_time(), [held, writer, channel]() {
            if (!writer->Publish(std::move(*held))) {
              AWARN_EVERY(100) << "Zero-copy publish failed on " << channel;
            }
            return true;
          })) {
    return false;
  }
  frame_counter_++;
  return true;
}

void JpegToBgrComponent::SaveImage(const cv::Mat& bgr_image) {
  std::string filename = save_path_ + "frame_" + std::to_string(frame_counter_) + ".jpg";

  if (cv::imwrite(filename, bgr_image)) {
    AINFO << "Saved image: " << filename;
  } else {
    AWARN << "Failed to save image: " << filename;
  }
}

JpegToBgrComponent::~JpegToBgrComponent() {
  // No cleanup needed for OpenCV
}

}  // namespace camera_jpeg_to_bgr
}  // namespace drivers
}  // namespace apollo
