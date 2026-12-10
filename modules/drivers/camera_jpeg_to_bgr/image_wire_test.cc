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

#include "modules/drivers/camera_jpeg_to_bgr/image_wire.h"

#include <cstring>
#include <string>
#include <vector>

#include "gtest/gtest.h"
#include "opencv2/core.hpp"
#include "opencv2/imgcodecs.hpp"

namespace apollo {
namespace drivers {
namespace camera_jpeg_to_bgr {
namespace {

Image MakeMeta(uint32_t width, uint32_t height) {
  Image meta;
  meta.mutable_header()->set_timestamp_sec(1726729051.5);
  meta.mutable_header()->set_frame_id("camera_front");
  meta.set_frame_id("camera_front");
  meta.set_measurement_time(1726729051.43);
  meta.set_width(width);
  meta.set_height(height);
  meta.set_encoding("bgr8");
  meta.set_step(width * 3);
  return meta;
}

TEST(ImageWireTest, PrefixPlusPixelsParsesAsImage) {
  // Sizes chosen so the data length varint is 1, 2 and 4 bytes.
  for (const auto& wh : std::vector<std::pair<uint32_t, uint32_t>>{
           {4, 2}, {64, 32}, {1920, 1080}}) {
    const Image meta = MakeMeta(wh.first, wh.second);
    const std::size_t data_size =
        static_cast<std::size_t>(wh.first) * wh.second * 3;
    const std::size_t prefix = ImageWirePrefixSize(meta, data_size);
    std::vector<uint8_t> buf(prefix + data_size);
    ASSERT_TRUE(WriteImageWirePrefix(meta, data_size, buf.data(), prefix));
    for (std::size_t i = 0; i < data_size; ++i) {
      buf[prefix + i] = static_cast<uint8_t>(i * 31 + 7);
    }

    Image parsed;
    ASSERT_TRUE(parsed.ParseFromArray(buf.data(), static_cast<int>(buf.size())));
    EXPECT_EQ(meta.header().frame_id(), parsed.header().frame_id());
    EXPECT_DOUBLE_EQ(meta.measurement_time(), parsed.measurement_time());
    EXPECT_EQ(wh.first, parsed.width());
    EXPECT_EQ(wh.second, parsed.height());
    EXPECT_EQ("bgr8", parsed.encoding());
    ASSERT_EQ(data_size, parsed.data().size());
    EXPECT_EQ(0, memcmp(parsed.data().data(), buf.data() + prefix, data_size));

    // Same bytes as building the message the normal way.
    Image full = meta;
    full.set_data(std::string(buf.begin() + prefix, buf.end()));
    Image reparsed;
    ASSERT_TRUE(reparsed.ParseFromString(full.SerializeAsString()));
    EXPECT_EQ(reparsed.SerializeAsString(), parsed.SerializeAsString());
  }
}

TEST(ImageWireTest, RejectsWrongBuffer) {
  Image meta = MakeMeta(4, 2);
  const std::size_t prefix = ImageWirePrefixSize(meta, 24);
  std::vector<uint8_t> buf(prefix);
  EXPECT_FALSE(WriteImageWirePrefix(meta, 24, buf.data(), prefix - 1));
  EXPECT_FALSE(WriteImageWirePrefix(meta, 24, nullptr, prefix));
  meta.set_data("x");
  EXPECT_FALSE(WriteImageWirePrefix(meta, 24, buf.data(), prefix));
}

TEST(ImageWireTest, ReadsJpegSizeAndDecodesInPlace) {
  cv::Mat src(37, 53, CV_8UC3, cv::Scalar(10, 120, 230));
  std::vector<uint8_t> jpeg;
  ASSERT_TRUE(cv::imencode(".jpg", src, jpeg));

  uint32_t width = 0;
  uint32_t height = 0;
  ASSERT_TRUE(ReadJpegSize(jpeg.data(), jpeg.size(), &width, &height));
  EXPECT_EQ(53u, width);
  EXPECT_EQ(37u, height);

  std::vector<uint8_t> out(width * height * 3);
  cv::Mat dst(height, width, CV_8UC3, out.data());
  cv::imdecode(jpeg, cv::IMREAD_COLOR, &dst);
  EXPECT_EQ(out.data(), dst.data);  // decoded into our buffer, no realloc
  EXPECT_NEAR(230, out[2], 3);

  EXPECT_FALSE(ReadJpegSize(jpeg.data(), 3, &width, &height));
  std::vector<uint8_t> png;
  ASSERT_TRUE(cv::imencode(".png", src, png));
  EXPECT_FALSE(ReadJpegSize(png.data(), png.size(), &width, &height));
  std::vector<uint8_t> truncated(jpeg.begin(), jpeg.begin() + 20);
  EXPECT_FALSE(ReadJpegSize(truncated.data(), truncated.size(), &width, &height));
}

}  // namespace
}  // namespace camera_jpeg_to_bgr
}  // namespace drivers
}  // namespace apollo
