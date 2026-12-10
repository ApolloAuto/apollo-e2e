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

// Helpers for publishing drivers::Image without building the 6 MB `data`
// string: the small fields are serialized normally and the pixel bytes are
// written by the decoder straight into the shared-memory block, after a
// hand-written tag/length for field 8. Protobuf accepts fields in any order,
// so the result parses as an ordinary Image.

#include <cstddef>
#include <cstdint>

#include "google/protobuf/io/coded_stream.h"
#include "google/protobuf/wire_format_lite.h"

#include "modules/common_msgs/sensor_msgs/sensor_image.pb.h"

namespace apollo {
namespace drivers {
namespace camera_jpeg_to_bgr {

// Reads the frame size from the JPEG SOF marker without decoding.
// Returns false for anything that is not a well-formed baseline/progressive
// JPEG header; the caller then uses the copying path.
inline bool ReadJpegSize(const uint8_t* data, std::size_t size,
                         uint32_t* width, uint32_t* height) {
  if (data == nullptr || size < 4 || data[0] != 0xFF || data[1] != 0xD8) {
    return false;
  }
  std::size_t pos = 2;
  while (pos + 4 <= size) {
    if (data[pos] != 0xFF) {
      return false;
    }
    uint8_t marker = data[pos + 1];
    if (marker == 0xFF) {  // fill byte
      ++pos;
      continue;
    }
    pos += 2;
    if (marker == 0x01 || (marker >= 0xD0 && marker <= 0xD7)) {
      continue;  // markers without a length field
    }
    if (marker == 0xD9 || marker == 0xDA) {
      return false;  // end of image / start of scan before any SOF
    }
    if (pos + 2 > size) {
      return false;
    }
    const std::size_t length = (static_cast<std::size_t>(data[pos]) << 8) |
                               data[pos + 1];
    if (length < 2 || pos + length > size) {
      return false;
    }
    const bool is_sof = marker >= 0xC0 && marker <= 0xCF && marker != 0xC4 &&
                        marker != 0xC8 && marker != 0xCC;
    if (is_sof) {
      if (length < 7) {
        return false;
      }
      *height = (static_cast<uint32_t>(data[pos + 3]) << 8) | data[pos + 4];
      *width = (static_cast<uint32_t>(data[pos + 5]) << 8) | data[pos + 6];
      return *width > 0 && *height > 0;
    }
    pos += length;
  }
  return false;
}

// Bytes in front of the pixel data: `meta` (which must not set `data`)
// followed by the tag and length of field 8.
inline std::size_t ImageWirePrefixSize(const Image& meta,
                                       std::size_t data_size) {
  using google::protobuf::io::CodedOutputStream;
  return meta.ByteSizeLong() +
         CodedOutputStream::VarintSize32(
             google::protobuf::internal::WireFormatLite::MakeTag(
                 Image::kDataFieldNumber,
                 google::protobuf::internal::WireFormatLite::
                     WIRETYPE_LENGTH_DELIMITED)) +
         CodedOutputStream::VarintSize64(data_size);
}

// Writes the prefix into `out`, which must hold ImageWirePrefixSize() bytes.
// The caller then writes exactly `data_size` pixel bytes right after it.
inline bool WriteImageWirePrefix(const Image& meta, std::size_t data_size,
                                 uint8_t* out, std::size_t out_size) {
  using google::protobuf::internal::WireFormatLite;
  using google::protobuf::io::CodedOutputStream;
  if (meta.has_data() || out == nullptr ||
      out_size != ImageWirePrefixSize(meta, data_size)) {
    return false;
  }
  const std::size_t meta_size = meta.ByteSizeLong();
  if (!meta.SerializeToArray(out, static_cast<int>(meta_size))) {
    return false;
  }
  uint8_t* p = out + meta_size;
  p = CodedOutputStream::WriteVarint32ToArray(
      WireFormatLite::MakeTag(Image::kDataFieldNumber,
                              WireFormatLite::WIRETYPE_LENGTH_DELIMITED),
      p);
  p = CodedOutputStream::WriteVarint64ToArray(data_size, p);
  return static_cast<std::size_t>(p - out) == out_size;
}

}  // namespace camera_jpeg_to_bgr
}  // namespace drivers
}  // namespace apollo
