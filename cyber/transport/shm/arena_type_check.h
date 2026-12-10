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

#ifndef CYBER_TRANSPORT_SHM_ARENA_TYPE_CHECK_H_
#define CYBER_TRANSPORT_SHM_ARENA_TYPE_CHECK_H_

#include <type_traits>
#include <unordered_set>

#include "google/protobuf/descriptor.h"
#include "google/protobuf/message.h"

namespace apollo {
namespace cyber {
namespace transport {

// The arena transport hands the reader a pointer into the writer's protobuf
// arena. With protobuf 3.14 a string/bytes field on an arena is a std::string
// object whose character buffer is still allocated on the writer's heap once
// it is longer than the small-string buffer (15 bytes in libstdc++). Another
// process then reads a foreign heap pointer and crashes. Only message types
// without string/bytes fields at any depth can use the arena transport.
inline bool ArenaSafeDescriptor(
    const google::protobuf::Descriptor* descriptor,
    std::unordered_set<const google::protobuf::Descriptor*>* visited) {
  if (descriptor == nullptr) {
    return false;
  }
  if (!visited->insert(descriptor).second) {
    return true;
  }
  for (int i = 0; i < descriptor->field_count(); ++i) {
    const auto* field = descriptor->field(i);
    switch (field->cpp_type()) {
      case google::protobuf::FieldDescriptor::CPPTYPE_STRING:
        return false;
      case google::protobuf::FieldDescriptor::CPPTYPE_MESSAGE:
        if (!ArenaSafeDescriptor(field->message_type(), visited)) {
          return false;
        }
        break;
      default:
        break;
    }
  }
  return true;
}

template <typename MessageT>
bool IsArenaTransportSafe() {
  if constexpr (!std::is_base_of<google::protobuf::Message, MessageT>::value) {
    return false;
  } else {
    static const bool safe = [] {
      std::unordered_set<const google::protobuf::Descriptor*> visited;
      return ArenaSafeDescriptor(MessageT::descriptor(), &visited);
    }();
    return safe;
  }
}

}  // namespace transport
}  // namespace cyber
}  // namespace apollo

#endif  // CYBER_TRANSPORT_SHM_ARENA_TYPE_CHECK_H_
