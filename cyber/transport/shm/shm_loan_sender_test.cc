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

#include "cyber/transport/transmitter/shm_transmitter.h"

#include <cstring>

#include "gtest/gtest.h"

#include "cyber/message/raw_message.h"
#include "cyber/transport/shm/segment_factory.h"

namespace apollo {
namespace cyber {
namespace transport {

TEST(ShmLoanSenderTest, PublishKeepsCallerSenderIdAndSeq) {
  proto::RoleAttributes attr;
  attr.set_channel_name("/cyber_shm_loan_sender_test");
  attr.set_channel_id(0x43594211);
  attr.set_host_ip("127.0.0.1");
  attr.set_host_name("localhost");
  attr.set_message_type(message::MessageType<message::RawMessage>());

  ShmTransmitter<message::RawMessage> transmitter(attr);
  transmitter.Enable(attr);
  ASSERT_TRUE(transmitter.IsLoanSupported());

  LoanedMessage<message::RawMessage> loan;
  ASSERT_TRUE(transmitter.Loan(32, &loan));
  std::memset(loan.data(), 0x11, 32);
  ASSERT_TRUE(loan.set_size(32));

  Identity sender(false);
  char raw[ID_SIZE];
  std::memset(raw, 0x5a, sizeof(raw));
  sender.set_data(raw);
  EXPECT_NE(sender, transmitter.id());

  MessageInfo info(sender, 42);
  info.set_send_time(99);
  ASSERT_TRUE(transmitter.Publish(std::move(loan), info));

  auto segment = SegmentFactory::CreateSegment(attr.channel_id());
  ASSERT_NE(segment, nullptr);
  bool found = false;
  for (uint32_t index = 0; index < 512 && !found; ++index) {
    ReadableBlock block;
    block.index = index;
    if (!segment->AcquireBlockToRead(&block)) {
      continue;
    }
    if (block.block->msg_size() == 32 && block.block->publish_seq() != 0) {
      MessageInfo parsed;
      const char* addr =
          reinterpret_cast<const char*>(block.buf) + block.block->msg_size();
      if (parsed.DeserializeFrom(addr, block.block->msg_info_size()) &&
          parsed.sender_id() == sender && parsed.seq_num() == 42) {
        EXPECT_EQ(99u, parsed.send_time());
        EXPECT_NE(parsed.sender_id(), transmitter.id());
        EXPECT_EQ(block.block->publish_seq(), 1u);
        found = true;
      }
    }
    segment->ReleaseReadBlock(block);
  }
  EXPECT_TRUE(found);
}

}  // namespace transport
}  // namespace cyber
}  // namespace apollo
