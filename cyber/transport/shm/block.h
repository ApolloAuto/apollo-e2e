/******************************************************************************
 * Copyright 2018 The Apollo Authors. All Rights Reserved.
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

#ifndef CYBER_TRANSPORT_SHM_BLOCK_H_
#define CYBER_TRANSPORT_SHM_BLOCK_H_

#include <atomic>
#include <cstdint>

namespace apollo {
namespace cyber {
namespace transport {

// Shared-memory reader/writer lock. The holder of each lock is a pid, so a
// crashed process can be reclaimed instead of pinning the block forever.
// Eight reader slots match the arena block's 128-byte metadata budget.
class ShmBlockLock {
 public:
  static constexpr int kMaxReaderSlots = 8;

  bool TryLockForWrite();
  bool TryLockForRead();
  void ReleaseWriteLock();
  void ReleaseReadLock();

  bool write_locked() const {
    return write_owner_pid_.load(std::memory_order_acquire) != 0;
  }

  // Bumped once per successful publish, while the write lock is held.
  // Zero means the block has not been published.
  uint64_t BumpPublishSeq();
  uint64_t publish_seq() const {
    return publish_seq_.load(std::memory_order_acquire);
  }

  void Reset();

 private:
  void ReclaimDeadReaders();
  static bool ProcessAlive(int32_t pid);

  std::atomic<int32_t> write_owner_pid_ = {0};
  std::atomic<uint64_t> publish_seq_ = {0};
  std::atomic<int32_t> reader_pids_[kMaxReaderSlots] = {};
};

class Block {
  friend class Segment;

 public:
  Block();
  virtual ~Block();

  uint64_t msg_size() const { return msg_size_; }
  void set_msg_size(uint64_t msg_size) { msg_size_ = msg_size; }

  uint64_t msg_info_size() const { return msg_info_size_; }
  void set_msg_info_size(uint64_t msg_info_size) {
    msg_info_size_ = msg_info_size;
  }

  uint64_t BumpPublishSeq() { return lock_.BumpPublishSeq(); }
  uint64_t publish_seq() const { return lock_.publish_seq(); }

  static const int32_t kRWLockFree;
  static const int32_t kWriteExclusive;
  static const int32_t kMaxTryLockTimes;

 private:
  bool TryLockForWrite() { return lock_.TryLockForWrite(); }
  bool TryLockForRead() { return lock_.TryLockForRead(); }
  void ReleaseWriteLock() { lock_.ReleaseWriteLock(); }
  void ReleaseReadLock() { lock_.ReleaseReadLock(); }

  ShmBlockLock lock_;
  uint64_t msg_size_;
  uint64_t msg_info_size_;
};

}  // namespace transport
}  // namespace cyber
}  // namespace apollo

#endif  // CYBER_TRANSPORT_SHM_BLOCK_H_
