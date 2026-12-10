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

#include "cyber/transport/shm/block.h"

#include <errno.h>
#include <signal.h>
#include <unistd.h>

#include "cyber/common/log.h"

namespace apollo {
namespace cyber {
namespace transport {

const int32_t Block::kRWLockFree = 0;
const int32_t Block::kWriteExclusive = -1;
const int32_t Block::kMaxTryLockTimes = 5;

namespace {

void AbandonWriteClaim(std::atomic<int32_t>* owner, int32_t me) {
  owner->compare_exchange_strong(me, 0, std::memory_order_acq_rel,
                                 std::memory_order_relaxed);
}

}  // namespace

bool ShmBlockLock::ProcessAlive(int32_t pid) {
  if (pid <= 0) {
    return false;
  }
  if (pid == static_cast<int32_t>(getpid())) {
    return true;
  }
  if (kill(pid, 0) == 0) {
    return true;
  }
  // Exists, but this process may not signal it.
  return errno == EPERM;
}

void ShmBlockLock::ReclaimDeadReaders() {
  for (int i = 0; i < kMaxReaderSlots; ++i) {
    int32_t pid = reader_pids_[i].load(std::memory_order_acquire);
    if (pid == 0 || ProcessAlive(pid)) {
      continue;
    }
    if (reader_pids_[i].compare_exchange_strong(pid, 0, std::memory_order_acq_rel,
                                               std::memory_order_relaxed)) {
      AWARN << "reclaimed shm read lock held by dead pid " << pid;
    }
  }
}

void ShmBlockLock::Reset() {
  write_owner_pid_.store(0, std::memory_order_relaxed);
  publish_seq_.store(0, std::memory_order_relaxed);
  for (int i = 0; i < kMaxReaderSlots; ++i) {
    reader_pids_[i].store(0, std::memory_order_relaxed);
  }
}

uint64_t ShmBlockLock::BumpPublishSeq() {
  return publish_seq_.fetch_add(1, std::memory_order_acq_rel) + 1;
}

bool ShmBlockLock::TryLockForWrite() {
  ReclaimDeadReaders();
  const int32_t me = static_cast<int32_t>(getpid());
  int32_t owner = write_owner_pid_.load(std::memory_order_acquire);
  if (owner != 0 && owner != me && ProcessAlive(owner)) {
    return false;
  }
  if (owner != 0 && owner != me) {
    if (!write_owner_pid_.compare_exchange_strong(
            owner, 0, std::memory_order_acq_rel, std::memory_order_relaxed)) {
      return false;
    }
    AWARN << "reclaimed shm write lock held by dead pid " << owner;
  }

  int32_t unlocked = 0;
  if (!write_owner_pid_.compare_exchange_strong(
          unlocked, me, std::memory_order_acq_rel, std::memory_order_relaxed)) {
    return false;
  }

  for (int i = 0; i < kMaxReaderSlots; ++i) {
    int32_t pid = reader_pids_[i].load(std::memory_order_acquire);
    if (pid == 0) {
      continue;
    }
    if (!ProcessAlive(pid)) {
      reader_pids_[i].compare_exchange_strong(pid, 0, std::memory_order_acq_rel,
                                              std::memory_order_relaxed);
      continue;
    }
    AbandonWriteClaim(&write_owner_pid_, me);
    return false;
  }
  return true;
}

bool ShmBlockLock::TryLockForRead() {
  ReclaimDeadReaders();
  int32_t owner = write_owner_pid_.load(std::memory_order_acquire);
  if (owner != 0) {
    if (ProcessAlive(owner)) {
      ADEBUG << "block is being written by pid " << owner;
      return false;
    }
    if (!write_owner_pid_.compare_exchange_strong(
            owner, 0, std::memory_order_acq_rel, std::memory_order_relaxed)) {
      AINFO << "block is being written.";
      return false;
    }
    AWARN << "reclaimed shm write lock held by dead pid " << owner;
  }

  const int32_t me = static_cast<int32_t>(getpid());
  for (int i = 0; i < kMaxReaderSlots; ++i) {
    int32_t empty = 0;
    if (!reader_pids_[i].compare_exchange_strong(
            empty, me, std::memory_order_acq_rel, std::memory_order_relaxed)) {
      continue;
    }
    owner = write_owner_pid_.load(std::memory_order_acquire);
    if (owner != 0 && ProcessAlive(owner)) {
      int32_t slot = me;
      reader_pids_[i].compare_exchange_strong(slot, 0, std::memory_order_acq_rel,
                                              std::memory_order_relaxed);
      AINFO << "block is being written.";
      return false;
    }
    return true;
  }
  AINFO << "shm block reader slots are full";
  return false;
}

void ShmBlockLock::ReleaseWriteLock() {
  int32_t me = static_cast<int32_t>(getpid());
  write_owner_pid_.compare_exchange_strong(me, 0, std::memory_order_acq_rel,
                                           std::memory_order_relaxed);
}

void ShmBlockLock::ReleaseReadLock() {
  const int32_t me = static_cast<int32_t>(getpid());
  for (int i = 0; i < kMaxReaderSlots; ++i) {
    int32_t pid = me;
    if (reader_pids_[i].compare_exchange_strong(
            pid, 0, std::memory_order_acq_rel, std::memory_order_relaxed)) {
      return;
    }
  }
  AWARN << "shm read unlock found no slot for pid " << me;
}

Block::Block() : msg_size_(0), msg_info_size_(0) {}

Block::~Block() {}

}  // namespace transport
}  // namespace cyber
}  // namespace apollo
