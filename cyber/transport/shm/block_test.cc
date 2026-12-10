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

#include "cyber/transport/shm/block.h"

#include <sys/mman.h>
#include <sys/wait.h>
#include <unistd.h>

#include <cstring>
#include <vector>

#include "gtest/gtest.h"

#include "cyber/transport/shm/readable_info.h"
#include "cyber/transport/shm/xsi_segment.h"

namespace apollo {
namespace cyber {
namespace transport {

namespace {

ShmBlockLock* SharedLock() {
  void* mem = mmap(nullptr, sizeof(ShmBlockLock), PROT_READ | PROT_WRITE,
                   MAP_SHARED | MAP_ANONYMOUS, -1, 0);
  EXPECT_NE(mem, MAP_FAILED);
  return new (mem) ShmBlockLock();
}

}  // namespace

TEST(ShmBlockLockTest, WriteAndReadExcludeEachOther) {
  auto* lock = SharedLock();
  ASSERT_TRUE(lock->TryLockForWrite());
  EXPECT_FALSE(lock->TryLockForRead());
  EXPECT_FALSE(lock->TryLockForWrite());
  lock->ReleaseWriteLock();

  ASSERT_TRUE(lock->TryLockForRead());
  ASSERT_TRUE(lock->TryLockForRead());
  EXPECT_FALSE(lock->TryLockForWrite());
  lock->ReleaseReadLock();
  EXPECT_FALSE(lock->TryLockForWrite());
  lock->ReleaseReadLock();
  ASSERT_TRUE(lock->TryLockForWrite());
  lock->ReleaseWriteLock();
  munmap(lock, sizeof(ShmBlockLock));
}

TEST(ShmBlockLockTest, PublishSeqIncrements) {
  ShmBlockLock lock;
  EXPECT_EQ(0u, lock.publish_seq());
  EXPECT_EQ(1u, lock.BumpPublishSeq());
  EXPECT_EQ(2u, lock.BumpPublishSeq());
  EXPECT_EQ(2u, lock.publish_seq());
}

TEST(ShmBlockLockTest, DeadWriterIsReclaimed) {
  auto* lock = SharedLock();
  int fds[2];
  ASSERT_EQ(0, pipe(fds));
  pid_t pid = fork();
  ASSERT_NE(pid, -1);
  if (pid == 0) {
    if (!lock->TryLockForWrite()) {
      _exit(2);
    }
    char ready = 1;
    if (write(fds[1], &ready, 1) != 1) {
      _exit(3);
    }
    _exit(0);
  }
  char ready = 0;
  ASSERT_EQ(1, read(fds[0], &ready, 1));
  int status = 0;
  ASSERT_EQ(pid, waitpid(pid, &status, 0));
  ASSERT_TRUE(WIFEXITED(status));
  ASSERT_EQ(0, WEXITSTATUS(status));
  ASSERT_TRUE(lock->TryLockForWrite());
  lock->ReleaseWriteLock();
  close(fds[0]);
  close(fds[1]);
  munmap(lock, sizeof(ShmBlockLock));
}

TEST(ShmBlockLockTest, DeadReaderIsReclaimed) {
  auto* lock = SharedLock();
  int fds[2];
  ASSERT_EQ(0, pipe(fds));
  pid_t pid = fork();
  ASSERT_NE(pid, -1);
  if (pid == 0) {
    if (!lock->TryLockForRead()) {
      _exit(2);
    }
    char ready = 1;
    if (write(fds[1], &ready, 1) != 1) {
      _exit(3);
    }
    _exit(0);
  }
  char ready = 0;
  ASSERT_EQ(1, read(fds[0], &ready, 1));
  int status = 0;
  ASSERT_EQ(pid, waitpid(pid, &status, 0));
  ASSERT_TRUE(WIFEXITED(status));
  ASSERT_EQ(0, WEXITSTATUS(status));
  ASSERT_TRUE(lock->TryLockForWrite());
  lock->ReleaseWriteLock();
  close(fds[0]);
  close(fds[1]);
  munmap(lock, sizeof(ShmBlockLock));
}

TEST(ShmBlockLockTest, LiveReaderIsNotStolen) {
  auto* lock = SharedLock();
  int parent_to_child[2];
  int child_to_parent[2];
  ASSERT_EQ(0, pipe(parent_to_child));
  ASSERT_EQ(0, pipe(child_to_parent));
  pid_t pid = fork();
  ASSERT_NE(pid, -1);
  if (pid == 0) {
    if (!lock->TryLockForRead()) {
      _exit(2);
    }
    char ready = 1;
    if (write(child_to_parent[1], &ready, 1) != 1) {
      _exit(3);
    }
    char release = 0;
    if (read(parent_to_child[0], &release, 1) != 1) {
      _exit(4);
    }
    lock->ReleaseReadLock();
    _exit(0);
  }
  char ready = 0;
  ASSERT_EQ(1, read(child_to_parent[0], &ready, 1));
  EXPECT_FALSE(lock->TryLockForWrite());
  char release = 1;
  ASSERT_EQ(1, write(parent_to_child[1], &release, 1));
  int status = 0;
  ASSERT_EQ(pid, waitpid(pid, &status, 0));
  ASSERT_TRUE(lock->TryLockForWrite());
  lock->ReleaseWriteLock();
  close(parent_to_child[0]);
  close(parent_to_child[1]);
  close(child_to_parent[0]);
  close(child_to_parent[1]);
  munmap(lock, sizeof(ShmBlockLock));
}

TEST(ReadableInfoTest, SeqRoundTrip) {
  ReadableInfo info;
  info.set_host_id(7);
  info.set_block_index(3);
  info.set_channel_id(11);
  info.set_arena_block_index(-1);
  info.set_block_seq(42);
  info.set_arena_block_seq(0);
  std::string bytes;
  ASSERT_TRUE(info.SerializeTo(&bytes));
  EXPECT_EQ(ReadableInfo::kSize, bytes.size());
  EXPECT_LE(ReadableInfo::kSize, 64u);

  ReadableInfo parsed;
  ASSERT_TRUE(parsed.DeserializeFrom(bytes));
  EXPECT_EQ(7u, parsed.host_id());
  EXPECT_EQ(3, parsed.block_index());
  EXPECT_EQ(11u, parsed.channel_id());
  EXPECT_EQ(-1, parsed.arena_block_index());
  EXPECT_EQ(42u, parsed.block_seq());
  EXPECT_EQ(0u, parsed.arena_block_seq());
}

TEST(SegmentTest, WriteAcquireFailsWhenEveryBlockIsHeld) {
  XsiSegment segment(0x43594201);
  std::vector<WritableBlock> held;
  while (held.size() <= 600) {
    WritableBlock block;
    if (!segment.AcquireBlockToWrite(32, &block)) {
      break;
    }
    held.push_back(block);
  }
  EXPECT_EQ(512u, held.size());
  for (const auto& block : held) {
    segment.ReleaseWrittenBlock(block);
  }
}

}  // namespace transport
}  // namespace cyber
}  // namespace apollo
