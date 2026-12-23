// Copyright 2026 Open Source Robotics Foundation, Inc.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#ifndef DMABUF_BUFFER__DMABUF_REF_TABLE_HPP_
#define DMABUF_BUFFER__DMABUF_REF_TABLE_HPP_

#include <sys/types.h>

#include <array>
#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <mutex>

namespace dmabuf_buffer_backend
{

/// Maximum number of refs on one dmabuf at a time
constexpr uint32_t kDmabufMaxRefs = 64;
constexpr uint32_t kDmabufRefMagic = 0x46524d44;  // "DMRF" little endian
constexpr uint16_t kDmabufRefVersion = 1;

/// State of one ref
///
///   FREE --reserve()--> RESERVED --acquire()--> ACQUIRED --release()--> FREE
///                          |                       |
///                          +--------clean()--------+--> FREE
///                          (acquire timeout)  (consumer died)
enum class RefState : uint16_t
{
  kFree = 0,
  kReserved = 1,
  kAcquired = 2,
};

/// One row of the ref table, changed only by a 64 bit CAS
struct alignas(8) RefEntry
{
  uint32_t pid{0};
  RefState state{RefState::kFree};
  uint16_t gen{0};
};

constexpr bool operator==(const RefEntry & a, const RefEntry & b)
{
  return a.pid == b.pid && a.state == b.state && a.gen == b.gen;
}

/// Shared memory of one dmabuf's ref table, in a sealed memfd created by
/// DmabufRefTable and mapped by every consumer through meta_fd.
/// It is a 64 byte header followed by the rows, refs[].
///
///   +--------+---------------+----------------------------------------+
///   | offset | field         | meaning                                |
///   +--------+---------------+----------------------------------------+
///   |      0 | magic         | "DMRF"                                 |
///   |      4 | version       | layout version                         |
///   |      6 | ref_count     | number of rows, 64                     |
///   |      8 | inode         | inode of the dmabuf                    |
///   |     16 | use_bitmap    | bit i set while refs[i] is in use      |
///   |     24 | wake_seq      | futex word, bumped when a ref is freed |
///   |     28 | wake_waiters  | threads sleeping in wait_reusable()    |
///   |     32 | padding       | reserved for new fields                |
///   |     64 | refs[64]      | one RefEntry per row, 8 bytes each     |
///   +--------+---------------+----------------------------------------+
///
/// Example rows, each one a RefEntry:
///
///             +------+----------+-----+
///             | pid  | state    | gen |
///             +------+----------+-----+
///   refs[0]   | 1234 | ACQUIRED |   5 |  consumer 1234 holds it
///   refs[1]   |    0 | RESERVED |   3 |  handed out, not acquired yet
///   refs[2]   | 1240 | FREE     |   7 |  released by 1240
///   ...       | ...  | ...      | ... |
///   refs[63]  |    0 | FREE     |   0 |  never used
///             +------+----------+-----+
///
/// A ref is named by {index, gen}. The buffer is reusable when use_bitmap == 0.
struct alignas(64) DmabufRefBlock
{
  uint32_t magic;
  uint16_t version;
  uint16_t ref_count;
  uint64_t inode;
  /// Records which rows are in use.
  std::atomic<uint64_t> use_bitmap;
  /// Futex word, bumped when a ref is freed
  std::atomic<uint32_t> wake_seq;
  /// Threads sleeping on wake_seq
  std::atomic<uint32_t> wake_waiters;
  /// Reserved for new fields
  uint8_t padding[32];
  std::atomic<RefEntry> refs[kDmabufMaxRefs];
};

/// Ref table of one dmabuf, stored as a DmabufRefBlock. Thread safe.
/// The producer creates it, consumers open it through meta_fd.
class DmabufRefTable
{
private:
  DmabufRefTable(int memfd, DmabufRefBlock * block, uint64_t inode);

public:
  DmabufRefTable() = default;
  ~DmabufRefTable();

  DmabufRefTable(const DmabufRefTable &) = delete;
  DmabufRefTable & operator=(const DmabufRefTable &) = delete;
  DmabufRefTable(DmabufRefTable &&) = delete;
  DmabufRefTable & operator=(DmabufRefTable &&) = delete;

  static std::shared_ptr<DmabufRefTable> create(uint64_t inode);
  static std::shared_ptr<DmabufRefTable> open(int meta_fd, uint64_t inode);

  /// Producer: reserve a row for one new ref.
  int reserve(uint32_t & index, uint16_t & gen);

  /// Consumer: RESERVED -> ACQUIRED.
  bool acquire(uint32_t index, uint16_t gen);

  /// Consumer: ACQUIRED -> FREE.
  void release(uint32_t index, uint16_t gen);

  /// Producer: free rows not acquired within acquire_timeout,
  /// or held by a dead process.
  size_t clean(std::chrono::milliseconds acquire_timeout);

  size_t count(RefState state) const;

  bool reusable() const;
  bool wait_reusable(std::chrono::milliseconds timeout) const;

  int meta_fd() const {return memfd_;}
  uint64_t inode() const {return inode_;}

private:
  int memfd_{-1};
  DmabufRefBlock * block_{nullptr};
  uint64_t inode_{0};

  mutable std::mutex mutex_;
  uint32_t cursor_{0};
  std::array<std::chrono::steady_clock::time_point, kDmabufMaxRefs> reserved_at_{};
};

}  // namespace dmabuf_buffer_backend

#endif  // DMABUF_BUFFER__DMABUF_REF_TABLE_HPP_
