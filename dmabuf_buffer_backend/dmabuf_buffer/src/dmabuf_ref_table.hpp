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

#ifndef DMABUF_REF_TABLE_HPP_
#define DMABUF_REF_TABLE_HPP_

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
  uint32_t consumer_id{0};
  RefState state{RefState::kFree};
  uint16_t gen{0};
};

constexpr bool operator==(const RefEntry & a, const RefEntry & b)
{
  return a.consumer_id == b.consumer_id && a.state == b.state && a.gen == b.gen;
}

/// Shared memory of one dmabuf's ref table, in a sealed memfd created by
/// DmabufRefTable and mapped by every consumer through ref_fd.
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
///             +-------------+----------+-----+
///             | consumer_id | state    | gen |
///             +-------------+----------+-----+
///   refs[0]   |           3 | ACQUIRED |   5 |  consumer 3 holds it
///   refs[1]   |           0 | RESERVED |   3 |  handed out, not acquired yet
///   refs[2]   |           4 | FREE     |   7 |  released by consumer 4
///   ...       | ...         | ...      | ... |
///   refs[63]  |           0 | FREE     |   0 |  never used
///             +-------------+----------+-----+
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

/// A consumer_id names one consumer of one table. The producer numbers them and never
/// reuses one. 0 is nobody and 1 is any consumer in the producer's own process,
/// which is always alive. Consumer c >= 2 is alive while some open file description
/// of the memfd holds an OFD lock on byte kDmabufConsumerLockBase + c. The byte is
/// past the end of the file, nothing is stored there. The kernel drops the lock when
/// the consumer dies, whatever the reason.
constexpr uint32_t kDmabufLocalConsumer = 1;
constexpr off_t kDmabufConsumerLockBase = sizeof(DmabufRefBlock);

/// Tracks the refs of one dmabuf in a shared DmabufRefBlock. The producer creates it,
/// each consumer opens it from ref_fd. Thread safe.
class DmabufRefTable
{
private:
  DmabufRefTable(
    int memfd, DmabufRefBlock * block, uint64_t inode, std::chrono::milliseconds acquire_timeout);

public:
  DmabufRefTable() = default;
  ~DmabufRefTable();

  DmabufRefTable(const DmabufRefTable &) = delete;
  DmabufRefTable & operator=(const DmabufRefTable &) = delete;
  DmabufRefTable(DmabufRefTable &&) = delete;
  DmabufRefTable & operator=(DmabufRefTable &&) = delete;

  /// Producer: a ref not acquired within acquire_timeout is freed by clean().
  static std::shared_ptr<DmabufRefTable> create(
    uint64_t inode, std::chrono::milliseconds acquire_timeout);

  /// Map the table behind ref_fd. The table keeps its own dup of ref_fd.
  static std::shared_ptr<DmabufRefTable> open(int ref_fd, uint64_t inode);

  /// Producer: reopen the memfd as a new open file description, one per consumer, so
  /// that the lock of a consumer is not shared with anyone else. Returns -errno on
  /// failure, the caller owns the fd.
  int reopen_ofd() const;

  /// Consumer: keep consumer_id alive for the producer until the table is destroyed,
  /// by an OFD lock on its byte.
  bool mark_alive(uint32_t consumer_id);

  /// Producer: reserve a row for one new ref.
  int reserve(uint32_t & index, uint16_t & gen);

  /// Consumer: RESERVED -> ACQUIRED.
  bool acquire(uint32_t index, uint16_t gen, uint32_t consumer_id);

  /// Consumer: ACQUIRED -> FREE.
  void release(uint32_t index, uint16_t gen, uint32_t consumer_id);

  /// Producer: free rows not acquired in time, or whose consumer died.
  size_t clean();

  size_t count(RefState state) const;

  bool reusable() const;
  bool wait_reusable(std::chrono::milliseconds timeout) const;

  uint64_t inode() const {return inode_;}

private:
  bool consumer_alive(uint32_t consumer_id) const;

  int memfd_{-1};
  DmabufRefBlock * block_{nullptr};
  uint64_t inode_{0};
  std::chrono::milliseconds acquire_timeout_{0};

  mutable std::mutex mutex_;
  uint32_t next_reserve_index_{0};
  std::array<std::chrono::steady_clock::time_point, kDmabufMaxRefs> reserved_at_{};
};

}  // namespace dmabuf_buffer_backend

#endif  // DMABUF_REF_TABLE_HPP_
