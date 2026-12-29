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

#include "dmabuf_ref_table.hpp"

#include <fcntl.h>
#include <linux/futex.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <sys/syscall.h>
#include <unistd.h>

#include <cerrno>
#include <climits>
#include <cstdio>
#include <cstring>
#include <ctime>
#include <new>

#include <rcutils/logging_macros.h>

namespace dmabuf_buffer_backend
{

// Shared between processes: fixed layout, lock free atomics, no padding in
// RefEntry since CAS compares raw bytes
static_assert(sizeof(DmabufRefBlock) == 64 + 8 * kDmabufMaxRefs, "unexpected layout");
static_assert(sizeof(RefEntry) == 8, "RefEntry must be 8 bytes without padding");
static_assert(std::atomic<RefEntry>::is_always_lock_free, "RefEntry atomic must be lock free");
static_assert(std::atomic<uint64_t>::is_always_lock_free, "uint64 atomic must be lock free");
static_assert(std::atomic<uint32_t>::is_always_lock_free, "uint32 atomic must be lock free");

namespace
{

constexpr int kRequiredSeals = F_SEAL_SHRINK | F_SEAL_GROW;

uint16_t next_gen(uint16_t gen)
{
  ++gen;
  return gen == 0 ? 1 : gen;
}

void futex_wait(std::atomic<uint32_t> * addr, uint32_t expected, std::chrono::nanoseconds timeout)
{
  struct timespec ts;
  ts.tv_sec = static_cast<time_t>(
    std::chrono::duration_cast<std::chrono::seconds>(timeout).count());
  ts.tv_nsec = static_cast<long>((timeout % std::chrono::seconds(1)).count());
  syscall(SYS_futex, reinterpret_cast<uint32_t *>(addr), FUTEX_WAIT, expected, &ts, nullptr, 0);
}

void futex_wake(std::atomic<uint32_t> * addr, int count)
{
  syscall(SYS_futex, reinterpret_cast<uint32_t *>(addr), FUTEX_WAKE, count, nullptr, nullptr, 0);
}

void notify_change(DmabufRefBlock * block)
{
  block->wake_seq.fetch_add(1);
  if (block->wake_waiters.load() != 0) {
    futex_wake(&block->wake_seq, INT_MAX);
  }
}

}  // namespace

DmabufRefTable::DmabufRefTable(
  int memfd, DmabufRefBlock * block, uint64_t inode, std::chrono::milliseconds acquire_timeout)
: memfd_(memfd), block_(block), inode_(inode), acquire_timeout_(acquire_timeout) {}

DmabufRefTable::~DmabufRefTable()
{
  munmap(block_, sizeof(DmabufRefBlock));
  if (memfd_ >= 0) {
    close(memfd_);
  }
}

std::shared_ptr<DmabufRefTable> DmabufRefTable::create(
  uint64_t inode, std::chrono::milliseconds acquire_timeout)
{
  int fd = memfd_create("dmabuf-ref", MFD_CLOEXEC | MFD_ALLOW_SEALING);
  if (fd < 0) {
    RCUTILS_LOG_ERROR_NAMED("dmabuf_ref_table", "create memfd failed: %s", strerror(errno));
    return nullptr;
  }

  if (ftruncate(fd, sizeof(DmabufRefBlock)) != 0 ||
    fcntl(fd, F_ADD_SEALS, kRequiredSeals | F_SEAL_SEAL) != 0)
  {
    RCUTILS_LOG_ERROR_NAMED("dmabuf_ref_table", "setup memfd failed: %s", strerror(errno));
    close(fd);
    return nullptr;
  }

  void * addr = mmap(nullptr, sizeof(DmabufRefBlock), PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
  if (addr == MAP_FAILED) {
    RCUTILS_LOG_ERROR_NAMED("dmabuf_ref_table", "mmap failed: %s", strerror(errno));
    close(fd);
    return nullptr;
  }

  auto * block = ::new (addr) DmabufRefBlock();
  block->magic = kDmabufRefMagic;
  block->version = kDmabufRefVersion;
  block->ref_count = kDmabufMaxRefs;
  block->inode = inode;

  return std::shared_ptr<DmabufRefTable>(
    new DmabufRefTable(fd, block, inode, acquire_timeout));
}

std::shared_ptr<DmabufRefTable> DmabufRefTable::open(int ref_fd, uint64_t inode)
{
  struct stat st;
  if (ref_fd < 0 || fstat(ref_fd, &st) != 0 || !S_ISREG(st.st_mode) ||
    st.st_size < static_cast<off_t>(sizeof(DmabufRefBlock)))
  {
    RCUTILS_LOG_ERROR_NAMED("dmabuf_ref_table", "open rejected, ref_fd is not a ref table");
    return nullptr;
  }

  // The shrink seal keeps the mapping from raising SIGBUS
  int seals = fcntl(ref_fd, F_GET_SEALS);
  if (seals < 0 || (seals & kRequiredSeals) != kRequiredSeals) {
    RCUTILS_LOG_ERROR_NAMED("dmabuf_ref_table", "open rejected, ref_fd is not sealed");
    return nullptr;
  }

  void * addr = mmap(
    nullptr, sizeof(DmabufRefBlock), PROT_READ | PROT_WRITE, MAP_SHARED, ref_fd, 0);
  if (addr == MAP_FAILED) {
    RCUTILS_LOG_ERROR_NAMED("dmabuf_ref_table", "open mmap failed: %s", strerror(errno));
    return nullptr;
  }
  auto * block = static_cast<DmabufRefBlock *>(addr);

  if (block->magic != kDmabufRefMagic || block->version != kDmabufRefVersion ||
    block->ref_count != kDmabufMaxRefs)
  {
    RCUTILS_LOG_ERROR_NAMED(
      "dmabuf_ref_table", "open rejected, unknown ref table, magic: 0x%x, version: %u",
      block->magic, block->version);
    munmap(addr, sizeof(DmabufRefBlock));
    return nullptr;
  }

  if (block->inode != inode) {
    RCUTILS_LOG_ERROR_NAMED(
      "dmabuf_ref_table", "open rejected, inode mismatch: table %lu, descriptor %lu",
      static_cast<unsigned long>(block->inode), static_cast<unsigned long>(inode));
    munmap(addr, sizeof(DmabufRefBlock));
    return nullptr;
  }

  // Keep the fd, the consumer lock lives on its open file description
  int fd = fcntl(ref_fd, F_DUPFD_CLOEXEC, 0);
  if (fd < 0) {
    RCUTILS_LOG_ERROR_NAMED("dmabuf_ref_table", "open dup failed: %s", strerror(errno));
    munmap(addr, sizeof(DmabufRefBlock));
    return nullptr;
  }

  // A consumer never calls clean(), so it has no acquire timeout
  return std::shared_ptr<DmabufRefTable>(
    new DmabufRefTable(fd, block, inode, std::chrono::milliseconds(0)));
}

int DmabufRefTable::reopen_ofd() const
{
  char path[64];
  snprintf(path, sizeof(path), "/proc/self/fd/%d", memfd_);
  int fd = ::open(path, O_RDWR | O_CLOEXEC);
  if (fd < 0) {
    int err = errno;
    RCUTILS_LOG_ERROR_NAMED("dmabuf_ref_table", "reopen memfd failed: %s", strerror(err));
    return -err;
  }
  return fd;
}

bool DmabufRefTable::mark_alive(uint32_t consumer_id)
{
  if (consumer_id <= kDmabufLocalConsumer) {
    return false;
  }

  struct flock fl;
  memset(&fl, 0, sizeof(fl));
  fl.l_type = F_WRLCK;
  fl.l_whence = SEEK_SET;
  fl.l_start = kDmabufConsumerLockBase + consumer_id;
  fl.l_len = 1;
  if (fcntl(memfd_, F_OFD_SETLK, &fl) != 0) {
    RCUTILS_LOG_ERROR_NAMED(
      "dmabuf_ref_table", "mark consumer %u alive failed: %s", consumer_id, strerror(errno));
    return false;
  }
  return true;
}

int DmabufRefTable::reserve(uint32_t & out_index, uint16_t & out_gen)
{
  std::lock_guard<std::mutex> lock(mutex_);

  uint64_t in_use = block_->use_bitmap.load();
  if (in_use == ~0ULL) {
    return -ENOSPC;
  }

  uint32_t index = 0;
  for (uint32_t i = 0; i < kDmabufMaxRefs; ++i) {
    index = (next_reserve_index_ + i) % kDmabufMaxRefs;
    if ((in_use & (1ULL << index)) == 0) {
      break;
    }
  }
  next_reserve_index_ = (index + 1) % kDmabufMaxRefs;

  block_->use_bitmap.fetch_or(1ULL << index);
  uint16_t gen = next_gen(block_->refs[index].load().gen);
  reserved_at_[index] = std::chrono::steady_clock::now();
  block_->refs[index].store(RefEntry{0, RefState::kReserved, gen});

  out_index = index;
  out_gen = gen;
  return 0;
}

bool DmabufRefTable::acquire(uint32_t index, uint16_t gen, uint32_t consumer_id)
{
  if (index >= kDmabufMaxRefs || gen == 0 || consumer_id == 0) {
    RCUTILS_LOG_ERROR_NAMED(
      "dmabuf_ref_table", "acquire rejected, index: %u, gen: %u, consumer: %u", index, gen,
      consumer_id);
    return false;
  }

  RefEntry expected{0, RefState::kReserved, gen};
  RefEntry acquired{consumer_id, RefState::kAcquired, gen};
  if (!block_->refs[index].compare_exchange_strong(expected, acquired)) {
    RCUTILS_LOG_ERROR_NAMED(
      "dmabuf_ref_table", "acquire rejected, ref %u gen %u is not reserved", index, gen);
    return false;
  }
  return true;
}

void DmabufRefTable::release(uint32_t index, uint16_t gen, uint32_t consumer_id)
{
  if (index >= kDmabufMaxRefs) {
    return;
  }

  // Keep the consumer_id in the FREE row, see clean()
  RefEntry expected{consumer_id, RefState::kAcquired, gen};
  RefEntry freed{consumer_id, RefState::kFree, gen};
  if (block_->refs[index].compare_exchange_strong(expected, freed)) {
    block_->use_bitmap.fetch_and(~(1ULL << index));
    notify_change(block_);
  }
}

size_t DmabufRefTable::clean()
{
  std::lock_guard<std::mutex> lock(mutex_);

  auto now = std::chrono::steady_clock::now();
  uint64_t in_use = block_->use_bitmap.load();
  size_t freed = 0;

  // RESERVED/ACQUIRED -> FREE; false if the row changed since it was loaded
  auto free_entry = [this](uint32_t index, RefEntry expected) {
      RefEntry freed_entry{0, RefState::kFree, expected.gen};
      if (!block_->refs[index].compare_exchange_strong(expected, freed_entry)) {
        return false;
      }
      block_->use_bitmap.fetch_and(~(1ULL << index));
      return true;
    };

  while (in_use != 0) {
    auto index = static_cast<uint32_t>(__builtin_ctzll(in_use));
    in_use &= in_use - 1;

    RefEntry entry = block_->refs[index].load();
    switch (entry.state) {
      case RefState::kReserved:
        if (now - reserved_at_[index] >= acquire_timeout_ && free_entry(index, entry)) {
          RCUTILS_LOG_DEBUG_NAMED(
            "dmabuf_ref_table", "clean expired ref (not acquired in time), inode: %lu, index: %u, gen: %u",
            static_cast<unsigned long>(inode_), index, entry.gen);
          ++freed;
        }
        break;
      case RefState::kAcquired:
        if (!consumer_alive(entry.consumer_id) && free_entry(index, entry)) {
          RCUTILS_LOG_WARN_NAMED(
            "dmabuf_ref_table", "clean expired ref (consumer %u died), inode: %lu, index: %u",
            entry.consumer_id, static_cast<unsigned long>(inode_), index);
          ++freed;
        }
        break;
      default:
        // FREE but bit set: the consumer died inside release()
        if (!consumer_alive(entry.consumer_id) && block_->refs[index].load() == entry) {
          block_->use_bitmap.fetch_and(~(1ULL << index));
          ++freed;
        }
        break;
    }
  }

  if (freed != 0) {
    notify_change(block_);
  }
  return freed;
}

size_t DmabufRefTable::count(RefState state) const
{
  uint64_t in_use = block_->use_bitmap.load();

  if (state == RefState::kFree) {
    return kDmabufMaxRefs - static_cast<size_t>(__builtin_popcountll(in_use));
  }

  size_t in_state = 0;
  while (in_use != 0) {
    auto index = static_cast<uint32_t>(__builtin_ctzll(in_use));
    in_use &= in_use - 1;
    if (block_->refs[index].load().state == state) {
      ++in_state;
    }
  }
  return in_state;
}

bool DmabufRefTable::reusable() const
{
  return block_->use_bitmap.load() == 0;
}

bool DmabufRefTable::wait_reusable(std::chrono::milliseconds timeout) const
{
  if (reusable()) {
    return true;
  }

  auto deadline = std::chrono::steady_clock::now() + timeout;
  block_->wake_waiters.fetch_add(1);

  bool ok = false;
  for (;;) {
    // Read before checking, so a release in between is not missed
    uint32_t seq = block_->wake_seq.load();
    if (reusable()) {
      ok = true;
      break;
    }
    auto now = std::chrono::steady_clock::now();
    if (now >= deadline) {
      break;
    }
    futex_wait(&block_->wake_seq, seq, deadline - now);
  }

  block_->wake_waiters.fetch_sub(1);
  return ok;
}

bool DmabufRefTable::consumer_alive(uint32_t consumer_id) const
{
  if (consumer_id == kDmabufLocalConsumer) {
    return true;
  }
  if (consumer_id == 0) {
    return false;
  }

  // Ask whether another open file description locks the byte of consumer_id
  struct flock fl;
  memset(&fl, 0, sizeof(fl));
  fl.l_type = F_WRLCK;
  fl.l_whence = SEEK_SET;
  fl.l_start = kDmabufConsumerLockBase + consumer_id;
  fl.l_len = 1;
  if (fcntl(memfd_, F_OFD_GETLK, &fl) != 0) {
    // Unknown, so do not free the ref
    return true;
  }
  return fl.l_type != F_UNLCK;
}

}  // namespace dmabuf_buffer_backend
