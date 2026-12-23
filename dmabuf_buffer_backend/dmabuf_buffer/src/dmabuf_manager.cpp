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

#include "dmabuf_buffer/dmabuf_manager.hpp"

#include <fcntl.h>
#include <sys/stat.h>
#include <sys/syscall.h>
#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <cstring>
#include <utility>
#include <vector>

#include <rcutils/logging_macros.h>

namespace dmabuf_buffer_backend
{

namespace
{

bool get_inode(int fd, uint64_t & inode)
{
  struct stat st;
  if (fstat(fd, &st) != 0) {
    RCUTILS_LOG_ERROR_NAMED("dmabuf_manager", "fstat failed, fd: %d, %s", fd, strerror(errno));
    return false;
  }
  inode = static_cast<uint64_t>(st.st_ino);
  return true;
}

/// A ref not acquired within this time expires
constexpr std::chrono::milliseconds kAcquireTimeout{1000};

/// How often expired refs are cleaned
constexpr std::chrono::milliseconds kCleanInterval{100};

/// Translate remote_fd, a fd number that only means something inside process pid,
/// into a new fd of this process that refers to the same open file.
int translate_fd(pid_t pid, int remote_fd)
{
  if (remote_fd < 0) {
    return -1;
  }

  if (pid == getpid()) {
    int fd = fcntl(remote_fd, F_DUPFD_CLOEXEC, 0);
    if (fd < 0) {
      RCUTILS_LOG_ERROR_NAMED("dmabuf_manager", "dup fd failed: %s", strerror(errno));
    }
    return fd;
  }

  long pidfd = syscall(SYS_pidfd_open, pid, 0);
  if (pidfd < 0) {
    RCUTILS_LOG_ERROR_NAMED("dmabuf_manager", "pidfd_open failed: %s", strerror(errno));
    return -1;
  }

  // TODO: PTRACE permission check
  long fd = syscall(SYS_pidfd_getfd, pidfd, remote_fd, 0);
  if (fd < 0) {
    RCUTILS_LOG_ERROR_NAMED("dmabuf_manager", "pidfd_getfd failed: %s", strerror(errno));
  }
  close(static_cast<int>(pidfd));
  return static_cast<int>(fd);
}

}  // namespace

DmabufManager & DmabufManager::instance()
{
  static DmabufManager manager;
  return manager;
}

DmabufManager::~DmabufManager()
{
  {
    std::lock_guard<std::mutex> lock(mutex_);
    thread_running_ = false;
  }
  cv_.notify_all();
  if (cleanup_thread_.joinable()) {
    cleanup_thread_.join();
  }
}

std::shared_ptr<DmabufBuffer> DmabufManager::allocate(size_t size, const std::string & heap)
{
  // TODO: pooling
  return DmabufBuffer::alloc(size, heap);
}

int DmabufManager::share(const std::shared_ptr<DmabufBuffer> & buf, DmabufDescriptor & desc)
{
  if (buf == nullptr || buf->fd() < 0) {
    return -EINVAL;
  }

  std::lock_guard<std::mutex> lock(mutex_);

  if (!cleanup_thread_.joinable()) {
    thread_running_ = true;
    cleanup_thread_ = std::thread([this]() {cleanup_loop();});
  }

  auto it = ref_tables_.find(buf);
  if (it == ref_tables_.end()) {
    uint64_t inode = 0;
    if (!get_inode(buf->fd(), inode)) {
      return -EIO;
    }
    auto table = DmabufRefTable::create(inode);
    if (table == nullptr) {
      return -EIO;
    }
    it = ref_tables_.emplace(buf, std::move(table)).first;
  }

  auto & table = it->second;
  int ret = table->reserve(desc.ref_index, desc.ref_gen);
  if (ret == -ENOSPC && table->clean(kAcquireTimeout) != 0) {
    ret = table->reserve(desc.ref_index, desc.ref_gen);
  }
  if (ret != 0) {
    return ret;
  }

  desc.pid = getpid();
  desc.fd = buf->fd();
  desc.size = buf->size();
  desc.meta_fd = table->meta_fd();
  desc.inode = table->inode();
  return 0;
}

std::shared_ptr<DmabufBuffer> DmabufManager::attach(const DmabufDescriptor & desc)
{
  int meta_fd = translate_fd(desc.pid, desc.meta_fd);
  if (meta_fd < 0) {
    return nullptr;
  }
  auto table = DmabufRefTable::open(meta_fd, desc.inode);
  close(meta_fd);
  if (table == nullptr) {
    return nullptr;
  }

  int fd = translate_fd(desc.pid, desc.fd);
  if (fd < 0) {
    return nullptr;
  }
  uint64_t inode = 0;
  bool same = get_inode(fd, inode) && inode == desc.inode;
  auto buffer = same ? DmabufBuffer::import(fd, desc.size) : nullptr;
  close(fd);
  if (!same) {
    // The fd maybe be reused
    RCUTILS_LOG_ERROR_NAMED(
      "dmabuf_manager", "attach rejected, inode mismatch: descriptor %lu, fd %lu",
      static_cast<unsigned long>(desc.inode), static_cast<unsigned long>(inode));
    return nullptr;
  }
  if (buffer == nullptr || !table->acquire(desc.ref_index, desc.ref_gen)) {
    return nullptr;
  }

  // Release the ref when close the buffer
  DmabufBuffer * raw = buffer.get();
  uint32_t index = desc.ref_index;
  uint16_t gen = desc.ref_gen;
  return std::shared_ptr<DmabufBuffer>(
    raw, [buffer = std::move(buffer), table = std::move(table), index, gen](DmabufBuffer *) mutable {
      buffer.reset();
      table->release(index, gen);
    });
}

bool DmabufManager::reusable(const std::shared_ptr<DmabufBuffer> & buf)
{
  if (buf == nullptr) {
    return true;
  }
  auto table = get_ref_table(buf);
  if (table == nullptr) {
    return true;
  }
  if (table->reusable()) {
    return true;
  }
  table->clean(kAcquireTimeout);
  return table->reusable();
}

bool DmabufManager::wait_reusable(
  const std::shared_ptr<DmabufBuffer> & buf, std::chrono::milliseconds timeout)
{
  if (buf == nullptr) {
    return true;
  }
  auto table = get_ref_table(buf);
  if (table == nullptr) {
    return true;
  }

  // Wait in slices, cleaning expired refs in between
  auto deadline = std::chrono::steady_clock::now() + timeout;
  for (;;) {
    table->clean(kAcquireTimeout);
    auto now = std::chrono::steady_clock::now();
    if (now >= deadline) {
      return table->reusable();
    }
    auto slice = std::min(
      std::chrono::duration_cast<std::chrono::milliseconds>(deadline - now),
      kCleanInterval);
    if (table->wait_reusable(slice)) {
      return true;
    }
  }
}

std::shared_ptr<DmabufRefTable> DmabufManager::get_ref_table(
  const std::shared_ptr<DmabufBuffer> & buf) const
{
  std::lock_guard<std::mutex> lock(mutex_);
  auto it = ref_tables_.find(buf);
  return it == ref_tables_.end() ? nullptr : it->second;
}

void DmabufManager::cleanup_loop()
{
  std::unique_lock<std::mutex> lock(mutex_);
  while (thread_running_) {
    cv_.wait_for(lock, kCleanInterval);
    if (!thread_running_) {
      break;
    }

    std::vector<RefTableMap::node_type> released;
    for (auto it = ref_tables_.begin(); it != ref_tables_.end(); ) {
      const auto & buf = it->first;
      const auto & table = it->second;
      table->clean(kAcquireTimeout);

      // The app released the buffer and no descriptor is pending
      if (buf.use_count() == 1 && table->count(RefState::kReserved) == 0) {
        released.push_back(ref_tables_.extract(it++));
      } else {
        ++it;
      }
    }

    lock.unlock();
    released.clear();
    lock.lock();
  }
}

}  // namespace dmabuf_buffer_backend
