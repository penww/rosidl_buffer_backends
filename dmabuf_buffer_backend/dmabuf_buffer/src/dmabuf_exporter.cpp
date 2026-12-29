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

#include "dmabuf_exporter.hpp"

#include <fcntl.h>
#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <utility>
#include <vector>

namespace dmabuf_buffer_backend
{

namespace
{

constexpr std::chrono::milliseconds kAcquireTimeout{1000};

constexpr std::chrono::milliseconds kCleanInterval{100};

}  // namespace

DmabufExporter::~DmabufExporter()
{
  {
    std::lock_guard<std::mutex> lock(mutex_);
    running_ = false;
  }
  cv_.notify_all();
  if (cleanup_thread_.joinable()) {
    cleanup_thread_.join();
  }

  // The server thread calls export_fds(), so stop it before the members go away
  server_.reset();
}

int DmabufExporter::export_buffer(
  const std::shared_ptr<DmabufBuffer> & buf, DmabufDescriptor & desc)
{
  if (buf == nullptr || buf->fd() < 0 || buf->inode() == 0) {
    return -EINVAL;
  }

  std::lock_guard<std::mutex> lock(mutex_);
  int ret = start_threads();
  if (ret != 0) {
    return ret;
  }

  auto it = exported_buffers_.find(buf->inode());
  if (it == exported_buffers_.end()) {
    auto table = DmabufRefTable::create(buf->inode(), kAcquireTimeout);
    if (table == nullptr) {
      return -EIO;
    }
    it = exported_buffers_.emplace(buf->inode(), ExportedBuffer{buf, std::move(table)}).first;
  }

  auto & table = it->second.table;
  ret = table->reserve(desc.ref_index, desc.ref_gen);
  if (ret == -ENOSPC && table->clean() != 0) {
    ret = table->reserve(desc.ref_index, desc.ref_gen);
  }
  if (ret != 0) {
    return ret;
  }

  desc.inode = buf->inode();
  desc.size = buf->size();
  desc.socket_name = server_->socket_name();
  return 0;
}

bool DmabufExporter::reusable(const std::shared_ptr<DmabufBuffer> & buf)
{
  auto table = find_table(buf);
  if (table == nullptr || table->reusable()) {
    return true;
  }
  table->clean();
  return table->reusable();
}

bool DmabufExporter::wait_reusable(
  const std::shared_ptr<DmabufBuffer> & buf, std::chrono::milliseconds timeout)
{
  auto table = find_table(buf);
  if (table == nullptr) {
    return true;
  }

  // Wait in slices, cleaning expired refs in between
  auto deadline = std::chrono::steady_clock::now() + timeout;
  for (;; ) {
    table->clean();
    auto now = std::chrono::steady_clock::now();
    if (now >= deadline) {
      return table->reusable();
    }
    auto slice = std::min(
      std::chrono::duration_cast<std::chrono::milliseconds>(deadline - now), kCleanInterval);
    if (table->wait_reusable(slice)) {
      return true;
    }
  }
}

DmabufExporter::ExportedBuffer DmabufExporter::find(uint64_t inode) const
{
  std::lock_guard<std::mutex> lock(mutex_);
  auto it = exported_buffers_.find(inode);
  return it == exported_buffers_.end() ? ExportedBuffer{} : it->second;
}

std::string DmabufExporter::socket_name() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return server_ == nullptr ? std::string() : server_->socket_name();
}

std::shared_ptr<DmabufRefTable> DmabufExporter::find_table(
  const std::shared_ptr<DmabufBuffer> & buf) const
{
  if (buf == nullptr) {
    return nullptr;
  }
  return find(buf->inode()).table;
}

int DmabufExporter::export_fds(uint64_t inode, DmabufFdPayload & payload)
{
  ExportedBuffer exported = find(inode);
  if (exported.buf == nullptr) {
    return -ENOENT;
  }

  uint32_t consumer_id = next_consumer_id_.fetch_add(1);
  if (consumer_id <= kDmabufLocalConsumer) {
    return -EBUSY;
  }

  // A dup, so the fd stays valid until it is sent even if the buffer goes away
  int dmabuf_fd = fcntl(exported.buf->fd(), F_DUPFD_CLOEXEC, 0);
  if (dmabuf_fd < 0) {
    return -errno;
  }
  // A new open file description per consumer, its consumer lock lives on it
  int ref_fd = exported.table->reopen_ofd();
  if (ref_fd < 0) {
    close(dmabuf_fd);
    return ref_fd;
  }

  payload.fds[0] = dmabuf_fd;
  payload.fds[1] = ref_fd;
  payload.consumer_id = consumer_id;
  payload.size = exported.buf->size();
  return 0;
}

int DmabufExporter::start_threads()
{
  if (server_ == nullptr) {
    server_ = DmabufFdServer::create(
      [this](uint64_t inode, DmabufFdPayload & payload) {return export_fds(inode, payload);});
    if (server_ == nullptr) {
      return -EIO;
    }
  }
  if (!cleanup_thread_.joinable()) {
    running_ = true;
    cleanup_thread_ = std::thread([this]() {cleanup_loop();});
  }
  return 0;
}

void DmabufExporter::cleanup_loop()
{
  std::unique_lock<std::mutex> lock(mutex_);
  while (running_) {
    cv_.wait_for(lock, kCleanInterval);
    if (!running_) {
      break;
    }

    std::vector<std::shared_ptr<DmabufRefTable>> tables;
    for (const auto & [inode, entry] : exported_buffers_) {
      tables.push_back(entry.table);
    }
    // Clean without the lock
    lock.unlock();
    for (const auto & table : tables) {
      table->clean();
    }
    tables.clear();
    lock.lock();

    // Clean the buffer not be used and reusable
    std::vector<ExportedBuffer> removed;
    for (auto it = exported_buffers_.begin(); it != exported_buffers_.end(); ) {
      if (it->second.buf.use_count() == 1 && it->second.table->reusable()) {
        removed.push_back(std::move(it->second));
        it = exported_buffers_.erase(it);
      } else {
        ++it;
      }
    }

    lock.unlock();
    removed.clear();
    lock.lock();
  }
}

}  // namespace dmabuf_buffer_backend
