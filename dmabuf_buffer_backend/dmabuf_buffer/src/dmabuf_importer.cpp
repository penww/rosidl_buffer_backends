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

#include "dmabuf_importer.hpp"

#include <unistd.h>

#include <chrono>
#include <cstring>
#include <utility>

#include <rcutils/logging_macros.h>

#include "./dmabuf_fd_channel.hpp"

namespace dmabuf_buffer_backend
{

namespace
{

constexpr std::chrono::milliseconds kFetchTimeout{200};

}  // namespace

DmabufImporter::DmabufImporter(const DmabufExporter & exporter)
: exporter_(exporter) {}

std::shared_ptr<DmabufBuffer> DmabufImporter::import_buffer(const DmabufDescriptor & desc)
{
  std::string key = desc.socket_name + "/" + std::to_string(desc.inode);
  auto imported = find_cached(key);
  if (imported == nullptr) {
    bool local = !desc.socket_name.empty() && desc.socket_name == exporter_.socket_name();
    imported = local ? fetch_local(desc) : fetch_remote(desc);
    if (imported == nullptr) {
      return nullptr;
    }
    std::lock_guard<std::mutex> lock(mutex_);
    cached_buffers_[key] = imported;
  }

  if (!imported->table->acquire(desc.ref_index, desc.ref_gen, imported->consumer_id)) {
    return nullptr;
  }

  // Alias of the shared buf whose deleter releases this ref
  DmabufBuffer * raw = imported->buf.get();
  uint32_t index = desc.ref_index;
  uint16_t gen = desc.ref_gen;
  return std::shared_ptr<DmabufBuffer>(
    raw, [imported = std::move(imported), index, gen](DmabufBuffer *) {
      imported->table->release(index, gen, imported->consumer_id);
    });
}

std::shared_ptr<DmabufImporter::ImportedBuffer> DmabufImporter::find_cached(const std::string & key)
{
  std::lock_guard<std::mutex> lock(mutex_);
  auto it = cached_buffers_.find(key);
  if (it == cached_buffers_.end()) {
    return nullptr;
  }
  auto imported = it->second.lock();
  if (imported == nullptr) {
    cached_buffers_.erase(it);
  }
  return imported;
}

std::shared_ptr<DmabufImporter::ImportedBuffer> DmabufImporter::fetch_remote(
  const DmabufDescriptor & desc) const
{
  DmabufFdPayload payload;
  int ret = DmabufFdClient::request(desc.socket_name, desc.inode, kFetchTimeout, payload);
  if (ret != 0) {
    RCUTILS_LOG_WARN_NAMED(
      "dmabuf_importer", "import rejected, request to %s failed: %s",
      desc.socket_name.c_str(), strerror(-ret));
    return nullptr;
  }

  // Both keep a dup of their own, so the received fds are closed either way
  auto buf = DmabufBuffer::from_fd(payload.fds[0], payload.size);
  auto table = DmabufRefTable::open(payload.fds[1], desc.inode);
  close(payload.fds[0]);
  close(payload.fds[1]);
  if (buf == nullptr || table == nullptr) {
    return nullptr;
  }
  if (buf->inode() != desc.inode) {
    RCUTILS_LOG_ERROR_NAMED(
      "dmabuf_importer", "import rejected, inode mismatch: descriptor %lu, fd %lu",
      static_cast<unsigned long>(desc.inode), static_cast<unsigned long>(buf->inode()));
    return nullptr;
  }

  // The lock tells the producer that this consumer is alive
  if (!table->mark_alive(payload.consumer_id)) {
    return nullptr;
  }
  return std::make_shared<ImportedBuffer>(
    ImportedBuffer{std::move(buf), std::move(table), payload.consumer_id});
}

std::shared_ptr<DmabufImporter::ImportedBuffer> DmabufImporter::fetch_local(
  const DmabufDescriptor & desc) const
{
  DmabufExporter::ExportedBuffer exported = exporter_.find(desc.inode);
  if (exported.buf == nullptr) {
    RCUTILS_LOG_WARN_NAMED("dmabuf_importer", "import rejected, dmabuf is gone");
    return nullptr;
  }

  // A dup of its own, so the producer's buffer is free to go once it is dropped
  auto buf = DmabufBuffer::from_fd(exported.buf->fd(), exported.buf->size());
  if (buf == nullptr) {
    return nullptr;
  }
  return std::make_shared<ImportedBuffer>(
    ImportedBuffer{std::move(buf), std::move(exported.table), kDmabufLocalConsumer});
}

}  // namespace dmabuf_buffer_backend
