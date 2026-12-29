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

#ifndef DMABUF_EXPORTER_HPP_
#define DMABUF_EXPORTER_HPP_

#include <chrono>
#include <atomic>
#include <condition_variable>
#include <cstdint>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <unordered_map>

#include "dmabuf_buffer/dmabuf_buffer.hpp"
#include "dmabuf_buffer/dmabuf_descriptor.hpp"
#include "./dmabuf_fd_channel.hpp"
#include "./dmabuf_ref_table.hpp"

namespace dmabuf_buffer_backend
{

/// Producer side: exports dmabufs as descriptors and serves their fds to consumers.
/// An exported buffer is kept until the application drops it and no ref on it
class DmabufExporter
{
public:
  DmabufExporter() = default;
  ~DmabufExporter();

  DmabufExporter(const DmabufExporter &) = delete;
  DmabufExporter & operator=(const DmabufExporter &) = delete;

  /// Reserve a ref of buf for one consumer and describe it in desc. The first call
  /// starts the server. Returns 0 or -errno, -ENOSPC when all refs of buf are in use.
  int export_buffer(const std::shared_ptr<DmabufBuffer> & buf, DmabufDescriptor & desc);

  bool reusable(const std::shared_ptr<DmabufBuffer> & buf);
  bool wait_reusable(const std::shared_ptr<DmabufBuffer> & buf, std::chrono::milliseconds timeout);

  struct ExportedBuffer
  {
    std::shared_ptr<DmabufBuffer> buf;
    std::shared_ptr<DmabufRefTable> table;
  };

  ExportedBuffer find(uint64_t inode) const;
  std::string socket_name() const;

private:
  std::shared_ptr<DmabufRefTable> find_table(const std::shared_ptr<DmabufBuffer> & buf) const;
  int export_fds(uint64_t inode, DmabufFdPayload & payload);
  /// Start the server thread and the cleanup thread.
  int start_threads();
  void cleanup_loop();

  std::unique_ptr<DmabufFdServer> server_;
  std::thread cleanup_thread_;
  bool running_{false};
  mutable std::mutex mutex_;
  std::condition_variable cv_;

  std::unordered_map<uint64_t, ExportedBuffer> exported_buffers_;
  std::atomic<uint32_t> next_consumer_id_{kDmabufLocalConsumer + 1};
};

}  // namespace dmabuf_buffer_backend

#endif  // DMABUF_EXPORTER_HPP_
