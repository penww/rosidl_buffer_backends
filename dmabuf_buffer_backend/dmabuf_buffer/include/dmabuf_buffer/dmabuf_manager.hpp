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

#ifndef DMABUF_BUFFER__DMABUF_MANAGER_HPP_
#define DMABUF_BUFFER__DMABUF_MANAGER_HPP_

#include <chrono>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <unordered_map>

#include "dmabuf_buffer/dmabuf_buffer.hpp"
#include "dmabuf_buffer/dmabuf_ref_table.hpp"

namespace dmabuf_buffer_backend
{

class DmabufManager
{
private:
  DmabufManager() = default;

public:
  struct DmabufDescriptor
  {
    int32_t pid{0};
    int32_t fd{-1};
    uint64_t size{0};
    int32_t meta_fd{-1};
    uint64_t inode{0};
    uint32_t ref_index{0};
    uint16_t ref_gen{0};
  };

  static DmabufManager & instance();

  ~DmabufManager();

  DmabufManager(const DmabufManager &) = delete;
  DmabufManager & operator=(const DmabufManager &) = delete;
  DmabufManager(DmabufManager &&) = delete;
  DmabufManager & operator=(DmabufManager &&) = delete;

  std::shared_ptr<DmabufBuffer> allocate(
    size_t size, const std::string & heap = "/dev/dma_heap/system");

  /// Reserve a ref for one descriptor and fill desc.
  int share(const std::shared_ptr<DmabufBuffer> & buf, DmabufDescriptor & desc);
  /// Attach to a received descriptor.
  std::shared_ptr<DmabufBuffer> attach(const DmabufDescriptor & desc);

  bool reusable(const std::shared_ptr<DmabufBuffer> & buf);
  bool wait_reusable(const std::shared_ptr<DmabufBuffer> & buf, std::chrono::milliseconds timeout);

private:
  using RefTableMap =
    std::unordered_map<std::shared_ptr<DmabufBuffer>, std::shared_ptr<DmabufRefTable>>;

  std::shared_ptr<DmabufRefTable> get_ref_table(const std::shared_ptr<DmabufBuffer> & buf) const;

  void cleanup_loop();

  RefTableMap ref_tables_;
  mutable std::mutex mutex_;
  std::condition_variable cv_;

  std::thread cleanup_thread_;
  bool thread_running_{false};
};

}  // namespace dmabuf_buffer_backend

#endif  // DMABUF_BUFFER__DMABUF_MANAGER_HPP_
