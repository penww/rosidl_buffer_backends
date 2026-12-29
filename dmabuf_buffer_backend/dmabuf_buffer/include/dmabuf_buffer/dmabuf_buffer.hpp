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

#ifndef DMABUF_BUFFER__DMABUF_BUFFER_HPP_
#define DMABUF_BUFFER__DMABUF_BUFFER_HPP_

#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <string>

namespace dmabuf_buffer_backend {

class DmabufBuffer {
private:
  DmabufBuffer(int fd, size_t size);
public:
  DmabufBuffer(const DmabufBuffer &) = delete;
  DmabufBuffer &operator=(const DmabufBuffer &) = delete;
  DmabufBuffer(DmabufBuffer &&) = delete;
  DmabufBuffer &operator=(DmabufBuffer &&) = delete;

  ~DmabufBuffer();

  /// Allocate a new dmabuf from heap_name
  static std::shared_ptr<DmabufBuffer> alloc(size_t size, const std::string &heap_name);

  /// Wrap a dup() of an existing dmabuf fd
  static std::shared_ptr<DmabufBuffer> from_fd(int fd, size_t size);

  /// Copy n bytes from the dmabuf into dst address
  bool read(void *dst, size_t n) const;
  /// Copy n bytes from src address into the dmabuf
  bool write(const void *src, size_t n);
  /// Copy the whole content into dst dmabuf
  bool copy(DmabufBuffer &dst) const;

  /// CPU access with dma-buf synchronization
  bool cpu_access(int prot, uint64_t sync_rw, const std::function<void(void *, size_t)> &fn) const;

  void set_destroy_callback(std::function<void(DmabufBuffer *)> cb);

  int fd() const { return fd_; }
  size_t size() const { return size_; }
  uint64_t inode() const { return inode_; }

private:
  int fd_{-1};
  size_t size_{0};
  uint64_t inode_{0};
  std::function<void(DmabufBuffer *)> destroy_callback_{nullptr};
};

} // namespace dmabuf_buffer_backend

#endif // DMABUF_BUFFER__DMABUF_BUFFER_HPP_
