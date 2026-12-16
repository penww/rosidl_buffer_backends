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

#ifndef DMABUF_BUFFER__DMABUF_BUFFER_IMPL_HPP_
#define DMABUF_BUFFER__DMABUF_BUFFER_IMPL_HPP_

#include <rcutils/logging_macros.h>

#include "rosidl_buffer/buffer_impl_base.hpp"
#include "rosidl_buffer/cpu_buffer_impl.hpp"
#include "dmabuf_buffer/dmabuf_buffer.hpp"

#include <cstdint>
#include <vector>

namespace dmabuf_buffer_backend {

template <typename T>
class DmabufBufferImpl : public rosidl::BufferImplBase<T> {
public:
  DmabufBufferImpl() : fd_(-1), size_(0) {}
  explicit DmabufBufferImpl(int fd, size_t size) : fd_(fd), size_(size) {}

  DmabufBufferImpl(const DmabufBufferImpl &) = delete;
  DmabufBufferImpl &operator=(const DmabufBufferImpl &) = delete;
  DmabufBufferImpl(DmabufBufferImpl &&) = delete;
  DmabufBufferImpl &operator=(DmabufBufferImpl &&) = delete;

  ~DmabufBufferImpl() = default;

  /// Get the backend type identifier (e.g., "cpu", "cuda", "demo").
  /// Each concrete implementation returns its own fixed identifier.
  std::string get_backend_type() const override { return "dmabuf"; }

  /// Get the number of elements in the buffer.
  /// Required by the serialization layer for all backends.
  size_t size() const override { return size_; };

  int fd() const { return fd_; }

  /// Create a CPU copy of this buffer.
  /// If already on CPU, may return a copy or the same instance.
  /// @return New BufferImplBase instance on CPU
  std::unique_ptr<rosidl::BufferImplBase<T>> to_cpu() const override {
    RCUTILS_LOG_INFO_NAMED("dmabuf_buffer_backend", "to_cpu");
    auto cpu_impl = std::make_unique<rosidl::CpuBufferImpl<T>>();

    auto dma_buf = std::make_unique<DmabufBuffer>(fd_, size_);
    dma_buf->set_auto_release(false);
    cpu_impl->get_storage().resize(size_);
    if (!dma_buf->read(cpu_impl->get_storage().data(), size_ * sizeof(T))) {
      cpu_impl->get_storage().clear();
    }

    return cpu_impl;
  }

  /// Create a deep copy of this buffer.
  /// @return New BufferImplBase instance with copied data
  std::unique_ptr<rosidl::BufferImplBase<T>> clone() const override {
    RCUTILS_LOG_INFO_NAMED("dmabuf_buffer_backend", "clone");

    if (fd_ < 0 || size_ == 0) {
      return std::make_unique<DmabufBufferImpl<T>>();
    }

    auto clone_buf = DmabufBuffer::alloc(size_, "/dev/dma_heap/system");
    if (!clone_buf) {
      RCUTILS_LOG_ERROR_NAMED("dmabuf_buffer_backend", "alloc new dmabuf failed");
      return nullptr;
    }
    clone_buf->set_auto_release(false);

    auto dma_buf = std::make_unique<DmabufBuffer>(fd_, size_);
    dma_buf->set_auto_release(false);

    if (!dma_buf->copy(*clone_buf)) {
      clone_buf->release();
      return nullptr;
    }

    return std::make_unique<DmabufBufferImpl<T>>(clone_buf->fd(), clone_buf->size());
  }

private:
  int fd_;
  size_t size_;
};

} // namespace dmabuf_buffer_backend

#endif // DMABUF_BUFFER__DMABUF_BUFFER_IMPL_HPP_
