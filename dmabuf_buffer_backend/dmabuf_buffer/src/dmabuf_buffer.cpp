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

#include "dmabuf_buffer/dmabuf_buffer.hpp"

#include <fcntl.h>
#include <linux/dma-buf.h>
#include <linux/dma-heap.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <sys/types.h>
#include <unistd.h>

#include <cerrno>
#include <cstdint>
#include <cstring>

#include <rcutils/logging_macros.h>

namespace dmabuf_buffer_backend {

DmabufBuffer::DmabufBuffer(int fd, size_t size)
: fd_(fd), size_(size)
{
  struct stat st;
  if (fstat(fd_, &st) == 0) {
    inode_ = static_cast<uint64_t>(st.st_ino);
  } else {
    RCUTILS_LOG_ERROR_NAMED("dmabuf_buffer", "fstat failed, fd: %d, %s", fd_, strerror(errno));
  }
}

DmabufBuffer::~DmabufBuffer()
{
  if (destroy_callback_ != nullptr) {
    destroy_callback_(this);
  }

  if (close(fd_) != 0) {
    RCUTILS_LOG_ERROR_NAMED(
      "dmabuf_buffer", "dma buffer release failed, fd: %d, size: %zu", fd_, size_);
  }
}

std::shared_ptr<DmabufBuffer> DmabufBuffer::alloc(size_t size, const std::string & heap_name)
{
  int heap_fd = open(heap_name.c_str(), O_RDONLY | O_CLOEXEC);
  if (heap_fd < 0) {
    RCUTILS_LOG_ERROR_NAMED("dmabuf_buffer", "open dma heap failed, heap: %s", heap_name.c_str());
    return nullptr;
  }

  struct dma_heap_allocation_data heap_data = {};
  heap_data.len = size;
  heap_data.fd_flags = O_RDWR | O_CLOEXEC;

  if (ioctl(heap_fd, DMA_HEAP_IOCTL_ALLOC, &heap_data) != 0) {
    RCUTILS_LOG_ERROR_NAMED("dmabuf_buffer", "dma heap alloc failed, len: %llu, %s",
      static_cast<unsigned long long>(heap_data.len), strerror(errno));
    close(heap_fd);
    return nullptr;
  }
  close(heap_fd);
  return std::shared_ptr<DmabufBuffer>(new DmabufBuffer(heap_data.fd, heap_data.len));
}

std::shared_ptr<DmabufBuffer> DmabufBuffer::from_fd(int fd, size_t size) {
  if (fd < 0 || size == 0) {
    RCUTILS_LOG_ERROR_NAMED("dmabuf_buffer", "from_fd failed, fd: %d, size: %zu", fd, size);
    return nullptr;
  }

  int dup_fd = fcntl(fd, F_DUPFD_CLOEXEC, 0);
  if (dup_fd == -1) {
    RCUTILS_LOG_ERROR_NAMED("dmabuf_buffer", "dup fd failed, %s", strerror(errno));
    return nullptr;
  }

  return std::shared_ptr<DmabufBuffer>(new DmabufBuffer(dup_fd, size));
}

static bool sync_ioctl(int fd, uint64_t flags)
{
  struct dma_buf_sync sync = {};
  sync.flags = flags;
  int ret;
  do {
    ret = ioctl(fd, DMA_BUF_IOCTL_SYNC, &sync);
  } while (ret != 0 && errno == EINTR);

  if (ret != 0) {
    RCUTILS_LOG_ERROR_NAMED("dmabuf_buffer", "dma buf sync failed: %s", strerror(errno));
    return false;
  }
  return true;
}

bool DmabufBuffer::cpu_access(
  int prot, uint64_t sync_rw, const std::function<void(void *, size_t)> & fn) const
{
  if (fd_ < 0 || size_ == 0) {
    return false;
  }

  void * addr = mmap(nullptr, size_, prot, MAP_SHARED, fd_, 0);
  if (addr == MAP_FAILED) {
    RCUTILS_LOG_ERROR_NAMED(
      "dmabuf_buffer", "mmap failed, fd: %d, error: %s", fd_, strerror(errno));
    return false;
  }

  bool ok = sync_ioctl(fd_, DMA_BUF_SYNC_START | sync_rw);
  if (ok) {
    fn(addr, size_);
    ok = sync_ioctl(fd_, DMA_BUF_SYNC_END | sync_rw);
  }

  munmap(addr, size_);
  return ok;
}

bool DmabufBuffer::read(void * dst, size_t n) const
{
  if (dst == nullptr || n > size_) {
    return false;
  }
  return cpu_access(PROT_READ, DMA_BUF_SYNC_READ, [&](void * addr, size_t) {
      std::memcpy(dst, addr, n);
    });
}

bool DmabufBuffer::write(const void * src, size_t n)
{
  if (src == nullptr || n > size_) {
    return false;
  }
  return cpu_access(PROT_WRITE, DMA_BUF_SYNC_WRITE, [&](void * addr, size_t) {
      std::memcpy(addr, src, n);
    });
}

bool DmabufBuffer::copy(DmabufBuffer & dst) const
{
  if (dst.size_ != size_) {
    return false;
  }

  bool dst_succ = false;
  bool src_succ = cpu_access(PROT_READ, DMA_BUF_SYNC_READ, [&](void * src_addr, size_t) {
      dst_succ = dst.cpu_access(PROT_WRITE, DMA_BUF_SYNC_WRITE, [&](void * dst_addr, size_t) {
          std::memcpy(dst_addr, src_addr, size_);
        });
    });
  return src_succ && dst_succ;
}

void DmabufBuffer::set_destroy_callback(std::function<void(DmabufBuffer *)> cb)
{
  destroy_callback_ = cb;
}

}  // namespace dmabuf_buffer_backend
