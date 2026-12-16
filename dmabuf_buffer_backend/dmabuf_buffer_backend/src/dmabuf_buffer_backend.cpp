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

#include "dmabuf_buffer_backend/dmabuf_buffer_backend.hpp"
#include "dmabuf_buffer/dmabuf_buffer_impl.hpp"

#include <rcutils/logging_macros.h>

#include <pluginlib/class_list_macros.hpp>

#include <sys/syscall.h>
#include <unistd.h>

#include <cerrno>
#include <cstring>

namespace dmabuf_buffer_backend {

/// Hook invoked when discovering a remote endpoint.
/// Returns {compatible, groups of endpoint GID hashes}.
/// @param endpoint_info Information about the discovered endpoint
/// @param existing_endpoints List of existing endpoints for grouping decisions
/// @param endpoint_supported_backends Map of backend type to backend metadata string
///        for the discovered endpoint
std::pair<bool, std::vector<std::set<uint32_t>>> DmabufBufferBackend::on_discovering_endpoint(
  const rmw_topic_endpoint_info_t & endpoint_info,
  const std::vector<rmw_topic_endpoint_info_t> & existing_endpoints,
  const std::unordered_map<std::string, std::string> & endpoint_supported_backends)
{
  (void)endpoint_info;
  (void)existing_endpoints;

  if (endpoint_supported_backends.find("dmabuf") == endpoint_supported_backends.end()) {
    return {false, {}};
  }

  // TODO: check compatibility

  return {true, {}};
}

/// Create a descriptor message with endpoint awareness.
/// @param impl Non-owning, type-erased BufferImplBase pointer (read-only).
///        Backends that need internal bookkeeping (e.g. IPC handle setup,
///        memory pinning) should use `mutable` members in their impl class.
/// @param endpoint_info Endpoint info for the peer.
/// @return Type-erased descriptor message, or nullptr if the backend cannot
///         handle this endpoint (e.g., the peer does not support this backend).
///         Returning nullptr signals the serialization layer to fall back to
///         CPU-based serialization. The descriptor must not exceed
///         kMaxBufferDescriptorSize bytes.
std::shared_ptr<void> DmabufBufferBackend::create_descriptor_with_endpoint(
    const void *impl, const rmw_topic_endpoint_info_t &endpoint_info) const {

  (void)endpoint_info;

  RCUTILS_LOG_DEBUG_NAMED("dmabuf_buffer_backend", "create descriptor");

  // TODO: check compatibility
  auto * buffer_impl = dynamic_cast<DmabufBufferImpl<uint8_t> *>(
    const_cast<rosidl::BufferImplBase<uint8_t> *>(
      static_cast<const rosidl::BufferImplBase<uint8_t> *>(impl)));

  if (!buffer_impl || !buffer_impl->get_dmabuf_buffer()) {
    return nullptr;
  }

  auto descriptor = std::make_shared<dmabuf_buffer_backend_msgs::msg::DmabufBufferDescriptor>();
  descriptor->set__fd(buffer_impl->get_dmabuf_buffer()->fd());
  descriptor->set__pid(getpid());
  descriptor->set__size(buffer_impl->size());
  return descriptor;
}

/// Create a BufferImpl from descriptor with endpoint awareness.
/// @param descriptor Non-owning, type-erased descriptor message pointer
/// (read-only).
/// @param endpoint_info Endpoint info for the peer.
/// @return Type-erased unique pointer to a newly created BufferImplBase
/// instance.
///         The custom deleter ensures correct destruction across the plugin
///         boundary.
std::unique_ptr<void, void (*)(void *)>
DmabufBufferBackend::from_descriptor_with_endpoint(
    const void *descriptor,
    const rmw_topic_endpoint_info_t &endpoint_info) const {

  (void)endpoint_info;

  RCUTILS_LOG_DEBUG_NAMED("dmabuf_buffer_backend", "from_descriptor");

  auto desc = static_cast<const dmabuf_buffer_backend_msgs::msg::DmabufBufferDescriptor *>(
    descriptor);

  long fd = 0;
  long pidfd = 0;
  std::unique_ptr<DmabufBufferImpl<uint8_t>> buffer_impl = nullptr;

  // intra process but use_intra_process_comms = false
  if (desc->pid == getpid()) {
    buffer_impl = std::make_unique<DmabufBufferImpl<uint8_t>>(
      DmabufBuffer::import(desc->fd, desc->size));
    goto L_RETURN;
  }

  pidfd = syscall(SYS_pidfd_open, desc->pid, 0);
  if (pidfd < 0) {
    buffer_impl = std::make_unique<DmabufBufferImpl<uint8_t>>();
    RCUTILS_LOG_ERROR_NAMED("dmabuf_buffer_backend", "pidfd_open failed: %s", strerror(errno));
    goto L_RETURN;
  }

  // TODO: PTRACE permission check
  fd = syscall(SYS_pidfd_getfd, pidfd, desc->fd, 0);

  if (fd < 0) {
    close(pidfd);
    buffer_impl = std::make_unique<DmabufBufferImpl<uint8_t>>();
    RCUTILS_LOG_ERROR_NAMED("dmabuf_buffer_backend", "pidfd_getfd failed: %s", strerror(errno));
    goto L_RETURN;
  }

  buffer_impl = std::make_unique<DmabufBufferImpl<uint8_t>>(DmabufBuffer::import(fd, desc->size));
  RCUTILS_LOG_DEBUG_NAMED("dmabuf_buffer_backend", "pid(%d), fd(%d), new_fd(%ld)", 
    desc->pid, desc->fd, fd);

  close(pidfd);
  close(fd);

L_RETURN:
  return {buffer_impl.release(), [](void * p) {
    delete static_cast<rosidl::BufferImplBase<uint8_t> *>(p);
  }};
}

} // namespace dmabuf_buffer_backend

PLUGINLIB_EXPORT_CLASS(
  dmabuf_buffer_backend::DmabufBufferBackend,
  rosidl::BufferBackend)
