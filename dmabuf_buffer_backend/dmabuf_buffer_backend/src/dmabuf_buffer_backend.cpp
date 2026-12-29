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
#include "dmabuf_buffer/dmabuf_manager.hpp"

#include <rcutils/logging_macros.h>

#include <pluginlib/class_list_macros.hpp>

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

  DmabufDescriptor desc;
  int ret = DmabufManager::instance().export_buffer(buffer_impl->get_dmabuf_buffer(), desc);
  if (ret != 0) {
    RCUTILS_LOG_ERROR_NAMED("dmabuf_buffer_backend", "export_buffer failed: %s", strerror(-ret));
    return nullptr;
  }

  auto msg = std::make_shared<dmabuf_buffer_backend_msgs::msg::DmabufBufferDescriptor>();
  msg->inode = desc.inode;
  msg->size = desc.size;
  msg->socket_name = desc.socket_name;
  msg->ref_index = desc.ref_index;
  msg->ref_gen = desc.ref_gen;
  return msg;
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

  auto deleter = [](void * p) {
      delete static_cast<rosidl::BufferImplBase<uint8_t> *>(p);
    };

  // rosidl::Buffer rejects a null impl, so a failed import gives an empty buffer
  auto msg = static_cast<const dmabuf_buffer_backend_msgs::msg::DmabufBufferDescriptor *>(
    descriptor);
  if (msg == nullptr) {
    RCUTILS_LOG_ERROR_NAMED("dmabuf_buffer_backend", "from_descriptor: descriptor is null");
    return {new DmabufBufferImpl<uint8_t>(), deleter};
  }

  DmabufDescriptor desc;
  desc.inode = msg->inode;
  desc.size = msg->size;
  desc.socket_name = msg->socket_name;
  desc.ref_index = msg->ref_index;
  desc.ref_gen = msg->ref_gen;

  auto buf = DmabufManager::instance().import_buffer(desc);
  if (buf == nullptr) {
    RCUTILS_LOG_WARN_NAMED(
      "dmabuf_buffer_backend", "import_buffer failed, inode: %lu, from: %s, the buffer is empty",
      static_cast<unsigned long>(desc.inode), desc.socket_name.c_str());
  }

  auto buffer_impl = std::make_unique<DmabufBufferImpl<uint8_t>>(std::move(buf));
  return {buffer_impl.release(), deleter};
}

} // namespace dmabuf_buffer_backend

PLUGINLIB_EXPORT_CLASS(
  dmabuf_buffer_backend::DmabufBufferBackend,
  rosidl::BufferBackend)
