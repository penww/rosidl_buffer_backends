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

#ifndef DMABUF_BUFFER_BACKEND__DMABUFBUFFERBACKEND_HPP_
#define DMABUF_BUFFER_BACKEND__DMABUFBUFFERBACKEND_HPP_

#include "dmabuf_buffer_backend_msgs/msg/dmabuf_buffer_descriptor.hpp"
#include "rosidl_buffer_backend/buffer_backend.hpp"
#include "rosidl_typesupport_cpp/message_type_support.hpp"

namespace dmabuf_buffer_backend {

class DmabufBufferBackend : public rosidl::BufferBackend {
public:
  DmabufBufferBackend(): compatible_(true) {}
  ~DmabufBufferBackend() = default;

 /// Get the backend type name
  virtual std::string get_backend_type() const override {
    return "dmabuf";
  }

  /// Get the message type support handle for this backend's descriptor type.
  /// Implementations should return the generic aggregate handle, typically via
  /// `rosidl_typesupport_cpp::get_message_type_support_handle<YourDescriptor>()`.
  /// The consuming RMW resolves this aggregate to the concrete per-typesupport
  /// library handle it needs at runtime (e.g. rosidl_typesupport_fastrtps_cpp),
  /// so the plugin itself stays RMW-agnostic.
  const rosidl_message_type_support_t * get_descriptor_type_support() const override {
    return rosidl_typesupport_cpp::get_message_type_support_handle<dmabuf_buffer_backend_msgs::msg::DmabufBufferDescriptor>();
  }

  /// Create an empty descriptor message instance for this backend.
  /// The returned object must match get_descriptor_type_support().
  std::shared_ptr<void> create_empty_descriptor() const override {
    return std::make_shared<dmabuf_buffer_backend_msgs::msg::DmabufBufferDescriptor>();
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
  std::shared_ptr<void> create_descriptor_with_endpoint(
    const void * impl,
    const rmw_topic_endpoint_info_t & endpoint_info) const override;

  /// Create a BufferImpl from descriptor with endpoint awareness.
  /// @param descriptor Non-owning, type-erased descriptor message pointer (read-only).
  /// @param endpoint_info Endpoint info for the peer.
  /// @return Type-erased unique pointer to a newly created BufferImplBase instance.
  ///         The custom deleter ensures correct destruction across the plugin boundary.
  std::unique_ptr<void, void (*)(void *)> from_descriptor_with_endpoint(
    const void * descriptor,
    const rmw_topic_endpoint_info_t & endpoint_info) const override;

  /// Hook invoked when discovering a remote endpoint.
  /// Returns {compatible, groups of endpoint GID hashes}.
  /// @param endpoint_info Information about the discovered endpoint
  /// @param existing_endpoints List of existing endpoints for grouping decisions
  /// @param endpoint_supported_backends Map of backend type to backend metadata string
  ///        for the discovered endpoint
  std::pair<bool, std::vector<std::set<uint32_t>>> on_discovering_endpoint(
    const rmw_topic_endpoint_info_t & endpoint_info,
    const std::vector<rmw_topic_endpoint_info_t> & existing_endpoints,
    const std::unordered_map<std::string, std::string> & endpoint_supported_backends) override;

private:
  bool compatible_;
};

} // namespace dmabuf_buffer_backend

#endif // DMABUF_BUFFER_BACKEND__DMABUFBUFFERBACKEND_HPP_
