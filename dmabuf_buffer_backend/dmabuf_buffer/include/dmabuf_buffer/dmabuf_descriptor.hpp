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

#ifndef DMABUF_BUFFER__DMABUF_DESCRIPTOR_HPP_
#define DMABUF_BUFFER__DMABUF_DESCRIPTOR_HPP_

#include <cstdint>
#include <string>

namespace dmabuf_buffer_backend
{

struct DmabufDescriptor
{
  uint64_t inode{0};
  uint64_t size{0};
  std::string socket_name;
  uint32_t ref_index{0};
  uint16_t ref_gen{0};
};

}  // namespace dmabuf_buffer_backend

#endif  // DMABUF_BUFFER__DMABUF_DESCRIPTOR_HPP_
