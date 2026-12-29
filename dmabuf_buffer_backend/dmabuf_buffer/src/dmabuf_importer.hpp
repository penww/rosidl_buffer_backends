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

#ifndef DMABUF_IMPORTER_HPP_
#define DMABUF_IMPORTER_HPP_

#include <cstdint>
#include <memory>
#include <mutex>
#include <string>
#include <unordered_map>

#include "dmabuf_buffer/dmabuf_buffer.hpp"
#include "dmabuf_buffer/dmabuf_descriptor.hpp"
#include "./dmabuf_exporter.hpp"
#include "./dmabuf_ref_table.hpp"

namespace dmabuf_buffer_backend
{

/// Consumer side: imports a dmabuf from a descriptor and releases its ref when the
/// last copy of the buffer goes away. The fds of each dmabuf are fetched once and
/// reused while any of its buffers is alive.
class DmabufImporter
{
public:
  explicit DmabufImporter(const DmabufExporter & exporter);

  DmabufImporter(const DmabufImporter &) = delete;
  DmabufImporter & operator=(const DmabufImporter &) = delete;

  std::shared_ptr<DmabufBuffer> import_buffer(const DmabufDescriptor & desc);

private:
  struct ImportedBuffer
  {
    std::shared_ptr<DmabufBuffer> buf;
    std::shared_ptr<DmabufRefTable> table;
    uint32_t consumer_id{0};
  };

  std::shared_ptr<ImportedBuffer> find_cached(const std::string & key);
  std::shared_ptr<ImportedBuffer> fetch_remote(const DmabufDescriptor & desc) const;
  std::shared_ptr<ImportedBuffer> fetch_local(const DmabufDescriptor & desc) const;

  const DmabufExporter & exporter_;

  std::mutex mutex_;
  std::unordered_map<std::string, std::weak_ptr<ImportedBuffer>> cached_buffers_;
};

}  // namespace dmabuf_buffer_backend

#endif  // DMABUF_IMPORTER_HPP_
