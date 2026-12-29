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
#include <cstddef>
#include <memory>
#include <string>

#include "dmabuf_buffer/dmabuf_buffer.hpp"
#include "dmabuf_buffer/dmabuf_descriptor.hpp"

namespace dmabuf_buffer_backend
{

class DmabufExporter;
class DmabufImporter;

/// Allocates dmabufs, exports them as a producer and imports them as a consumer.
class DmabufManager
{
public:
  static DmabufManager & instance();

  ~DmabufManager();

  DmabufManager(const DmabufManager &) = delete;
  DmabufManager & operator=(const DmabufManager &) = delete;

  std::shared_ptr<DmabufBuffer> allocate(
    size_t size, const std::string & heap = "/dev/dma_heap/system");

  /// Producer: describe buf in desc so that one consumer can import it. Call it once
  /// for each consumer. A desc that is not imported within 1s becomes invalid.
  /// Returns 0 or -errno, -ENOSPC when buf is shared with too many consumers at once.
  int export_buffer(const std::shared_ptr<DmabufBuffer> & buf, DmabufDescriptor & desc);

  /// Consumer: get the buffer described by desc, or nullptr on failure. Release the
  /// returned buffer when done, the producer cannot reuse it until then.
  std::shared_ptr<DmabufBuffer> import_buffer(const DmabufDescriptor & desc);

  /// Producer: true when no consumer uses buf anymore, so it can be written again
  bool reusable(const std::shared_ptr<DmabufBuffer> & buf);

  bool wait_reusable(const std::shared_ptr<DmabufBuffer> & buf, std::chrono::milliseconds timeout);

private:
  DmabufManager();

  std::unique_ptr<DmabufExporter> exporter_;
  std::unique_ptr<DmabufImporter> importer_;
};

}  // namespace dmabuf_buffer_backend

#endif  // DMABUF_BUFFER__DMABUF_MANAGER_HPP_
