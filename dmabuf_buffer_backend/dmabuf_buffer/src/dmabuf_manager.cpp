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

#include "dmabuf_buffer/dmabuf_manager.hpp"

#include "./dmabuf_exporter.hpp"
#include "./dmabuf_importer.hpp"

namespace dmabuf_buffer_backend
{

DmabufManager & DmabufManager::instance()
{
  static DmabufManager manager;
  return manager;
}

DmabufManager::DmabufManager()
: exporter_(std::make_unique<DmabufExporter>()),
  importer_(std::make_unique<DmabufImporter>(*exporter_))
{
}

DmabufManager::~DmabufManager() = default;

std::shared_ptr<DmabufBuffer> DmabufManager::allocate(size_t size, const std::string & heap)
{
  // TODO: pooling
  return DmabufBuffer::alloc(size, heap);
}

int DmabufManager::export_buffer(const std::shared_ptr<DmabufBuffer> & buf, DmabufDescriptor & desc)
{
  return exporter_->export_buffer(buf, desc);
}

std::shared_ptr<DmabufBuffer> DmabufManager::import_buffer(const DmabufDescriptor & desc)
{
  return importer_->import_buffer(desc);
}

bool DmabufManager::reusable(const std::shared_ptr<DmabufBuffer> & buf)
{
  return exporter_->reusable(buf);
}

bool DmabufManager::wait_reusable(
  const std::shared_ptr<DmabufBuffer> & buf, std::chrono::milliseconds timeout)
{
  return exporter_->wait_reusable(buf, timeout);
}

}  // namespace dmabuf_buffer_backend
