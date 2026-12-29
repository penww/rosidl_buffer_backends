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

#ifndef DMABUF_FD_CHANNEL_HPP_
#define DMABUF_FD_CHANNEL_HPP_

#include <atomic>
#include <chrono>
#include <cstdint>
#include <functional>
#include <memory>
#include <string>
#include <thread>

namespace dmabuf_buffer_backend
{

/// A consumer gets a dmabuf from the producer once, by receiving its fds through
/// SCM_RIGHTS on a unix socket. After that it only takes refs in the shared ref table,
/// no socket is involved.
///
///   consumer                                         producer
///      |-- request {inode} ---------------------------->|
///      |                                                |  prepare_payload(inode)
///      |<-- response {status, consumer_id, size} -------|
///      |    + SCM_RIGHTS [dmabuf_fd, ref_fd]            |
///
/// The channel only carries the fds. What they mean, and how consumer_id is chosen, is
/// up to the producer's prepare_payload and to the consumer.

/// dmabuf_fd, ref_fd
constexpr int kDmabufFdCount = 2;

/// What the producer sends to a consumer for one dmabuf
struct DmabufFdPayload
{
  int fds[kDmabufFdCount]{-1, -1};
  uint32_t consumer_id{0};
  uint64_t size{0};
};

class DmabufFdServer
{
public:
  /// Fill payload for one new consumer of inode. Returns 0 or -errno, the status sent
  /// back. On success the server owns payload.fds and closes them once sent.
  using PreparePayloadFn = std::function<int(uint64_t inode, DmabufFdPayload & payload)>;

  /// Binds the socket and starts the thread. nullptr on failure.
  static std::unique_ptr<DmabufFdServer> create(PreparePayloadFn prepare_payload);

  ~DmabufFdServer();

  DmabufFdServer(const DmabufFdServer &) = delete;
  DmabufFdServer & operator=(const DmabufFdServer &) = delete;
  DmabufFdServer(DmabufFdServer &&) = delete;
  DmabufFdServer & operator=(DmabufFdServer &&) = delete;

  /// File name of the socket, inside the shared socket directory
  const std::string & socket_name() const {return socket_name_;}

private:
  DmabufFdServer() = default;

  void run();
  void handle_request(int conn);

  int listen_fd_{-1};
  int wake_fd_{-1};
  std::string socket_name_;
  std::string socket_path_;

  PreparePayloadFn prepare_payload_;

  std::atomic<bool> running_{false};
  std::thread thread_;
};

class DmabufFdClient
{
public:
  /// Ask the server for the dmabuf fd and ref table fd of inode, with the consumer_id
  /// and size. Returns 0 or -errno. On success the caller owns payload.fds.
  static int request(
    const std::string & socket_name, uint64_t inode, std::chrono::milliseconds timeout,
    DmabufFdPayload & payload);

private:
  static int connect_to(const std::string & path);
  static int receive(int sock, void * data, size_t len, int * fds, int max_fds);
};

}  // namespace dmabuf_buffer_backend

#endif  // DMABUF_FD_CHANNEL_HPP_
