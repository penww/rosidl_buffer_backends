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

#include "dmabuf_fd_channel.hpp"

#include <poll.h>
#include <sys/eventfd.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/un.h>
#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <random>
#include <utility>

#include <rcutils/logging_macros.h>

namespace dmabuf_buffer_backend
{

namespace
{

/// Directory of the sockets, shared by the producer and its consumers.
/// DMABUF_BUFFER_SOCKET_DIR, else $XDG_RUNTIME_DIR/dmabuf_buffer,
/// else /tmp/dmabuf_buffer-<uid>.
std::string dmabuf_socket_dir()
{
  const char * dir = getenv("DMABUF_BUFFER_SOCKET_DIR");
  if (dir != nullptr && *dir != '\0') {
    return dir;
  }
  const char * runtime = getenv("XDG_RUNTIME_DIR");
  if (runtime != nullptr && *runtime != '\0') {
    return std::string(runtime) + "/dmabuf_buffer";
  }
  return "/tmp/dmabuf_buffer-" + std::to_string(getuid());
}

constexpr uint32_t kDmabufFdMagic = 0x46444d44;

struct DmabufFdRequest
{
  uint32_t magic;
  uint32_t reserved;
  uint64_t inode;
};

struct DmabufFdResponse
{
  int32_t status;
  uint32_t consumer_id;
  uint64_t size;
};

/// A client that connects and then stays silent must not block the thread
constexpr int kRequestTimeoutMs = 200;

void send_response(int conn, const DmabufFdResponse & response, const int * fds, int num_fds)
{
  struct iovec iov = {const_cast<DmabufFdResponse *>(&response), sizeof(response)};
  char ctrl[CMSG_SPACE(sizeof(int) * kDmabufFdCount)];
  memset(ctrl, 0, sizeof(ctrl));

  struct msghdr msg;
  memset(&msg, 0, sizeof(msg));
  msg.msg_iov = &iov;
  msg.msg_iovlen = 1;

  if (num_fds > 0) {
    msg.msg_control = ctrl;
    msg.msg_controllen = CMSG_SPACE(sizeof(int) * num_fds);
    struct cmsghdr * cm = CMSG_FIRSTHDR(&msg);
    cm->cmsg_level = SOL_SOCKET;
    cm->cmsg_type = SCM_RIGHTS;
    cm->cmsg_len = CMSG_LEN(sizeof(int) * num_fds);
    memcpy(CMSG_DATA(cm), fds, sizeof(int) * num_fds);
  }

  if (sendmsg(conn, &msg, MSG_NOSIGNAL) < 0) {
    RCUTILS_LOG_WARN_NAMED("dmabuf_fd_channel", "send response failed: %s", strerror(errno));
  }
}

}  // namespace

std::unique_ptr<DmabufFdServer> DmabufFdServer::create(PreparePayloadFn prepare_payload)
{
  std::unique_ptr<DmabufFdServer> server(new DmabufFdServer());
  server->prepare_payload_ = std::move(prepare_payload);

  std::string dir = dmabuf_socket_dir();
  if (mkdir(dir.c_str(), 0700) != 0 && errno != EEXIST) {
    RCUTILS_LOG_ERROR_NAMED(
      "dmabuf_fd_channel", "create dir %s failed: %s", dir.c_str(), strerror(errno));
    return nullptr;
  }

  // Not the pid, it can repeat in another container that shares the directory
  std::random_device rd;
  char name[32];
  snprintf(name, sizeof(name), "%08x%08x", rd(), rd());
  server->socket_name_ = name;
  server->socket_path_ = dir + "/" + server->socket_name_;

  struct sockaddr_un addr;
  memset(&addr, 0, sizeof(addr));
  addr.sun_family = AF_UNIX;
  if (server->socket_path_.size() >= sizeof(addr.sun_path)) {
    RCUTILS_LOG_ERROR_NAMED(
      "dmabuf_fd_channel", "socket path too long: %s", server->socket_path_.c_str());
    return nullptr;
  }
  memcpy(addr.sun_path, server->socket_path_.c_str(), server->socket_path_.size());

  server->listen_fd_ = socket(AF_UNIX, SOCK_SEQPACKET | SOCK_CLOEXEC, 0);
  if (server->listen_fd_ < 0 ||
    bind(server->listen_fd_, reinterpret_cast<sockaddr *>(&addr), sizeof(addr)) != 0 ||
    listen(server->listen_fd_, 64) != 0)
  {
    RCUTILS_LOG_ERROR_NAMED(
      "dmabuf_fd_channel", "listen on %s failed: %s", server->socket_path_.c_str(), strerror(errno));
    return nullptr;
  }

  server->wake_fd_ = eventfd(0, EFD_CLOEXEC);
  if (server->wake_fd_ < 0) {
    RCUTILS_LOG_ERROR_NAMED("dmabuf_fd_channel", "eventfd failed: %s", strerror(errno));
    return nullptr;
  }

  server->running_ = true;
  server->thread_ = std::thread([s = server.get()]() {s->run();});
  return server;
}

DmabufFdServer::~DmabufFdServer()
{
  if (thread_.joinable()) {
    running_ = false;
    uint64_t one = 1;
    if (write(wake_fd_, &one, sizeof(one)) < 0) {
      RCUTILS_LOG_ERROR_NAMED("dmabuf_fd_channel", "wake thread failed: %s", strerror(errno));
    }
    thread_.join();
  }
  if (listen_fd_ >= 0) {
    close(listen_fd_);
    unlink(socket_path_.c_str());
  }
  if (wake_fd_ >= 0) {
    close(wake_fd_);
  }
}

void DmabufFdServer::run()
{
  struct pollfd fds[2] = {{listen_fd_, POLLIN, 0}, {wake_fd_, POLLIN, 0}};
  while (running_) {
    if (poll(fds, 2, -1) < 0 && errno != EINTR) {
      break;
    }
    if (fds[0].revents & POLLIN) {
      int conn = accept4(listen_fd_, nullptr, nullptr, SOCK_CLOEXEC);
      if (conn >= 0) {
        handle_request(conn);
        close(conn);
      }
    }
  }
}

void DmabufFdServer::handle_request(int conn)
{
  struct pollfd pfd = {conn, POLLIN, 0};
  DmabufFdRequest req;
  DmabufFdResponse resp = {0, 0, 0};

  if (poll(&pfd, 1, kRequestTimeoutMs) <= 0 ||
    recv(conn, &req, sizeof(req), 0) != static_cast<ssize_t>(sizeof(req)) ||
    req.magic != kDmabufFdMagic)
  {
    resp.status = -EPROTO;
  }
  if (resp.status != 0) {
    send_response(conn, resp, nullptr, 0);
    return;
  }

  DmabufFdPayload payload;
  resp.status = prepare_payload_(req.inode, payload);
  if (resp.status != 0) {
    send_response(conn, resp, nullptr, 0);
    return;
  }

  resp.consumer_id = payload.consumer_id;
  resp.size = payload.size;
  send_response(conn, resp, payload.fds, kDmabufFdCount);
  for (int fd : payload.fds) {
    close(fd);
  }
}

int DmabufFdClient::request(
  const std::string & socket_name, uint64_t inode, std::chrono::milliseconds timeout,
  DmabufFdPayload & payload)
{
  if (socket_name.empty()) {
    return -EINVAL;
  }
  int sock = connect_to(dmabuf_socket_dir() + "/" + socket_name);
  if (sock < 0) {
    return sock;
  }

  DmabufFdRequest request = {kDmabufFdMagic, 0, inode};
  struct pollfd pfd = {sock, POLLIN, 0};
  DmabufFdResponse response;
  int fds[kDmabufFdCount];
  int num_fds = 0;

  int ret = 0;
  if (send(sock, &request, sizeof(request), MSG_NOSIGNAL) !=
    static_cast<ssize_t>(sizeof(request)))
  {
    ret = -errno;
  } else if (poll(&pfd, 1, static_cast<int>(timeout.count())) <= 0) {
    ret = -ETIMEDOUT;
  } else {
    num_fds = receive(sock, &response, sizeof(response), fds, kDmabufFdCount);
    ret = num_fds < 0 ? num_fds : response.status;
  }
  close(sock);

  if (ret == 0 && num_fds != kDmabufFdCount) {
    ret = -EPROTO;
  }
  if (ret != 0) {
    for (int i = 0; i < num_fds; ++i) {
      close(fds[i]);
    }
    return ret;
  }

  std::copy(fds, fds + kDmabufFdCount, payload.fds);
  payload.consumer_id = response.consumer_id;
  payload.size = response.size;
  return 0;
}

int DmabufFdClient::connect_to(const std::string & path)
{
  struct sockaddr_un addr;
  memset(&addr, 0, sizeof(addr));
  addr.sun_family = AF_UNIX;
  if (path.size() >= sizeof(addr.sun_path)) {
    return -EINVAL;
  }
  memcpy(addr.sun_path, path.c_str(), path.size());

  int sock = socket(AF_UNIX, SOCK_SEQPACKET | SOCK_CLOEXEC | SOCK_NONBLOCK, 0);
  if (sock < 0) {
    return -errno;
  }
  if (connect(sock, reinterpret_cast<sockaddr *>(&addr), sizeof(addr)) != 0) {
    // A full backlog of a busy server shows as EAGAIN on a non blocking socket
    int err = errno == EAGAIN ? ETIMEDOUT : errno;
    close(sock);
    return -err;
  }
  return sock;
}

int DmabufFdClient::receive(int sock, void * data, size_t len, int * fds, int max_fds)
{
  struct iovec iov = {data, len};
  char ctrl[CMSG_SPACE(sizeof(int) * kDmabufFdCount)];
  struct msghdr msg;
  memset(&msg, 0, sizeof(msg));
  msg.msg_iov = &iov;
  msg.msg_iovlen = 1;
  msg.msg_control = ctrl;
  msg.msg_controllen = CMSG_SPACE(sizeof(int) * max_fds);

  if (recvmsg(sock, &msg, MSG_CMSG_CLOEXEC) != static_cast<ssize_t>(len)) {
    return -EPROTO;
  }

  int num_fds = 0;
  for (struct cmsghdr * cm = CMSG_FIRSTHDR(&msg); cm != nullptr; cm = CMSG_NXTHDR(&msg, cm)) {
    if (cm->cmsg_level == SOL_SOCKET && cm->cmsg_type == SCM_RIGHTS) {
      int n = static_cast<int>((cm->cmsg_len - CMSG_LEN(0)) / sizeof(int));
      for (int i = 0; i < n && num_fds < max_fds; ++i) {
        memcpy(&fds[num_fds++], CMSG_DATA(cm) + i * sizeof(int), sizeof(int));
      }
    }
  }

  // The fds past max_fds were dropped by the kernel, the message is not what we expect
  if (msg.msg_flags & MSG_CTRUNC) {
    for (int i = 0; i < num_fds; ++i) {
      close(fds[i]);
    }
    return -EPROTO;
  }
  return num_fds;
}

}  // namespace dmabuf_buffer_backend
