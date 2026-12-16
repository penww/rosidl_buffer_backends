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

#ifndef DMABUF_BUFFER_BACKEND_DEMO__DEMO_PUB_NODE_HPP_
#define DMABUF_BUFFER_BACKEND_DEMO__DEMO_PUB_NODE_HPP_

#include "rclcpp/rclcpp.hpp"
#include "dmabuf_buffer_backend_demo_msgs/msg/demo.hpp"

namespace dmabuf_buffer_backend_demo {

class DemoPubNode : public rclcpp::Node {
public:
  explicit DemoPubNode(const rclcpp::NodeOptions &options);

private:
  rclcpp::Publisher<dmabuf_buffer_backend_demo_msgs::msg::Demo>::SharedPtr pub_;
  rclcpp::TimerBase::SharedPtr timer_{ nullptr };
};

} // namespace dmabuf_buffer_backend_demo

#endif // DMABUF_BUFFER_BACKEND_DEMO__DEMO_PUB_NODE_HPP_
