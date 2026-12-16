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

#include "dmabuf_buffer_backend_demo/demo_sub_node.hpp"

#include "dmabuf_buffer/dmabuf_buffer_impl.hpp"
#include "dmabuf_buffer/dmabuf_buffer.hpp"

namespace dmabuf_buffer_backend_demo {

DemoSubNode::DemoSubNode(const rclcpp::NodeOptions &options)
    : Node("DemoSubNode", options) {

        auto backends = this->declare_parameter<std::string>("acceptable_buffer_backends", "dmabuf");

        rclcpp::SubscriptionOptions sub_options;
        sub_options.acceptable_buffer_backends = backends;

        sub_ = this->create_subscription<dmabuf_buffer_backend_demo_msgs::msg::Demo>(
            "/dma_demo", 10, [this](dmabuf_buffer_backend_demo_msgs::msg::Demo::ConstSharedPtr msg){

            RCLCPP_INFO(get_logger(), "got a message: msg addr: %p, backend: %s", 
                static_cast<const void *>(msg.get()), msg->data.get_backend_type().c_str());

            if (msg->data.get_backend_type() == "dmabuf") {

                auto buffer_impl = dynamic_cast<const dmabuf_buffer_backend::DmabufBufferImpl<uint8_t> *>(msg->data.get_impl());
                if (buffer_impl == nullptr) {
                    RCLCPP_ERROR(get_logger(), "buffer impl is nullptr");
                    return;
                }

                auto buf = dmabuf_buffer_backend::DmabufBuffer(buffer_impl->fd(), buffer_impl->size());
                buf.set_auto_release(false);
                buf.set_destroy_callback([this](auto *){
                    RCLCPP_INFO(get_logger(), "sub release buf");
                });
                RCLCPP_INFO(get_logger(), "got fd: %d, size:  %ld", buf.fd(), buf.size());

            }
        }, sub_options);

    }

} // namespace dmabuf_buffer_backend_demo

#include "rclcpp_components/register_node_macro.hpp"
RCLCPP_COMPONENTS_REGISTER_NODE(dmabuf_buffer_backend_demo::DemoSubNode)
