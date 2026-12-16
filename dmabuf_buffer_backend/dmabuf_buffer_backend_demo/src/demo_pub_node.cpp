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

#include "dmabuf_buffer_backend_demo/demo_pub_node.hpp"

#include "dmabuf_buffer/dmabuf_buffer_impl.hpp"
#include "dmabuf_buffer/dmabuf_buffer.hpp"

namespace dmabuf_buffer_backend_demo {

DemoPubNode::DemoPubNode(const rclcpp::NodeOptions &options)
    : Node("DemoPubNode", options) {

        pub_ = this->create_publisher<dmabuf_buffer_backend_demo_msgs::msg::Demo>("/dma_demo", 10);

        timer_ = this->create_wall_timer(std::chrono::seconds(1), [this](){

            auto msg = std::make_unique<dmabuf_buffer_backend_demo_msgs::msg::Demo>();

            auto buf = dmabuf_buffer_backend::DmabufBuffer::alloc(64, "/dev/dma_heap/system");
            buf->set_destroy_callback([this](auto *){
                RCLCPP_INFO(get_logger(), "pub release buf");
            });

            auto buffer_impl = std::make_unique<dmabuf_buffer_backend::DmabufBufferImpl<uint8_t>>(buf->fd(), buf->size());
            msg->data = rosidl::Buffer<uint8_t>(std::move(buffer_impl));

            RCLCPP_INFO(get_logger(), "send a message: %p", static_cast<void *>(msg.get()));
            pub_->publish(std::move(msg));

            // workaround
            std::this_thread::sleep_for(std::chrono::milliseconds(100));

        });
    }

} // namespace dmabuf_buffer_backend_demo

#include "rclcpp_components/register_node_macro.hpp"
RCLCPP_COMPONENTS_REGISTER_NODE(dmabuf_buffer_backend_demo::DemoPubNode)
