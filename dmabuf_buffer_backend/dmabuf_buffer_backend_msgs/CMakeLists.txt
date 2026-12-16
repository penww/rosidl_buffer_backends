cmake_minimum_required(VERSION 3.20)
project(dmabuf_buffer_backend_msgs)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/DmabufBufferDescriptor.msg"
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
