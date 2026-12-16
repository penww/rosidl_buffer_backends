cmake_minimum_required(VERSION 3.20)
project(dmabuf_buffer_backend_demo)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(dmabuf_buffer REQUIRED)
find_package(dmabuf_buffer_backend_demo_msgs REQUIRED)

add_library(${PROJECT_NAME}_pub SHARED
  src/demo_pub_node.cpp
)
target_include_directories(${PROJECT_NAME}_pub PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>
)

target_link_libraries(${PROJECT_NAME}_pub
  ${dmabuf_buffer_backend_demo_msgs_TARGETS}
  rclcpp::rclcpp
  rclcpp_components::component
  dmabuf_buffer::dmabuf_buffer
)

rclcpp_components_register_node(${PROJECT_NAME}_pub
  PLUGIN "dmabuf_buffer_backend_demo::DemoPubNode"
  EXECUTABLE demo_pub_node
)

install(TARGETS ${PROJECT_NAME}_pub
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)


add_library(${PROJECT_NAME}_sub SHARED
  src/demo_sub_node.cpp
)
target_include_directories(${PROJECT_NAME}_sub PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>
)

target_link_libraries(${PROJECT_NAME}_sub
  ${dmabuf_buffer_backend_demo_msgs_TARGETS}
  rclcpp::rclcpp
  rclcpp_components::component
  dmabuf_buffer::dmabuf_buffer
)

rclcpp_components_register_node(${PROJECT_NAME}_sub
  PLUGIN "dmabuf_buffer_backend_demo::DemoSubNode"
  EXECUTABLE demo_sub_node
)

install(TARGETS ${PROJECT_NAME}_sub
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(DIRECTORY launch/ DESTINATION share/${PROJECT_NAME})

ament_package()
