cmake_minimum_required(VERSION 3.8)
project(serial_driver)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(-Wall -Wextra -Wpedantic -Werror)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)

include_directories(include)

add_executable(serial_node
  src/main.cc
  src/serial_node.cc
  src/serial_port.cc
  src/turret_protocol.cc
)

ament_target_dependencies(serial_node
  rclcpp
  std_msgs
)

install(TARGETS serial_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY include/
  DESTINATION include
)

ament_package()
