cmake_minimum_required(VERSION 3.8)
project(auto_aim_hw2026)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(-Wall -Wextra -Wpedantic -Werror)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(image_transport REQUIRED)

if(EXISTS "/usr/lib/x86_64-linux-gnu/cmake/opencv4/OpenCVConfig.cmake")
  set(OpenCV_DIR "/usr/lib/x86_64-linux-gnu/cmake/opencv4" CACHE PATH
      "Prefer distro OpenCV to match ROS cv_bridge." FORCE)
endif()
find_package(OpenCV 4 REQUIRED COMPONENTS core imgproc video)
find_package(cv_bridge REQUIRED)

include_directories(include)

add_executable(auto_aim_node
  src/main.cc
  src/auto_aim_node.cc
  src/armor_detector.cc
  src/target_tracker.cc
  src/visualizer.cc
)

ament_target_dependencies(auto_aim_node
  rclcpp
  sensor_msgs
  std_msgs
  cv_bridge
  image_transport
)

target_link_libraries(auto_aim_node ${OpenCV_LIBS})

install(TARGETS auto_aim_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY include/
  DESTINATION include
)

install(DIRECTORY launch/
  DESTINATION share/${PROJECT_NAME}/launch
)

install(DIRECTORY config/
  DESTINATION share/${PROJECT_NAME}/config
)

ament_package()
