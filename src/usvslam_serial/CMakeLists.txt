cmake_minimum_required(VERSION 3.8)
project(usvslam_serial)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)

add_executable(serial_receiver src/serial_receiver.cpp)
target_compile_features(serial_receiver PUBLIC cxx_std_17)
ament_target_dependencies(serial_receiver
  rclcpp
  geometry_msgs
  sensor_msgs
)

install(TARGETS
  serial_receiver
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY
  launch
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
