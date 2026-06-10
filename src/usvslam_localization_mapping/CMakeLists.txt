cmake_minimum_required(VERSION 3.8)
project(usvslam_localization_mapping)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(tf2_ros REQUIRED)

add_executable(gps_odometry_node src/gps_odometry_node.cpp)
target_compile_features(gps_odometry_node PUBLIC cxx_std_17)
ament_target_dependencies(gps_odometry_node
  geometry_msgs
  nav_msgs
  rclcpp
  sensor_msgs
)

install(TARGETS
  gps_odometry_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY
  config
  description
  launch
  models
  rviz
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
