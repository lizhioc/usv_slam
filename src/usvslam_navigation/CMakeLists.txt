cmake_minimum_required(VERSION 3.8)
project(usvslam_navigation)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)

add_executable(rviz_goal_planner src/rviz_goal_planner.cpp)
target_compile_features(rviz_goal_planner PUBLIC cxx_std_17)
ament_target_dependencies(rviz_goal_planner
  geometry_msgs
  nav2_msgs
  nav_msgs
  rclcpp
  rclcpp_action
)

add_executable(global_path_client src/global_path_client.cpp)
target_compile_features(global_path_client PUBLIC cxx_std_17)
ament_target_dependencies(global_path_client
  geometry_msgs
  nav2_msgs
  nav_msgs
  rclcpp
  rclcpp_action
)

install(TARGETS
  rviz_goal_planner
  global_path_client
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY
  config
  launch
  rviz
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
