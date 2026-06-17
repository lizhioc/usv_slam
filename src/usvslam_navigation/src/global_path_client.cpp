#include <chrono>
#include <algorithm>
#include <cmath>
#include <limits>
#include <memory>
#include <string>
#include <thread>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav2_msgs/action/compute_path_to_pose.hpp"
#include "nav_msgs/msg/path.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"

namespace
{

geometry_msgs::msg::Quaternion quaternion_from_yaw(double yaw)
{
  geometry_msgs::msg::Quaternion q;
  q.z = std::sin(yaw * 0.5);
  q.w = std::cos(yaw * 0.5);
  return q;
}

geometry_msgs::msg::PoseStamped make_pose(
  rclcpp::Node & node, const std::string & frame_id, double x, double y, double yaw)
{
  geometry_msgs::msg::PoseStamped pose;
  pose.header.frame_id = frame_id;
  pose.header.stamp = node.get_clock()->now();
  pose.pose.position.x = x;
  pose.pose.position.y = y;
  pose.pose.orientation = quaternion_from_yaw(yaw);
  return pose;
}

double path_length(const nav_msgs::msg::Path & path)
{
  if (path.poses.size() < 2) {
    return 0.0;
  }

  double total = 0.0;
  auto previous = path.poses.front().pose.position;
  for (size_t i = 1; i < path.poses.size(); ++i) {
    const auto & current = path.poses[i].pose.position;
    total += std::hypot(current.x - previous.x, current.y - previous.y);
    previous = current;
  }
  return total;
}

std::chrono::nanoseconds seconds_to_timeout(double seconds)
{
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
    std::chrono::duration<double>(std::max(0.0, seconds)));
}

}  // namespace

class GlobalPathClient : public rclcpp::Node
{
public:
  using ComputePathToPose = nav2_msgs::action::ComputePathToPose;
  using GoalHandle = rclcpp_action::ClientGoalHandle<ComputePathToPose>;

  GlobalPathClient()
  : Node("global_path_client")
  {
    const double nan = std::numeric_limits<double>::quiet_NaN();
    goal_x_ = declare_parameter<double>("goal_x", nan);
    goal_y_ = declare_parameter<double>("goal_y", nan);
    goal_yaw_ = declare_parameter<double>("goal_yaw", 0.0);
    start_x_ = declare_parameter<double>("start_x", nan);
    start_y_ = declare_parameter<double>("start_y", nan);
    start_yaw_ = declare_parameter<double>("start_yaw", 0.0);
    frame_id_ = declare_parameter<std::string>("frame_id", "map");
    planner_id_ = declare_parameter<std::string>("planner_id", "GridBased");
    action_name_ = declare_parameter<std::string>("action_name", "compute_path_to_pose");
    path_topic_ = declare_parameter<std::string>("path_topic", "/planned_global_path");
    wait_timeout_ = declare_parameter<double>("wait_timeout", 30.0);
    action_timeout_ = declare_parameter<double>("action_timeout", 15.0);
    keep_alive_sec_ = declare_parameter<double>("keep_alive_sec", 60.0);

    const auto path_qos = rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local();
    path_pub_ = create_publisher<nav_msgs::msg::Path>(path_topic_, path_qos);
    action_client_ = rclcpp_action::create_client<ComputePathToPose>(this, action_name_);
  }

  int run()
  {
    if (!std::isfinite(goal_x_) || !std::isfinite(goal_y_)) {
      RCLCPP_ERROR(
        get_logger(),
        "Parameters goal_x and goal_y are required, for example: "
        "ros2 run usvslam_navigation global_path_client --ros-args -p goal_x:=5.0 -p goal_y:=2.0");
      return 2;
    }

    RCLCPP_INFO(get_logger(), "Waiting for action server: %s", action_name_.c_str());
    if (!action_client_->wait_for_action_server(std::chrono::duration<double>(wait_timeout_))) {
      RCLCPP_ERROR(get_logger(), "Action server not available: %s", action_name_.c_str());
      return 1;
    }

    auto goal = build_goal();
    if (goal.use_start) {
      RCLCPP_INFO(
        get_logger(), "Planning in %s: start=(%.2f, %.2f) goal=(%.2f, %.2f)",
        frame_id_.c_str(), start_x_, start_y_, goal_x_, goal_y_);
    } else {
      RCLCPP_INFO(
        get_logger(), "Planning in %s: current robot pose -> goal=(%.2f, %.2f)",
        frame_id_.c_str(), goal_x_, goal_y_);
    }

    auto goal_future = action_client_->async_send_goal(goal);
    const auto goal_status = rclcpp::spin_until_future_complete(
      shared_from_this(), goal_future, seconds_to_timeout(action_timeout_));
    if (goal_status != rclcpp::FutureReturnCode::SUCCESS) {
      RCLCPP_ERROR(get_logger(), "Timed out waiting for planner goal response.");
      return 1;
    }

    auto goal_handle = goal_future.get();
    if (!goal_handle) {
      RCLCPP_ERROR(get_logger(), "Global planning goal was rejected.");
      return 1;
    }

    auto result_future = action_client_->async_get_result(goal_handle);
    const auto result_status = rclcpp::spin_until_future_complete(
      shared_from_this(), result_future, seconds_to_timeout(action_timeout_));
    if (result_status != rclcpp::FutureReturnCode::SUCCESS) {
      RCLCPP_ERROR(get_logger(), "Timed out waiting for planner result.");
      return 1;
    }

    const auto wrapped_result = result_future.get();
    if (wrapped_result.code != rclcpp_action::ResultCode::SUCCEEDED || !wrapped_result.result) {
      RCLCPP_ERROR(
        get_logger(), "Global planner failed with result code %d.",
        static_cast<int>(wrapped_result.code));
      return 1;
    }

    const auto path = wrapped_result.result->path;
    path_pub_->publish(path);
    RCLCPP_INFO(
      get_logger(), "Path ready: poses=%zu, length=%.2f m. Published on %s",
      path.poses.size(), path_length(path), path_topic_.c_str());
    republish_for(path);
    return 0;
  }

private:
  ComputePathToPose::Goal build_goal()
  {
    ComputePathToPose::Goal goal;
    goal.goal = make_pose(*this, frame_id_, goal_x_, goal_y_, goal_yaw_);
    goal.planner_id = planner_id_;

    const bool has_start = std::isfinite(start_x_) && std::isfinite(start_y_);
    if (has_start) {
      goal.start = make_pose(*this, frame_id_, start_x_, start_y_, start_yaw_);
      goal.use_start = true;
    } else {
      goal.use_start = false;
    }
    return goal;
  }

  void republish_for(const nav_msgs::msg::Path & path)
  {
    if (keep_alive_sec_ <= 0.0) {
      return;
    }

    const auto deadline = std::chrono::steady_clock::now() +
      std::chrono::duration<double>(keep_alive_sec_);
    rclcpp::WallRate rate(1.0);
    while (rclcpp::ok() && std::chrono::steady_clock::now() < deadline) {
      path_pub_->publish(path);
      rclcpp::spin_some(shared_from_this());
      rate.sleep();
    }
  }

  double goal_x_ {};
  double goal_y_ {};
  double goal_yaw_ {};
  double start_x_ {};
  double start_y_ {};
  double start_yaw_ {};
  double wait_timeout_ {};
  double action_timeout_ {};
  double keep_alive_sec_ {};
  std::string frame_id_;
  std::string planner_id_;
  std::string action_name_;
  std::string path_topic_;
  rclcpp_action::Client<ComputePathToPose>::SharedPtr action_client_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  const auto node = std::make_shared<GlobalPathClient>();
  const int exit_code = node->run();
  rclcpp::shutdown();
  return exit_code;
}
