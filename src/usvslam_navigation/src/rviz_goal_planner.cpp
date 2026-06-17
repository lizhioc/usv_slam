#include <chrono>
#include <cmath>
#include <memory>
#include <string>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav2_msgs/action/compute_path_to_pose.hpp"
#include "nav_msgs/msg/path.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"

namespace
{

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

}  // namespace

class RvizGoalPlanner : public rclcpp::Node
{
public:
  using ComputePathToPose = nav2_msgs::action::ComputePathToPose;
  using GoalHandle = rclcpp_action::ClientGoalHandle<ComputePathToPose>;

  RvizGoalPlanner()
  : Node("rviz_goal_planner")
  {
    goal_topic_ = declare_parameter<std::string>("goal_topic", "/goal_pose");
    path_topic_ = declare_parameter<std::string>("path_topic", "/planned_global_path");
    action_name_ = declare_parameter<std::string>("action_name", "compute_path_to_pose");
    planner_id_ = declare_parameter<std::string>("planner_id", "GridBased");
    action_timeout_ = declare_parameter<double>("action_timeout", 15.0);

    const auto path_qos = rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local();
    path_pub_ = create_publisher<nav_msgs::msg::Path>(path_topic_, path_qos);
    action_client_ = rclcpp_action::create_client<ComputePathToPose>(this, action_name_);
    goal_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>(
      goal_topic_, 10, std::bind(&RvizGoalPlanner::on_goal, this, std::placeholders::_1));

    RCLCPP_INFO(
      get_logger(), "RViz goal planner active: %s -> %s -> %s",
      goal_topic_.c_str(), action_name_.c_str(), path_topic_.c_str());
  }

private:
  void on_goal(const geometry_msgs::msg::PoseStamped::SharedPtr msg)
  {
    if (planning_active_) {
      RCLCPP_WARN(get_logger(), "Ignoring RViz goal because a planning request is already active.");
      return;
    }

    if (!action_client_->action_server_is_ready()) {
      RCLCPP_INFO(get_logger(), "Waiting for planner action server: %s", action_name_.c_str());
      if (!action_client_->wait_for_action_server(std::chrono::duration<double>(action_timeout_))) {
        RCLCPP_ERROR(get_logger(), "Action server not available: %s", action_name_.c_str());
        return;
      }
    }

    ComputePathToPose::Goal goal;
    goal.goal = *msg;
    goal.planner_id = planner_id_;
    goal.use_start = false;

    const auto & position = msg->pose.position;
    RCLCPP_INFO(
      get_logger(), "Planning from current robot pose to RViz goal (%.2f, %.2f).",
      position.x, position.y);

    planning_active_ = true;

    rclcpp_action::Client<ComputePathToPose>::SendGoalOptions options;
    options.goal_response_callback =
      std::bind(&RvizGoalPlanner::on_goal_response, this, std::placeholders::_1);
    options.result_callback =
      std::bind(&RvizGoalPlanner::on_result, this, std::placeholders::_1);
    action_client_->async_send_goal(goal, options);
  }

  void on_goal_response(const GoalHandle::SharedPtr & goal_handle)
  {
    if (!goal_handle) {
      planning_active_ = false;
      RCLCPP_ERROR(get_logger(), "RViz planning goal was rejected.");
      return;
    }
    RCLCPP_INFO(get_logger(), "RViz planning goal accepted.");
  }

  void on_result(const GoalHandle::WrappedResult & wrapped_result)
  {
    planning_active_ = false;

    if (wrapped_result.code != rclcpp_action::ResultCode::SUCCEEDED || !wrapped_result.result) {
      RCLCPP_ERROR(
        get_logger(), "Planner failed for RViz goal with result code %d.",
        static_cast<int>(wrapped_result.code));
      return;
    }

    const auto & path = wrapped_result.result->path;
    path_pub_->publish(path);
    RCLCPP_INFO(
      get_logger(), "Published RViz global path: poses=%zu, length=%.2f m.",
      path.poses.size(), path_length(path));
  }

  std::string goal_topic_;
  std::string path_topic_;
  std::string action_name_;
  std::string planner_id_;
  double action_timeout_ {15.0};
  bool planning_active_ {false};
  rclcpp_action::Client<ComputePathToPose>::SharedPtr action_client_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr goal_sub_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<RvizGoalPlanner>());
  rclcpp::shutdown();
  return 0;
}
