#include <cmath>
#include <limits>
#include <string>

#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/nav_sat_fix.hpp"

namespace
{

constexpr double kEarthRadiusMeters = 6378137.0;
constexpr double kPi = 3.14159265358979323846;

double deg_to_rad(double degrees)
{
  return degrees * kPi / 180.0;
}

bool valid_fix(const sensor_msgs::msg::NavSatFix & msg)
{
  return msg.status.status >= sensor_msgs::msg::NavSatStatus::STATUS_FIX &&
         std::isfinite(msg.latitude) && std::isfinite(msg.longitude);
}

}  // namespace

class GpsOdometryNode : public rclcpp::Node
{
public:
  GpsOdometryNode()
  : Node("gps_odometry_node")
  {
    gps_topic_ = declare_parameter<std::string>("gps_topic", "/usv/gps/fix");
    odom_topic_ = declare_parameter<std::string>("odom_topic", "/usv/odom/gps");
    odom_frame_ = declare_parameter<std::string>("odom_frame", "odom");
    base_frame_ = declare_parameter<std::string>("base_frame", "base_link");
    position_variance_ = declare_parameter<double>("position_variance", 25.0);

    const double configured_origin_lat =
      declare_parameter<double>("origin_latitude", std::numeric_limits<double>::quiet_NaN());
    const double configured_origin_lon =
      declare_parameter<double>("origin_longitude", std::numeric_limits<double>::quiet_NaN());
    if (std::isfinite(configured_origin_lat) && std::isfinite(configured_origin_lon)) {
      origin_latitude_ = configured_origin_lat;
      origin_longitude_ = configured_origin_lon;
      origin_latitude_rad_ = deg_to_rad(origin_latitude_);
      has_origin_ = true;
    }

    odom_pub_ = create_publisher<nav_msgs::msg::Odometry>(odom_topic_, 10);
    gps_sub_ = create_subscription<sensor_msgs::msg::NavSatFix>(
      gps_topic_, rclcpp::SensorDataQoS(),
      std::bind(&GpsOdometryNode::on_gps, this, std::placeholders::_1));

    RCLCPP_INFO(
      get_logger(), "GPS 里程计适配节点：gps=%s odom=%s frame=%s->%s",
      gps_topic_.c_str(), odom_topic_.c_str(), odom_frame_.c_str(), base_frame_.c_str());
  }

private:
  void on_gps(const sensor_msgs::msg::NavSatFix::SharedPtr msg)
  {
    if (!valid_fix(*msg)) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "忽略无效 GPS 定位");
      return;
    }

    if (!has_origin_) {
      origin_latitude_ = msg->latitude;
      origin_longitude_ = msg->longitude;
      origin_latitude_rad_ = deg_to_rad(origin_latitude_);
      has_origin_ = true;
      RCLCPP_INFO(
        get_logger(), "设置 GPS 里程计原点：lat=%.8f lon=%.8f",
        origin_latitude_, origin_longitude_);
    }

    const double d_lat = deg_to_rad(msg->latitude - origin_latitude_);
    const double d_lon = deg_to_rad(msg->longitude - origin_longitude_);
    const double x_east = kEarthRadiusMeters * d_lon * std::cos(origin_latitude_rad_);
    const double y_north = kEarthRadiusMeters * d_lat;

    nav_msgs::msg::Odometry odom;
    odom.header.stamp = msg->header.stamp;
    odom.header.frame_id = odom_frame_;
    odom.child_frame_id = base_frame_;
    odom.pose.pose.position.x = x_east;
    odom.pose.pose.position.y = y_north;
    odom.pose.pose.orientation.w = 1.0;
    odom.pose.covariance[0] = position_variance_;
    odom.pose.covariance[7] = position_variance_;
    odom.pose.covariance[14] = 1000.0;
    odom.pose.covariance[21] = 1000.0;
    odom.pose.covariance[28] = 1000.0;
    odom.pose.covariance[35] = 1000.0;
    odom_pub_->publish(odom);
  }

  std::string gps_topic_;
  std::string odom_topic_;
  std::string odom_frame_;
  std::string base_frame_;
  bool has_origin_ {false};
  double origin_latitude_ {};
  double origin_longitude_ {};
  double origin_latitude_rad_ {};
  double position_variance_ {25.0};
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
  rclcpp::Subscription<sensor_msgs::msg::NavSatFix>::SharedPtr gps_sub_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<GpsOdometryNode>());
  rclcpp::shutdown();
  return 0;
}
