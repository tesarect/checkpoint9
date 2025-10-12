#include "my_components/read_odom.hpp"

#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include <memory>
#include <mutex>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

using std::placeholders::_1;

namespace my_components {
OdomSubscriber::OdomSubscriber(const rclcpp::NodeOptions &options,
                               std::shared_ptr<double> current_yaw,
                               std::shared_ptr<std::mutex> mtx)
    : Node("odom_subscriber", options), current_yaw_(current_yaw),
      yaw_mtx_(mtx) {
  auto callback =
      [this](const typename nav_msgs::msg::Odometry::SharedPtr msg) -> void {
    // Convert quaternion to yaw angle
    tf2::Quaternion q(
        msg->pose.pose.orientation.x, msg->pose.pose.orientation.y,
        msg->pose.pose.orientation.z, msg->pose.pose.orientation.w);

    tf2::Matrix3x3 m(q);
    double roll, pitch;
    m.getRPY(roll, pitch, yaw);

    std::lock_guard<std::mutex> lock(*yaw_mtx_);
    *current_yaw_ = yaw;
  };

  subscription_ = create_subscription<nav_msgs::msg::Odometry>(
      "/diffbot_base_controller/odom", 10, callback);
}

} // namespace my_components

// #include "rclcpp_components/register_node_macro.hpp"

// RCLCPP_COMPONENTS_REGISTER_NODE(my_components::OdomSubscriber)