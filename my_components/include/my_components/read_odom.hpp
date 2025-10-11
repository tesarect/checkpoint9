#ifndef COMPOSITION__READ_ODOM_HPP_
#define COMPOSITION__READ_ODOM_HPP_

#include "my_components/visibility_control.h"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include <memory>
#include <mutex>

namespace my_components {

class OdomSubscriber : public rclcpp::Node {
public:
  COMPOSITION_PUBLIC
  explicit OdomSubscriber(const rclcpp::NodeOptions &options,
                          std::shared_ptr<double> current_yaw,
                          std::shared_ptr<std::mutex> mtx);

private:
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr subscription_;
  std::shared_ptr<double> current_yaw_;
  std::shared_ptr<std::mutex> yaw_mtx_;
  double yaw;
};

} // namespace my_components

#endif // COMPOSITION__READ_ODOM_HPP_