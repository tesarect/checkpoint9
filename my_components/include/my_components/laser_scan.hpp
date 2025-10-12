#ifndef COMPOSITION__LASER_SCAN_HPP_
#define COMPOSITION__LASER_SCAN_HPP_

#include "my_components/visibility_control.h"
// #include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include <memory>
#include <mutex>
#include <sensor_msgs/msg/laser_scan.hpp>

namespace my_components {

class LaserScan : public rclcpp::Node {
public:
  COMPOSITION_PUBLIC
  explicit LaserScan(const rclcpp::NodeOptions &options,
                     sensor_msgs::msg::LaserScan::SharedPtr latest_scan_,
                     std::shared_ptr<std::mutex> mtx);

private:
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr laser_sub_;
  sensor_msgs::msg::LaserScan::SharedPtr latest_scan_;
  std::shared_ptr<std::mutex> latest_scan_mtx_;private:
  bool first_scan_received_;
};

} // namespace my_components

#endif // COMPOSITION__LASER_SCAN_HPP_
