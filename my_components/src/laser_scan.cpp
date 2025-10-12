#include "my_components/laser_scan.hpp"

#include "my_components/visibility_control.h"
// #include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/node_options.hpp"
#include "rclcpp/rclcpp.hpp"
#include <memory>
#include <mutex>
#include <sensor_msgs/msg/laser_scan.hpp>

namespace my_components {

LaserScan::LaserScan(const rclcpp::NodeOptions &options,
                     sensor_msgs::msg::LaserScan::SharedPtr latest_scan,
                     std::shared_ptr<std::mutex> mtx)
    : Node("laser_scan", options), latest_scan_(latest_scan),
      latest_scan_mtx_(mtx) {

  auto callback =
      [this](const sensor_msgs::msg::LaserScan::SharedPtr msg) -> void {
    // Store latest scan

    std::lock_guard<std::mutex> lock(*latest_scan_mtx_);
    *latest_scan_ = *msg;

    if (!first_scan_received_) {
      first_scan_received_ = true;
      RCLCPP_INFO(this->get_logger(), "First laser scan received!");
    }
  };
}

} // namespace my_components

// #include "rclcpp_components/register_node_macro.hpp"

// RCLCPP_COMPONENTS_REGISTER_NODE(my_components::LaserScan)