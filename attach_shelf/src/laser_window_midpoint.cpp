#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include <algorithm>
#include <cmath>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <sstream>
#include <tf2_ros/transform_broadcaster.h>
#include <vector>

class LaserAnalyzer : public rclcpp::Node {
public:
  LaserAnalyzer() : Node("laser_analyzer_midpoint") {
    subscription_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
        "/scan", 10,
        std::bind(&LaserAnalyzer::scan_callback, this, std::placeholders::_1));

    broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
  }

private:
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr subscription_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> broadcaster_;
  const float threshold_ = 6000.0f;

  void scan_callback(const sensor_msgs::msg::LaserScan::SharedPtr msg) {
    const auto &intensities = msg->intensities;
    const auto &ranges = msg->ranges;

    if (intensities.empty() || ranges.size() != intensities.size()) {
      RCLCPP_WARN(this->get_logger(), "Invalid laser scan data.");
      return;
    }

    struct Island {
      size_t start;
      size_t end;
    };

    std::vector<Island> islands;
    auto it = intensities.begin();

    while (it != intensities.end() && islands.size() < 2) {
      // Find start of an island
      it = std::find_if(it, intensities.end(),
                        [this](float val) { return val >= threshold_; });

      if (it == intensities.end())
        break;

      size_t start = std::distance(intensities.begin(), it);

      // Find end of island
      it = std::find_if(it, intensities.end(),
                        [this](float val) { return val < threshold_; });

      size_t end = (it == intensities.end())
                       ? intensities.size() - 1
                       : std::distance(intensities.begin(), it) - 1;

      islands.push_back({start, end});
    }

    if (islands.size() < 2) {
      RCLCPP_INFO(this->get_logger(), "Less than two reflective bands found.");
      return;
    }

    const Island &first = islands[0];  // Left band
    const Island &second = islands[1]; // Right band

    size_t left_index = first.end;
    size_t right_index = second.start;

    if (left_index >= ranges.size() || right_index >= ranges.size()) {
      RCLCPP_WARN(this->get_logger(), "Index out of range.");
      return;
    }

    float range_left = ranges[left_index];
    float range_right = ranges[right_index];

    if (!std::isfinite(range_left) || !std::isfinite(range_right)) {
      RCLCPP_WARN(this->get_logger(), "Invalid range at island edges.");
      return;
    }

    float angle_left = msg->angle_min + left_index * msg->angle_increment;
    float angle_right = msg->angle_min + right_index * msg->angle_increment;

    float x1 = range_left * std::cos(angle_left);
    float y1 = range_left * std::sin(angle_left);

    float x2 = range_right * std::cos(angle_right);
    float y2 = range_right * std::sin(angle_right);

    float mid_x = (x1 + x2) / 2.0f;
    float mid_y = (y1 + y2) / 2.0f;

    // Broadcast TF frame at midpoint
    geometry_msgs::msg::TransformStamped tf_msg;
    tf_msg.header.stamp = this->get_clock()->now();
    tf_msg.header.frame_id =
        msg->header.frame_id; // Usually "laser" or "base_scan"
    tf_msg.child_frame_id = "cart_frame";

    tf_msg.transform.translation.x = mid_x;
    tf_msg.transform.translation.y = mid_y;
    tf_msg.transform.translation.z = 0.0;

    tf_msg.transform.rotation.w = 1.0;
    tf_msg.transform.rotation.x = 0.0;
    tf_msg.transform.rotation.y = 0.0;
    tf_msg.transform.rotation.z = 0.0;

    broadcaster_->sendTransform(tf_msg);

    RCLCPP_INFO(this->get_logger(), "Published cart_frame at (%.2f, %.2f)",
                mid_x, mid_y);
  }
};

int main(int argc, char *argv[]) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<LaserAnalyzer>());
  rclcpp::shutdown();
  return 0;
}
