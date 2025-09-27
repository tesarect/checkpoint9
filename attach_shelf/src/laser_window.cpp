#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"

#include <algorithm>
#include <sstream>
#include <vector>

class LaserAnalyzer : public rclcpp::Node {
public:
  LaserAnalyzer() : Node("laser_analyzer") {
    subscription_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
        "/scan", 10,
        std::bind(&LaserAnalyzer::scan_callback, this, std::placeholders::_1));
  }

private:
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr subscription_;
  const float threshold_ = 6000.0f;

  void scan_callback(const sensor_msgs::msg::LaserScan::SharedPtr msg) {
    const std::vector<float> &data = msg->intensities;

    if (data.empty()) {
      // RCLCPP_WARN(this->get_logger(), "Received empty intensity data.");
      return;
    }

    struct Island {
      size_t start;
      size_t end;
    };

    std::vector<Island> islands;
    bool in_island = false;
    size_t island_start = 0;

    for (size_t i = 0; i < data.size(); ++i) {
      if (data[i] >= threshold_) {
        if (!in_island) {
          in_island = true;
          island_start = i;
        }
      } else {
        if (in_island) {
          islands.push_back({island_start, i - 1});
          in_island = false;

          // Breal the loop after 2 islands
          if (islands.size() == 2) {
            break;
          }
        }
      }
    }

    // Handle case where second island runs to the end
    if (in_island && islands.size() < 2) {
      islands.push_back({island_start, data.size() - 1});
    }

    // Less than 2 island
    if (islands.size() < 2) {
      //   RCLCPP_WARN(this->get_logger(),
      //               "Less than two islands found. Skipping window
      //               calculation.");
      return;
    }

    const Island &first = islands[0];
    const Island &second = islands[1];

    // RCLCPP_INFO(this->get_logger(), "Island 1: Start = %zu, End = %zu",
    //             first.start, first.end);
    // RCLCPP_INFO(this->get_logger(), "Island 2: Start = %zu, End = %zu",
    //             second.start, second.end);

    // Compute window between first and second islands
    size_t window_start = first.end + 1;
    size_t window_end = second.start - 1;

    if (window_end >= window_start) {
      size_t window_size = window_end - window_start + 1;
      RCLCPP_INFO(this->get_logger(),
                  "Window: Start = %zu, End = %zu, Size = %zu", window_start,
                  window_end, window_size);
    }
    // else {
    //   RCLCPP_INFO(
    //       this->get_logger(),
    //       "No valid window between islands (they are adjacent or
    //       overlapping)");
    // }
  }
};

int main(int argc, char *argv[]) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<LaserAnalyzer>());
  rclcpp::shutdown();
  return 0;
}
