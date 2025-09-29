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

    if (data.empty())
      return;

    struct Island {
      size_t start;
      size_t end;
    };

    std::vector<Island> islands;
    auto it = data.begin();

    while (it != data.end() && islands.size() < 2) {
      // Find start of island (first above threshold)
      it = std::find_if(it, data.end(),
                        [this](float val) { return val >= threshold_; });

      if (it == data.end())
        break;

      // auto start = std::distance(data.begin(), it);
      auto start = static_cast<size_t>(std::distance(data.begin(), it));

      // Find end of island (first below threshold after start)
      it = std::find_if(it, data.end(),
                        [this](float val) { return val < threshold_; });

      auto end = (it == data.end()) ? data.size() - 1
                                    : std::distance(data.begin(), it) - 1;

      islands.push_back({start, end});
    }

    if (islands.size() < 2)
      return;

    const Island &first = islands[0];
    const Island &second = islands[1];

    size_t window_start = first.end + 1;
    size_t window_end = second.start - 1;

    if (window_end >= window_start) {
      size_t window_size = window_end - window_start + 1;
      RCLCPP_INFO(this->get_logger(),
                  "Window: Start = %zu, End = %zu, Size = %zu", window_start,
                  window_end, window_size);
    } else {
      RCLCPP_INFO(
          this->get_logger(),
          "No valid window between islands (they are adjacent or overlapping)");
    }
  }
};

int main(int argc, char *argv[]) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<LaserAnalyzer>());
  rclcpp::shutdown();
  return 0;
}
