#include "attach_shelf/srv/go_to_location.hpp"
#include "memory"
#include "rclcpp/publisher.hpp"
#include "rclcpp/service.hpp"
#include "rclcpp/subscription.hpp"
#include "sensor_msgs/msg/detail/laser_scan__struct.hpp"
#include <chrono>
#include <cstddef>
#include <memory>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <type_traits>
#include <vector>

using std::placeholders::_1;
using std::placeholders::_2;

using namespace std::chrono_literals;

class ApproachServiceServer : public rclcpp::Node {
public:
  ApproachServiceServer() : Node("approach_service_node") {
    approach_service_ = this->create_service<attach_shelf::srv::GoToLocation>(
        "approach_shelf",
        std::bind(&ApproachServiceServer::handle_approach_shelf, this, _1, _2));

    laser_sub_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
        "/scan", 10, std::bind(&LaserProcessorNode::laser_callback, this, _1));

    cart_frame_pub_ = this->create_publishe TODO

                          timer_ =
        this->create_wall_timer(100ms,
                                std::bind(&ApproachServiceServer::, this) std::)

            RCLCPP_INFO(this->get_logger(),
                        "Approach service Started. [Service available at "
                        "`/approach_shelf`");
  }

private:
  rclcpp::Service<attach_shelf::srv::GoToLocation>::SharedPtr approach_service_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr laser_sub_;
  rclcpp::Publisher < ? ? > ::SharedPtr cart_frame_pub_;
  const float intensities_threshold = 7000.0f;

  void laser_callback(const sensor_msgs::msg::LaserScan::SharedPtr msg) {
    const std::vector<float> &intensity_data = msg->intensities;

    if (data.empty()) {
      return;
    }

    struct ShelfLeg {
        size_t start;
        size_t end;
    }

    std::vector<shelfLeg> shelf_legs;
    bool leg_found = false;
    size_t leg_start = 0;

    for (size_t i = 0; i < intensity_data.size(); i++) {
        if (intensity_data[i] >= intensities_threshold) {
            if (!leg_found) {
                leg_found = true;
                leg_start = i;
            }
        } else {
            if (leg_found) {
                shelf_legs.push_back({leg_start, i-1});
                leg
            }
        }
    }
  }

  void handle_final_approach(
      const std::shared_ptr<attach_shelf::srv::GoToLocation::Request> request,
      std::shared_ptr<attach_shelf::srv::GoToLocation::Response> response) {

    const auto &laser_intensities = request->scan.intensities;
  }
}