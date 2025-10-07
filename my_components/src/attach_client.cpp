#include "my_components/attach_client.hpp"
#include "geometry_msgs/msg/point_stamped.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "memory"
#include "my_components/srv/go_to_loading.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/node.hpp"
#include "rclcpp/node_options.hpp"
#include "rclcpp/publisher.hpp"
#include "rclcpp/service.hpp"
#include "rclcpp/subscription.hpp"
#include "sensor_msgs/msg/detail/laser_scan__struct.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <ios>
#include <iterator>
#include <memory>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <sstream>
#include <std_msgs/msg/string.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
// #include <tf2_ros/static_transform_broadcaster.h>
#include "tf2_ros/transform_listener.h"
#include <type_traits>
#include <vector>

using Empty = std_srvs::srv::Empty;
using std::placeholders::_1;
using std::placeholders::_2;

using namespace std::chrono_literals;

namespace my_components {

ApproachClient::ApproachClient(const rclcpp::NodeOptions &options)
    : Node("attach_client_node") {
  approach_shelf_client_ =
      this->create_client<attach_shelf::srv::GoToLoading>("/approach_shelf");

  tf_buffer_ = std::make_shared<tf2_ros::Buffer>(this->get_clock());
  tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

  // Initialize state machine
  current_state_ = State::CALLING_SERVICE;
  service_called_ = false;
  final_approach_ = true;

  // Control loop timer - state machine
  control_timer_ = this->create_wall_timer(
      100ms, std::bind(&PreApproach::control_loop, this));

  //   timer_ = create_wall_timer(2s, std::bind(&Client::on_timer, this));
}

std::string ApproachClient::state_to_string(State state) {
  switch (state) {
  case State::CALLING_SERVICE:
    return "CALLING_SERVICE";
  case State::WAITING_FOR_SERVICE:
    return "WAITING_FOR_SERVICE";
  case State::FINISHED:
    return "FINISHED";
  default:
    return "UNKNOWN";
  }
}

void ApproachClient::control_loop() {
  auto twist_msg = geometry_msgs::msg::Twist();

  switch (current_state_) {
  case State::WAITING_FOR_SERVICE:
    handle_waiting_for_service(twist_msg);
    break;

  case State::CALLING_SERVICE:
    handle_calling_service(twist_msg);
    break;

  case State::FINISHED:
    handle_finished(twist_msg);
    break;
  }

  cmd_vel_publisher_->publish(twist_msg);
}

void ApproachClient::handle_calling_service(
    geometry_msgs::msg::Twist &twist_msg) {
  twist_msg.linear.x = 0.0;
  twist_msg.angular.z = 0.0;

  if (!service_called_) {
    // Wait for service to be available
    if (!approach_shelf_client_->wait_for_service(15s)) {
      RCLCPP_WARN(this->get_logger(), "Waiting for /approach_shelf service...");
      return;
    }

    // Create request
    auto request = std::make_shared<attach_shelf::srv::GoToLoading::Request>();
    request->attach_to_shelf = final_approach_;

    // Send async request
    auto future = approach_shelf_client_->async_send_request(request);

    // Store future for later
    service_future_ = future.future.share();
    service_called_ = true;
    current_state_ = State::WAITING_FOR_SERVICE;

    RCLCPP_INFO(this->get_logger(),
                "Service request sent with attach_to_shelf = %s",
                final_approach_ ? "true" : "false");
  }
}

void ApproachClient::handle_waiting_for_service(
    geometry_msgs::msg::Twist &twist_msg) {
  twist_msg.linear.x = 0.0;
  twist_msg.angular.z = 0.0;

  // Check if service response is ready
  if (service_future_.wait_for(std::chrono::milliseconds(0)) ==
      std::future_status::ready) {
    auto response = service_future_.get();

    RCLCPP_INFO(this->get_logger(), "Service response received: complete=%s",
                response->complete ? "true" : "false");

    current_state_ = State::FINISHED;
  }
}

// TODO : Do i need to check if cartframe is available, on the client side ?
/* function implemintation not done anywhere yet
if (static_tf_exists(
        std::make_shared<tf2_ros::Buffer>(this->get_clock()),
        "map", "base_link",
        rclcpp::Duration::from_seconds(0.1)))
{
    RCLCPP_INFO(this->get_logger(), "Static transform map → base_link exists!");
} else {
    RCLCPP_WARN(this->get_logger(), "Static transform map → base_link not
found.");
}
*/
// bool ApproachClient::cart_frame_available(
//     std::shared_ptr<tf2_ros::Buffer> tf_buffer) {
//   try {
//     tf_buffer->lookupTransform("cart_frame", "base_link", tf2::TimePointZero,
//                                timeout);
//     return true;
//   } catch (const tf2::TransformException &ex) {
//     RCLCPP_WARN(rclcpp::get_logger("tf_checker"),
//                 "cart frame TF not available: %s", ex.what());
//     return false;
//   }
// }

void ApproachClient::handle_finished(geometry_msgs::msg::Twist &twist_msg) {
  // Complete stop
  twist_msg.linear.x = 0.0;
  twist_msg.angular.z = 0.0;

  // Prevent multiple shutdown
  static bool shutdown_initiated = false;

  if (!shutdown_initiated) {
    shutdown_initiated = true;
    RCLCPP_INFO(this->get_logger(),
                "Pre-approach sequence completed. Shutting down node.");

    // Cancel main timer
    control_timer_->cancel();

    // Complete shutdown
    rclcpp::shutdown();
  }

} // namespace my_components

#endif // COMPOSITION__APPROACH_CLIENT_HPP_