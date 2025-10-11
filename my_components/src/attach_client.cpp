#include "my_components/attach_client.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "my_components/srv/go_to_loading.hpp"
#include "rclcpp/rclcpp.hpp"
#include <chrono>

// using std::placeholders::_1;
// using std::placeholders::_2;

// using namespace std::chrono_literals;

namespace my_components {

AttachClient::AttachClient(const rclcpp::NodeOptions &options)
    : Node("attach_client_node", options) {
  approach_shelf_client_ =
      this->create_client<my_components::srv::GoToLoading>("/approach_shelf");

  // Initialize state machine
  current_state_ = State::WAITING_FOR_SERVICE;
  service_called_ = false;
  final_approach_ = true;

  // Control loop timer - state machine
  control_timer_ =
      this->create_wall_timer(std::chrono::milliseconds(100),
                              std::bind(&AttachClient::control_loop, this));
}

std::string AttachClient::state_to_string(State state) {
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

void AttachClient::control_loop() {
  switch (current_state_) {
  case State::WAITING_FOR_SERVICE:
    handle_waiting_for_service();
    break;

  case State::CALLING_SERVICE:
    handle_calling_service();
    break;

  case State::FINISHED:
    handle_finished();
    break;
  }
}

void AttachClient::handle_calling_service() {

  if (!service_called_) {
    // Wait for service to be available
    if (!approach_shelf_client_->wait_for_service(std::chrono::seconds(15))) {
      RCLCPP_WARN(this->get_logger(), "Waiting for /approach_shelf service...");
      return;
    }

    // Create request
    auto request = std::make_shared<my_components::srv::GoToLoading::Request>();
    request->attach_to_shelf = final_approach_;

    // Send async request
    auto future = approach_shelf_client_->async_send_request(request);

    // Store future for later
    // service_future_ = future.future.share();
    service_future_ = future;
    service_called_ = true;
    current_state_ = State::WAITING_FOR_SERVICE;

    RCLCPP_INFO(this->get_logger(),
                "Service request sent with attach_to_shelf = %s",
                final_approach_ ? "true" : "false");
  }
}

void AttachClient::handle_waiting_for_service() {

  // Check if service response is ready
  if (service_called_) {
    if (service_future_.wait_for(std::chrono::milliseconds(0)) ==
        std::future_status::ready) {
      auto response = service_future_.get();

      RCLCPP_INFO(this->get_logger(), "Service response received: complete=%s",
                  response->complete ? "true" : "false");

      current_state_ = State::FINISHED;
      return;
    }
  } else {
    // For first time iteration
    current_state_ = State::CALLING_SERVICE;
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
// bool AttachClient::cart_frame_available(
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

void AttachClient::handle_finished() {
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

}

} // namespace my_components

#include "rclcpp_components/register_node_macro.hpp"

RCLCPP_COMPONENTS_REGISTER_NODE(my_components::AttachClient)