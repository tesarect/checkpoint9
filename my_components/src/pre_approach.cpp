#include "my_components/pre_approach.hpp"

#include "geometry_msgs/msg/twist.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp/utilities.hpp"
#include <chrono>
#include <cstdio>
#include <nav_msgs/msg/odometry.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>

// using namespace std::chrono_literals;

using std::placeholders::_1;
using std::placeholders::_2;

namespace my_components {

PreApproach::PreApproach(const rclcpp::NodeOptions &options)
    : Node("pre_approach_node", options),
      current_state_(State::MOVING_FORWARD) {
  // Declare and get parameters
  this->declare_parameter("obstacle", 0.3);
  this->declare_parameter("degrees", -90);

  obstacle_distance_ = this->get_parameter("obstacle").as_double();
  degrees_to_rotate_ = this->get_parameter("degrees").as_int();

  // Initialize subscribers and publishers
  scan_subscription_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
      "/scan", 10, std::bind(&PreApproach::scan_callback, this, _1));

  odom_subscription_ = this->create_subscription<nav_msgs::msg::Odometry>(
      "/diffbot_base_controller/odom", 10,
      std::bind(&PreApproach::odom_callback, this, _1));

  cmd_vel_publisher_ = this->create_publisher<geometry_msgs::msg::Twist>(
      "/diffbot_base_controller/cmd_vel_unstamped", 10);

  // Initialize state machine
  // current_state_ = State::MOVING_FORWARD;
  front_distance_ = std::numeric_limits<double>::infinity();
  current_yaw_ = 0.0;
  target_yaw_ = 0.0;

  // Control loop timer - runs the state machine
  control_timer_ =
      this->create_wall_timer(std::chrono::milliseconds(100),
                              std::bind(&PreApproach::control_loop, this));

  RCLCPP_INFO(this->get_logger(),
              "Pre-approach started. CurState: %s Target: %.2f m, Rotation: "
              "%d degrees",
              state_to_string(current_state_).c_str(), obstacle_distance_,
              degrees_to_rotate_);
}

std::string PreApproach::state_to_string(State state) {
  switch (state) {
  case State::MOVING_FORWARD:
    return "MOVING_FORWARD";
  case State::STOPPING:
    return "STOPPING";
  case State::ROTATING:
    return "ROTATING";
  case State::WAITING_FOR_SERVICE:
    return "WAITING_FOR_SERVICE";
  case State::FINISHED:
    return "FINISHED";
  default:
    return "UNKNOWN";
  }
}

void PreApproach::scan_callback(
    const sensor_msgs::msg::LaserScan::SharedPtr msg) {
  // Get front laser reading
  int front_index = msg->ranges.size() / 2;
  front_distance_ = msg->ranges[front_index];
}

void PreApproach::odom_callback(const nav_msgs::msg::Odometry::SharedPtr msg) {
  // Convert quaternion to yaw angle
  tf2::Quaternion q(msg->pose.pose.orientation.x, msg->pose.pose.orientation.y,
                    msg->pose.pose.orientation.z, msg->pose.pose.orientation.w);

  tf2::Matrix3x3 m(q);
  double roll, pitch;
  m.getRPY(roll, pitch, current_yaw_);
}

void PreApproach::control_loop() {
  auto twist_msg = geometry_msgs::msg::Twist();

  // Just printing status once in a while - need to remove later
//   static int loop_count = 0;
//   if (loop_count++ % 10 == 0) {
//     RCLCPP_INFO(this->get_logger(), "State: %s, Front distance: %.2f m",
//                 state_to_string(current_state_).c_str(), front_distance_);
//   }

  switch (current_state_) {
  case State::MOVING_FORWARD:
    handle_moving_forward(twist_msg);
    break;

  case State::STOPPING:
    handle_stopping(twist_msg);
    break;

  case State::ROTATING:
    handle_rotating(twist_msg);
    break;

  case State::WAITING_FOR_SERVICE:
    handle_waiting_for_service(twist_msg);
    break;

  case State::FINISHED:
    handle_finished(twist_msg);
    break;
  }

  cmd_vel_publisher_->publish(twist_msg);
}

void PreApproach::handle_moving_forward(geometry_msgs::msg::Twist &twist_msg) {
  double braking_distance = 0.30;
  double effective_stop_distance = obstacle_distance_ + braking_distance;

  if (front_distance_ <= obstacle_distance_) {
    // Obstacle detected - stop
    twist_msg.linear.x = 0.0;
    twist_msg.angular.z = 0.0;

    current_state_ = State::STOPPING;

    RCLCPP_INFO(this->get_logger(), "Obstacle detected at %.2f m. Stopping...",
                front_distance_);
  } else if (front_distance_ >= effective_stop_distance) {
    // Keep moving forward at higher speed
    twist_msg.linear.x = 0.6;
    twist_msg.angular.z = 0.0;
  } else {
    // Keep moving forward at lower speed
    twist_msg.linear.x = 0.1;
    twist_msg.angular.z = 0.0;
    // RCLCPP_INFO(this->get_logger(), "Slowing down . . .");
  }
}

void PreApproach::handle_stopping(geometry_msgs::msg::Twist &twist_msg) {
  // Stop for a brief moment before rotating
  twist_msg.linear.x = 0.0;
  twist_msg.angular.z = 0.0;

  current_state_ = State::ROTATING;

  // Set target yaw ( current position + desired rotation )
  double target_rotation_rad =
      degrees_to_rotate_ * M_PI / 180.0; // Convert to radians
  target_yaw_ = current_yaw_ + target_rotation_rad;

  // Normalize angle to +/- PI (Handle angle wrap-around or shortest path)
  while (target_yaw_ > M_PI)
    target_yaw_ -= 2.0 * M_PI;
  while (target_yaw_ < -M_PI)
    target_yaw_ += 2.0 * M_PI;

  RCLCPP_INFO(this->get_logger(),
              "Starting rotation from %.2f to %.2f rad (%.1f to %.1f deg)",
              current_yaw_, target_yaw_, current_yaw_ * 180.0 / M_PI,
              target_yaw_ * 180.0 / M_PI);
}

void PreApproach::handle_rotating(geometry_msgs::msg::Twist &twist_msg) {
  // Calculate angle difference
  double angle_diff = target_yaw_ - current_yaw_;

  // Normalize angle to +/- PI (Handle angle wrap-around or shortest path)
  while (angle_diff > M_PI)
    angle_diff -= 2.0 * M_PI;
  while (angle_diff < -M_PI)
    angle_diff += 2.0 * M_PI;

  // Check for target (tolerance of 1 degrees)
  if (std::abs(angle_diff) < 0.017) // 1 degrees in radians
  {
    // Rotation complete
    twist_msg.linear.x = 0.0;
    twist_msg.angular.z = 0.0;

    current_state_ = State::WAITING_FOR_SERVICE;
    RCLCPP_INFO(this->get_logger(),
                "Rotation completed. Final yaw: %.2f rad (%.1f deg)",
                current_yaw_, current_yaw_ * 180.0 / M_PI);
  } else {
    // Rotating
    twist_msg.linear.x = 0.0;
    if (std::abs(angle_diff) <= 0.2) {
      // Slower angular velocity
      twist_msg.angular.z = (angle_diff > 0) ? 0.20 : -0.20; // ~11 deg/s
    } else {
      // Faster angular velocity
      twist_msg.angular.z = (angle_diff > 0) ? 0.52 : -0.52; // ~30 deg/s
    }
  }
}

bool PreApproach::service_exists(rclcpp::Node::SharedPtr node,
                                 const std::string &service_name) {
  auto service_map = node->get_service_names_and_types();
  return service_map.find(service_name) != service_map.end();
}

void PreApproach::handle_waiting_for_service(
    geometry_msgs::msg::Twist &twist_msg) {
  twist_msg.linear.x = 0.0;
  twist_msg.angular.z = 0.0;

  if (!service_exists(this->shared_from_this(), "/approach_shelf")) {
    RCLCPP_INFO(
        this->get_logger(),
        "Service `/approach_shelf` not running. Preparing for shutdown");
    current_state_ = State::FINISHED;
  } else {
    // RCLCPP_INFO(
    //     this->get_logger(),
    //     "Service `/approach_shelf` found. Waiting for client to call it...");
    // static int wait_count = 0;
    // // if (++wait_count > 200) {
    // if (++wait_count > 20000000) {
    //   // state change after 20 seconds (100ms * 200)
    //   RCLCPP_INFO(this->get_logger(),
    //               "Waited sufficient time for service completion");
    //   current_state_ = State::FINISHED;
    // }
  }
}

void PreApproach::handle_finished(geometry_msgs::msg::Twist &twist_msg) {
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

    // Complete shutdown -seems container will manage lifecycle. need to test
    // rclcpp::shutdown();
  }
}

} // namespace my_components

#include "rclcpp_components/register_node_macro.hpp"

RCLCPP_COMPONENTS_REGISTER_NODE(my_components::PreApproach)