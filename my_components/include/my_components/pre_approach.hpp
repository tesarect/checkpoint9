#ifndef COMPOSITION__PRE_APPROACH_HPP_
#define COMPOSITION__PRE_APPROACH_HPP_

#include "geometry_msgs/msg/twist.hpp"
#include "my_components/visibility_control.h"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp/utilities.hpp"
#include <chrono>
#include <cstdio>
#include <nav_msgs/msg/odometry.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>

// using namespace std::chrono_literals;

namespace my_components {

class PreApproach : public rclcpp::Node {
public:
  COMPOSITION_PUBLIC
  explicit PreApproach(const rclcpp::NodeOptions &options);

protected:
  void control_loop();

private:
  double obstacle_distance_;
  int degrees_to_rotate_;

  // State machine
  enum class State {
    MOVING_FORWARD,
    STOPPING,
    ROTATING,
    WAITING_FOR_SERVICE,
    FINISHED
  };
  std::string state_to_string(State state);
  State current_state_;
  double front_distance_;
  double current_yaw_;
  double target_yaw_;

  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr
      scan_subscription_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_subscription_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_publisher_;
  rclcpp::TimerBase::SharedPtr control_timer_;

  void scan_callback(const sensor_msgs::msg::LaserScan::SharedPtr msg);
  void odom_callback(const nav_msgs::msg::Odometry::SharedPtr msg);
  void handle_moving_forward(geometry_msgs::msg::Twist &twist_msg);
  void handle_stopping(geometry_msgs::msg::Twist &twist_msg);
  void handle_rotating(geometry_msgs::msg::Twist &twist_msg);
  void handle_waiting_for_service(geometry_msgs::msg::Twist &twist_msg);
  void handle_finished(geometry_msgs::msg::Twist &twist_msg);
  bool service_exists(rclcpp::Node::SharedPtr node,
                      const std::string &service_name);
};

} // namespace my_components

#endif // COMPOSITION__PRE_APPROACH_HPP_