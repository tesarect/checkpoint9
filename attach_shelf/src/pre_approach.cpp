#include <geometry_msgs/msg/twist.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>

class PreApproach : public rclcpp::Node {
public:
  PreApproach() : Node("pre_approach_node") {
    // Declare and get parameters
    this->declare_parameter("obstacle", 0.3);
    this->declare_parameter("degrees", -90);

    obstacle_distance_ = this->get_parameter("obstacle").as_double();
    degrees_to_rotate_ = this->get_parameter("degrees").as_int();

    // Initialize subscribers and publishers
    scan_subscription_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
        "/scan", 10,
        std::bind(&PreApproach::scan_callback, this, std::placeholders::_1));

    cmd_vel_publisher_ = this->create_publisher<geometry_msgs::msg::Twist>(
        "/diffbot_base_controller/cmd_vel_unstamped", 10);

    // Initialize state
    obstacle_detected_ = false;
    rotation_completed_ = false;

    // Send forward commands until obstacle detected
    move_timer_ =
        this->create_wall_timer(std::chrono::milliseconds(100),
                                std::bind(&PreApproach::move_forward, this));

    RCLCPP_INFO(this->get_logger(),
                "Pre-approach node started. Target distance: %.2f m, Rotation: "
                "%d degrees",
                obstacle_distance_, degrees_to_rotate_);
  }

private:
  void scan_callback(const sensor_msgs::msg::LaserScan::SharedPtr msg) {
    // Get front laser reading
    int front_index = msg->ranges.size() / 2;
    double front_distance = msg->ranges[front_index];

    RCLCPP_INFO(this->get_logger(), "Front distance: %.2f m", front_distance);

    // Check if we hit the obstacle and haven't started rotation yet
    if (front_distance <= obstacle_distance_ && !obstacle_detected_) {
      obstacle_detected_ = true;
      RCLCPP_INFO(this->get_logger(),
                  "Obstacle detected at %.2f m. Stopping and rotating.",
                  front_distance);

      // Stop the robot first
      stop_robot();

      // Start rotation immediately
      start_rotation();
    }
  }

  void move_forward() {
    // Only move if no obstacle detected and not finished
    if (!obstacle_detected_ && !rotation_completed_) {
      auto twist_msg = geometry_msgs::msg::Twist();
      twist_msg.linear.x = 0.5; // Move forward at 0.1 m/s
      twist_msg.angular.z = 0.0;
      cmd_vel_publisher_->publish(twist_msg);
    }
  }

  void stop_robot() {
    auto twist_msg = geometry_msgs::msg::Twist();
    twist_msg.linear.x = 0.0;
    twist_msg.angular.z = 0.0;
    cmd_vel_publisher_->publish(twist_msg);

    RCLCPP_INFO(this->get_logger(), "Robot stopped.");
  }

  void start_rotation() {
    // Calculate rotation duration (assuming 30 deg/s)
    double rotation_duration = std::abs(degrees_to_rotate_) / 30.0;

    // Start rotating
    auto twist_msg = geometry_msgs::msg::Twist();
    twist_msg.linear.x = 0.0;
    twist_msg.angular.z = (degrees_to_rotate_ > 0) ? 0.5 : -0.5; // 30 deg/s
    cmd_vel_publisher_->publish(twist_msg);

    RCLCPP_INFO(this->get_logger(), "Starting rotation for %.1f seconds...",
                rotation_duration);

    // Set timer to stop rotation
    stop_rotation_timer_ = this->create_wall_timer(
        std::chrono::milliseconds(static_cast<int>(rotation_duration * 1000)),
        std::bind(&PreApproach::stop_rotation, this));
  }

  void stop_rotation() {
    stop_robot();
    rotation_completed_ = true;

    RCLCPP_INFO(this->get_logger(),
                "Rotation completed. Robot positioned facing the shelf.");
    RCLCPP_INFO(this->get_logger(), "Pre-approach sequence finished.");
  }

  // Parameters
  double obstacle_distance_;
  int degrees_to_rotate_;

  // State flags
  bool obstacle_detected_;
  bool rotation_completed_;

  // ROS2 objects
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr
      scan_subscription_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_publisher_;
  rclcpp::TimerBase::SharedPtr move_timer_;
  rclcpp::TimerBase::SharedPtr stop_rotation_timer_;
};

int main(int argc, char *argv[]) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<PreApproach>());
  rclcpp::shutdown();
  return 0;
}