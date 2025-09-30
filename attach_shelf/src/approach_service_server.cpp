#include "attach_shelf/srv/go_to_loading.hpp"
#include "geometry_msgs/msg/point_stamped.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "memory"
#include "nav_msgs/msg/odometry.hpp"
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
#include <tf2_ros/static_transform_broadcaster.h>
#include <type_traits>
#include <vector>

using std::placeholders::_1;
using std::placeholders::_2;

using namespace std::chrono_literals;

class ApproachServiceServer : public rclcpp::Node {
public:
  ApproachServiceServer() : Node("approach_service_server") {

    approach_shelf_service_ =
        this->create_service<attach_shelf::srv::GoToLoading>(
            "/approach_shelf",
            std::bind(&ApproachServiceServer::handle_approach_shelf, this, _1,
                      _2));

    laser_sub_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
        "/scan", 10,
        std::bind(&ApproachServiceServer::laser_callback, this, _1));

    odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
        "/diffbot_base_controller/odom", 10,
        std::bind(&ApproachServiceServer::odom_callback, this,
                  std::placeholders::_1));

    cmd_vel_publisher_ = this->create_publisher<geometry_msgs::msg::Twist>(
        "/diffbot_base_controller/cmd_vel_unstamped", 10);

    // TF broadcaster
    cart_static_tf_broadcaster_ =
        std::make_shared<tf2_ros::StaticTransformBroadcaster>(this);
    tf_buffer_ = std::make_shared<tf2_ros::Buffer>(this->get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

    cartframe_broadcasted_ = false;
    current_yaw_ = 0.0;
    front_distance_ = std::numeric_limits<double>::infinity();

    // // TODO : Do i need to create wall timer. i mean do i need control loop
    // here timer_ = this->create_wall_timer(
    //     100ms, std::bind(&ApproachServiceServer::control_loop, this));

    RCLCPP_INFO(this->get_logger(),
                "Approach Shelf service Started @ `/approach_shelf`");
  }

private:
  // Ros2 Objs
  rclcpp::Service<attach_shelf::srv::GoToLoading>::SharedPtr
      approach_shelf_service_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr laser_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_publisher_;
  std::shared_ptr<tf2_ros::StaticTransformBroadcaster>
      cart_static_tf_broadcaster_;
  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

  // rclcpp::Subscription<geometry_msgs::msg::PointStamped>::SharedPtr
  // goal_sub_;  xxxxxxxxxxxxxxxxxx
  // rclcpp::TimerBase::SharedPtr timer_;   xxxxxxxxxxxxxxxxxxxxxxx

  // Parameters
  const float intensities_threshold_ = 7000.0f;
  bool cartframe_broadcasted_;
  double current_yaw_;
  double front_distance_;
  sensor_msgs::msg::LaserScan::SharedPtr latest_scan_;
  //   bool carts_tf_initiated = false;

  void laser_callback(const sensor_msgs::msg::LaserScan::SharedPtr msg) {
    // Store latest scan
    latest_scan_ = msg;

    // if (!intensity_data.empty() && !carts_tf_initiated) {
    //   // intesity not empty AND legs not found AND static tf not initated
    //   const std::vector<float> &intensity_data = msg->intensities;
    //   get_midpoint_btw_carts_legs(&intensity_data);
    // }            xxxxxxxxxxxxxxxxxxxx

    // Update front distance
    int front_index = msg->ranges.size() / 2;
    front_distance_ = msg->ranges[front_index];
  }

  void odom_callback(const nav_msgs::msg::Odometry::SharedPtr msg) {
    // Convert quaternion to yaw angle
    tf2::Quaternion q(
        msg->pose.pose.orientation.x, msg->pose.pose.orientation.y,
        msg->pose.pose.orientation.z, msg->pose.pose.orientation.w);

    tf2::Matrix3x3 m(q);
    double roll, pitch;
    m.getRPY(roll, pitch, current_yaw_);
  }

  void handle_approach_shelf(
      const std::shared_ptr<attach_shelf::srv::GoToLoading::Request> request,
      std::shared_ptr<attach_shelf::srv::GoToLoading::Response> response) {

    RCLCPP_INFO(this->get_logger(),
                "Approach shelf service called. attach_to_shelf: %s",
                request->attach_to_shelf ? "true" : "false");

    // Check if we have laser scan data
    if (!latest_scan_) {
      RCLCPP_WARN(this->get_logger(), "No laser scan data available yet");
      response->complete = false;
      return;
    }

    // Static TF broadcast of cart_frame
    if (!cartframe_broadcasted_) {
      bool legs_found = detect_and_broadcast_cart_frame();

      if (!legs_found) {
        RCLCPP_WARN(this->get_logger(), "Could not detect 2 shelf legs");
        response->complete = false;
        return;
      }

      cartframe_broadcasted_ = true;
      RCLCPP_INFO(this->get_logger(), "Cart frame successfully broadcasted");
    }

    // If attach_to_shelf is true, perform final approach
    if (request->attach_to_shelf) {
      bool success = perform_final_approach();
      response->complete = success;
    } else {
      // Just detection and TF broadcast, no movement
      response->complete = true;
    }
  }

  bool detect_and_broadcast_cart_frame() {
    const std::vector<float> &intensity_data = latest_scan_->intensities;
    const std::vector<float> &ranges = latest_scan_->ranges;

    if (intensity_data.empty()) {
      RCLCPP_WARN(this->get_logger(), "No intensity data available");
      return false;
    }

    // Find shelf legs using intensities
    struct ShelfLeg {
      size_t start;
      size_t end;
    };

    std::vector<ShelfLeg> shelf_legs;
    auto iter = intensity_data.begin();

    // Find up to 2 shelf legs
    while (iter != intensity_data.end() && shelf_legs.size() < 2) {
      // Find start of a leg (high intensity)
      iter = std::find_if(iter, intensity_data.end(), [this](float val) {
        return val >= intensities_threshold_;
      });

      if (iter == intensity_data.end())
        break;

      size_t start = std::distance(intensity_data.begin(), iter);

      // Find end of the same leg (intensity drops)
      iter = std::find_if(iter, intensity_data.end(), [this](float val) {
        return val < intensities_threshold_;
      });

      size_t end = (iter == intensity_data.end())
                       ? intensity_data.size() - 1
                       : std::distance(intensity_data.begin(), iter) - 1;

      shelf_legs.push_back({start, end});

      RCLCPP_INFO(this->get_logger(), "Detected leg %zu: indices [%zu, %zu]",
                  shelf_legs.size(), start, end);
    }

    // Check if we found exactly 2 legs
    if (shelf_legs.size() != 2) {
      RCLCPP_WARN(this->get_logger(), "Found %zu shelf legs, need exactly 2",
                  shelf_legs.size());
      return false;
    }

    // Calculate midpoint between the two legs
    const ShelfLeg &left_leg = shelf_legs[0];
    const ShelfLeg &right_leg = shelf_legs[1];

    // Use the inner edges of the legs (left leg's end, right leg's start)
    size_t left_index = left_leg.end;
    size_t right_index = right_leg.start;

    if (left_index >= ranges.size() || right_index >= ranges.size()) {
      RCLCPP_WARN(this->get_logger(), "Index out of range");
      return false;
    }

    float range_left = ranges[left_index];
    float range_right = ranges[right_index];

    if (!std::isfinite(range_left) || !std::isfinite(range_right)) {
      RCLCPP_WARN(this->get_logger(), "Invalid range at leg edges");
      return false;
    }

    // Convert polar to cartesian coordinates
    float angle_left =
        latest_scan_->angle_min + left_index * latest_scan_->angle_increment;
    float angle_right =
        latest_scan_->angle_min + right_index * latest_scan_->angle_increment;

    float x1 = range_left * std::cos(angle_left);
    float y1 = range_left * std::sin(angle_left);

    float x2 = range_right * std::cos(angle_right);
    float y2 = range_right * std::sin(angle_right);

    float mid_x = (x1 + x2) / 2.0f;
    float mid_y = (y1 + y2) / 2.0f;

    // // Broadcast static TF at midpoint
    // geometry_msgs::msg::TransformStamped tf_msg;
    // tf_msg.header.stamp = this->get_clock()->now();
    // // tf_msg.header.frame_id = latest_scan_->header.frame_id;
    // tf_msg.header.frame_id = "odom";
    // tf_msg.child_frame_id = "cart_frame";

    // tf_msg.transform.translation.x = mid_x;
    // tf_msg.transform.translation.y = mid_y;
    // tf_msg.transform.translation.z = 0.0;

    // // No rotation - identity quaternion
    // tf_msg.transform.rotation.w = 1.0;
    // tf_msg.transform.rotation.x = 0.0;
    // tf_msg.transform.rotation.y = 0.0;
    // tf_msg.transform.rotation.z = 0.0;

    // After calculating mid_x and mid_y in laser frame:

    // First, get transform from odom to laser frame
    geometry_msgs::msg::TransformStamped laser_to_odom;
    try {
      laser_to_odom = tf_buffer_->lookupTransform(
          "odom", latest_scan_->header.frame_id, tf2::TimePointZero);
    } catch (tf2::TransformException &ex) {
      RCLCPP_ERROR(this->get_logger(), "Could not get transform: %s",
                   ex.what());
      return false;
    }

    // Transform the midpoint from laser frame to odom frame
    geometry_msgs::msg::PointStamped point_in_laser;
    point_in_laser.header.frame_id = latest_scan_->header.frame_id;
    point_in_laser.point.x = mid_x;
    point_in_laser.point.y = mid_y;
    point_in_laser.point.z = 0.0;

    geometry_msgs::msg::PointStamped point_in_odom;
    tf2::doTransform(point_in_laser, point_in_odom, laser_to_odom);

    // Now broadcast in odom frame
    geometry_msgs::msg::TransformStamped tf_msg;
    tf_msg.header.stamp = this->get_clock()->now();
    tf_msg.header.frame_id = "odom";
    tf_msg.child_frame_id = "cart_frame";
    tf_msg.transform.translation.x = point_in_odom.point.x;
    tf_msg.transform.translation.y = point_in_odom.point.y;
    tf_msg.transform.translation.z = 0.0;

    cart_static_tf_broadcaster_->sendTransform(tf_msg);

    RCLCPP_INFO(this->get_logger(),
                "Broadcasted cart_frame at (%.2f, %.2f) in frame '%s'", mid_x,
                mid_y, latest_scan_->header.frame_id.c_str());

    return true;
  }

  bool perform_final_approach() {
    RCLCPP_INFO(this->get_logger(), "Starting final approach to shelf");

    // Step 1: Wait for cart_frame transform to be available
    // std::string robot_frame = "robot_front_laser_base_link"; // The laser
    // frame
    std::string robot_frame = "robot_base_link"; // The laser frame
    std::string target_frame = "cart_frame";

    geometry_msgs::msg::TransformStamped transform_stamped;

    try {
      // Wait up to 3 seconds for the transform
      if (!tf_buffer_->canTransform(robot_frame, target_frame,
                                    tf2::TimePointZero,
                                    std::chrono::seconds(3))) {
        RCLCPP_ERROR(this->get_logger(),
                     "Transform from %s to %s not available",
                     robot_frame.c_str(), target_frame.c_str());
        return false;
      }

      // Get the transform
      transform_stamped = tf_buffer_->lookupTransform(robot_frame, target_frame,
                                                      tf2::TimePointZero);

      RCLCPP_INFO(this->get_logger(), "`cart_frame` TF found: x=%.2f, y=%.2f",
                  transform_stamped.transform.translation.x,
                  transform_stamped.transform.translation.y);

    } catch (tf2::TransformException &ex) {
      RCLCPP_ERROR(this->get_logger(), "TF2 exception: %s", ex.what());
      return false;
    }

    // Step 2: Navigate to cart_frame using the transform
    double target_x = transform_stamped.transform.translation.x;
    double target_y = transform_stamped.transform.translation.y;

    // Calculate distance and angle to target
    double distance_to_target =
        std::sqrt(target_x * target_x + target_y * target_y);
    double angle_to_target = std::atan2(target_y, target_x);

    RCLCPP_INFO(this->get_logger(),
                "Distance to cart_frame: %.2f m, Angle: %.2f rad (%.1f deg)",
                distance_to_target, angle_to_target,
                angle_to_target * 180.0 / M_PI);

    // First, rotate to face the target (if needed)
    if (std::abs(angle_to_target) > 0.05) { // More than ~3 degrees
      RCLCPP_INFO(this->get_logger(), "Rotating to face cart_frame...");

      auto twist_msg = geometry_msgs::msg::Twist();
      twist_msg.linear.x = 0.0;
      twist_msg.angular.z = (angle_to_target > 0) ? 0.3 : -0.3;

      // Rotate for calculated time
      double rotation_time = std::abs(angle_to_target) / 0.3;
      auto start_time = this->now();

      while ((this->now() - start_time).seconds() < rotation_time) {
        cmd_vel_publisher_->publish(twist_msg);
        rclcpp::sleep_for(std::chrono::milliseconds(50));
      }

      // Stop rotation
      twist_msg.angular.z = 0.0;
      cmd_vel_publisher_->publish(twist_msg);
      rclcpp::sleep_for(std::chrono::milliseconds(200));
    }

    // Step 3: Move forward to cart_frame position
    RCLCPP_INFO(this->get_logger(), "Moving forward to cart_frame (%.2f m)...",
                distance_to_target);

    auto twist_msg = geometry_msgs::msg::Twist();
    twist_msg.linear.x = 0.2; // 0.2 m/s
    twist_msg.angular.z = 0.0;

    // Move for calculated time to reach cart_frame
    double move_time = distance_to_target / 0.2;
    auto start_time = this->now();

    while ((this->now() - start_time).seconds() < move_time) {
      cmd_vel_publisher_->publish(twist_msg);
      rclcpp::sleep_for(std::chrono::milliseconds(50));
    }

    // Stop
    twist_msg.linear.x = 0.0;
    cmd_vel_publisher_->publish(twist_msg);
    rclcpp::sleep_for(std::chrono::milliseconds(500));

    RCLCPP_INFO(this->get_logger(), "Reached cart_frame position");

    // Step 4: Move forward additional 30cm to go under shelf
    RCLCPP_INFO(this->get_logger(), "Moving 30cm forward to go under shelf...");

    twist_msg.linear.x = 0.2;
    start_time = this->now();

    while ((this->now() - start_time).seconds() <
           1.5) { // 0.2 m/s * 1.5s = 0.3m
      cmd_vel_publisher_->publish(twist_msg);
      rclcpp::sleep_for(std::chrono::milliseconds(50));
    }

    // Final stop
    twist_msg.linear.x = 0.0;
    cmd_vel_publisher_->publish(twist_msg);

    RCLCPP_INFO(this->get_logger(), "Robot positioned under shelf");

    // Step 5: Lift the shelf
    rclcpp::sleep_for(std::chrono::milliseconds(500));

    auto elevator_publisher =
        this->create_publisher<std_msgs::msg::String>("/elevator_up", 10);
    rclcpp::sleep_for(
        std::chrono::milliseconds(200)); // Let publisher initialize

    auto elevator_msg = std_msgs::msg::String();
    elevator_msg.data = "";
    elevator_publisher->publish(elevator_msg);

    RCLCPP_INFO(this->get_logger(), "Shelf lifted successfully");

    return true;
  }

  //   void control_loop() {}

  //   // TODO : need to correct the way parameter passing is being handled
  //   void get_midpoint_btw_carts_legs(*intensity_data) {
  //     // Skip if no intensity data found
  //     if (intensity_data.empty()) {
  //       return;
  //     }

  //     struct ShelfLeg {
  //       size_t start;
  //       size_t end;
  //     };

  //     std::vector<ShelfLeg> shelf_legs;
  //     auto iter = intensity_data.begin();

  //     // Find the shelf legs start and end index
  //     while (iter != intensity_data.end() && shelf_legs.size < 2) {
  //       // Start of a leg
  //       iter = std::find_if(iter, intensity_data.end(), [this](float val) {
  //         return val >= intensities_threshold_;
  //       });

  //       if (iter == intensity_data.end())
  //         break;

  //       // convert iterator to index
  //       size_t start = std::distance(intensity_data.begin(), iter);

  //       // End of the same leg
  //       iter = std::find_if(iter, intensity_data.end(), [this](float val) {
  //         return val < intensities_threshold_;
  //       });

  //       size_t end = (iter == intensity_data.end())
  //                        ? intensity_data.size() - 1
  //                        : std::distance(intensity_data.begin(), iter) - 1;

  //       shelf_legs.push_back({start, end});
  //     }

  //     if (shelf_legs.size() == 2) {

  //       // TODO: call the function to update_response(true)

  //       const ShelfLeg &first = shelf_legs[0];  // Left leg
  //       const ShelfLeg &second = shelf_legs[1]; // Right leg

  //       size_t left_index = first.end;
  //       size_t right_index = second.start;

  //       //   if (left_index >= ranges.size() || right_index >= ranges.size())
  //       {
  //       //     RCLCPP_WARN(this->get_logger(), "Index out of range.");
  //       //     return;
  //       //   }

  //       // TODO : need to correct the way parmeters are passed into
  //       broadcast_cart_frames_static_transform(&left_index, &right_index);

  //     } else {
  //       // TODO : make sure update_response is false
  //     }
  //   }

  //   // TODO : same, need to correct the way parameter is being passed into
  //   void broadcast_cart_frames_static_transform(*left_index, *right_index) {

  //     //   TODO : need to figure out how to handle `msg` as the function have
  //     been
  //     //   splited based on functionality
  //     float range_left = ranges[left_index];
  //     float range_right = ranges[right_index];

  //     // if (!std::isfinite(range_left) || !std::isfinite(range_right)) {
  //     //   RCLCPP_WARN(this->get_logger(), "Invalid range at island edges.");
  //     //   return;
  //     // }

  //     float angle_left = msg->angle_min + left_index * msg->angle_increment;
  //     float angle_right = msg->angle_min + right_index *
  //     msg->angle_increment;

  //     float x1 = range_left * std::cos(angle_left);
  //     float y1 = range_left * std::sin(angle_left);

  //     float x2 = range_right * std::cos(angle_right);
  //     float y2 = range_right * std::sin(angle_right);

  //     float mid_x = (x1 + x2) / 2.0f;
  //     float mid_y = (y1 + y2) / 2.0f;

  //     // Broadcast TF frame at midpoint
  //     geometry_msgs::msg::TransformStamped tf_msg;
  //     tf_msg.header.stamp = this->get_clock()->now();
  //     // TODO: need to Check this header.frame_id
  //     tf_msg.header.frame_id = msg->header.frame_id;
  //     tf_msg.child_frame_id = "cart_frame";

  //     tf_msg.transform.translation.x = mid_x;
  //     tf_msg.transform.translation.y = mid_y;
  //     tf_msg.transform.translation.z = 0.0;

  //     tf_msg.transform.rotation.w = 1.0;
  //     tf_msg.transform.rotation.x = 0.0;
  //     tf_msg.transform.rotation.y = 0.0;
  //     tf_msg.transform.rotation.z = 0.0;

  //     cart_static_tf_broadcaster_->sendTransform(tf_msg);

  //     RCLCPP_INFO(this->get_logger(), "Published cart_frame at (%.2f, %.2f)",
  //                 mid_x, mid_y);

  //     carts_tf_initiated = true;
  //   }

  //   void update_responce(flag) {
  //     // TODO : need hlp in handling the update response as a separate
  //     function so
  //     // that i can just pass in
  //     // std::shared_ptr<attach_shelf::srv::GoToLocation::Response> response
  //     // need pass in the bool and update that
  //     if (flag)
  //       response->complete = std::boolalpha(flag);
  //   }

  //   // TODO : how to start this function when we receive the request ?
  //   void handle_final_approach() {
  //     //   TODO'S :
  //     // 1. Need to move the bot to static tf(cart_frame) first
  //     // 2. And then need to move 30cm ahead so that botis placed beneath the
  //     //    shelfs center and stop the bot.
  //     // 3. now lift the shelf as mentioned
  //     // 4. change the response `complete` to true
  //   }
  // }
};

int main(int argc, char *argv[]) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ApproachServiceServer>());
  rclcpp::shutdown();
  return 0;
}