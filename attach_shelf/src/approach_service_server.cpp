#include "attach_shelf/srv/go_to_location.hpp"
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
#include <iterator>
#include <memory>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <sstream>
#include <tf2_ros/static_transform_broadcaster.h>
#include <type_traits>
#include <vector>

using std::placeholders::_1;
using std::placeholders::_2;

using namespace std::chrono_literals;

class ApproachServiceServer : public rclcpp::Node {
public:
  ApproachServiceServer() : Node("approach_service_node") {
    approach_shelf_service_ =
        this->create_service<attach_shelf::srv::GoToLocation>(
            "approach_shelf",
            std::bind(&ApproachServiceServer::handle_approach_shelf, this, _1,
                      _2));

    laser_sub_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
        "/scan", 10, std::bind(&LaserProcessorNode::laser_callback, this, _1));

    cart_static_tf_broadcaster_ =
        std::make_shared<tf2_ros::StaticTransformBroadcaster>(this);

    odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
        "/diffbot_base_controller/odom", 10,
        std::bind(&ApproachServiceServer::odom_callback, this,
                  std::placeholders::_1));

    cmd_vel_publisher_ = this->create_publisher<geometry_msgs::msg::Twist>(
        "/diffbot_base_controller/cmd_vel_unstamped", 10);

    // TODO : Do i need to create wall timer
    timer_ =
        this->create_wall_timer(std::chrono::milliseconds(100),
                                std::bind(&SimpleGoToGoal::control_loop, this));

    RCLCPP_INFO(this->get_logger(),
                "Approach Shelf service Started @ `/approach_shelf`");
  }

private:
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_publisher_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PointStamped>::SharedPtr goal_sub_;
  rclcpp::Service<attach_shelf::srv::GoToLocation>::SharedPtr
      approach_shelf_service_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr laser_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
  std::make_shared<tf2_ros::TransformBroadcaster> cart_static_tf_broadcaster_;
  const float intensities_threshold = 7000.0f;
  bool carts_tf_initiated = false;
  double front_distance_;

  void laser_callback(const sensor_msgs::msg::LaserScan::SharedPtr msg) {

    if (!intensity_data.empty() && !carts_tf_initiated) {
      // intesity not empty AND legs not found AND static tf not initated
      const std::vector<float> &intensity_data = msg->intensities;
      get_midpoint_btw_carts_legs(&intensity_data);
    }

    int front_index = msg->ranges.size() / 2;
    front_distance_ = msg->ranges[front_index];
  }

  // TODO : Do we need odom for our approach behaviour ?
  void odom_callback(const nav_msgs::msg::Odometry::SharedPtr msg) {
    // Convert quaternion to yaw angle
    tf2::Quaternion q(
        msg->pose.pose.orientation.x, msg->pose.pose.orientation.y,
        msg->pose.pose.orientation.z, msg->pose.pose.orientation.w);

    // TODO : need to handle this
    tf2::Matrix3x3 m(q);
    double roll, pitch;
    m.getRPY(roll, pitch, current_yaw_);
  }

  void get_midpoint_btw_carts_legs(*intensity_data) {
    // Skip if no intensity data found
    if (intensity_data.empty()) {
      return;
    }

    struct ShelfLeg {
      size_t start;
      size_t end;
    };

    std::vector<ShelfLeg> shelf_legs;
    auto iter = intensity_data.begin();

    // Find the shelf legs start and end index
    while (iter != intensity_data.end() && shelf_legs.size < 2) {
      // Start of a leg
      iter = std::find_if(iter, intensity_data.end(), [this](float val) {
        return val >= intensities_threshold;
      });

      if (iter == intensity_data.end())
        break;

      // convert iterator to index
      size_t start = std::distance(intensity_data.begin(), iter);

      // End of the same leg
      iter = std::find_if(iter, intensity_data.end(), [this](float val) {
        return val < intensities_threshold;
      });

      size_t end = (iter == intensity_data.end())
                       ? intensity_data.size() - 1
                       : std::distance(intensity_data.begin(), iter) - 1;

      shelf_legs.push_back({start, end});
    }

    if (shelf_legs.size() == 2) {

      // TODO: call the function to update_response(true)

      const ShelfLeg &first = shelf_legs[0];  // Left leg
      const ShelfLeg &second = shelf_legs[1]; // Right leg

      size_t left_index = first.end;
      size_t right_index = second.start;

      //   if (left_index >= ranges.size() || right_index >= ranges.size()) {
      //     RCLCPP_WARN(this->get_logger(), "Index out of range.");
      //     return;
      //   }

      broadcast_cart_frames_static_transform(&left_index, &right_index);

    } else {
      // TODO : make sure update_response is false
    }
  }

  void broadcast_cart_frames_static_transform(*left_index, *right_index) {

    //   TODO : need to figure out how to handle `msg` as the function have been
    //   splited based on functionality
    float range_left = ranges[left_index];
    float range_right = ranges[right_index];

    // if (!std::isfinite(range_left) || !std::isfinite(range_right)) {
    //   RCLCPP_WARN(this->get_logger(), "Invalid range at island edges.");
    //   return;
    // }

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
    // TODO: need to Check this header.frame_id
    tf_msg.header.frame_id = msg->header.frame_id;
    tf_msg.child_frame_id = "cart_frame";

    tf_msg.transform.translation.x = mid_x;
    tf_msg.transform.translation.y = mid_y;
    tf_msg.transform.translation.z = 0.0;

    tf_msg.transform.rotation.w = 1.0;
    tf_msg.transform.rotation.x = 0.0;
    tf_msg.transform.rotation.y = 0.0;
    tf_msg.transform.rotation.z = 0.0;

    cart_static_tf_broadcaster_->sendTransform(tf_msg);

    RCLCPP_INFO(this->get_logger(), "Published cart_frame at (%.2f, %.2f)",
                mid_x, mid_y);

    carts_tf_initiated = true;
  }

  void update_responce(flag) {
    // TODO : need hlp in handling this.update the
    // std::shared_ptr<attach_shelf::srv::GoToLocation::Response> response
    // need pass in the bool and update that
    if (flag)
      response->complete = true;
  }

  void handle_final_approach() {
    //   TODO'S :
    // 1. if `attach_frame` parameter true, Need to move the bot to static
    //    tf(cart_frame) first
    // 2. And then need to move 30cm ahead so that botis placed beneath the
    //    shelfs center and stop the bot.
    // 3. now lift the shelf as mentioned
    // 4. change the response `complete` to true
  }
}

int main(int argc, char *argv[]) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ApproachServiceServer>());
  rclcpp::shutdown();
  return 0;
}