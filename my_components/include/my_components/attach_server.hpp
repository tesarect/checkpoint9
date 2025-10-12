#ifndef COMPOSITION__ATTACH_SERVER_HPP_
#define COMPOSITION__ATTACH_SERVER_HPP_

#include "geometry_msgs/msg/point_stamped.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "my_components/srv/go_to_loading.hpp"
#include "my_components/visibility_control.h"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/static_transform_broadcaster.h"
#include "tf2_ros/transform_listener.h"
#include <memory>
#include <mutex>
#include <sensor_msgs/msg/laser_scan.hpp>

using namespace std::chrono_literals;

namespace my_components {

class AttachServer : public rclcpp::Node {

public:
  COMPOSITION_PUBLIC
  explicit AttachServer(const rclcpp::NodeOptions &options);

  //   explicit AttachServer(
  //       const rclcpp::NodeOptions &options,
  //       std::shared_ptr<sensor_msgs::msg::LaserScan> latest_scan,
  //       std::shared_ptr<std::mutex> scan_mtx);

protected:
  void control_loop();

private:
  rclcpp::Service<my_components::srv::GoToLoading>::SharedPtr
      approach_shelf_service_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_publisher_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr laser_sub_;
  std::shared_ptr<tf2_ros::StaticTransformBroadcaster>
      cart_static_tf_broadcaster_;
  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

  std::shared_ptr<sensor_msgs::msg::LaserScan> latest_scan_;
  std::shared_ptr<std::mutex> scan_mtx_;

  float intensities_threshold_;
  bool cartframe_broadcasted_;
  double front_distance_;

  void laser_callback(const sensor_msgs::msg::LaserScan::SharedPtr msg);
  void handle_approach_shelf(
      const std::shared_ptr<my_components::srv::GoToLoading::Request> request,
      std::shared_ptr<my_components::srv::GoToLoading::Response> response);
  bool detect_and_broadcast_cart_frame();
  bool perform_final_approach();
};

// TODO: need to shutit down once the final apprach is complete. its dependended
// on as `preapproach waits if service is still running

} // namespace my_components

#endif // COMPOSITION__ATTACH_SERVER_HPP_