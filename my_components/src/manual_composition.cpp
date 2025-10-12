#include <memory>
#include <mutex>

#include "my_components/attach_server.hpp"
// #include "my_components/laser_scan.hpp"
#include "my_components/read_odom.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"

int main(int argc, char *argv[]) {
  // Force flush of the stdout buffer.
  setvbuf(stdout, NULL, _IONBF, BUFSIZ);

  rclcpp::init(argc, argv);

  rclcpp::executors::SingleThreadedExecutor exec;
  rclcpp::NodeOptions options;

  auto current_yaw = std::make_shared<double>(0.0);
  auto yaw_mutex = std::make_shared<std::mutex>();

  //   auto latest_scan = std::make_shared<sensor_msgs::msg::LaserScan>();
  //   auto scan_mutex = std::make_shared<std::mutex>();

  auto readodom = std::make_shared<my_components::OdomSubscriber>(
      options, current_yaw, yaw_mutex);
  //   auto laserscan = std::make_shared<my_components::LaserScan>(
  //       options, latest_scan, scan_mutex);
  //   auto attachserver = std::make_shared<my_components::AttachServer>(
  //       options, latest_scan, scan_mutex);
  auto attachserver = std::make_shared<my_components::AttachServer>(options);

  exec.add_node(readodom);
  //   exec.add_node(laserscan);
  exec.add_node(attachserver);

  exec.spin();

  rclcpp::shutdown();

  return 0;
}