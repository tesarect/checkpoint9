#include "attach_shelf/srv/go_to_location.hpp"
#include <rclcpp/rclcpp.hpp>

using std::placeholders::_1;
using std::placeholders::_2;

class ApproachServiceServer : Node("approach_service_server") {
  service_ = this->create_service<attach_shelf / srv / GoToLocation>(
      "approach_shelf",
      std::bind(&ApproachServiceServer::handle_approach_shelf, this, _1, _2));
}