#ifndef COMPOSITION__ATTACH_CLIENT_HPP_
#define COMPOSITION__ATTACH_CLIENT_HPP_

#include "my_components/srv/go_to_loading.hpp"
#include "my_components/visibility_control.h"
#include "rclcpp/rclcpp.hpp"
#include <memory>

// using namespace std::chrono_literals;

namespace my_components {

class AttachClient : public rclcpp::Node {

public:
  COMPOSITION_PUBLIC
  explicit AttachClient(const rclcpp::NodeOptions &options);

protected:
  void control_loop();

private:
private:
  enum class State { WAITING_FOR_SERVICE, CALLING_SERVICE, FINISHED };
  std::string state_to_string(State state);

  rclcpp::Client<my_components::srv::GoToLoading>::SharedPtr
      approach_shelf_client_;
  std::shared_future<std::shared_ptr<my_components::srv::GoToLoading::Response>>
      service_future_;
  rclcpp::TimerBase::SharedPtr control_timer_;

  State current_state_;
  bool service_called_;
  bool final_approach_;

  void handle_calling_service();
  void handle_waiting_for_service();
  void handle_finished();
};

} // namespace my_components

#endif // COMPOSITION__ATTACH_CLIENT_HPP_