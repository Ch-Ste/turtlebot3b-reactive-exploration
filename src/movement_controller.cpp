#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/float32.hpp"
#include <chrono>

#include "autopilot/sector_logic.hpp"

using namespace std::chrono_literals;

// Reactive controller: drive straight, and when the front is blocked, stop and
// turn toward the side with more clearance. No map, no planning.
class MovementController : public rclcpp::Node
{
public:
  MovementController()
  : Node("movement_controller")
  {
    forward_speed_ = this->declare_parameter<double>("forward_speed", 0.22);
    turn_speed_ = this->declare_parameter<double>("turn_speed", 0.8);
    debounce_.set_cycles(this->declare_parameter<int>("debounce_cycles", 3));

    param_cb_ =
      this->add_on_set_parameters_callback(
      std::bind(
        &MovementController::on_parameters, this,
        std::placeholders::_1));

    // Publishers
    cmd_pub_ = this->create_publisher<geometry_msgs::msg::Twist>("/cmd_vel", 10);

    // Subscriptions
    obstacle_sub_ = this->create_subscription<std_msgs::msg::Bool>(
      "/obstacle_detected", 10, std::bind(
        &MovementController::obstacle_callback, this,
        std::placeholders::_1));

    left_sub_ =
      this->create_subscription<std_msgs::msg::Float32>(
      "/left_clearance", 10,
      [this](const std_msgs::msg::Float32::SharedPtr m) {left_clear_ = m->data;});
    right_sub_ =
      this->create_subscription<std_msgs::msg::Float32>(
      "/right_clearance", 10,
      [this](const std_msgs::msg::Float32::SharedPtr m) {right_clear_ = m->data;});

    stop_sub_ = this->create_subscription<std_msgs::msg::Bool>(
      "/stop_exploration", rclcpp::QoS(
        1).reliable().transient_local(),
      std::bind(&MovementController::stop_callback, this, std::placeholders::_1));

    // Control loop timer
    timer_ = this->create_wall_timer(100ms, std::bind(&MovementController::control_loop, this));
  }

private:
  rcl_interfaces::msg::SetParametersResult on_parameters(
    const std::vector<rclcpp::Parameter> & params)
  {
    rcl_interfaces::msg::SetParametersResult result;
    result.successful = true;
    for (const auto & p : params) {
      if (p.get_name() == "forward_speed") {
        forward_speed_ = p.as_double();
      } else if (p.get_name() == "turn_speed") {
        turn_speed_ = p.as_double();
      } else if (p.get_name() == "debounce_cycles") {
        debounce_.set_cycles(static_cast<int>(p.as_int()));
      }
    }
    return result;
  }

  void obstacle_callback(const std_msgs::msg::Bool::SharedPtr msg)
  {
    obstacle_ = debounce_.update(msg->data);
  }

  void stop_callback(const std_msgs::msg::Bool::SharedPtr msg)
  {
    // true halts the robot, false lets it resume.
    if (msg->data && !stop_requested_) {
      RCLCPP_WARN(this->get_logger(), "Stop command received. Halting motion.");
    }
    stop_requested_ = msg->data;
  }

  // Main control loop
  void control_loop()
  {
    geometry_msgs::msg::Twist cmd;  // zero-initialised

    if (!stop_requested_) {
      if (obstacle_) {
        cmd.angular.z = autopilot::choose_turn(left_clear_, right_clear_, turn_speed_);
      } else {
        cmd.linear.x = forward_speed_;
      }
    }
    cmd_pub_->publish(cmd);
  }
  // State
  double forward_speed_;
  double turn_speed_;
  autopilot::Debounce debounce_;

  bool obstacle_ = false;
  bool stop_requested_ = false;
  float left_clear_ = 1.0f;
  float right_clear_ = 1.0f;

  // Member variables
  // ROS interfaces
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr param_cb_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_pub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr obstacle_sub_;
  rclcpp::Subscription<std_msgs::msg::Float32>::SharedPtr left_sub_;
  rclcpp::Subscription<std_msgs::msg::Float32>::SharedPtr right_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr stop_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<MovementController>());
  rclcpp::shutdown();
  return 0;
}
