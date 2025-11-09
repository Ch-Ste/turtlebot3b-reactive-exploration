#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "std_msgs/msg/bool.hpp"
#include <random>
#include <chrono>
using namespace std::chrono_literals;

class MovementController : public rclcpp::Node {
public:
  MovementController() : Node("movement_controller"), rng_(std::random_device{}())
  {
    cmd_pub_ = this->create_publisher<geometry_msgs::msg::Twist>("/cmd_vel", 10);

    obstacle_sub_ = this->create_subscription<std_msgs::msg::Bool>(
      "/obstacle_detected", 10,
      std::bind(&MovementController::obstacle_callback, this, std::placeholders::_1));

    // parameters
    this->declare_parameter<double>("forward_speed", 0.22);
    this->declare_parameter<double>("turn_speed", 0.8);
    this->declare_parameter<int>("debounce_cycles", 3);

    timer_ = this->create_wall_timer(100ms, std::bind(&MovementController::control_loop, this));
  }

private:
  void obstacle_callback(const std_msgs::msg::Bool::SharedPtr msg)
  {
    // simple debounce to avoid instantaneous flicker
    if (msg->data) {
      obstacle_count_ = std::min(obstacle_count_ + 1, debounce_max_);
    } else {
      obstacle_count_ = std::max(obstacle_count_ - 1, -debounce_max_);
    }
    // set current logical state only when count saturates
    if (obstacle_count_ >= debounce_max_) {
      if (!obstacle_) { // rising edge
        choose_turn_direction();
      }
      obstacle_ = true;
    } else if (obstacle_count_ <= -debounce_max_) {
      obstacle_ = false;
    }
  }

  void choose_turn_direction()
  {
    // pick left or right randomly
    std::uniform_int_distribution<int> dist(0, 1);
    turn_left_ = (dist(rng_) == 0);
  }

  void control_loop()
  {
    geometry_msgs::msg::Twist cmd;
    const double forward_speed = this->get_parameter("forward_speed").as_double();
    const double turn_speed = this->get_parameter("turn_speed").as_double();

    if (obstacle_) {
      cmd.linear.x = 0.0;
      cmd.angular.z = turn_left_ ? turn_speed : -turn_speed;
    } else {
      cmd.linear.x = forward_speed;
      cmd.angular.z = 0.0;
    }

    cmd_pub_->publish(cmd);
  }

  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_pub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr obstacle_sub_;
  rclcpp::TimerBase::SharedPtr timer_;

  bool obstacle_ = false;
  int obstacle_count_ = 0;
  int debounce_max_ = 3; // can be tuned; read from parameter if needed
  bool turn_left_ = true;

  std::mt19937 rng_;
};

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<MovementController>());
  rclcpp::shutdown();
  return 0;
}
