#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/float32.hpp"
#include <chrono>
using namespace std::chrono_literals;

class MovementController : public rclcpp::Node
{
public:
  MovementController() : Node("movement_controller")
  {
<<<<<<< HEAD
    cmd_pub_ = this->create_publisher<geometry_msgs::msg::Twist>("/cmd_vel", 10);

    obstacle_sub_ = this->create_subscription<std_msgs::msg::Bool>(
      "/obstacle_detected", 10,
      std::bind(&MovementController::obstacle_callback, this, std::placeholders::_1));

    // parameters
=======
    // Parameters
>>>>>>> develop
    this->declare_parameter<double>("forward_speed", 0.22);
    this->declare_parameter<double>("turn_speed", 0.8);
    this->declare_parameter<int>("debounce_cycles", 3);

    // Publishers
    cmd_pub_ = this->create_publisher<geometry_msgs::msg::Twist>("/cmd_vel", 10);

    // Subscriptions
    obstacle_sub_ = this->create_subscription<std_msgs::msg::Bool>("/obstacle_detected", 10, std::bind(&MovementController::obstacle_callback, this, std::placeholders::_1));

    left_sub_ = this->create_subscription<std_msgs::msg::Float32>("/left_clearance", 10, std::bind(&MovementController::left_callback, this, std::placeholders::_1));

    right_sub_ = this->create_subscription<std_msgs::msg::Float32>("/right_clearance", 10, std::bind(&MovementController::right_callback, this, std::placeholders::_1));
    
    stop_sub_ = this->create_subscription<std_msgs::msg::Bool>("/stop_exploration", 10, std::bind(&MovementController::stop_callback, this, std::placeholders::_1));
      

    // Control loop timer
    timer_ = this->create_wall_timer(100ms, std::bind(&MovementController::control_loop, this));

    // Read debounce parameter
    debounce_max_ = this->get_parameter("debounce_cycles").as_int();
  }

private:
  // Callbacks
  void obstacle_callback(const std_msgs::msg::Bool::SharedPtr msg)
  {
    // Debounce logic to avoid flickering
    if (msg->data)
      obstacle_counter_ = std::min(obstacle_counter_ + 1, debounce_max_);
    else
      obstacle_counter_ = std::max(obstacle_counter_ - 1, -debounce_max_);

    if (obstacle_counter_ >= debounce_max_)
      obstacle_ = true;
    else if (obstacle_counter_ <= -debounce_max_)
      obstacle_ = false;
  }

  void left_callback(const std_msgs::msg::Float32::SharedPtr msg)
  {
    left_clear_ = msg->data;
  }

  void right_callback(const std_msgs::msg::Float32::SharedPtr msg)
  {
    right_clear_ = msg->data;
  }
  
  void stop_callback(const std_msgs::msg::Bool::SharedPtr msg)
{
    if (msg->data) {
        stop_requested_ = true;
        RCLCPP_WARN(this->get_logger(), "Stop command received. Halting motion.");
    }
}

  // Main control loop
  void control_loop()
  {
    if (stop_requested_) {
        geometry_msgs::msg::Twist cmd;
        cmd.linear.x = 0.0;
        cmd.angular.z = 0.0;
        cmd_pub_->publish(cmd);
        return;
    }
    
    geometry_msgs::msg::Twist cmd;

    double forward_speed = this->get_parameter("forward_speed").as_double();
    double turn_speed = this->get_parameter("turn_speed").as_double();

    if (obstacle_)
    {
      // Stop forward movement
      cmd.linear.x = 0.0;

      // Decide turn direction based on side clearance
      if (left_clear_ > right_clear_) {
        cmd.angular.z = turn_speed;    // turn left
      } else {
        cmd.angular.z = -turn_speed;   // turn right
      }
    }
    else
    {
      // No obstacle: move straight
      cmd.linear.x = forward_speed;
      cmd.angular.z = 0.0;
    }

    cmd_pub_->publish(cmd);
  }

  // Member variables
  // ROS interfaces
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_pub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr obstacle_sub_;
  rclcpp::Subscription<std_msgs::msg::Float32>::SharedPtr left_sub_;
  rclcpp::Subscription<std_msgs::msg::Float32>::SharedPtr right_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr stop_sub_;
  bool stop_requested_ = false;


  // State
  bool obstacle_ = false;
  int obstacle_counter_ = 0;
  int debounce_max_ = 3;

  float left_clear_ = 1.0;
  float right_clear_ = 1.0;
};


// Main
int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<MovementController>());
  rclcpp::shutdown();
  return 0;
}
<<<<<<< HEAD
=======

>>>>>>> develop
