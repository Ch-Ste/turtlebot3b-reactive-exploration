#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/float32.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include <chrono>
using namespace std::chrono_literals;

class MovementController : public rclcpp::Node
{
public:
  MovementController() : Node("movement_controller")
  {
    // Parameters
    this->declare_parameter<double>("forward_speed", 0.22);
    this->declare_parameter<double>("turn_speed", 0.9);
    this->declare_parameter<int>("debounce_cycles", 3);

    // Publishers
    cmd_pub_ = this->create_publisher<geometry_msgs::msg::Twist>("/cmd_vel", 10);

    // Subscriptions
    obstacle_sub_ = this->create_subscription<std_msgs::msg::Bool>(
      "/obstacle_detected", 10,
      std::bind(&MovementController::obstacle_callback, this, std::placeholders::_1));

    left_sub_ = this->create_subscription<std_msgs::msg::Float32>(
      "/left_clearance", 10,
      std::bind(&MovementController::left_callback, this, std::placeholders::_1));

    right_sub_ = this->create_subscription<std_msgs::msg::Float32>(
      "/right_clearance", 10,
      std::bind(&MovementController::right_callback, this, std::placeholders::_1));

    goal_sub_ = this->create_subscription<geometry_msgs::msg::PoseStamped>(
      "/goal_pose", 10,
      std::bind(&MovementController::goal_callback, this, std::placeholders::_1));

    stop_sub_ = this->create_subscription<std_msgs::msg::Bool>(
      "/stop_exploration", 10,
      std::bind(&MovementController::stop_callback, this, std::placeholders::_1));

    // Control loop
    timer_ = this->create_wall_timer(100ms, std::bind(&MovementController::control_loop, this));

    debounce_max_ = this->get_parameter("debounce_cycles").as_int();
  }

private:
  // -------------------------
  // Callbacks
  // -------------------------
  void obstacle_callback(const std_msgs::msg::Bool::SharedPtr msg)
  {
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
  { left_clear_ = msg->data; }

  void right_callback(const std_msgs::msg::Float32::SharedPtr msg)
  { right_clear_ = msg->data; }

  void goal_callback(const geometry_msgs::msg::PoseStamped::SharedPtr msg)
  {
    goal_active_ = true;   // A new frontier goal has been published
  }

  void stop_callback(const std_msgs::msg::Bool::SharedPtr msg)
  {
    if (msg->data) exploration_stopped_ = true;
  }

  // -------------------------
  // Control logic
  // -------------------------
  void control_loop()
  {
    geometry_msgs::msg::Twist cmd;

    if (exploration_stopped_) {
      cmd.linear.x = 0.0;
      cmd.angular.z = 0.0;
      cmd_pub_->publish(cmd);
      return;
    }

    // If frontier goal is active → movement controller stays passive except obstacle avoidance
    if (goal_active_) {
      if (obstacle_) {
        double turn_speed = this->get_parameter("turn_speed").as_double();
        // Apply side-aware safety turn
        if (left_clear_ > right_clear_) cmd.angular.z = turn_speed;
        else cmd.angular.z = -turn_speed;
      }
      // Publish command anyway (safe)
      cmd_pub_->publish(cmd);
      return;
    }

    // -------------------------
    // Reactive random exploration mode
    // -------------------------
    double forward_speed = this->get_parameter("forward_speed").as_double();
    double turn_speed = this->get_parameter("turn_speed").as_double();

    if (obstacle_) {
      cmd.linear.x = 0.0;
      if (left_clear_ > right_clear_)
        cmd.angular.z = turn_speed;
      else
        cmd.angular.z = -turn_speed;
    } else {
      cmd.linear.x = forward_speed;
      cmd.angular.z = 0.0;
    }

    cmd_pub_->publish(cmd);
  }

  // -------------------------
  // Members
  // -------------------------
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_pub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr obstacle_sub_;
  rclcpp::Subscription<std_msgs::msg::Float32>::SharedPtr left_sub_;
  rclcpp::Subscription<std_msgs::msg::Float32>::SharedPtr right_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr goal_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr stop_sub_;
  rclcpp::TimerBase::SharedPtr timer_;

  bool obstacle_ = false;
  int obstacle_counter_ = 0;
  int debounce_max_ = 3;

  float left_clear_ = 1.0;
  float right_clear_ = 1.0;

  bool goal_active_ = false;
  bool exploration_stopped_ = false;
};

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<MovementController>());
  rclcpp::shutdown();
  return 0;
}

