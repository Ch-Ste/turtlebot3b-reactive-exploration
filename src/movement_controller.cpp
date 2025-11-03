#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "std_msgs/msg/bool.hpp"
#include <random>

class MovementController : public rclcpp::Node {
public:
    MovementController() : Node("movement_controller")
    {
        cmd_pub_ = this->create_publisher<geometry_msgs::msg::Twist>("/cmd_vel", 10);

        obstacle_sub_ = this->create_subscription<std_msgs::msg::Bool>(
            "/obstacle_detected", 10,
            std::bind(&MovementController::obstacle_callback, this, std::placeholders::_1));

        timer_ = this->create_wall_timer(
            200ms, std::bind(&MovementController::control_loop, this));

        rng_.seed(std::random_device{}());
    }

private:
    void obstacle_callback(const std_msgs::msg::Bool::SharedPtr msg)
    {
        obstacle_ = msg->data;
    }

    void control_loop()
    {
        geometry_msgs::msg::Twist cmd;

        if (obstacle_) {
            std::uniform_real_distribution<double> dist(-1.5, 1.5);
            cmd.linear.x = 0.0;
            cmd.angular.z = dist(rng_);
        } else {
            cmd.linear.x = 0.3;
            cmd.angular.z = 0.0;
        }

        cmd_pub_->publish(cmd);
    }

    bool obstacle_ = false;
    std::mt19937 rng_;

    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_pub_;
    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr obstacle_sub_;
    rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<MovementController>());
    rclcpp::shutdown();
    return 0;
}
