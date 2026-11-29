#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/float32.hpp"
#include <cmath>

#include "autopilot/sector_logic.hpp"

// Turns a raw LiDAR scan into three small signals the controller can use:
// is something in front, and how much room is there on the left and right.
class ObstacleDetector : public rclcpp::Node
{
public:
  ObstacleDetector()
  : Node("obstacle_detector")
  {
    min_distance_ = this->declare_parameter<double>("min_distance", 0.5);
    sector_width_deg_ = this->declare_parameter<int>("sector_width_deg", 25);

    param_cb_ =
      this->add_on_set_parameters_callback(
      std::bind(
        &ObstacleDetector::on_parameters, this,
        std::placeholders::_1));

    scan_sub_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
      "/scan", rclcpp::SensorDataQoS(),
      std::bind(&ObstacleDetector::scan_callback, this, std::placeholders::_1));

    obstacle_pub_ = this->create_publisher<std_msgs::msg::Bool>("/obstacle_detected", 10);
    left_pub_ = this->create_publisher<std_msgs::msg::Float32>("/left_clearance", 10);
    right_pub_ = this->create_publisher<std_msgs::msg::Float32>("/right_clearance", 10);
  }

private:
  rcl_interfaces::msg::SetParametersResult on_parameters(
    const std::vector<rclcpp::Parameter> & params)
  {
    rcl_interfaces::msg::SetParametersResult result;
    result.successful = true;
    for (const auto & p : params) {
      if (p.get_name() == "min_distance") {
        if (p.as_double() <= 0.0) {
          result.successful = false;
          result.reason = "min_distance must be > 0";
        } else {
          min_distance_ = p.as_double();
        }
      } else if (p.get_name() == "sector_width_deg") {
        if (p.as_int() <= 0 || p.as_int() > 60) {
          result.successful = false;
          result.reason = "sector_width_deg must be in [1, 60]";
        } else {
          sector_width_deg_ = static_cast<int>(p.as_int());
        }
      }
    }
    return result;
  }

  void scan_callback(const sensor_msgs::msg::LaserScan::SharedPtr msg)
  {
    const auto s = autopilot::summarize_scan(
      msg->ranges, msg->angle_min, msg->angle_increment, msg->range_min, msg->range_max,
      min_distance_, static_cast<double>(sector_width_deg_));

    // Publish results
    std_msgs::msg::Bool obstacle;
    obstacle.data = s.front_blocked;
    obstacle_pub_->publish(obstacle);

    std_msgs::msg::Float32 left;
    left.data = s.left_clearance;
    left_pub_->publish(left);

    std_msgs::msg::Float32 right;
    right.data = s.right_clearance;
    right_pub_->publish(right);
  }

  double min_distance_;
  int sector_width_deg_;

  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr param_cb_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr obstacle_pub_;
  rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr left_pub_;
  rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr right_pub_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ObstacleDetector>());
  rclcpp::shutdown();
  return 0;
}
