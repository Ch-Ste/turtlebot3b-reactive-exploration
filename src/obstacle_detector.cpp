#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "std_msgs/msg/bool.hpp"
#include <cmath>

static double normalize_angle_2pi(double a) {
  // Normalize to [0, 2*pi)
  const double TWO_PI = 2.0 * M_PI;
  a = std::fmod(a, TWO_PI);
  if (a < 0.0) a += TWO_PI;
  return a;
}

class ObstacleDetector : public rclcpp::Node
{
public:
  ObstacleDetector() : Node("obstacle_detector")
  {
    scan_sub_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
      "/scan", rclcpp::SensorDataQoS(),
      std::bind(&ObstacleDetector::scan_callback, this, std::placeholders::_1));

    obstacle_pub_ = this->create_publisher<std_msgs::msg::Bool>("/obstacle_detected", 10);

    // parameterizable threshold & angle width
    this->declare_parameter<double>("min_distance", 0.5);
    this->declare_parameter<double>("half_angle_deg", 25.0);
  }

private:
  void scan_callback(const sensor_msgs::msg::LaserScan::SharedPtr msg)
  {
    const double min_dist = this->get_parameter("min_distance").as_double();
    const double half_angle_rad = this->get_parameter("half_angle_deg").as_double() * M_PI / 180.0;

    bool obstacle = false;

    const double angle_min = msg->angle_min;
    const double angle_inc = msg->angle_increment;
    const size_t n = msg->ranges.size();

    // target direction is 0 rad (front). We'll normalize all angles to [0, 2pi)
    const double target = 0.0;
    const double target_norm = normalize_angle_2pi(target);

    for (size_t i = 0; i < n; ++i) {
      float r = msg->ranges[i];
      if (std::isnan(r) || std::isinf(r) || r <= 0.01f) continue;

      double angle = angle_min + static_cast<double>(i) * angle_inc; // in radians
      double a_norm = normalize_angle_2pi(angle);

      // compute smallest angular difference to target (taking wrap-around into account)
      double diff = fabs(a_norm - target_norm);
      if (diff > M_PI) diff = 2.0 * M_PI - diff; // shortest distance

      if (diff <= half_angle_rad) {
        if (r < min_dist) {
          obstacle = true;
          break;
        }
      }
    }

    std_msgs::msg::Bool out;
    out.data = obstacle;
    obstacle_pub_->publish(out);
  }

  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr obstacle_pub_;
};

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ObstacleDetector>());
  rclcpp::shutdown();
  return 0;
}
