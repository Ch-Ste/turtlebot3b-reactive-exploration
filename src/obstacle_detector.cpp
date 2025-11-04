#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/float32.hpp"
#include <cmath>

class ObstacleDetector : public rclcpp::Node
{
public:
  ObstacleDetector() : Node("obstacle_detector")
  {
    this->declare_parameter<double>("min_distance", 0.5);
    this->declare_parameter<int>("sector_width_deg", 30);

    scan_sub_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
      "/scan", rclcpp::SensorDataQoS(),
      std::bind(&ObstacleDetector::scan_callback, this, std::placeholders::_1));

    obstacle_pub_ = this->create_publisher<std_msgs::msg::Bool>("/obstacle_detected", 10);
    left_pub_     = this->create_publisher<std_msgs::msg::Float32>("/left_clearance", 10);
    right_pub_    = this->create_publisher<std_msgs::msg::Float32>("/right_clearance", 10);
  }

private:

  void scan_callback(const sensor_msgs::msg::LaserScan::SharedPtr msg)
  {
    double min_dist = this->get_parameter("min_distance").as_double();
    int width_deg   = this->get_parameter("sector_width_deg").as_int();

    int width = width_deg;  // ~1° per reading → width in indices

    auto &ranges = msg->ranges;
    int n = ranges.size();

    // ---------------------------
    // Sector definitions (indexes)
    // ---------------------------
    // FRONT: indices near 0 and near end (wrap-around)
    // LEFT : indices around +20°
    // RIGHT: indices around 360°-20°
    
    int front_start_1 = 0;
    int front_end_1   = width;

    int front_start_2 = n - width;
    int front_end_2   = n - 1;

    int left_start    = width;
    int left_end      = 2 * width;

    int right_start   = n - 2 * width;
    int right_end     = n - width;

    bool forward_obstacle = false;
    float left_min  = 1000.0f;
    float right_min = 1000.0f;

    // ---------------------------
    // FRONT detection
    // ---------------------------

    auto check_range = [&](int i){
      float r = ranges[i];
      return (!std::isnan(r) && !std::isinf(r) && r > 0.01f);
    };

    for (int i = front_start_1; i <= front_end_1; i++) {
      if (check_range(i) && ranges[i] < min_dist)
        forward_obstacle = true;
    }
    for (int i = front_start_2; i <= front_end_2; i++) {
      if (check_range(i) && ranges[i] < min_dist)
        forward_obstacle = true;
    }

    // ---------------------------
    // LEFT sector
    // ---------------------------
    for (int i = left_start; i <= left_end; i++) {
      if (check_range(i) && ranges[i] < left_min)
        left_min = ranges[i];
    }

    // ---------------------------
    // RIGHT sector
    // ---------------------------
    for (int i = right_start; i <= right_end; i++) {
      if (check_range(i) && ranges[i] < right_min)
        right_min = ranges[i];
    }

    // Publish results
    std_msgs::msg::Bool obs_msg;
    obs_msg.data = forward_obstacle;
    obstacle_pub_->publish(obs_msg);

    std_msgs::msg::Float32 msg_l;
    msg_l.data = left_min;
    left_pub_->publish(msg_l);

    std_msgs::msg::Float32 msg_r;
    msg_r.data = right_min;
    right_pub_->publish(msg_r);
  }

  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr obstacle_pub_;
  rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr left_pub_;
  rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr right_pub_;
};

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ObstacleDetector>());
  rclcpp::shutdown();
  return 0;
}

