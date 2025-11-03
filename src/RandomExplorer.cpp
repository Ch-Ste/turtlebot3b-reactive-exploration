#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include <chrono>
#include <cmath>
#include <random>

using namespace std::chrono_literals;

class RandomExplorer : public rclcpp::Node
{
public:
    RandomExplorer() : Node("random_explorer")
    {
        // 1. Declare Parameters
        this->declare_parameter("linear_speed", 0.2); // m/s
        this->declare_parameter("angular_speed_max", 1.5); // rad/s
        this->declare_parameter("stop_distance", 0.4); // meters
        this->declare_parameter("exploration_duration_sec", 60.0); // Stop criterion: stop after 60 seconds

        // 2. Initial Setup
        start_time_ = this->now();
        robot_state_ = RobotState::MOVING_FORWARD;
        RCLCPP_INFO(this->get_logger(), "Random Explorer Node initialized. Starting exploration.");

        // 3. ROS Communications Setup
        // Subscriber to /scan for obstacle detection
        scan_sub_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
            "/scan", rclcpp::SensorDataQoS(),
            std::bind(&RandomExplorer::scan_callback, this, std::placeholders::_1));

        // Publisher to /cmd_vel for movement commands
        cmd_pub_ = this->create_publisher<geometry_msgs::msg::Twist>("/cmd_vel", 10);

        // Control loop timer (runs the main logic periodically)
        // This is preferred over using the scan_callback for primary control
        control_timer_ = this->create_wall_timer(
            100ms, std::bind(&RandomExplorer::control_loop_callback, this));
    }

private:
    // --- State and Variables ---
    enum RobotState { MOVING_FORWARD, ROTATING, STOPPED };
    RobotState robot_state_;
    
    rclcpp::Time start_time_;
    
    bool obstacle_detected_ = false;
    double current_stop_distance_;
    double rotation_duration_ = 0.0;
    rclcpp::Time rotation_start_time_;

    // --- ROS Objects ---
    rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_pub_;
    rclcpp::TimerBase::SharedPtr control_timer_;

    // --- Function Declarations ---

    /**
     * @brief Detects obstacles based on laser scan data.
     * @param msg The incoming LaserScan message.
     */
    void scan_callback(const sensor_msgs::msg::LaserScan::SharedPtr msg)
    {
        // Get the declared stop distance parameter
        this->get_parameter("stop_distance", current_stop_distance_);

        // Check the front sector (e.g., 30 degrees to the left and right)
        size_t num_ranges = msg->ranges.size();
        if (num_ranges == 0) return;

        size_t center_index = num_ranges / 2;
        int check_window = static_cast<int>(std::round(num_ranges * (M_PI / 6.0) / (msg->angle_max - msg->angle_min)));
        // Check 30 degrees total (approx. 15 degrees left/right of center)

        obstacle_detected_ = false;

        for (int i = center_index - check_window; i <= center_index + check_window; ++i)
        {
            // Clamp index to valid range
            size_t idx = std::max(0, std::min((int)num_ranges - 1, i));

            float distance = msg->ranges[idx];

            // Check if distance is valid and below the threshold
            if (std::isfinite(distance) && distance < current_stop_distance_)
            {
                obstacle_detected_ = true;
                RCLCPP_DEBUG(this->get_logger(), "Obstacle detected at index %zu, distance %.2f m", idx, distance);
                break;
            }
        }
    }

    /**
     * @brief Publishes zero velocity to stop the robot.
     */
    void stop_robot()
    {
        auto cmd_msg = geometry_msgs::msg::Twist();
        cmd_msg.linear.x = 0.0;
        cmd_msg.angular.z = 0.0;
        cmd_pub_->publish(cmd_msg);
        RCLCPP_INFO(this->get_logger(), "Exploration complete. Shutting down node.");
        rclcpp::shutdown(); // Stops the ROS2 node execution
    }

    /**
     * @brief Generates a random spin angle and duration.
     * @return The angular velocity (rad/s).
     */
    double start_random_spin()
    {
        double max_speed;
        this->get_parameter("angular_speed_max", max_speed);

        // 1. Generate a random angle (e.g., 90 to 270 degrees, or PI/2 to 3*PI/2)
        std::random_device rd;
        std::mt19937 gen(rd());
        std::uniform_real_distribution<> angle_dist(M_PI / 2.0, 3.0 * M_PI / 2.0); // 90 to 270 degrees
        double random_angle = angle_dist(gen);

        // 2. Determine spin direction (positive or negative angular velocity)
        // We'll use the sign of the random angle for simplicity here, but a fixed max speed is safer.
        double angular_vel = (random_angle > M_PI) ? -max_speed : max_speed; // Force max speed for consistency

        // 3. Calculate rotation duration (Time = Angle / Angular Velocity)
        rotation_duration_ = std::abs(random_angle) / std::abs(angular_vel);
        rotation_start_time_ = this->now();

        RCLCPP_INFO(this->get_logger(), "Starting random rotation of %.2f rad for %.2f seconds.",
                    random_angle, rotation_duration_);
        
        return angular_vel;
    }

    /**
     * @brief Drives the robot based on the current state. This is the main control function.
     */
    void control_loop_callback()
    {
        if (robot_state_ == RobotState::STOPPED)
        {
            return; // Robot is already stopped, do nothing
        }

        // --- Stop Criterion Check ---
        double max_duration;
        this->get_parameter("exploration_duration_sec", max_duration);
        if ((this->now() - start_time_).seconds() >= max_duration)
        {
            RCLCPP_WARN(this->get_logger(), "Exploration duration of %.2f seconds reached.", max_duration);
            robot_state_ = RobotState::STOPPED;
            stop_robot();
            return;
        }

        auto cmd_msg = geometry_msgs::msg::Twist();
        
        if (robot_state_ == RobotState::MOVING_FORWARD)
        {
            if (obstacle_detected_)
            {
                // Obstacle detected, transition to ROTATING
                robot_state_ = RobotState::ROTATING;
                RCLCPP_INFO(this->get_logger(), "Collision risk detected! Switching to ROTATING state.");
                
                // Start a random spin (angular velocity is returned)
                cmd_msg.angular.z = start_random_spin();
                cmd_pub_->publish(cmd_msg);
            }
            else
            {
                // Drive forward
                double linear_speed;
                this->get_parameter("linear_speed", linear_speed);
                cmd_msg.linear.x = linear_speed;
                cmd_msg.angular.z = 0.0;
                cmd_pub_->publish(cmd_msg);
            }
        }
        else if (robot_state_ == RobotState::ROTATING)
        {
            // Check if rotation time is over
            if ((this->now() - rotation_start_time_).seconds() >= rotation_duration_)
            {
                // Rotation complete, transition back to MOVING_FORWARD
                RCLCPP_INFO(this->get_logger(), "Rotation complete. Switching back to MOVING_FORWARD state.");
                robot_state_ = RobotState::MOVING_FORWARD;
                
                // Publish zero rotation before moving forward (handled in the next loop)
                cmd_msg.linear.x = 0.0;
                cmd_msg.angular.z = 0.0;
                cmd_pub_->publish(cmd_msg);
            }
            else
            {
                // Continue rotating (Angular velocity is stored via the rotation_start_time check)
                // For simplicity, we re-publish the last determined velocity every loop
                double angular_vel = std::abs(start_random_spin()); // Re-using a calculated speed placeholder
                double rotation_time_elapsed = (this->now() - rotation_start_time_).seconds();
                
                // Determine direction based on whether it started positive or negative
                if (rotation_time_elapsed > 0.0) { // Check ensures rotation_start_time_ is set
                    cmd_msg.angular.z = (start_random_spin() > 0) ? angular_vel : -angular_vel; // Re-use the sign logic
                }
                // A simpler, cleaner way is to store the velocity, but we keep it here for minimal state change:
                // For simplicity and robustness, we rely on the next call to start_random_spin() to set the velocity.
                // In a real application, you would store the target angular velocity.
                // For this example, let's just make it turn in one direction for the calculated duration.
                // We'll use a fixed arbitrary angular velocity for rotation for simplicity
                double max_speed;
                this->get_parameter("angular_speed_max", max_speed);
                cmd_msg.angular.z = max_speed; // Fixed turn speed for now (simplified state machine)
                cmd_pub_->publish(cmd_msg);
            }
        }
    }
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "Starting RandomExplorer node...");
    rclcpp::spin(std::make_shared<RandomExplorer>());
    RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "RandomExplorer node stopped.");
    rclcpp::shutdown();
    return 0;
}
