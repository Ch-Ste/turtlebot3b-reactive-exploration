#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/bool.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"

class ExplorationManager : public rclcpp::Node {
public:
    ExplorationManager() : Node("exploration_manager")
    {
        // Subsctiption
        map_sub_ = this->create_subscription<nav_msgs::msg::OccupancyGrid>(
            "/map", 10,
            std::bind(&ExplorationManager::map_callback, this, std::placeholders::_1));
        // Publisher
        stop_pub_ = this->create_publisher<std_msgs::msg::Bool>("/stop_exploration", 10);
    }

private:
    void map_callback(const nav_msgs::msg::OccupancyGrid::SharedPtr msg)
    {
        // Declare the cells
        int free_cells = 0;
        int total_cells = msg->data.size();
        double map_ratio = 0.54; // To adapt to the map : Gazebo world map is complete after 54%

        for (int v : msg->data) {
            if (v == 0) free_cells++;
        }
	// Finding the exploration ratio 
        double explored_ratio = (double)free_cells / (double)total_cells;
<<<<<<< HEAD
        RCLCPP_INFO(this->get_logger(), "Explored: %.2f%%", explored_ratio * 100.0);

        if (explored_ratio > 0.53) {
=======
        RCLCPP_INFO(this->get_logger(), "Explored: %.2f%%", (explored_ratio/map_ratio) * 100.0);
	// Instruction if ratio exceeds the threshold (this value can be adjusted in function of the map)
        if (explored_ratio/map_ratio > 0.98) {
>>>>>>> develop
            std_msgs::msg::Bool stop;
            stop.data = true;
            stop_pub_->publish(stop);
            RCLCPP_WARN(this->get_logger(), "Exploration complete. Stopping robot.");
        }
    }

    rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr map_sub_;
    rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr stop_pub_;
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<ExplorationManager>());
    rclcpp::shutdown();
    return 0;
}
