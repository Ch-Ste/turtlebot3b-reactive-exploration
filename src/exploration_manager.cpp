#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/bool.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"

// Watches /map and tells the controller to stop once enough of it is explored.
//
// "Explored" = known free cells / all cells in the grid. Cartographer's grid is
// bigger than the arena, so that ratio never reaches 100%. map_ratio is the
// value the ratio reaches when the arena is fully mapped (found by running the
// robot once in the same world). Progress is reported as ratio / map_ratio.

class ExplorationManager : public rclcpp::Node {
public:
    ExplorationManager() : Node("exploration_manager")
    {
		map_ratio_ = this->declare_parameter<double>("map_ratio", 0.54);
		completion_threshold_ = this->declare_parameter<double>("completion_threshold", 0.98);

    	param_cb_ = this->add_on_set_parameters_callback(std::bind(&ExplorationManager::on_parameters, this, std::placeholders::_1));

		map_sub_ = this->create_subscription<nav_msgs::msg::OccupancyGrid>("/map", 10,std::bind(&ExplorationManager::map_callback, this, std::placeholders::_1));

	    // the stop request is published once and stays available.
	    stop_pub_ = this->create_publisher<std_msgs::msg::Bool>("/stop_exploration", rclcpp::QoS(1).reliable().transient_local());
    }

private:

	rcl_interfaces::msg::SetParametersResult on_parameters(const std::vector<rclcpp::Parameter> & params)
  	{
		rcl_interfaces::msg::SetParametersResult result;
	    result.successful = true;
	    for (const auto & p : params) {
	  		if (p.get_name() == "map_ratio") {
				if (p.as_double() <= 0.0 || p.as_double() > 1.0) {
		  			result.successful = false;
	          		result.reason = "map_ratio must be in (0, 1]";
	        	} else {
		  			map_ratio_ = p.as_double();
				}
			} else if (p.get_name() == "completion_threshold") {
	        	completion_threshold_ = p.as_double();
	  		}
		}
	    return result;
  	}

	
    void map_callback(const nav_msgs::msg::OccupancyGrid::SharedPtr msg)
    {
        const auto total_cells = msg->data.size();
	    if (total_cells == 0) {
			RCLCPP_WARN(this->get_logger(), "Received an empty map.");
			return;
	    }

		// Declare the cells
        const auto free_cells = std::count(msg->data.begin(), msg->data.end(), 0);
	    const double explored_ratio = static_cast<double>(free_cells) / static_cast<double>(total_cells);
	    const double progress = explored_ratio / map_ratio_;
		
        for (int v : msg->data) {
            if (v == 0) free_cells++;
        } 
		// Finding the exploration ratio
		double explored_ratio = (double)free_cells / (double)total_cells;

		RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 5000, "Explored: %.1f%% (raw free ratio %.3f)", progress * 100.0, explored_ratio);
		
		// Instruction if ratio exceeds the threshold (this value can be adjusted in function of the map)
	    if (!done_ && progress > completion_threshold_) {
	      done_ = true;
	      std_msgs::msg::Bool stop;
	      stop.data = true;
	      stop_pub_->publish(stop);
	      RCLCPP_WARN(this->get_logger(), "Exploration complete. Stopping robot.");
	    }
    }

    double map_ratio_;
	double completion_threshold_;
	bool done_ = false;
	
	rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr param_cb_;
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
