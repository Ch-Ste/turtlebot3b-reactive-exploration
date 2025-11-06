#include "rclcpp/rclcpp.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "std_msgs/msg/bool.hpp"

#include "visualization_msgs/msg/marker_array.hpp"

#include "rclcpp_action/rclcpp_action.hpp"
#include "nav2_msgs/action/navigate_to_pose.hpp"

#include <chrono>
#include <queue>
#include <cmath>
#include <algorithm>

using namespace std::chrono_literals;

class FrontierExplorer : public rclcpp::Node
{
public:
    using NavigateToPose = nav2_msgs::action::NavigateToPose;
    using GoalHandleNav = rclcpp_action::ClientGoalHandle<NavigateToPose>;

    FrontierExplorer()
        : Node("frontier_explorer")
    {
        RCLCPP_INFO(this->get_logger(), "Starting Frontier Explorer with robust completion logic...");

        this->declare_parameter("use_sim_time", true);
        this->declare_parameter("minimal_growth_threshold", 50);

        minimal_growth_threshold_ = this->get_parameter("minimal_growth_threshold").as_int();

        map_sub_ = this->create_subscription<nav_msgs::msg::OccupancyGrid>(
            "/map",
            rclcpp::QoS(rclcpp::KeepLast(1)).transient_local(),
            std::bind(&FrontierExplorer::map_callback, this, std::placeholders::_1));

        odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
            "/odom", 10,
            std::bind(&FrontierExplorer::odom_callback, this, std::placeholders::_1));

        stop_pub_ = this->create_publisher<std_msgs::msg::Bool>("/stop_exploration", 10);
        goal_pub_ = this->create_publisher<geometry_msgs::msg::PoseStamped>("/goal_pose", 10);

        marker_pub_ = this->create_publisher<visualization_msgs::msg::MarkerArray>("/frontiers_markers", 10);

        nav_client_ = rclcpp_action::create_client<NavigateToPose>(this, "navigate_to_pose");

        timer_ = this->create_wall_timer(500ms, std::bind(&FrontierExplorer::process_map, this));

        last_growth_check_time_ = this->now();
    }

private:

    // ----------------------------------------------------------
    // Callback functions
    // ----------------------------------------------------------

    void odom_callback(const nav_msgs::msg::Odometry::SharedPtr msg)
    {
        odom_ = msg;
    }

    void map_callback(const nav_msgs::msg::OccupancyGrid::SharedPtr msg)
    {
        latest_map_ = msg;
    }

    // ----------------------------------------------------------
    // Frontier data structure
    // ----------------------------------------------------------
    struct Frontier {
        std::vector<int> cells;
        double cx, cy;   // centroid
        double score;    // used if needed
    };

    // ----------------------------------------------------------
    // MAIN LOOP
    // ----------------------------------------------------------
    void process_map()
    {
        if (!latest_map_ || !odom_) return;

        auto &grid = *latest_map_;

        int width = grid.info.width;
        int height = grid.info.height;

        // ----------------------------------------------------------
        // (1) Known-area growth tracking
        // ----------------------------------------------------------
        int known_cells = 0;
        for (int v : grid.data) {
            if (v != -1) known_cells++;
        }

        auto now = this->now();
        if ((now - last_growth_check_time_).seconds() > 10.0) {

            if ((known_cells - last_known_count_) < minimal_growth_threshold_) {
                growth_stagnant_ = true;
            } else {
                growth_stagnant_ = false;
            }

            last_known_count_ = known_cells;
            last_growth_check_time_ = now;

            RCLCPP_INFO(this->get_logger(),
                        "[Growth] known=%d stagnant=%d", known_cells, growth_stagnant_);
        }

        // ----------------------------------------------------------
        // (2) Robot movement stagnation detection
        // ----------------------------------------------------------
        double rx = odom_->pose.pose.position.x;
        double ry = odom_->pose.pose.position.y;

        double move = std::hypot(rx - last_x_, ry - last_y_);
        robot_static_ = (move < 0.05); // 5cm threshold

        last_x_ = rx;
        last_y_ = ry;

        // ----------------------------------------------------------
        // (3) Frontier detection
        // ----------------------------------------------------------
        std::vector<int> frontier_cells;

        for (int i = 0; i < (int)grid.data.size(); i++) {
            if (grid.data[i] == 0) {
                for (int dx = -1; dx <= 1; dx++) {
                    for (int dy = -1; dy <= 1; dy++) {
                        if (dx == 0 && dy == 0) continue;
                        int nx = (i % width) + dx;
                        int ny = (i / width) + dy;
                        if (nx >= 0 && nx < width && ny >= 0 && ny < height) {
                            int ni = ny * width + nx;
                            if (grid.data[ni] == -1) {
                                frontier_cells.push_back(i);
                                break;
                            }
                        }
                    }
                }
            }
        }

        if (frontier_cells.empty()) {
            RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
                                 "No frontier cells detected.");
        }

        // ----------------------------------------------------------
        // (4) Cluster frontiers into frontier regions
        // ----------------------------------------------------------
        std::vector<bool> visited(grid.data.size(), false);
        std::vector<Frontier> frontiers;

        for (int c : frontier_cells) visited[c] = false;

        for (int c : frontier_cells) {
            if (visited[c]) continue;

            Frontier f;
            std::queue<int> q;
            q.push(c);
            visited[c] = true;

            int sum_x = 0, sum_y = 0;

            while (!q.empty()) {
                int cell = q.front(); q.pop();
                f.cells.push_back(cell);

                int cx = cell % width;
                int cy = cell / width;
                sum_x += cx;
                sum_y += cy;

                for (int dx = -1; dx <= 1; dx++) {
                    for (int dy = -1; dy <= 1; dy++) {
                        if (dx == 0 && dy == 0) continue;
                        int nx = cx + dx;
                        int ny = cy + dy;
                        if (nx >= 0 && nx < width && ny >= 0 && ny < height) {
                            int ni = ny * width + nx;
                            if (!visited[ni] &&
                                grid.data[ni] == 0 &&
                                is_frontier_cell(grid, ni)) 
                            {
                                visited[ni] = true;
                                q.push(ni);
                            }
                        }
                    }
                }
            }

            if (!f.cells.empty()) {
                double nc = (double)f.cells.size();
                double cx = sum_x / nc;
                double cy = sum_y / nc;

                f.cx = grid.info.origin.position.x + (cx + 0.5) * grid.info.resolution;
                f.cy = grid.info.origin.position.y + (cy + 0.5) * grid.info.resolution;

                frontiers.push_back(f);
            }
        }

        // ----------------------------------------------------------
        // (5) Robust stopping criteria
        // ----------------------------------------------------------

        if (frontiers.empty() &&
            growth_stagnant_ &&
            robot_static_ &&
            !navigating_to_goal_)
        {
            exploration_confirm_counter_++;

            RCLCPP_WARN(this->get_logger(),
                "Exploration completion check %d/5 "
                "(no frontiers + stagnant + static)",
                exploration_confirm_counter_);

            if (exploration_confirm_counter_ >= 5) {
                std_msgs::msg::Bool stop;
                stop.data = true;
                stop_pub_->publish(stop);
                RCLCPP_ERROR(this->get_logger(),
                             "Exploration COMPLETED.");
                return;
            }
        } else {
            exploration_confirm_counter_ = 0;
        }

        if (frontiers.empty()) {
            return; // wait for more scans
        }

        // ----------------------------------------------------------
        // (6) Choose nearest frontier region
        // ----------------------------------------------------------
        int best_idx = -1;
        double best_dist = 1e9;

        for (int i = 0; i < (int)frontiers.size(); i++) {
            double dx = frontiers[i].cx - rx;
            double dy = frontiers[i].cy - ry;
            double d = std::hypot(dx, dy);
            if (d < best_dist) {
                best_dist = d;
                best_idx = i;
            }
        }

        publish_markers(frontiers, best_idx);

        if (best_idx >= 0) {
            send_nav_goal(frontiers[best_idx]);
        }
    }

    // ----------------------------------------------------------
    // Helper: check if frontier
    // ----------------------------------------------------------
    bool is_frontier_cell(const nav_msgs::msg::OccupancyGrid &grid, int c)
    {
        int width = grid.info.width;
        int height = grid.info.height;

        int x = c % width;
        int y = c / width;

        if (grid.data[c] != 0) return false;

        for (int dx = -1; dx <= 1; dx++) {
            for (int dy = -1; dy <= 1; dy++) {
                if (dx == 0 && dy == 0) continue;
                int nx = x + dx;
                int ny = y + dy;
                if (nx >= 0 && nx < width && ny >= 0 && ny < height) {
                    int ni = ny * width + nx;
                    if (grid.data[ni] == -1) return true;
                }
            }
        }
        return false;
    }

    // ----------------------------------------------------------
    // Visualization
    // ----------------------------------------------------------
    void publish_markers(const std::vector<Frontier> &frontiers, int best)
    {
        visualization_msgs::msg::MarkerArray arr;
        int id = 0;

        for (size_t i = 0; i < frontiers.size(); i++) {
            visualization_msgs::msg::Marker mk;
            mk.header.frame_id = "map";
            mk.header.stamp = this->now();
            mk.ns = "frontier_cells";
            mk.id = id++;
            mk.type = visualization_msgs::msg::Marker::POINTS;
            mk.scale.x = 0.03;
            mk.scale.y = 0.03;
            mk.color.r = 1.0;
            mk.color.g = 1.0;
            mk.color.b = 0.0;
            mk.color.a = 1.0;

            for (int cell : frontiers[i].cells) {
                int width = latest_map_->info.width;
                int x = cell % width;
                int y = cell / width;

                geometry_msgs::msg::Point p;
                p.x = latest_map_->info.origin.position.x + (x + 0.5) * latest_map_->info.resolution;
                p.y = latest_map_->info.origin.position.y + (y + 0.5) * latest_map_->info.resolution;
                mk.points.push_back(p);
            }

            arr.markers.push_back(mk);
        }

        // Highlight centroids
        for (size_t i = 0; i < frontiers.size(); i++) {
            visualization_msgs::msg::Marker mk;
            mk.header.frame_id = "map";
            mk.header.stamp = this->now();
            mk.ns = "frontier_centroids";
            mk.id = id++;
            mk.type = visualization_msgs::msg::Marker::SPHERE;
            mk.scale.x = 0.15;
            mk.scale.y = 0.15;
            mk.scale.z = 0.15;
            mk.color.a = 1.0;

            if ((int)i == best) {
                mk.color.g = 1.0;
                mk.color.r = 0.0;
            } else {
                mk.color.r = 1.0;
                mk.color.g = 0.0;
            }

            mk.pose.position.x = frontiers[i].cx;
            mk.pose.position.y = frontiers[i].cy;
            arr.markers.push_back(mk);
        }

        marker_pub_->publish(arr);
    }

    // ----------------------------------------------------------
    // Send Nav2 goal
    // ----------------------------------------------------------
    void send_nav_goal(const Frontier &f)
{
    if (!nav_client_->wait_for_action_server(2s)) {
        RCLCPP_ERROR(this->get_logger(), "Nav2 action server not available.");
        return;
    }

    geometry_msgs::msg::PoseStamped goal;
    goal.header.frame_id = "map";
    goal.header.stamp = this->now();
    goal.pose.position.x = f.cx;
    goal.pose.position.y = f.cy;
    goal.pose.orientation.w = 1.0;

    auto goal_msg = NavigateToPose::Goal();
    goal_msg.pose = goal;

    navigating_to_goal_ = true;

    rclcpp_action::Client<NavigateToPose>::SendGoalOptions options;

    // ✅ Called when server accepts or rejects the goal
    options.goal_response_callback =
        [this](const GoalHandleNav::SharedPtr &handle)
        {
            if (!handle) {
                RCLCPP_ERROR(this->get_logger(), "Goal was rejected!");
                navigating_to_goal_ = false;
            } else {
                RCLCPP_INFO(this->get_logger(), "Goal accepted by Nav2.");
            }
        };

    // ✅ Optional feedback (ignored)
    options.feedback_callback =
        [this](GoalHandleNav::SharedPtr,
               const std::shared_ptr<const NavigateToPose::Feedback>)
        {};

    // ✅ Called when result arrives
    options.result_callback =
        [this](const GoalHandleNav::WrappedResult &result)
        {
            navigating_to_goal_ = false;

            switch (result.code)
            {
                case rclcpp_action::ResultCode::SUCCEEDED:
                    RCLCPP_INFO(this->get_logger(), "Nav2: Goal succeeded.");
                    break;

                case rclcpp_action::ResultCode::ABORTED:
                    RCLCPP_WARN(this->get_logger(), "Nav2: Goal aborted.");
                    break;

                case rclcpp_action::ResultCode::CANCELED:
                    RCLCPP_WARN(this->get_logger(), "Nav2: Goal canceled.");
                    break;

                default:
                    RCLCPP_ERROR(this->get_logger(), "Nav2: Unknown result.");
                    break;
            }
        };

    // ✅ Send goal using correct ROS2 Humble API
    nav_client_->async_send_goal(goal_msg, options);

    // Publish goal for visualization
    goal_pub_->publish(goal);
}


    // ----------------------------------------------------------
    // Members
    // ----------------------------------------------------------
    rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr map_sub_;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;

    rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr stop_pub_;
    rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr goal_pub_;
    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_pub_;

    rclcpp_action::Client<NavigateToPose>::SharedPtr nav_client_;

    rclcpp::TimerBase::SharedPtr timer_;

    nav_msgs::msg::OccupancyGrid::SharedPtr latest_map_;
    nav_msgs::msg::Odometry::SharedPtr odom_;

    // Movement stagnation & growth tracking
    int minimal_growth_threshold_;
    int last_known_count_ = 0;
    rclcpp::Time last_growth_check_time_;
    bool growth_stagnant_ = false;

    double last_x_ = 0.0, last_y_ = 0.0;
    bool robot_static_ = false;

    int exploration_confirm_counter_ = 0;

    bool navigating_to_goal_ = false;
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<FrontierExplorer>());
    rclcpp::shutdown();
    return 0;
}

