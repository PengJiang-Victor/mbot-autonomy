#include "rclcpp/rclcpp.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "nav_msgs/msg/path.hpp"
#include "geometry_msgs/msg/pose2_d.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/pose_with_covariance_stamped.hpp"
#include "mbot_interfaces/msg/pose2_d_array.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"
#include "tf2/exceptions.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include <memory>
#include <optional>
#include <cmath>
#include <algorithm>
#include <limits>
#include "obstacle_distance_grid.hpp"
#include "utils.hpp"

// To switch planners, change the include and the type of Planner below.
#include "planners/astar_planner.hpp"
// #include "planners/theta_star_planner.hpp"
// #include "planners/example_planner.hpp"

using Planner = AStarPlanner;
// using Planner = ThetaStarPlanner;
// using Planner = ExamplePlanner;

class NavigationNode : public rclcpp::Node
{
public:
    NavigationNode()
        : Node("navigation_node")
    {
        // Declare and get pose_source parameter
        this->declare_parameter<std::string>("pose_source", "manual");
        pose_source_ = this->get_parameter("pose_source").as_string();

        RCLCPP_INFO(this->get_logger(), "Pose source: %s", pose_source_.c_str());

        // Publishers
        waypoints_pub_ = this->create_publisher<mbot_interfaces::msg::Pose2DArray>(
            "/waypoints", rclcpp::QoS(1).transient_local());

        path_pub_ = this->create_publisher<nav_msgs::msg::Path>(
            "/planned_path", 10);

        // Latched like /map so RViz receives it even if it starts later
        costmap_pub_ = this->create_publisher<nav_msgs::msg::OccupancyGrid>(
            "/costmap", rclcpp::QoS(rclcpp::KeepLast(1)).transient_local().reliable());

        // Setup TF listener if using TF mode
        if (pose_source_ == "tf") {
            tf_buffer_ = std::make_shared<tf2_ros::Buffer>(this->get_clock());
            tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

            // Create a timer to periodically update robot pose from TF
            tf_update_timer_ = this->create_wall_timer(
                std::chrono::milliseconds(1000),
                std::bind(&NavigationNode::updateRobotPose, this));

            RCLCPP_INFO(this->get_logger(), "Using TF-based pose lookup");
        } else {
            // Subscribe to /initialpose topic in manual mode
            initial_pose_sub_ = this->create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
                "/initialpose",
                rclcpp::QoS(10),
                std::bind(&NavigationNode::initialPoseCallback, this, std::placeholders::_1));

            RCLCPP_INFO(this->get_logger(), "Using manual pose from RViz");
        }

        // Subscriptions
        map_sub_ = this->create_subscription<nav_msgs::msg::OccupancyGrid>(
            "/map",
            rclcpp::QoS(rclcpp::KeepLast(1)).transient_local().reliable(),
            std::bind(&NavigationNode::mapCallback, this, std::placeholders::_1));

        goal_pose_sub_ = this->create_subscription<geometry_msgs::msg::PoseStamped>(
            "/goal_pose",
            rclcpp::QoS(10),
            std::bind(&NavigationNode::goalPoseCallback, this, std::placeholders::_1));
    }

private:
    // Subscriptions
    rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr map_sub_;
    rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr initial_pose_sub_;
    rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr goal_pose_sub_;

    // Publishers
    rclcpp::Publisher<mbot_interfaces::msg::Pose2DArray>::SharedPtr waypoints_pub_;
    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub_;
    rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr costmap_pub_;

    // Data
    nav_msgs::msg::OccupancyGrid::SharedPtr latest_map_;
    std::optional<geometry_msgs::msg::Pose2D> robot_pose_;
    std::optional<geometry_msgs::msg::Pose2D> goal_pose_;
    double goal_reached_threshold_ = 0.15;
    // Replan only if the robot strays farther than this from the current path.
    double replan_deviation_threshold_ = 0.15;
    // Last successfully published plan; empty when there is no active plan.
    mbot_interfaces::msg::Pose2DArray current_path_;

    // Planners
    Planner planner_;
    ObstacleDistanceGrid dist_grid_;

    // TF support
    std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
    std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

    // Configuration
    std::string pose_source_;  // "manual" or "tf"
    rclcpp::TimerBase::SharedPtr tf_update_timer_;

    // Subscribers callbacks
    void mapCallback(const nav_msgs::msg::OccupancyGrid::SharedPtr msg)
    {
        latest_map_ = msg;
        dist_grid_.computeDistFromMap(*msg);
        // RCLCPP_INFO(this->get_logger(), "Updated distance grid from map");
        publishCostmap(*msg);
    }

    // Publish the planner's view of the map. Uses the same cost function as A*:
    //   -1      unknown (A* never enters)
    //   100     closer than the inflation radius (A* never enters)
    //   0..99   soft proximity penalty, 0 = no extra cost
    // View in RViz with a Map display on /costmap, Color Scheme: costmap.
    // Note: relies on AStarPlanner::obstaclePenalty()/inflationRadius(); remove this
    // call if you switch Planner to one without them.
    void publishCostmap(const nav_msgs::msg::OccupancyGrid& map)
    {
        nav_msgs::msg::OccupancyGrid costmap;
        costmap.header = map.header;
        costmap.info = map.info;
        costmap.data.resize(map.data.size());

        const int width = dist_grid_.getWidth();
        const int height = dist_grid_.getHeight();
        for (int y = 0; y < height; ++y) {
            for (int x = 0; x < width; ++x) {
                int8_t& cell = costmap.data[y * width + x];
                if (dist_grid_.getOccupancy(x, y) < 0) {
                    cell = -1;
                    continue;
                }
                float d = dist_grid_.getDistance(x, y);
                if (d < planner_.inflationRadius()) {
                    cell = 100;
                } else {
                    cell = static_cast<int8_t>(std::lround(99.0f * planner_.obstaclePenalty(d)));
                }
            }
        }
        costmap_pub_->publish(costmap);
    }

    void initialPoseCallback(const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr msg)
    {
        // This callback is used for visualizing planned path, for testing only
        geometry_msgs::msg::Pose2D pose2d;
        pose2d.x     = msg->pose.pose.position.x;
        pose2d.y     = msg->pose.pose.position.y;
        pose2d.theta = yawFromQuaternion(msg->pose.pose.orientation);

        robot_pose_ = pose2d;
        RCLCPP_INFO(this->get_logger(), "Received initial pose: (%.2f, %.2f, %.2f)",
                    pose2d.x, pose2d.y, pose2d.theta);

        // If we already have a goal, replan
        if (goal_pose_) {
            planPath();
        }
    }

    void goalPoseCallback(const geometry_msgs::msg::PoseStamped::SharedPtr msg)
    {
        // Extract Pose2D from PoseStamped
        geometry_msgs::msg::Pose2D pose2d;
        pose2d.x     = msg->pose.position.x;
        pose2d.y     = msg->pose.position.y;
        pose2d.theta = yawFromQuaternion(msg->pose.orientation);

        goal_pose_ = pose2d;
        RCLCPP_INFO(this->get_logger(), "Received goal pose: (%.2f, %.2f, %.2f)",
                    pose2d.x, pose2d.y, pose2d.theta);

        // Plan path immediately if we have robot pose
        if (robot_pose_) {
            planPath();
        }
    }

    void updateRobotPose()
    {
        geometry_msgs::msg::Pose2D pose;
        try {
            geometry_msgs::msg::TransformStamped transform =
                tf_buffer_->lookupTransform("map", "base_footprint", tf2::TimePointZero);

            // Extract position
            pose.x     = transform.transform.translation.x;
            pose.y     = transform.transform.translation.y;
            pose.theta = yawFromQuaternion(transform.transform.rotation);
            robot_pose_ = pose;
        } catch (tf2::TransformException& ex) {
            RCLCPP_WARN(this->get_logger(), "Robot pose TF map->base_footprint look up error: %s", ex.what());
            return;
        }

        // Check if goal has been reached
        if (goal_pose_) {
            double dx = pose.x - goal_pose_->x;
            double dy = pose.y - goal_pose_->y;
            double dist = std::sqrt(dx * dx + dy * dy);
            if (dist <= goal_reached_threshold_) {
                RCLCPP_INFO(this->get_logger(), "Goal reached.");
                goal_pose_.reset();  // Clear goal so we stop checking
                current_path_.poses.clear();
            } else {
                // Don't replan on every tick: each new plan restarts the controller,
                // and a plan built from a slightly stale pose can make it turn back.
                // Only replan if the robot has drifted off the current path.
                double deviation = distanceToPath(pose.x, pose.y, current_path_);
                if (deviation > replan_deviation_threshold_) {
                    RCLCPP_INFO(this->get_logger(),
                                "Robot is %.2f m off the path; replanning", deviation);
                    planPath();
                }
            }
        }
    }

    // Shortest distance from (x, y) to the polyline through the path's waypoints.
    // Returns +infinity for an empty path so that "no plan" always triggers planning.
    static double distanceToPath(double x, double y, const mbot_interfaces::msg::Pose2DArray& path)
    {
        const auto& p = path.poses;
        if (p.empty()) return std::numeric_limits<double>::infinity();
        if (p.size() == 1) return std::hypot(x - p[0].x, y - p[0].y);

        double best = std::numeric_limits<double>::infinity();
        for (size_t i = 0; i + 1 < p.size(); ++i) {
            double ax = p[i].x, ay = p[i].y;
            double bx = p[i + 1].x, by = p[i + 1].y;
            double vx = bx - ax, vy = by - ay;
            double len2 = vx * vx + vy * vy;
            // Projection of (x, y) onto segment a-b, clamped to the segment
            double t = (len2 > 0.0) ? ((x - ax) * vx + (y - ay) * vy) / len2 : 0.0;
            t = std::clamp(t, 0.0, 1.0);
            best = std::min(best, std::hypot(x - (ax + t * vx), y - (ay + t * vy)));
        }
        return best;
    }

    // Planning
    void planPath()
    {
        if (!latest_map_) {
            RCLCPP_WARN(this->get_logger(), "No map available yet");
            return;
        }

        if (!robot_pose_ || !goal_pose_) {
            RCLCPP_WARN(this->get_logger(), "Missing robot_pose or goal_pose");
            return;
        }

        mbot_interfaces::msg::Pose2DArray path;
        bool success = planner_.planPath(dist_grid_, robot_pose_.value(), goal_pose_.value(), path);

        if (!success || path.poses.empty()) {
            RCLCPP_WARN(this->get_logger(),
                        "Failed to plan path from (%.2f, %.2f) to (%.2f, %.2f); dropping goal and stopping",
                        robot_pose_->x, robot_pose_->y, goal_pose_->x, goal_pose_->y);
            // Stop retrying the same unreachable goal every second, and tell the
            // controller to abandon any previous plan (empty waypoints = stop).
            goal_pose_.reset();
            current_path_.poses.clear();
            mbot_interfaces::msg::Pose2DArray empty;
            publishWaypoints(empty);
            publishPath(empty);  // clears the path shown in RViz
            return;
        }

        current_path_ = path;
        publishWaypoints(path);
        publishPath(path);
    }

    void publishWaypoints(const mbot_interfaces::msg::Pose2DArray& path)
    {
        waypoints_pub_->publish(path);
    }

    void publishPath(const mbot_interfaces::msg::Pose2DArray& path)
    {
        nav_msgs::msg::Path path_msg;
        path_msg.header.stamp = this->now();
        path_msg.header.frame_id = "map";

        for (const auto& pose2d : path.poses) {
            geometry_msgs::msg::PoseStamped pose_stamped;
            pose_stamped.header.stamp = this->now();
            pose_stamped.header.frame_id = "map";
            pose_stamped.pose.position.x = pose2d.x;
            pose_stamped.pose.position.y = pose2d.y;
            pose_stamped.pose.position.z = 0.0;
            pose_stamped.pose.orientation = quaternionFromYaw(pose2d.theta);

            path_msg.poses.push_back(pose_stamped);
        }

        path_pub_->publish(path_msg);
    }
};

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<NavigationNode>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
