#include "rclcpp/rclcpp.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "geometry_msgs/msg/pose2_d.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "visualization_msgs/msg/marker_array.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/u_int32.hpp"
#include <tf2_ros/transform_listener.h>
#include <tf2_ros/buffer.h>
#include <tf2/exceptions.h>
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

#include "frontier_explorer.hpp"
#include "obstacle_distance_grid.hpp"
#include "utils.hpp"

#include <memory>
#include <optional>
#include <cmath>

class ExplorationNode : public rclcpp::Node
{
public:
    ExplorationNode()
    : Node("exploration_node")
    {
        // look_around: at the start and at every frontier goal, ask a look-around helper
        //   (mbot_patrol tag_sweep) to point the camera at nearby unseen walls, and wait
        //   for it (/look_around/request -> /look_around/done, matched by sequence number).
        // return_home: when exploration is done, drive back to the origin (true) or just
        //   publish /exploration_done and stop (false, e.g. when a tag sweep runs next).
        look_around_         = this->declare_parameter<bool>("look_around", false);
        return_home_         = this->declare_parameter<bool>("return_home", true);
        look_around_timeout_ = this->declare_parameter<double>("look_around_timeout", 30.0);
        // spin_at_waypoints: while exploring, the controller spins 360 deg in place at every
        //   frontier goal (the last waypoint of each plan; not at the corners on the way)
        //   (/controller/spin_at_waypoints, latched).
        //   At a frontier goal this node waits for the controller to finish (/controller/idle)
        //   before choosing the next frontier, so the spin is not cut short and the choice
        //   uses what the spin revealed. Turned off again when exploration is done.
        //   Also one spin at the start position (/controller/spin_request) before the
        //   first frontier is chosen.
        spin_at_waypoints_ = this->declare_parameter<bool>("spin_at_waypoints", false);
        spin_wait_timeout_ = this->declare_parameter<double>("spin_wait_timeout", 45.0);  // a stepped spin takes ~19 s

        // Publishers
        goal_pub_ = this->create_publisher<geometry_msgs::msg::PoseStamped>("/goal_pose", 10);
        done_pub_ = this->create_publisher<std_msgs::msg::Bool>(
            "/exploration_done", rclcpp::QoS(1).transient_local());
        // Latched: tag_sweep (Python) starts a few seconds after this node, so without it
        // look-around #1 at the start is published before anyone listens and is lost
        // (exploration then sits out look_around_timeout). tag_sweep subscribes latched too.
        look_request_pub_ = this->create_publisher<std_msgs::msg::UInt32>(
            "/look_around/request", rclcpp::QoS(1).transient_local().reliable());
        look_done_sub_ = this->create_subscription<std_msgs::msg::UInt32>(
            "/look_around/done", 10,
            [this](const std_msgs::msg::UInt32::SharedPtr msg) { look_done_seq_ = msg->data; });
        {
            std_msgs::msg::Bool done;
            done.data = false;
            done_pub_->publish(done);
        }
        frontier_pub_ = this->create_publisher<visualization_msgs::msg::MarkerArray>("/frontiers", 10);

        spin_pub_ = this->create_publisher<std_msgs::msg::Bool>(
            "/controller/spin_at_waypoints", rclcpp::QoS(1).transient_local());
        spin_request_pub_ = this->create_publisher<std_msgs::msg::UInt32>(
            "/controller/spin_request", rclcpp::QoS(1).transient_local());
        idle_sub_ = this->create_subscription<std_msgs::msg::Bool>(
            "/controller/idle", rclcpp::QoS(1).transient_local(),
            [this](const std_msgs::msg::Bool::SharedPtr msg) { controller_idle_ = msg->data; });
        if (spin_at_waypoints_) {
            setControllerSpin(true);
            if (look_around_) {
                RCLCPP_INFO(this->get_logger(),
                            "spin_at_waypoints is on: no look-around at the start and frontier goals (the spins cover it)");
            }
        }

        // Subscriptions
        map_sub_ = this->create_subscription<nav_msgs::msg::OccupancyGrid>(
            "/map",
            rclcpp::QoS(rclcpp::KeepLast(1)).transient_local().reliable(),
            std::bind(&ExplorationNode::mapCallback, this, std::placeholders::_1));

        // Timer to run frontier selection
        timer_ = this->create_wall_timer(
            std::chrono::duration<double>(1.0),
            std::bind(&ExplorationNode::timerCallback, this));

        tf_buffer_   = std::make_unique<tf2_ros::Buffer>(this->get_clock());
        tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
    }

private:
    // Subscriptions
    rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr map_sub_;

    // Timer for periodic frontier selection
    rclcpp::TimerBase::SharedPtr timer_;

    // Publishers
    rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr goal_pub_;
    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr frontier_pub_;
    rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr done_pub_;
    rclcpp::Publisher<std_msgs::msg::UInt32>::SharedPtr look_request_pub_;
    rclcpp::Subscription<std_msgs::msg::UInt32>::SharedPtr look_done_sub_;
    rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr spin_pub_;
    rclcpp::Publisher<std_msgs::msg::UInt32>::SharedPtr spin_request_pub_;
    uint32_t spin_request_seq_ = 0;
    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr idle_sub_;

    // Spin at waypoints (see constructor)
    bool spin_at_waypoints_ = false;
    double spin_wait_timeout_ = 45.0;
    bool controller_idle_ = false;
    bool waiting_spin_ = false;
    rclcpp::Time spin_wait_start_;

    void setControllerSpin(bool on)
    {
        std_msgs::msg::Bool msg;
        msg.data = on;
        spin_pub_->publish(msg);
        RCLCPP_INFO(this->get_logger(), "Controller spin at waypoints %s", on ? "ON" : "OFF");
    }

    // Look-around handshake / end-of-exploration behaviour
    bool look_around_ = false;
    bool return_home_ = true;
    double look_around_timeout_ = 30.0;
    uint32_t look_seq_ = 0;          // last request sent
    uint32_t look_done_seq_ = 0;     // last request completed (from the helper)
    bool waiting_look_ = false;
    rclcpp::Time look_start_;
    bool finished_ = false;          // exploration done and return_home_ == false

    void requestLookAround()
    {
        if (!look_around_) return;
        std_msgs::msg::UInt32 msg;
        msg.data = ++look_seq_;
        look_request_pub_->publish(msg);
        waiting_look_ = true;
        look_start_ = this->now();
        RCLCPP_INFO(this->get_logger(), "Look-around #%u requested", look_seq_);
    }

    // Data
    nav_msgs::msg::OccupancyGrid::SharedPtr latest_map_;
    std::optional<geometry_msgs::msg::Pose2D> current_goal_;

    // Frontier detection
    FrontierExplorer frontier_explorer_;
    ObstacleDistanceGrid dist_grid_;

    // TF support
    std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
    std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

    // Exploration state
    std::optional<geometry_msgs::msg::Pose2D> origin_pose_;
    bool is_returning_ = false;
    int no_frontier_count_ = 0;       // Counter for consecutive "no frontier" results
    int no_frontier_retry_ = 10;      // Give it N retries before returning to origin
    double goal_reached_threshold_ = 0.15;

    void mapCallback(const nav_msgs::msg::OccupancyGrid::SharedPtr msg)
    {
        latest_map_ = msg;
        dist_grid_.computeDistFromMap(*msg);
    }

    void timerCallback()
    {
        if (!latest_map_) {
            RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000, "Waiting for map...");
            return;
        }

        geometry_msgs::msg::Pose2D robot_pose;
        try {
            geometry_msgs::msg::TransformStamped tf = tf_buffer_->lookupTransform(
                "map", "base_footprint", tf2::TimePointZero);

            robot_pose.x     = tf.transform.translation.x;
            robot_pose.y     = tf.transform.translation.y;
            robot_pose.theta = yawFromQuaternion(tf.transform.rotation);
        } catch (tf2::TransformException& ex) {
            RCLCPP_WARN(this->get_logger(), "TF lookup failed: %s", ex.what());
            return;
        }

        publishFrontierMarkers(robot_pose);

        if (finished_) return;

        // Wait for the controller to finish the frontier goal, spin included (or time out)
        if (waiting_spin_) {
            if (controller_idle_) {
                waiting_spin_ = false;
            } else if ((this->now() - spin_wait_start_).seconds() > spin_wait_timeout_) {
                RCLCPP_WARN(this->get_logger(), "Controller still busy after %.0f s; continuing",
                            spin_wait_timeout_);
                waiting_spin_ = false;
            } else {
                return;
            }
        }

        // Wait for a pending look-around to finish (or time out)
        if (waiting_look_) {
            if (look_done_seq_ >= look_seq_) {
                waiting_look_ = false;
            } else if ((this->now() - look_start_).seconds() > look_around_timeout_) {
                RCLCPP_WARN(this->get_logger(), "Look-around #%u timed out; continuing", look_seq_);
                waiting_look_ = false;
            } else {
                return;
            }
        }

        // Latch origin on first successful pose
        if (!origin_pose_) {
            origin_pose_ = robot_pose;
            RCLCPP_INFO(this->get_logger(), "Origin: (%.2f, %.2f)", origin_pose_->x, origin_pose_->y);
            if (spin_at_waypoints_) {
                // One spin at the start, then wait for it like a frontier-goal spin
                std_msgs::msg::UInt32 req;
                req.data = ++spin_request_seq_;
                spin_request_pub_->publish(req);
                controller_idle_ = false;   // set true again by the controller once it is done
                waiting_spin_ = true;
                spin_wait_start_ = this->now();
                RCLCPP_INFO(this->get_logger(), "Spin at the start position requested");
                return;
            }
            requestLookAround();
            return;
        }

        // Check if current goal was reached
        if (current_goal_) {
            double dx = robot_pose.x - current_goal_->x;
            double dy = robot_pose.y - current_goal_->y;
            if (std::sqrt(dx * dx + dy * dy) <= goal_reached_threshold_) {
                RCLCPP_INFO(this->get_logger(), "Goal reached.");
                current_goal_.reset();
                if (spin_at_waypoints_ && !is_returning_) {
                    // The controller is still on its last few cm; let it arrive and spin
                    waiting_spin_ = true;
                    spin_wait_start_ = this->now();
                    return;
                }
                if (look_around_ && !is_returning_) {
                    requestLookAround();
                    return;
                }
            } else {
                return;  // Still navigating — navigation_node replans on its own timer
            }
        }

        // Return to origin once exploration is done
        if (is_returning_) {
            double dx = robot_pose.x - origin_pose_->x;
            double dy = robot_pose.y - origin_pose_->y;
            if (std::sqrt(dx * dx + dy * dy) <= goal_reached_threshold_) {
                RCLCPP_INFO(this->get_logger(), "Returned to origin. Exploration complete.");
            }
            return;
        }

        // Select the next frontier goal
        auto goal = frontier_explorer_.selectGoal(robot_pose, dist_grid_);
        if (!goal) {
            no_frontier_count_++;
            RCLCPP_WARN(this->get_logger(), "No frontier found (%d/%d).",
                        no_frontier_count_, no_frontier_retry_);
            if (no_frontier_count_ >= no_frontier_retry_ && !return_home_) {
                RCLCPP_INFO(this->get_logger(), "Exploration done. Publishing /exploration_done (return_home is false).");
                std_msgs::msg::Bool done;
                done.data = true;
                done_pub_->publish(done);
                finished_ = true;
                if (spin_at_waypoints_) setControllerSpin(false);
                return;
            }
            if (no_frontier_count_ >= no_frontier_retry_) {
                RCLCPP_INFO(this->get_logger(), "Exploration done. Returning to origin.");
                if (spin_at_waypoints_) setControllerSpin(false);
                current_goal_    = origin_pose_.value();
                is_returning_    = true;
                no_frontier_count_ = 0;
                publishGoal(current_goal_.value());
            }
            return;
        }

        no_frontier_count_ = 0;
        current_goal_ = goal.value();
        RCLCPP_INFO(this->get_logger(), "New goal: (%.2f, %.2f)",
                    current_goal_->x, current_goal_->y);
        publishGoal(current_goal_.value());
    }

    // Visualization (/frontiers, MarkerArray in the map frame):
    //   id 0 "frontier_cells"    yellow points  - every frontier cell
    //   id 1 "frontier_clusters" cyan spheres   - one point per cluster (goal candidates)
    //   id 2 "frontier_goal"     red sphere     - the goal currently being driven to
    void publishFrontierMarkers(const geometry_msgs::msg::Pose2D& robot_pose)
    {
        std::vector<geometry_msgs::msg::Point> cells, clusters;
        frontier_explorer_.computeFrontiers(robot_pose, dist_grid_, cells, clusters);

        auto make = [this](int id, const char* ns, int type, double size,
                           float r, float g, float b) {
            visualization_msgs::msg::Marker m;
            m.header.frame_id = "map";
            m.header.stamp = this->now();
            m.ns = ns;
            m.id = id;
            m.type = type;
            m.action = visualization_msgs::msg::Marker::ADD;
            m.pose.orientation.w = 1.0;
            m.scale.x = m.scale.y = m.scale.z = size;
            m.color.r = r; m.color.g = g; m.color.b = b; m.color.a = 1.0f;
            return m;
        };

        visualization_msgs::msg::MarkerArray arr;
        auto pts = make(0, "frontier_cells", visualization_msgs::msg::Marker::POINTS, 0.02, 1.0f, 0.85f, 0.0f);
        pts.points = cells;
        auto cl = make(1, "frontier_clusters", visualization_msgs::msg::Marker::SPHERE_LIST, 0.08, 0.0f, 0.9f, 1.0f);
        cl.points = clusters;
        auto goal = make(2, "frontier_goal", visualization_msgs::msg::Marker::SPHERE, 0.12, 1.0f, 0.1f, 0.1f);
        if (current_goal_) {
            goal.pose.position.x = current_goal_->x;
            goal.pose.position.y = current_goal_->y;
        }
        // Empty point lists / no goal: delete instead of drawing nothing (RViz warns on empty lists)
        if (pts.points.empty()) pts.action = visualization_msgs::msg::Marker::DELETE;
        if (cl.points.empty())  cl.action  = visualization_msgs::msg::Marker::DELETE;
        if (!current_goal_)     goal.action = visualization_msgs::msg::Marker::DELETE;
        arr.markers = {pts, cl, goal};
        frontier_pub_->publish(arr);
    }

    void publishGoal(const geometry_msgs::msg::Pose2D& goal)
    {
        geometry_msgs::msg::PoseStamped msg;
        msg.header.stamp    = this->now();
        msg.header.frame_id = "map";
        msg.pose.position.x = goal.x;
        msg.pose.position.y = goal.y;
        msg.pose.position.z = 0.0;
        msg.pose.orientation = quaternionFromYaw(goal.theta);
        goal_pub_->publish(msg);
    }
};

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<ExplorationNode>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
