#include <cmath>
#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/pose2_d.hpp"
#include "mbot_interfaces/msg/pose2_d_array.hpp"

class Event1Publisher : public rclcpp::Node {
public:
    Event1Publisher() : Node("event1_publisher") {
        pub_ = this->create_publisher<mbot_interfaces::msg::Pose2DArray>(
            "/waypoints", rclcpp::QoS(1).transient_local());

        const float FT_2_M = 0.3048;

        // Publish once — transient_local QoS delivers the cached message to any late-connecting subscriber
        mbot_interfaces::msg::Pose2DArray goal_array;
        // Event 1 path (start at origin facing +x; +y is to the robot's left / "up" in the diagram).
        // theta = heading the robot holds on arrival at each point (direction of travel into it),
        // except the final pose, which turns back to face +x as at the start.
        const double D = 2.0 * FT_2_M;  // 2 ft grid spacing
        goal_array.poses = {
            pose(1 * D, 0 * D, 0.0),       // right 2 ft
            pose(1 * D, 1 * D, M_PI_2),    // up 2 ft
            pose(2 * D, 1 * D, 0.0),       // right 2 ft
            pose(2 * D, 0 * D, -M_PI_2),   // down 2 ft
            pose(3 * D, 0 * D, 0.0),       // right 2 ft
            pose(3 * D, 2 * D, M_PI_2),    // up 4 ft
            pose(0 * D, 2 * D, M_PI),      // left 6 ft
            pose(0 * D, 0 * D, 0.0)        // down 4 ft back to start, then rotate to face +x
        };
        pub_->publish(goal_array);
        RCLCPP_INFO(this->get_logger(), "Published event 1 trajectory with %zu poses.", goal_array.poses.size());
    }

private:
    rclcpp::Publisher<mbot_interfaces::msg::Pose2DArray>::SharedPtr pub_;

    static geometry_msgs::msg::Pose2D pose(double x, double y, double theta) {
        geometry_msgs::msg::Pose2D p;
        p.x = x;
        p.y = y;
        p.theta = theta;
        return p;
    }
};

int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<Event1Publisher>());
    rclcpp::shutdown();
    return 0;
}