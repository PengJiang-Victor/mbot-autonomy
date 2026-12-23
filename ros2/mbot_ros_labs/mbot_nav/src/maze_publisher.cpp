#include <cmath>
#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/pose2_d.hpp"
#include "mbot_interfaces/msg/pose2_d_array.hpp"

class SquarePublisher : public rclcpp::Node {
public:
    SquarePublisher() : Node("maze_publisher") {
        pub_ = this->create_publisher<mbot_interfaces::msg::Pose2DArray>(
            "/waypoints", rclcpp::QoS(1).transient_local());

        // Publish once — transient_local QoS delivers the cached message to any late-connecting subscriber
        mbot_interfaces::msg::Pose2DArray goal_array;
        goal_array.poses = {
            pose(0.61, 0.0, 0.0),
            pose(0.61, -0.61, -M_PI_2),
            pose(1.22, -0.61, 0.0),
            pose(1.22, 0.61, M_PI_2),
            pose(1.83, 0.61, 0.0),
            pose(1.83, -0.61, -M_PI_2),
            pose(2.44, -0.61, 0.0),
            pose(2.44, 0.0, M_PI_2),
            pose(3.05, 0.0, 0),
            // Back the same way. theta = direction of travel into each point (as above),
            // so the robot turns 180 deg at (3.05, 0) and ends at the start facing -x.
            pose(2.44, 0.0, M_PI),
            pose(2.44, -0.61, -M_PI_2),
            pose(1.83, -0.61, M_PI),
            pose(1.83, 0.61, M_PI_2),
            pose(1.22, 0.61, M_PI),
            pose(1.22, -0.61, -M_PI_2),
            pose(0.61, -0.61, M_PI),
            pose(0.61, 0.0, M_PI_2),
            pose(0.0, 0.0, M_PI)
        };
        pub_->publish(goal_array);
        RCLCPP_INFO(this->get_logger(), "Published square trajectory with %zu poses.", goal_array.poses.size());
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
    rclcpp::spin(std::make_shared<SquarePublisher>());
    rclcpp::shutdown();
    return 0;
}