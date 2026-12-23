#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <mbot_interfaces/msg/pose2_d_array.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <chrono>
#include <string>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/u_int32.hpp>

// The controller is chosen at startup with the `controller` parameter:
//   rtr           rotate-translate-rotate, stops at every waypoint (default; rtr.* params)
//   pure_pursuit  drives the waypoints as one path without stopping (pp.* params)
#include "controllers/rtr_controller.hpp"
#include "controllers/pure_pursuit_controller.hpp"

class ControllerNode : public rclcpp::Node
{
public:
    ControllerNode() : Node("controller_node")
    {
        this->declare_parameter<bool>("use_localization", false);
        use_localization_ = this->get_parameter("use_localization").as_bool();

        const std::string which = declare_parameter<std::string>("controller", "rtr");
        if (which == "pure_pursuit" || which == "pp") {
            use_pp_ = true;
        } else if (which != "rtr") {
            RCLCPP_ERROR(get_logger(), "Unknown controller '%s' (rtr | pure_pursuit), using rtr", which.c_str());
        }
        RCLCPP_INFO(get_logger(), "Controller: %s", use_pp_ ? "pure_pursuit" : "rtr");
        declareControllerParams();

        // Always read /gyrodom for body velocity; in odometry mode it also provides the pose.
        odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
            "/gyrodom", rclcpp::SensorDataQoS(),
            [this](const nav_msgs::msg::Odometry::SharedPtr msg) {
                current_vx_ = msg->twist.twist.linear.x;
                if (!use_localization_) {
                    current_x_     = msg->pose.pose.position.x;
                    current_y_     = msg->pose.pose.position.y;
                    current_theta_ = yawFromQuaternion(msg->pose.pose.orientation);
                }
            });

        if (use_localization_) {
            RCLCPP_INFO(get_logger(), "Using LOCALIZATION mode (pose from TF map->base_footprint, vx from /gyrodom)");
            tf_buffer_   = std::make_shared<tf2_ros::Buffer>(this->get_clock());
            tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
        } else {
            RCLCPP_INFO(get_logger(), "Using ODOMETRY mode (/gyrodom topic)");
        }

        waypoints_sub_ = create_subscription<mbot_interfaces::msg::Pose2DArray>(
            "/waypoints", rclcpp::QoS(1).transient_local(),
            [this](const mbot_interfaces::msg::Pose2DArray::SharedPtr msg) {
                setPlan(msg->poses);
                RCLCPP_INFO(get_logger(), "Received %zu waypoints", msg->poses.size());
            });

        cmd_vel_pub_ = create_publisher<geometry_msgs::msg::Twist>("/cmd_vel", 10);

        // /controller/enable (latched): false = stop publishing /cmd_vel and drop the plan,
        // so another node can drive directly (e.g. mbot_patrol during global localization,
        // when the map pose is still jumping). Enabled by default.
        enable_sub_ = create_subscription<std_msgs::msg::Bool>(
            "/controller/enable", rclcpp::QoS(1).transient_local(),
            [this](const std_msgs::msg::Bool::SharedPtr msg) {
                if (msg->data == enabled_) return;
                enabled_ = msg->data;
                if (!enabled_) {
                    setPlan({});
                }
                RCLCPP_INFO(get_logger(), "Controller %s", enabled_ ? "ENABLED" : "DISABLED (not publishing /cmd_vel)");
            });

        // /controller/spin_at_waypoints (latched): true = spin 360 deg in place at every
        // waypoint (exploration_node turns it on while exploring). Off by default.
        spin_sub_ = create_subscription<std_msgs::msg::Bool>(
            "/controller/spin_at_waypoints", rclcpp::QoS(1).transient_local(),
            [this](const std_msgs::msg::Bool::SharedPtr msg) {
                if (msg->data == rtr_.spinAtWaypoints()) return;
                if (use_pp_) {
                    RCLCPP_WARN(get_logger(), "Spin at waypoints: not supported by pure_pursuit, ignored");
                    return;
                }
                rtr_.setSpinAtWaypoints(msg->data);
                RCLCPP_INFO(get_logger(), "Spin at waypoints %s", msg->data ? "ON" : "OFF");
            });

        // /controller/spin_request (latched, sequence number): spin 360 deg in place now,
        // if idle (exploration_node asks for this at its start). Each number is done once.
        spin_request_sub_ = create_subscription<std_msgs::msg::UInt32>(
            "/controller/spin_request", rclcpp::QoS(1).transient_local(),
            [this](const std_msgs::msg::UInt32::SharedPtr msg) {
                if (msg->data <= last_spin_request_) return;
                last_spin_request_ = msg->data;
                if (!enabled_) {
                    RCLCPP_WARN(get_logger(), "Spin request #%u ignored: controller disabled", msg->data);
                } else if (use_pp_) {
                    RCLCPP_WARN(get_logger(), "Spin request #%u ignored: not supported by pure_pursuit", msg->data);
                } else if (!rtr_.spinInPlace()) {
                    RCLCPP_WARN(get_logger(), "Spin request #%u ignored: following a plan", msg->data);
                }
            });

        // /controller/idle (latched): true when there is no plan left to follow (all
        // waypoints reached, spins included). Published when it changes.
        idle_pub_ = create_publisher<std_msgs::msg::Bool>(
            "/controller/idle", rclcpp::QoS(1).transient_local());

        timer_ = create_wall_timer(std::chrono::milliseconds(50), [this]() { timerCallback(); });

        RCLCPP_INFO(get_logger(), "ControllerNode initialized");
    }

private:
    bool   use_localization_{false};
    double current_x_{0}, current_y_{0}, current_theta_{0};
    double current_vx_{0};

    bool use_pp_{false};
    RTRController rtr_;
    PurePursuitController pp_;

    void setPlan(const std::vector<geometry_msgs::msg::Pose2D>& poses)
    {
        if (use_pp_) pp_.setPlan(poses, current_x_, current_y_, current_theta_);
        else         rtr_.setPlan(poses, current_x_, current_y_, current_theta_);
    }
    bool controllerActive() const { return use_pp_ ? pp_.active() : rtr_.active(); }

    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr            odom_sub_;
    rclcpp::Subscription<mbot_interfaces::msg::Pose2DArray>::SharedPtr  waypoints_sub_;
    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr             cmd_vel_pub_;
    rclcpp::TimerBase::SharedPtr                                        timer_;
    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr                enable_sub_;
    bool enabled_{true};
    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr spin_sub_;
    rclcpp::Subscription<std_msgs::msg::UInt32>::SharedPtr spin_request_sub_;
    uint32_t last_spin_request_{0};
    rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr    idle_pub_;
    int last_idle_{-1};   // -1 = not published yet

    std::shared_ptr<tf2_ros::Buffer>            tf_buffer_;
    std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

    OnSetParametersCallbackHandle::SharedPtr param_cb_handle_;

    // Expose the controller's tunables as ROS parameters (rtr.* or pp.*, for the
    // controller in use), and apply changes made at runtime with
    // `ros2 param set /controller_node rtr.<name> <value>` (or pp.<name>).
    void declareControllerParams()
    {
        if (use_pp_) {
            const PurePursuitController::Params d;  // defaults
            PurePursuitController::Params p;
            p.max_lin_vel    = declare_parameter("pp.max_lin_vel",    d.max_lin_vel);
            p.max_ang_vel    = declare_parameter("pp.max_ang_vel",    d.max_ang_vel);
            p.max_lin_accel  = declare_parameter("pp.max_lin_accel",  d.max_lin_accel);
            p.max_lin_decel  = declare_parameter("pp.max_lin_decel",  d.max_lin_decel);
            p.plan_lin_decel = declare_parameter("pp.plan_lin_decel", d.plan_lin_decel);
            p.lookahead_min  = declare_parameter("pp.lookahead_min",  d.lookahead_min);
            p.lookahead_max  = declare_parameter("pp.lookahead_max",  d.lookahead_max);
            p.lookahead_time = declare_parameter("pp.lookahead_time", d.lookahead_time);
            p.max_lat_accel  = declare_parameter("pp.max_lat_accel",  d.max_lat_accel);
            p.max_wheel_vel  = declare_parameter("pp.max_wheel_vel",  d.max_wheel_vel);
            p.goal_tol       = declare_parameter("pp.goal_tol",       d.goal_tol);
            p.heading_tol    = declare_parameter("pp.heading_tol",    d.heading_tol);
            p.latency        = declare_parameter("pp.latency",        d.latency);
            std::string why;
            if (!validPP(p, why)) {
                RCLCPP_ERROR(get_logger(), "Bad pp.* parameters (%s), using the defaults", why.c_str());
                p = d;
            }
            pp_.setParams(p);
        } else {
            const RTRController::Params d;  // defaults
            RTRController::Params p;
            p.max_lin_vel    = declare_parameter("rtr.max_lin_vel",    d.max_lin_vel);
            p.max_ang_vel    = declare_parameter("rtr.max_ang_vel",    d.max_ang_vel);
            p.max_lin_accel  = declare_parameter("rtr.max_lin_accel",  d.max_lin_accel);
            p.max_lin_decel  = declare_parameter("rtr.max_lin_decel",  d.max_lin_decel);
            p.plan_lin_decel = declare_parameter("rtr.plan_lin_decel", d.plan_lin_decel);
            p.spin_vel       = declare_parameter("rtr.spin_vel",       d.spin_vel);
            p.spin_step      = declare_parameter("rtr.spin_step",      d.spin_step);
            p.spin_pause     = declare_parameter("rtr.spin_pause",     d.spin_pause);
            rtr_.setParams(p);
        }
        logControllerParams();

        param_cb_handle_ = add_on_set_parameters_callback(
            [this](const std::vector<rclcpp::Parameter>& params) {
                rcl_interfaces::msg::SetParametersResult result;
                result.successful = true;
                if (use_pp_) {
                    PurePursuitController::Params p = pp_.params();
                    bool ours = false;
                    for (const auto& param : params) {
                        const std::string& n = param.get_name();
                        if (n.rfind("pp.", 0) != 0) continue;  // not ours
                        ours = true;
                        const double v = param.as_double();
                        if      (n == "pp.max_lin_vel")    p.max_lin_vel    = v;
                        else if (n == "pp.max_ang_vel")    p.max_ang_vel    = v;
                        else if (n == "pp.max_lin_accel")  p.max_lin_accel  = v;
                        else if (n == "pp.max_lin_decel")  p.max_lin_decel  = v;
                        else if (n == "pp.plan_lin_decel") p.plan_lin_decel = v;
                        else if (n == "pp.lookahead_min")  p.lookahead_min  = v;
                        else if (n == "pp.lookahead_max")  p.lookahead_max  = v;
                        else if (n == "pp.lookahead_time") p.lookahead_time = v;
                        else if (n == "pp.max_lat_accel")  p.max_lat_accel  = v;
                        else if (n == "pp.max_wheel_vel")  p.max_wheel_vel  = v;
                        else if (n == "pp.goal_tol")       p.goal_tol       = v;
                        else if (n == "pp.heading_tol")    p.heading_tol    = v;
                        else if (n == "pp.latency")        p.latency        = v;
                    }
                    if (!ours) return result;
                    std::string why;
                    if (!validPP(p, why)) {
                        result.successful = false;
                        result.reason = why;
                        return result;
                    }
                    pp_.setParams(p);
                } else {
                    RTRController::Params p = rtr_.params();
                    bool ours = false;
                    for (const auto& param : params) {
                        const std::string& n = param.get_name();
                        if (n.rfind("rtr.", 0) != 0) continue;  // not ours
                        ours = true;
                        const double v = param.as_double();
                        if (v <= 0.0) {
                            result.successful = false;
                            result.reason = n + " must be > 0";
                            return result;
                        }
                        if      (n == "rtr.max_lin_vel")    p.max_lin_vel    = v;
                        else if (n == "rtr.max_ang_vel")    p.max_ang_vel    = v;
                        else if (n == "rtr.max_lin_accel")  p.max_lin_accel  = v;
                        else if (n == "rtr.max_lin_decel")  p.max_lin_decel  = v;
                        else if (n == "rtr.plan_lin_decel") p.plan_lin_decel = v;
                        else if (n == "rtr.spin_vel")       p.spin_vel       = v;
                        else if (n == "rtr.spin_step")      p.spin_step      = v;
                        else if (n == "rtr.spin_pause")     p.spin_pause     = v;
                    }
                    if (!ours) return result;
                    rtr_.setParams(p);
                }
                logControllerParams();
                return result;
            });
    }

    static bool validPP(const PurePursuitController::Params& p, std::string& why)
    {
        if (p.max_lin_vel <= 0 || p.max_ang_vel <= 0 || p.max_lin_accel <= 0 || p.max_lin_decel <= 0 ||
            p.plan_lin_decel <= 0 || p.lookahead_min <= 0 || p.lookahead_time <= 0 ||
            p.max_lat_accel <= 0 || p.max_wheel_vel <= 0 || p.goal_tol <= 0 || p.heading_tol <= 0) {
            why = "limits, lookaheads and tolerances must be > 0";
            return false;
        }
        if (p.lookahead_max < p.lookahead_min) { why = "pp.lookahead_max < pp.lookahead_min"; return false; }
        if (p.latency < 0.0 || p.latency > 0.5) { why = "pp.latency must be 0..0.5 s"; return false; }
        return true;
    }

    void logControllerParams() const
    {
        if (use_pp_) {
            const auto& p = pp_.params();
            RCLCPP_INFO(get_logger(),
                "Pure pursuit params: max_lin_vel %.2f m/s, max_ang_vel %.2f rad/s, max_lin_accel %.2f, "
                "max_lin_decel %.2f, plan_lin_decel %.2f m/s^2, lookahead %.2f-%.2f m (%.2f s), "
                "max_lat_accel %.2f m/s^2, max_wheel_vel %.2f m/s, goal_tol %.3f m, heading_tol %.3f rad, "
                "latency %.2f s",
                p.max_lin_vel, p.max_ang_vel, p.max_lin_accel, p.max_lin_decel, p.plan_lin_decel,
                p.lookahead_min, p.lookahead_max, p.lookahead_time, p.max_lat_accel, p.max_wheel_vel,
                p.goal_tol, p.heading_tol, p.latency);
        } else {
            const auto& p = rtr_.params();
            RCLCPP_INFO(get_logger(),
                "RTR params: max_lin_vel %.2f m/s, max_ang_vel %.2f rad/s, "
                "max_lin_accel %.2f, max_lin_decel %.2f, plan_lin_decel %.2f m/s^2, spin_vel %.2f rad/s, "
                "spin_step %.0f deg, spin_pause %.1f s",
                p.max_lin_vel, p.max_ang_vel, p.max_lin_accel, p.max_lin_decel, p.plan_lin_decel,
                p.spin_vel, p.spin_step * 180.0 / M_PI, p.spin_pause);
        }
    }

    void publishIdle()
    {
        const int idle = controllerActive() ? 0 : 1;
        if (idle == last_idle_) return;
        last_idle_ = idle;
        std_msgs::msg::Bool msg;
        msg.data = (idle == 1);
        idle_pub_->publish(msg);
    }

    void timerCallback()
    {
        publishIdle();
        if (!enabled_) return;   // someone else is driving
        if (use_localization_) {
            try {
                // Look up the two halves separately, each at its newest time, and compose.
                // A single map->base_footprint lookup at Time(0) is limited to the stamp of
                // the last map->odom from SLAM, i.e. one scan + processing old (~0.2-0.4 s:
                // 4-5 cm of overshoot at the waypoints in event1_fast_v4p1). map->odom
                // changes slowly, so carrying it forward with fresh odometry (~38 Hz) is
                // accurate and leaves only the odometry latency.
                const auto map_odom  = tf_buffer_->lookupTransform("map", "odom", rclcpp::Time(0));
                const auto odom_base = tf_buffer_->lookupTransform("odom", "base_footprint", rclcpp::Time(0));
                tf2::Transform t_map_odom, t_odom_base;
                tf2::fromMsg(map_odom.transform, t_map_odom);
                tf2::fromMsg(odom_base.transform, t_odom_base);
                const tf2::Transform t_map_base = t_map_odom * t_odom_base;
                current_x_     = t_map_base.getOrigin().x();
                current_y_     = t_map_base.getOrigin().y();
                current_theta_ = yawFromQuaternion(tf2::toMsg(t_map_base.getRotation()));
            } catch (tf2::TransformException& ex) {
                RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 1000,
                    "Cannot get map->base_footprint: %s", ex.what());
                return;
            }
        }

        auto cmd = use_pp_ ? pp_.computeVelocityCommands(current_x_, current_y_, current_theta_, current_vx_)
                           : rtr_.computeVelocityCommands(current_x_, current_y_, current_theta_, current_vx_);
        cmd_vel_pub_->publish(cmd);
    }

};

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<ControllerNode>());
    rclcpp::shutdown();
    return 0;
}
