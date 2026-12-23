#pragma once

#include <geometry_msgs/msg/twist.hpp>
#include <geometry_msgs/msg/pose2_d.hpp>
#include <cmath>
#include <vector>
#include "utils.hpp"  // wrapToPi

// Pure Pursuit controller: follows the waypoints as one polyline without stopping at
// the corners, steering toward a point a lookahead distance further along the path.
// It rounds every corner (the closer it passes a waypoint, the slower it must turn),
// stops at the LAST waypoint, then turns to that waypoint's heading. The headings of
// the other waypoints are ignored.
//
// Speed: max_lin_vel on the straights, slowed before each corner (to the speed its
// curve allows: max_lat_accel, max_ang_vel, max_wheel_vel) and before the goal, both
// planned with plan_lin_decel. Call computeVelocityCommands() at 20 Hz (every 50 ms).
class PurePursuitController
{
public:
    struct Params {
        double max_lin_vel    = 0.5;   // m/s    cap on forward speed
        double max_ang_vel    = 2.0;   // rad/s  cap on turn rate
        double max_lin_accel  = 0.5;   // m/s^2  ramp-up limit
        double max_lin_decel  = 2.0;   // m/s^2  ramp-down limit (also the final brake)
        double plan_lin_decel = 0.4;   // m/s^2  decel assumed when planning the slow-down
                                       //        before a corner and the stop at the goal
        double lookahead_min  = 0.10;  // m      lookahead at low speed (sets how close
                                       //        the robot passes the corners)
        double lookahead_max  = 0.30;  // m      lookahead at high speed
        double lookahead_time = 0.6;   // s      lookahead = lookahead_time * speed, clamped.
                                       //        0.4 made the steering oscillate at corners
                                       //        in simulation with a slow robot response
        double max_lat_accel  = 1.0;   // m/s^2  sideways acceleration allowed in a curve
        double max_wheel_vel  = 0.6;   // m/s    cap on either wheel (speed + 0.085 m * turn
                                       //        rate); speed and turn rate are scaled
                                       //        down together, so the curve is kept
        double goal_tol       = 0.02;  // m      stop within this of the last waypoint
        double heading_tol    = 0.05;  // rad    final heading tolerance
        double latency        = 0.15;  // s      the pose is predicted this far ahead with
                                       //        the last command (motor response + pose
                                       //        delay); 0 = off
    };

    PurePursuitController() = default;
    explicit PurePursuitController(const Params& params) : params_(params) {}

    void setParams(const Params& params) { params_ = params; }
    const Params& params() const { return params_; }

    // Load the whole path. The robot's current position becomes the path's first point.
    // An empty list stops the robot.
    void setPlan(const std::vector<geometry_msgs::msg::Pose2D>& waypoints,
                 double current_x, double current_y, double current_theta);

    // cmd_vel for the current pose; zero twist when there is no plan.
    geometry_msgs::msg::Twist computeVelocityCommands(double x, double y, double theta, double vx);

    // True while following a plan (including the final turn); false when idle.
    bool active() const { return state_ != State::Idle; }

    // Spinning is an RTR feature (exploration); Pure Pursuit does not spin.
    void setSpinAtWaypoints(bool) {}
    bool spinAtWaypoints() const { return false; }
    bool spinInPlace() { return false; }

    // For testing / logging
    double progress() const { return s_proj_; }      // m along the path
    double pathLength() const { return s_.empty() ? 0.0 : s_.back(); }

private:
    enum class State { Idle, Align, Track, Brake, FinalRotate };
    State state_{State::Idle};
    Params params_;

    std::vector<double> px_, py_;   // path points (robot start first)
    std::vector<double> s_;         // arc length at each point
    double final_theta_{0.0};
    double s_proj_{0.0};            // progress along the path (never goes back)
    size_t seg_{0};                 // segment containing s_proj_
    double v_ref_{0.0};             // commanded forward speed (ramped)
    double last_w_{0.0};

    static constexpr double dt_            = 0.05;  // 50 ms control period
    static constexpr double base_radius_   = 0.085; // m, wheel to centre (DIFF_BASE_RADIUS)
    static constexpr double align_angle_   = 1.0;   // rad, turn in place first if the
                                                    // lookahead point is further off than this
    static constexpr double align_done_    = 0.15;  // rad, ... until it is within this
    static constexpr double Kp_ang_        = 2.0;   // in-place turns
    static constexpr double min_turn_vel_  = 0.25;  // rad/s, floor for in-place turns
    static constexpr double delay_         = 0.06;  // s, command + pose latency allowed for
                                                    // when planning the stop at the goal
    static constexpr double corner_k_      = 1.8;   // peak curvature at a 90 deg corner is
                                                    // about corner_k_ / lookahead (simulated)

    void project(double x, double y);
    void pointAt(double s, double& x, double& y) const;   // s beyond the end: extends the last segment
    double cornerSpeed(double turn) const;                 // speed allowed through a corner
    double turnAt(size_t i) const;                         // turn angle at path point i
    double curveSpeed(double kappa) const;                 // speed allowed on curvature kappa
};
