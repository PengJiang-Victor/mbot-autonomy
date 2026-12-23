#pragma once

#include <geometry_msgs/msg/twist.hpp>
#include <geometry_msgs/msg/pose2_d.hpp>
#include <vector>
#include <cmath>
#include "utils.hpp"  // wrapToPi

// RTR (Rotate-Translate-Rotate) PID controller.
// Follows a queue of 2D waypoints. Call computeVelocityCommands() at 20 Hz (every 50 ms).
class RTRController
{
public:
    // Speed / acceleration limits. Defaults are the hand-tuned values; the
    // controller node overrides them from ROS parameters (rtr.*).
    struct Params {
        double max_lin_vel    = 0.4;  // m/s    cap on forward speed (Drive + safety clamp)
        double max_ang_vel    = 1.0;  // rad/s  cap on turn rate (safety clamp)
        double max_lin_accel  = 0.4;  // m/s^2  ramp-up limit while driving
        double max_lin_decel  = 0.7;  // m/s^2  ramp-down limit (Drive slow-down + Brake)
        double plan_lin_decel = 0.2;  // m/s^2  decel assumed when planning the stop at a waypoint
        double spin_vel       = 0.8;  // rad/s  turn rate between the stops of a spin (setSpinAtWaypoints)
        double spin_step      = M_PI / 3.0;  // rad  turn between stops (60 deg: 6 views; camera hfov 62 deg)
        double spin_pause     = 1.5;  // s      pause at each stop. tag_recorder ignores detections
                                      //        while turning > 0.6 rad/s and needs 3 per tag
    };

    RTRController() = default;
    explicit RTRController(const Params& params) : params_(params) {}

    void setParams(const Params& params) { params_ = params; }
    const Params& params() const { return params_; }

    // Load new waypoints; skips any already within reach of (current_x, current_y)
    void setPlan(const std::vector<geometry_msgs::msg::Pose2D>& waypoints,
                 double current_x, double current_y, double current_theta);

    // Compute and return cmd_vel for the current goal given the robot's current pose.
    // Returns zero twist when there is no active plan.
    geometry_msgs::msg::Twist computeVelocityCommands(double x, double y, double theta, double vx);

    // Spin in place at the LAST waypoint of each plan (not at the corners on the way),
    // after the final heading turn there: pause, turn params.spin_step CCW (at
    // params.spin_vel), pause, ... until every direction has had a pause (6 stops for
    // 60 deg). Used while exploring so the camera sees all around each frontier goal.
    // Not if the plan's last waypoint is where it started. Turning it off mid-spin ends
    // the spin.
    void setSpinAtWaypoints(bool on);
    bool spinAtWaypoints() const { return spin_at_waypoints_; }

    // One 360 deg spin in place right now, at the current pose (e.g. at the start of
    // exploration). Only when idle; returns false (and does nothing) while following a plan.
    // Works whether or not spinAtWaypoints() is on.
    bool spinInPlace();

    // True while following a plan (including a waypoint spin); false when idle.
    bool active() const { return goal_received_; }

private:
    enum class State { None, Rotate, Drive, Brake, FinalRotate, Spin };
    State state_{State::None};
    double goal_x_{0}, goal_y_{0}, goal_theta_{0};
    bool   goal_received_{false};
    std::vector<geometry_msgs::msg::Pose2D> goal_queue_;

    static constexpr double dist_thresh_     = 0.02;   // arrival radius for the final goal
    // Arrival radius for intermediate waypoints. Was 0.05: with max_lin_decel 2.0 the
    // robot stopped ~2.5 cm short of every intermediate waypoint (event1_fast_v5p1),
    // while the final goal (0.02) was on the dot.
    static constexpr double waypoint_dist_thresh_ = 0.02;
    static constexpr double angle_thresh_    = 0.05;
    static constexpr double dt_              = 0.05;   // 50 ms control period
    static constexpr double integral_limit_  = 1.0;
    static constexpr double vx_thresh_        = 0.03;   // if vx < this, consider robot stopped

    // Drive-state line following (see the Drive case in rtr_controller.cpp)
    static constexpr double line_gain_      = 1.0;   // pull-back angle = atan(gain * offset / (speed + soft))
    static constexpr double line_soft_vel_  = 0.1;   // m/s, keeps the pull gentle at low speed
    static constexpr double line_max_pull_  = 0.3;   // rad, cap on the pull-back angle
    static constexpr double line_hold_dist_ = 0.05;  // m, below this remaining: hold heading only

    // PID gains
    static constexpr double Kp_lin = 1.2, Ki_lin = 0.05, Kd_lin = 0.00;
    static constexpr double Kp_ang = 1.2, Ki_ang = 0.05, Kd_ang = 0.00;

    Params params_;

    double v_ref_ = 0.0;

    // Unit direction of the current Drive leg, captured when Drive starts.
    // Used to detect that the robot has driven past the waypoint.
    double drive_dir_x_{1.0}, drive_dir_y_{0.0};

    double arrivalRadius() const { return goal_queue_.empty() ? dist_thresh_ : waypoint_dist_thresh_; }

    // Waypoint spin (see setSpinAtWaypoints)
    bool   spin_at_waypoints_{false};
    double spin_turned_{0.0};          // rad turned so far in this spin
    int    spin_view_{0};              // stop being turned to / paused at (0 = start heading)
    bool   spin_pausing_{false};
    int    spin_pause_ticks_{0};
    double spin_last_theta_{0.0};
    int    spin_ticks_{0};                // 0 = first tick of the spin: heading not read yet
    bool   spin_requested_{false};        // this spin came from spinInPlace()
    double plan_start_x_{0.0}, plan_start_y_{0.0};   // pose when the current plan arrived
    // A plan that arrives mid-spin waits here until the spin is done
    bool   has_pending_plan_{false};
    std::vector<geometry_msgs::msg::Pose2D> pending_plan_;
    static constexpr double spin_min_leg_   = 0.10;  // m, no spin at waypoints this close to the plan start
    static constexpr double spin_min_vel_   = 0.3;   // rad/s, floor of the slow-down at the end of the spin
    static constexpr double spin_time_factor_ = 2.0; // give up after this x the nominal spin time

    // PID state
    double lin_error_sum_{0}, lin_error_last_{0};
    double ang_error_sum_{0}, ang_error_last_{0};

    void resetPID();
    void loadNextGoal();
    void applyPlan(const std::vector<geometry_msgs::msg::Pose2D>& waypoints,
                   double current_x, double current_y, double current_theta);
    // Waypoint reached and turned to its heading: spin there, or move on
    void finishWaypoint(double x, double y, double theta);
    // Move on to the next waypoint, or to a plan that arrived during a spin
    void advance(double x, double y, double theta);
    // Enter State::Spin (pause at the current heading first)
    void startSpin(bool requested);
    int spinViews() const;   // stops per spin: ceil(360 deg / spin_step)
    void transitionToState(State next, double final_error, double angle_error, double dist_error);
};
