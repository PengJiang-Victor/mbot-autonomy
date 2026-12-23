#include "controllers/rtr_controller.hpp"
#include <rclcpp/rclcpp.hpp>
#include <algorithm>  // std::clamp
#include <cmath>

void RTRController::setPlan(const std::vector<geometry_msgs::msg::Pose2D>& waypoints,
                            double current_x, double current_y, double current_theta)
{
    // An empty plan means "stop": always immediate, also cancels a spin.
    // A new plan during a waypoint spin waits until the spin is done (advance()).
    if (!waypoints.empty() && state_ == State::Spin && goal_received_) {
        pending_plan_ = waypoints;
        has_pending_plan_ = true;
        return;
    }
    applyPlan(waypoints, current_x, current_y, current_theta);
}

void RTRController::applyPlan(const std::vector<geometry_msgs::msg::Pose2D>& waypoints,
                              double current_x, double current_y, double current_theta)
{
    goal_queue_.clear();
    has_pending_plan_ = false;
    pending_plan_.clear();
    plan_start_x_ = current_x;
    plan_start_y_ = current_y;

    // An empty plan means "stop": drop the current goal so computeVelocityCommands
    // returns zero twist.
    if (waypoints.empty()) {
        goal_received_ = false;
        state_ = State::None;
        v_ref_ = 0.0;
        resetPID();
        return;
    }

    for (const auto& p : waypoints) goal_queue_.push_back(p);

    // Skip waypoints already within reach
    while (!goal_queue_.empty()) {
        const auto& front = goal_queue_.front();
        double dx = front.x - current_x;
        double dy = front.y - current_y;
        double dtheta = wrapToPi(front.theta - current_theta);
        if (std::sqrt(dx*dx + dy*dy) < dist_thresh_ && std::fabs(dtheta) < angle_thresh_) {
            goal_queue_.erase(goal_queue_.begin());
        } else {
            break;
        }
    }

    if (!goal_queue_.empty()) {
        goal_x_       = goal_queue_.front().x;
        goal_y_       = goal_queue_.front().y;
        goal_theta_   = goal_queue_.front().theta;
        goal_queue_.erase(goal_queue_.begin());
        goal_received_ = true;
        state_ = State::None;
    } else {
        goal_received_ = false;
        state_ = State::None;
    }
}

geometry_msgs::msg::Twist RTRController::computeVelocityCommands(double x, double y, double theta, double vx)
{
    geometry_msgs::msg::Twist cmd;
    if (!goal_received_) return cmd;

    double final_error = wrapToPi(goal_theta_ - theta);

    double dx           = goal_x_ - x;
    double dy           = goal_y_ - y;
    double target_angle = std::atan2(dy, dx);
    double dist_error     = std::sqrt(dx*dx + dy*dy);
    double angle_error  = wrapToPi(target_angle - theta);

    if (state_ == State::None) {
        if (dist_error < arrivalRadius()) {
            transitionToState(
                State::Brake, final_error, angle_error, dist_error
            );
        }
        else {
            transitionToState(
                State::Rotate, final_error, angle_error, dist_error
            );
        }
    }

    switch(state_) {
        case State::Rotate: {
            if (std::fabs(angle_error) < angle_thresh_) {
                // Remember the leg direction so Drive can tell when we've passed the waypoint
                if (dist_error > 1e-6) {
                    drive_dir_x_ = dx / dist_error;
                    drive_dir_y_ = dy / dist_error;
                }
                transitionToState(State::Drive, final_error, angle_error, dist_error);
                break;
            }
            ang_error_sum_ += angle_error * dt_;
            ang_error_sum_ = std::clamp(ang_error_sum_, -integral_limit_, integral_limit_);
            double angle_deriv = (angle_error - ang_error_last_) / dt_;
            ang_error_last_ = angle_error;

            cmd.linear.x = 0.0;
            cmd.angular.z = Kp_ang * angle_error + Ki_ang * ang_error_sum_ + Kd_ang * angle_deriv;
            break;
        }
        case State::Drive: {
            // Follow the LINE through the waypoint along drive_dir_ (the leg direction
            // captured when Rotate finished), instead of pointing at the waypoint itself.
            // Pointing at the point made a ~2 cm sideways offset turn into a 50 deg
            // bearing error in the last few cm: the robot swung and slowed at every
            // waypoint (event1_fast_v6p1).
            //   along: distance left to the waypoint, measured along the line
            //   cross: sideways offset from the line, + = left of it
            const double along = dx * drive_dir_x_ + dy * drive_dir_y_;
            const double cross = dx * drive_dir_y_ - dy * drive_dir_x_;

            // Done when close enough along the line, or past the waypoint (along <= 0).
            if (along < arrivalRadius()) {
                transitionToState(State::Brake, final_error, angle_error, dist_error);
                break;
            }

            // Steering: hold the line's heading, plus a gentle pull back onto the line
            // (Stanley-style: the correction angle shrinks as speed grows). In the last
            // few cm only the heading is held, so there are no last-second swings.
            const double line_heading = std::atan2(drive_dir_y_, drive_dir_x_);
            double steer_error = wrapToPi(line_heading - theta);
            if (along > line_hold_dist_) {
                const double pull = std::atan(line_gain_ * cross / (std::max(0.0, vx) + line_soft_vel_));
                steer_error -= std::clamp(pull, -line_max_pull_, line_max_pull_);
            }

            double remaining = std::max(0.0, along - dist_thresh_);
            double delay_margin = std::max(0.0, vx) * 0.01;  // 10 ms assumed delay
            
            double safe_remaining = std::max(
                0.0,
                remaining - delay_margin
            );
            double v_brake = std::sqrt(2 * params_.plan_lin_decel * safe_remaining);

            lin_error_sum_ += along * dt_;
            lin_error_sum_ = std::clamp(lin_error_sum_, -integral_limit_, integral_limit_);
            double lin_deriv = (along - lin_error_last_) / dt_;
            lin_error_last_ = along;
            double v_pid = Kp_lin * along + Ki_lin * lin_error_sum_ + Kd_lin * lin_deriv;

            double v_target = std::clamp(v_pid, 0.0, std::min(v_brake, params_.max_lin_vel));
            // Slow down when not pointed along the line (zero at 90 degrees or more),
            // so a large heading error is fixed by turning, not by driving in a circle.
            v_target *= std::max(0.0, std::cos(steer_error));
            double dv = v_target - v_ref_;
            double max_dv = (dv > 0) ? params_.max_lin_accel * dt_ : params_.max_lin_decel * dt_;
            v_ref_ += std::clamp(dv, -max_dv, max_dv);
            cmd.linear.x = v_ref_;
            cmd.angular.z = Kp_ang * steer_error;
            break;
        }
        case State::Brake: {
            v_ref_ = std::max(0.0, v_ref_ - params_.max_lin_decel * dt_);
            if (v_ref_ < 0.01 && std::abs(vx) < 0.01) {
                v_ref_ = 0.0;
                transitionToState(
                    State::FinalRotate,
                    final_error, angle_error, dist_error
                );
            }

            cmd.linear.x = v_ref_;
            cmd.angular.z = 0.0;

            break;
        }
        case State::FinalRotate: {
            if (std::fabs(final_error) < angle_thresh_) {
                finishWaypoint(x, y, theta);
                return cmd;              // zero twist this tick
            }
            ang_error_sum_ += final_error * dt_;
            ang_error_sum_ = std::clamp(ang_error_sum_, -integral_limit_, integral_limit_);
            double angle_deriv = (final_error - ang_error_last_) / dt_;
            ang_error_last_ = final_error;

            cmd.linear.x = 0.0;
            cmd.angular.z = Kp_ang * final_error + Ki_ang * ang_error_sum_ + Kd_ang * angle_deriv;
            break;
        }
        case State::Spin: {
            // Stepped spin in place (CCW): pause at the start heading, then turn
            // spin_step and pause, until every stop has had its pause. The camera only
            // gets usable tag detections while (nearly) still: tag_recorder drops them
            // above 0.6 rad/s, so one continuous 0.8 rad/s turn missed tags. The heading
            // actually turned is counted, so each stop lands at k * spin_step.
            if (!spin_at_waypoints_ && !spin_requested_) {   // switched off mid-spin
                advance(x, y, theta);
                return cmd;
            }
            if (spin_ticks_ > 0) spin_turned_ += wrapToPi(theta - spin_last_theta_);
            spin_last_theta_ = theta;
            ++spin_ticks_;

            const int views = spinViews();
            const double nominal_s = (views - 1) * params_.spin_step / params_.spin_vel
                                   + views * (params_.spin_pause + 0.5);
            if (spin_ticks_ * dt_ > spin_time_factor_ * nominal_s) {
                RCLCPP_WARN(rclcpp::get_logger("rtr_controller"),
                            "Spin timed out at stop %d/%d (%.0f deg)", spin_view_ + 1, views,
                            spin_turned_ * 180.0 / M_PI);
                advance(x, y, theta);
                return cmd;
            }

            if (spin_pausing_) {
                if (++spin_pause_ticks_ * dt_ < params_.spin_pause) return cmd;   // hold still
                spin_pausing_ = false;
                if (++spin_view_ >= views) {      // every stop done
                    advance(x, y, theta);
                    return cmd;
                }
            }

            // Turn to the next stop, slowing down near it; pause once there
            const double left = spin_view_ * params_.spin_step - spin_turned_;
            if (left < angle_thresh_) {
                spin_pausing_ = true;
                spin_pause_ticks_ = 0;
                return cmd;                       // zero twist this tick
            }
            cmd.linear.x = 0.0;
            cmd.angular.z = std::clamp(Kp_ang * left, spin_min_vel_, params_.spin_vel);
            break;
        }
        default: break;

    }

    // Safety limits
    cmd.linear.x  = std::clamp(cmd.linear.x,  -params_.max_lin_vel, params_.max_lin_vel);
    cmd.angular.z = std::clamp(cmd.angular.z, -params_.max_ang_vel, params_.max_ang_vel);
    return cmd;
}

void RTRController::resetPID()
{
    lin_error_sum_ = lin_error_last_ = 0.0;
    ang_error_sum_ = ang_error_last_ = 0.0;
}

void RTRController::setSpinAtWaypoints(bool on)
{
    spin_at_waypoints_ = on;
}

bool RTRController::spinInPlace()
{
    if (goal_received_) return false;   // busy with a plan
    goal_queue_.clear();
    has_pending_plan_ = false;
    pending_plan_.clear();
    goal_received_ = true;              // active() until the spin is done
    v_ref_ = 0.0;
    startSpin(true);
    RCLCPP_INFO(rclcpp::get_logger("rtr_controller"), "Spinning in place (requested, %d stops)",
                spinViews());
    return true;
}

int RTRController::spinViews() const
{
    return std::max(1, static_cast<int>(std::ceil(2.0 * M_PI / params_.spin_step - 1e-6)));
}

void RTRController::startSpin(bool requested)
{
    resetPID();
    spin_turned_ = 0.0;
    spin_ticks_ = 0;                    // heading is read on the first tick
    spin_view_ = 0;
    spin_pausing_ = true;               // first stop: the heading it is at now
    spin_pause_ticks_ = 0;
    spin_requested_ = requested;
    state_ = State::Spin;
}

void RTRController::finishWaypoint(double x, double y, double theta)
{
    // Spin only at the plan's last waypoint (the frontier goal while exploring), not at
    // the corners on the way. Not where the plan started either (A* puts the robot's own
    // cell first; a one-point plan there means it is already at the goal).
    const bool last_waypoint = goal_queue_.empty();
    const bool at_plan_start = std::hypot(x - plan_start_x_, y - plan_start_y_) < spin_min_leg_;
    if (spin_at_waypoints_ && last_waypoint && !at_plan_start) {
        startSpin(false);
        RCLCPP_INFO(rclcpp::get_logger("rtr_controller"), "Spinning at %.2f %.2f (%d stops)",
                    x, y, spinViews());
        return;
    }
    advance(x, y, theta);
}

void RTRController::advance(double x, double y, double theta)
{
    if (has_pending_plan_) {
        const auto plan = pending_plan_;   // applyPlan clears pending_plan_
        applyPlan(plan, x, y, theta);
        RCLCPP_INFO(rclcpp::get_logger("rtr_controller"), "Starting the plan that arrived during the spin");
        return;
    }
    loadNextGoal();
    state_ = State::None;
}

void RTRController::loadNextGoal()
{
    if (!goal_queue_.empty()) {
        goal_x_     = goal_queue_.front().x;
        goal_y_     = goal_queue_.front().y;
        goal_theta_ = goal_queue_.front().theta;
        goal_queue_.erase(goal_queue_.begin());
        RCLCPP_INFO(rclcpp::get_logger("rtr_controller"), "Moving to next goal at %.2f %.2f", goal_x_, goal_y_);
    } else {
        goal_received_ = false;
    }
}

void RTRController::transitionToState(State next, double final_error, double angle_error, double dist_error)
{
    if (next != state_) {
        resetPID();
        ang_error_last_ = (next == State::FinalRotate) ? final_error : angle_error;
        lin_error_last_ = dist_error;
        state_ = next;
    }
}
