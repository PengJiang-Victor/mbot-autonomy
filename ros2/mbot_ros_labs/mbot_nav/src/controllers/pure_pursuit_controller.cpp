#include "controllers/pure_pursuit_controller.hpp"
#include <rclcpp/rclcpp.hpp>
#include <algorithm>
#include <cmath>

namespace {
const rclcpp::Logger kLog = rclcpp::get_logger("pure_pursuit");
}

void PurePursuitController::setPlan(const std::vector<geometry_msgs::msg::Pose2D>& waypoints,
                                    double current_x, double current_y, double current_theta)
{
    px_.clear(); py_.clear(); s_.clear();
    s_proj_ = 0.0;
    seg_ = 0;
    if (waypoints.empty()) {          // stop
        state_ = State::Idle;
        v_ref_ = 0.0;
        return;
    }

    px_.push_back(current_x);
    py_.push_back(current_y);
    s_.push_back(0.0);
    for (const auto& p : waypoints) {
        const double d = std::hypot(p.x - px_.back(), p.y - py_.back());
        if (d < 1e-3) continue;        // duplicate point
        px_.push_back(p.x);
        py_.push_back(p.y);
        s_.push_back(s_.back() + d);
    }
    final_theta_ = waypoints.back().theta;

    if (px_.size() < 2) {              // already at the only waypoint: just turn
        state_ = State::FinalRotate;
        v_ref_ = 0.0;
    } else {
        // Keep the current speed if a new plan arrives while driving
        state_ = (state_ == State::Track) ? State::Track : State::Align;
        if (state_ == State::Align) v_ref_ = 0.0;
    }
    (void)current_theta;
    RCLCPP_INFO(kLog, "Path: %zu points, %.2f m", px_.size(), s_.back());
}

// Arc-length position of point s on the path; past the end the last segment continues
// straight, so the lookahead point never collapses onto the goal.
void PurePursuitController::pointAt(double s, double& x, double& y) const
{
    const size_t n = px_.size();
    if (s >= s_.back()) {
        const double L = s_[n - 1] - s_[n - 2];
        const double ux = (px_[n - 1] - px_[n - 2]) / L, uy = (py_[n - 1] - py_[n - 2]) / L;
        x = px_[n - 1] + ux * (s - s_.back());
        y = py_[n - 1] + uy * (s - s_.back());
        return;
    }
    size_t i = std::min(seg_, n - 2);
    while (i + 1 < n - 1 && s > s_[i + 1]) ++i;
    const double t = (s - s_[i]) / (s_[i + 1] - s_[i]);
    x = px_[i] + t * (px_[i + 1] - px_[i]);
    y = py_[i] + t * (py_[i + 1] - py_[i]);
}

// Move s_proj_ to the closest point of the path near the current progress. Only
// segments within reach ahead are searched and progress never goes back, so a path
// that passes near itself cannot make it jump.
void PurePursuitController::project(double x, double y)
{
    const size_t n = px_.size();
    const double reach = s_proj_ + params_.lookahead_max + 0.2;
    double best_d = 1e9, best_s = s_proj_;
    size_t best_i = seg_;
    for (size_t i = seg_; i + 1 < n && s_[i] <= reach; ++i) {
        const double ex = px_[i + 1] - px_[i], ey = py_[i + 1] - py_[i];
        const double L = s_[i + 1] - s_[i];
        double t = ((x - px_[i]) * ex + (y - py_[i]) * ey) / (L * L);
        t = std::clamp(t, 0.0, 1.0);
        const double d = std::hypot(px_[i] + t * ex - x, py_[i] + t * ey - y);
        if (d < best_d) { best_d = d; best_s = s_[i] + t * L; best_i = i; }
    }
    if (best_s > s_proj_) {
        s_proj_ = best_s;
        seg_ = best_i;
    }
    while (seg_ + 2 < n && s_proj_ >= s_[seg_ + 1]) ++seg_;
}

double PurePursuitController::turnAt(size_t i) const
{
    const double a1 = std::atan2(py_[i] - py_[i - 1], px_[i] - px_[i - 1]);
    const double a2 = std::atan2(py_[i + 1] - py_[i], px_[i + 1] - px_[i]);
    return std::fabs(wrapToPi(a2 - a1));
}

double PurePursuitController::curveSpeed(double kappa) const
{
    const double k = std::fabs(kappa);
    double v = params_.max_lin_vel;
    if (k > 1e-6) {
        v = std::min(v, std::sqrt(params_.max_lat_accel / k));
        v = std::min(v, params_.max_ang_vel / k);
    }
    return std::min(v, params_.max_wheel_vel / (1.0 + base_radius_ * k));
}

// Speed allowed through a corner that turns by `turn`. The tightest curvature while
// rounding it is about corner_k_ * sin(turn/2) / sin(45 deg) / lookahead, and the
// lookahead itself depends on the speed, so iterate.
double PurePursuitController::cornerSpeed(double turn) const
{
    const double shape = std::sin(std::min(turn, 0.75 * M_PI) / 2.0) / std::sin(M_PI / 4.0);
    double v = params_.max_lin_vel;
    for (int k = 0; k < 6; ++k) {
        const double L = std::clamp(params_.lookahead_time * v, params_.lookahead_min, params_.lookahead_max);
        v = curveSpeed(corner_k_ * shape / L);
    }
    return v;
}

geometry_msgs::msg::Twist PurePursuitController::computeVelocityCommands(double x, double y, double theta, double vx)
{
    geometry_msgs::msg::Twist cmd;
    if (state_ == State::Idle) return cmd;

    if (state_ == State::FinalRotate) {
        const double err = wrapToPi(final_theta_ - theta);
        if (std::fabs(err) < params_.heading_tol) {
            state_ = State::Idle;
            RCLCPP_INFO(kLog, "Goal reached");
            return cmd;
        }
        double w = Kp_ang_ * err;
        w = std::copysign(std::max(std::fabs(w), min_turn_vel_), w);
        cmd.angular.z = std::clamp(w, -params_.max_ang_vel, params_.max_ang_vel);
        return cmd;
    }

    if (state_ == State::Brake) {
        v_ref_ = std::max(0.0, v_ref_ - params_.max_lin_decel * dt_);
        cmd.linear.x = v_ref_;
        if (v_ref_ < 0.01 && std::fabs(vx) < 0.01) {
            v_ref_ = 0.0;
            cmd.linear.x = 0.0;
            state_ = State::FinalRotate;
        }
        return cmd;
    }

    // Where the robot will be when this command takes effect: the motors respond and
    // the pose arrives late, which made the steering oscillate at corners in simulation.
    if (params_.latency > 0.0) {
        const double T = params_.latency;
        const double th_mid = theta + 0.5 * last_w_ * T;
        x += v_ref_ * std::cos(th_mid) * T;
        y += v_ref_ * std::sin(th_mid) * T;
        theta = wrapToPi(theta + last_w_ * T);
    }

    const size_t n = px_.size();
    project(x, y);

    // Distance left: along the last segment once on it (negative = past the goal)
    double remaining = s_.back() - s_proj_;
    if (seg_ == n - 2) {
        const double L = s_[n - 1] - s_[n - 2];
        const double ux = (px_[n - 1] - px_[n - 2]) / L, uy = (py_[n - 1] - py_[n - 2]) / L;
        remaining = (px_[n - 1] - x) * ux + (py_[n - 1] - y) * uy;
    }
    if (remaining < params_.goal_tol) {
        state_ = State::Brake;
        last_w_ = 0.0;
        RCLCPP_INFO(kLog, "At the goal (%.3f m left), stopping", remaining);
        cmd.linear.x = v_ref_ = std::max(0.0, v_ref_ - params_.max_lin_decel * dt_);
        return cmd;
    }

    // Lookahead point, in the robot frame
    const double Ld_want = std::clamp(params_.lookahead_time * v_ref_,
                                      params_.lookahead_min, params_.lookahead_max);
    double tx, ty;
    pointAt(s_proj_ + Ld_want, tx, ty);
    const double c = std::cos(theta), s = std::sin(theta);
    const double xr =  c * (tx - x) + s * (ty - y);
    const double yr = -s * (tx - x) + c * (ty - y);
    const double alpha = std::atan2(yr, xr);
    const double Ld2 = std::max(xr * xr + yr * yr, 1e-4);

    // Facing away from the path (start, or a new plan): turn in place first
    if (state_ == State::Align) {
        if (std::fabs(alpha) > align_done_) {
            double w = Kp_ang_ * alpha;
            w = std::copysign(std::max(std::fabs(w), min_turn_vel_), w);
            cmd.angular.z = std::clamp(w, -params_.max_ang_vel, params_.max_ang_vel);
            last_w_ = cmd.angular.z;
            return cmd;
        }
        state_ = State::Track;
    } else if (std::fabs(alpha) > align_angle_ && v_ref_ < 0.05) {
        state_ = State::Align;
        last_w_ = 0.0;
        return cmd;
    }

    const double kappa = 2.0 * yr / Ld2;

    // Target speed: straight-line cap, the current curve, the coming corners, the goal
    double v_target = curveSpeed(kappa);
    const double a = params_.plan_lin_decel;
    for (size_t i = seg_ + 1; i + 1 < n; ++i) {
        const double d = s_[i] - s_proj_;
        if (d > params_.max_lin_vel * params_.max_lin_vel / (2.0 * a) + params_.lookahead_max + 0.1) break;
        const double turn = turnAt(i);
        if (turn < 0.1) continue;
        const double vc = cornerSpeed(turn);
        const double Lc = std::clamp(params_.lookahead_time * vc, params_.lookahead_min, params_.lookahead_max);
        // reach vc by the time the lookahead point gets to the corner
        v_target = std::min(v_target, std::sqrt(vc * vc + 2.0 * a * std::max(0.0, d - Lc)));
    }
    const double stop_dist = std::max(0.0, remaining - params_.goal_tol - std::max(0.0, vx) * delay_);
    v_target = std::min(v_target, std::sqrt(2.0 * a * stop_dist));
    // Pointing well away from the path: slow down rather than drive a wide circle
    v_target *= std::clamp(std::cos(alpha) * 1.5, 0.0, 1.0);

    const double dv = v_target - v_ref_;
    const double max_dv = (dv > 0 ? params_.max_lin_accel : params_.max_lin_decel) * dt_;
    v_ref_ += std::clamp(dv, -max_dv, max_dv);

    // Turn rate for the arc through the lookahead point; keep the arc when a limit hits
    double v = v_ref_;
    double w = v * kappa;
    double scale = 1.0;
    if (std::fabs(w) > params_.max_ang_vel) scale = std::min(scale, params_.max_ang_vel / std::fabs(w));
    const double wheel = v + base_radius_ * std::fabs(w);
    if (wheel > params_.max_wheel_vel) scale = std::min(scale, params_.max_wheel_vel / wheel);
    v *= scale;
    w *= scale;
    v_ref_ = v;

    // Nearly stopped but needing to turn (e.g. tight spot): allow a minimum turn rate
    if (v < 0.03 && std::fabs(alpha) > align_done_) {
        w = std::clamp(Kp_ang_ * alpha, -params_.max_ang_vel, params_.max_ang_vel);
    }

    cmd.linear.x = v;
    cmd.angular.z = w;
    last_w_ = w;
    return cmd;
}
