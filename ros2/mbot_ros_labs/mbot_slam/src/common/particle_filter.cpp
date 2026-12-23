#include "common/particle_filter.hpp"
#include "common/utils.hpp"
#include "common/moving_laser_scan.hpp"
#include <algorithm>
#include <numeric>
#include <cmath>
#include <rclcpp/rclcpp.hpp>

// Constructor
ParticleFilter::ParticleFilter()
: num_particles_(NUM_PARTICLES),
  action_model_(),
  sensor_model_()
{
    particle_cloud_.particles.resize(num_particles_);

    std::random_device seed_source;
    random_gen = std::mt19937(seed_source());

    refine_model_.setFieldMode(true, REFINE_SIGMA, 1.0);
    refine_model_.setRayStride(REFINE_RAY_STRIDE);
}

geometry_msgs::msg::Pose ParticleFilter::refineEstimate(const nav_msgs::msg::Odometry&      odom,
                                                        const geometry_msgs::msg::Pose&     odom_scan_start,
                                                        const sensor_msgs::msg::LaserScan&  scan,
                                                        const nav_msgs::msg::OccupancyGrid& map)
{
    if (map.data.empty() || !converged_) return pose_estimate_;
    refine_model_.ensureDistanceField(map);

    // Scan deskewed between (pose + intra-scan motion) and pose, as in the sensor model
    const geometry_msgs::msg::Pose scan_start_rel = relativePose2D(odom.pose.pose, odom_scan_start);
    auto score = [&](double x, double y, double th) {
        geometry_msgs::msg::Pose p;
        p.position.x = x;  p.position.y = y;  p.orientation = quaternionFromYaw(th);
        MovingLaserScan deskewed(scan, composePose2D(p, scan_start_rel), p);
        return refine_model_.likelihood(deskewed, map);
    };

    const double x0 = pose_estimate_.position.x, y0 = pose_estimate_.position.y;
    const double th0 = yawFromQuaternion(pose_estimate_.orientation);
    double x = x0, y = y0, th = th0, best = score(x, y, th);

    // Coordinate hill-climb: 1 cm / 0.3 deg steps, halved until below 2 mm
    double step_xy = 0.01, step_th = 0.005;
    for (int it = 0; it < 40 && step_xy > 0.0019; ++it) {
        const double moves[6][3] = {{ step_xy, 0, 0}, {-step_xy, 0, 0}, {0,  step_xy, 0},
                                    {0, -step_xy, 0}, {0, 0,  step_th}, {0, 0, -step_th}};
        bool improved = false;
        for (const auto& d : moves) {
            const double v = score(x + d[0], y + d[1], th + d[2]);
            if (v > best) { best = v; x += d[0]; y += d[1]; th += d[2]; improved = true; break; }
        }
        if (!improved) { step_xy *= 0.5; step_th *= 0.5; }
    }

    const double dx = x - x0, dy = y - y0, dth = angleDiff(th, th0);
    if (std::hypot(dx, dy) >= REFINE_MAX_SHIFT || std::abs(dth) >= REFINE_MAX_SHIFT) {
        return pose_estimate_;   // implausibly large: keep the filter's estimate
    }

    // Move the whole cloud rigidly (rotate about the old estimate, then translate)
    const double c = std::cos(dth), sn = std::sin(dth);
    for (auto& p : particle_cloud_.particles) {
        const double px = p.pose.position.x - x0, py = p.pose.position.y - y0;
        p.pose.position.x = x0 + dx + c * px - sn * py;
        p.pose.position.y = y0 + dy + sn * px + c * py;
        p.pose.orientation = quaternionFromYaw(wrapToPi(yawFromQuaternion(p.pose.orientation) + dth));
    }
    pose_estimate_.position.x = x;
    pose_estimate_.position.y = y;
    pose_estimate_.orientation = quaternionFromYaw(wrapToPi(th));
    return pose_estimate_;
}

double ParticleFilter::mapAgreement(const MovingLaserScan& scan, const nav_msgs::msg::OccupancyGrid& map,
                                    double tol, double near, int& n_near)
{
    n_near = 0;
    if (map.data.empty()) return 1.0;
    refine_model_.ensureDistanceField(map);
    return refine_model_.agreement(scan, tol, near, n_near);
}

void ParticleFilter::initialize(const geometry_msgs::msg::Pose& pose,
                                const nav_msgs::msg::Odometry& odom)
{
    std::normal_distribution<double> nxy(0.0, SIGMA_XY);
    std::normal_distribution<double> nyaw(0.0, SIGMA_THETA);

    // Tracking mode (in case we were in global mode)
    num_particles_ = NUM_PARTICLES;
    particle_cloud_.particles.resize(num_particles_);
    sensor_model_.setRayStride(SensorModel::RAY_STRIDE);
    setGlobalScoring(false);
    pool_init_pending_ = false;
    free_cells_.clear();
    converged_ = true;
    converged_streak_ = 0;

    const double yaw0 = yawFromQuaternion(pose.orientation);
    const double w = 1.0 / static_cast<double>(num_particles_);
    RCLCPP_INFO(rclcpp::get_logger("particle_filter"),
                "uniform weight initialization %f", w);
    for (auto& p : particle_cloud_.particles) {
        p.pose   = pose;
        p.pose.position.x += nxy(random_gen);
        p.pose.position.y += nxy(random_gen);
        p.pose.orientation = quaternionFromYaw(wrapToPi(yaw0 + nyaw(random_gen)));
        p.weight = w;
    }
    needs_initial_update_ = true;
    pose_estimate_ = pose;
    action_model_.initialize(odom);
}

bool ParticleFilter::initializeGlobal(const nav_msgs::msg::OccupancyGrid& map,
                                      const nav_msgs::msg::Odometry& odom,
                                      int num_particles,
                                      int free_threshold,
                                      int ray_stride)
{
    // Collect indices of all free cells
    std::vector<size_t> free_cells;
    free_cells.reserve(map.data.size());
    for (size_t i = 0; i < map.data.size(); ++i) {
        const int8_t occ = map.data[i];
        if (occ >= 0 && occ <= free_threshold) free_cells.push_back(i);
    }

    if (free_cells.empty() || num_particles <= 0) {
        RCLCPP_ERROR(rclcpp::get_logger("particle_filter"),
                     "Global init failed: %zu free cells, %d particles requested",
                     free_cells.size(), num_particles);
        return false;
    }

    num_particles_ = num_particles;
    particle_cloud_.particles.resize(num_particles_);

    const double res = map.info.resolution;
    const double ox  = map.info.origin.position.x;
    const double oy  = map.info.origin.position.y;
    const unsigned width = map.info.width;
    // NOTE: assumes the map origin has zero rotation (true for our maps / slam_toolbox maps)

    std::uniform_int_distribution<size_t>  pick_cell(0, free_cells.size() - 1);
    std::uniform_real_distribution<double> in_cell(0.0, 1.0);
    std::uniform_real_distribution<double> yaw_dist(-M_PI, M_PI);

    const double w = 1.0 / static_cast<double>(num_particles_);
    for (auto& p : particle_cloud_.particles) {
        const size_t idx = free_cells[pick_cell(random_gen)];
        const unsigned cx = idx % width;
        const unsigned cy = idx / width;

        // Uniform position within the chosen cell
        p.pose = geometry_msgs::msg::Pose();
        p.pose.position.x  = ox + (cx + in_cell(random_gen)) * res;
        p.pose.position.y  = oy + (cy + in_cell(random_gen)) * res;
        p.pose.orientation = quaternionFromYaw(yaw_dist(random_gen));
        p.weight = w;
    }

    sensor_model_.setRayStride(ray_stride);
    setGlobalScoring(true);
    free_cells_ = free_cells;
    free_res_ = res;  free_ox_ = ox;  free_oy_ = oy;  free_width_ = width;
    pool_init_pending_ = true;
    converged_ = false;
    converged_streak_ = 0;
    global_rotation_ = 0.0;
    global_travel_ = 0.0;
    last_odom_pose_ = odom.pose.pose;

    RCLCPP_INFO(rclcpp::get_logger("particle_filter"),
                "Global init: %d particles over %zu free cells (%.2f m^2), ray stride %d",
                num_particles_, free_cells.size(), free_cells.size() * res * res,
                sensor_model_.rayStride());

    needs_initial_update_ = true;
    pose_estimate_ = computeEstimatePose(particle_cloud_);
    action_model_.initialize(odom);
    return true;
}

// Main update cycle
geometry_msgs::msg::Pose ParticleFilter::update(const nav_msgs::msg::Odometry&     odom,
                                                const geometry_msgs::msg::Pose&    odom_scan_start,
                                                const sensor_msgs::msg::LaserScan& scan,
                                                const nav_msgs::msg::OccupancyGrid& map)
{
    // Robot motion during this scan's sweep, in the robot frame at the scan end
    const geometry_msgs::msg::Pose scan_start_rel = relativePose2D(odom.pose.pose, odom_scan_start);

    if (!converged_) {
        const auto& o = odom.pose.pose;
        global_rotation_ += std::abs(angleDiff(yawFromQuaternion(o.orientation),
                                               yawFromQuaternion(last_odom_pose_.orientation)));
        global_travel_ += std::hypot(o.position.x - last_odom_pose_.position.x,
                                     o.position.y - last_odom_pose_.position.y);
        last_odom_pose_ = o;
    }

    bool moved = action_model_.processOdometry(odom);
    last_update_ran_ = needs_initial_update_ || moved;
    if (needs_initial_update_ && !converged_ && pool_init_pending_) {
        // Global start: score a big pool of random poses on this scan, keep num_particles_
        const auto t0 = std::chrono::steady_clock::now();
        auto pool = sensor_model_.weightParticles(randomCloud(GLOBAL_POOL_SIZE), scan_start_rel, scan, map);
        particle_cloud_ = sample(pool, num_particles_);
        std::normal_distribution<double> jxy(0.0, 0.01), jth(0.0, 0.02);
        for (auto& p : particle_cloud_.particles) {
            p.pose.position.x += jxy(random_gen);
            p.pose.position.y += jxy(random_gen);
            p.pose.orientation = quaternionFromYaw(wrapToPi(yawFromQuaternion(p.pose.orientation) + jth(random_gen)));
        }
        pose_estimate_ = computeEstimatePose(pool);
        pool_init_pending_ = false;
        needs_initial_update_ = false;
        RCLCPP_INFO(rclcpp::get_logger("particle_filter"),
                    "Global init: scored %d random poses on the first scan, kept %d (%.0f ms)",
                    GLOBAL_POOL_SIZE, num_particles_,
                    std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count());
    }
    if (needs_initial_update_) {
        auto posterior = sensor_model_.weightParticles(particle_cloud_, scan_start_rel, scan, map);
        pose_estimate_  = computeEstimatePose(posterior);
        // During global localization, don't resample on a single stationary scan:
        // with sharp weights it can wipe out the true cluster before any motion
        // disambiguates it. The weights are recomputed on the next update anyway.
        if (converged_) {
            particle_cloud_ = resampleParticles(posterior);
        }
        needs_initial_update_ = false;
    }
    if (moved) {
        // only update estimate pose if the robot has moved
        const auto t0 = std::chrono::steady_clock::now();

        nav2_msgs::msg::ParticleCloud proposal  = action_model_.propagateParticles(particle_cloud_);
        if (!converged_ && !free_cells_.empty()) {
            // Replace a few particles with good poses from a fresh random pool
            const int k = static_cast<int>(GLOBAL_INJECT_FRACTION * proposal.particles.size());
            if (k > 0) {
                auto pool = sensor_model_.weightParticles(randomCloud(GLOBAL_INJECT_POOL), scan_start_rel, scan, map);
                auto fresh = sample(pool, k);
                std::uniform_int_distribution<size_t> pick(0, proposal.particles.size() - 1);
                for (const auto& f : fresh.particles) proposal.particles[pick(random_gen)] = f;
            }
        }
        nav2_msgs::msg::ParticleCloud posterior = sensor_model_.weightParticles(proposal, scan_start_rel, scan, map);
        if (converged_) {
            // Tracking: posterior = prior weight x scan likelihood (weightParticles
            // returns the likelihood alone, normalized).
            double sum_w = 0.0;
            for (size_t i = 0; i < posterior.particles.size(); ++i) {
                posterior.particles[i].weight *= proposal.particles[i].weight;
                sum_w += posterior.particles[i].weight;
            }
            if (sum_w > 0.0 && std::isfinite(sum_w)) {
                for (auto& p : posterior.particles) p.weight /= sum_w;
            } else {
                // Underflow: fall back to the likelihood alone
                posterior = sensor_model_.weightParticles(proposal, scan_start_rel, scan, map);
            }
        }
        const double neff = effectiveSampleSize(posterior);
        recordNeff(neff);
        pose_estimate_  = computeEstimatePose(posterior);
        if (!converged_) {
            // May set num_particles_ = NUM_PARTICLES, so this resample shrinks the cloud
            checkConvergence(posterior);
            particle_cloud_ = resampleParticles(posterior);
        } else if (neff < RESAMPLE_NEFF_FRACTION * static_cast<double>(posterior.particles.size())) {
            particle_cloud_ = resampleParticles(posterior);
        } else {
            particle_cloud_ = posterior;   // keep the weights; no resample this step
        }

        const double ms = std::chrono::duration<double, std::milli>(
            std::chrono::steady_clock::now() - t0).count();
        recordUpdateTime(ms);
    }

    return pose_estimate_;
}

void ParticleFilter::checkConvergence(const nav2_msgs::msg::ParticleCloud& cloud)
{
    // Weighted mean / variance of position, and mean resultant length R of heading.
    // Weights are normalized (sum to 1) by the sensor model.
    double mx = 0.0, my = 0.0, c = 0.0, s = 0.0;
    for (const auto& p : cloud.particles) {
        const double th = yawFromQuaternion(p.pose.orientation);
        mx += p.weight * p.pose.position.x;
        my += p.weight * p.pose.position.y;
        c  += p.weight * std::cos(th);
        s  += p.weight * std::sin(th);
    }
    double vx = 0.0, vy = 0.0;
    for (const auto& p : cloud.particles) {
        const double dx = p.pose.position.x - mx;
        const double dy = p.pose.position.y - my;
        vx += p.weight * dx * dx;
        vy += p.weight * dy * dy;
    }
    const double pos_std = std::sqrt(vx + vy);                  // combined xy std-dev
    const double R       = std::clamp(std::hypot(c, s), 1e-9, 1.0);
    const double yaw_std = std::sqrt(-2.0 * std::log(R));       // circular std-dev

    const bool moved_enough = global_rotation_ >= CONVERGED_MIN_ROTATION &&
                              global_travel_ >= CONVERGED_MIN_TRAVEL;
    if (pos_std < CONVERGED_POS_STD && yaw_std < CONVERGED_YAW_STD && moved_enough) {
        ++converged_streak_;
    } else {
        converged_streak_ = 0;
    }

    // Log at most once per second (wall time)
    static std::chrono::steady_clock::time_point last_log{};
    const auto now = std::chrono::steady_clock::now();
    if (now - last_log >= std::chrono::seconds(1)) {
        last_log = now;
        RCLCPP_INFO(rclcpp::get_logger("particle_filter"),
                    "Global localization: pos std %.3f m, yaw std %.1f deg, streak %d/%d | "
                    "turned %.0f/%.0f deg, drove %.2f/%.2f m",
                    pos_std, yaw_std * 180.0 / M_PI, converged_streak_, CONVERGED_COUNT,
                    global_rotation_ * 180.0 / M_PI, CONVERGED_MIN_ROTATION * 180.0 / M_PI,
                    global_travel_, CONVERGED_MIN_TRAVEL);
    }

    if (converged_streak_ >= CONVERGED_COUNT) {
        converged_ = true;
        num_particles_ = NUM_PARTICLES;  // next resample draws only NUM_PARTICLES
        sensor_model_.setRayStride(SensorModel::RAY_STRIDE);
        setGlobalScoring(false);
        free_cells_.clear();
        RCLCPP_INFO(rclcpp::get_logger("particle_filter"),
                    "Global localization CONVERGED at (%.2f, %.2f, %.1f deg); "
                    "shrinking to %d particles, ray stride %d",
                    mx, my, std::atan2(s, c) * 180.0 / M_PI,
                    num_particles_, sensor_model_.rayStride());
    }
}

// Accumulate timing stats and log them at most every 2 s (wall time, not ROS/sim time)
void ParticleFilter::recordUpdateTime(double ms)
{
    ++timing_count_;
    timing_sum_ms_ += ms;
    timing_max_ms_ = std::max(timing_max_ms_, ms);

    const auto now = std::chrono::steady_clock::now();
    if (now - timing_last_log_ >= std::chrono::seconds(2)) {
        timing_last_log_ = now;
        logTimingSummary("update timing");
    }
}

void ParticleFilter::logTimingSummary(const char* label) const
{
    if (timing_count_ == 0) return;
    RCLCPP_DEBUG(rclcpp::get_logger("particle_filter"),
                "%s: N=%d | mean %.2f ms | max %.2f ms | %d updates",
                label, num_particles_, timing_sum_ms_ / timing_count_,
                timing_max_ms_, timing_count_);
}

// N_eff = 1 / sum(w_i^2) for normalized weights.
// = N when all weights are equal; = 1 when a single particle holds all the weight.
double ParticleFilter::effectiveSampleSize(const nav2_msgs::msg::ParticleCloud& cloud)
{
    double sum_sq = 0.0;
    for (const auto& p : cloud.particles) sum_sq += p.weight * p.weight;
    return sum_sq > 0.0 ? 1.0 / sum_sq : 0.0;
}

// Accumulate N_eff and log mean / min / last over a 2 s window (wall time), then reset.
void ParticleFilter::recordNeff(double neff)
{
    neff_min_ = (neff_count_ == 0) ? neff : std::min(neff_min_, neff);
    neff_sum_ += neff;
    neff_last_ = neff;
    ++neff_count_;

    const auto now = std::chrono::steady_clock::now();
    if (now - neff_last_log_ >= std::chrono::seconds(2)) {
        neff_last_log_ = now;
        RCLCPP_INFO(rclcpp::get_logger("particle_filter"),
                    "N_eff (of %d): mean %.1f (%.0f%%) | min %.1f | last %.1f | %d updates",
                    num_particles_, neff_sum_ / neff_count_,
                    100.0 * (neff_sum_ / neff_count_) / num_particles_,
                    neff_min_, neff_last_, neff_count_);
        neff_count_ = 0;
        neff_sum_   = 0.0;
    }
}

ParticleFilter::~ParticleFilter()
{
    logTimingSummary("FINAL update timing");
}

void ParticleFilter::setGlobalScoring(bool on)
{
    sensor_model_.setFieldMode(on, GLOBAL_FIELD_SIGMA, GLOBAL_TEMPERATURE);
    sensor_model_.setPassThrough(on ? GLOBAL_PASS_PENALTY : 0.0, GLOBAL_PASS_EVERY);
}

nav2_msgs::msg::ParticleCloud ParticleFilter::randomCloud(int n)
{
    nav2_msgs::msg::ParticleCloud cloud;
    cloud.particles.resize(n);
    std::uniform_int_distribution<size_t>  pick_cell(0, free_cells_.size() - 1);
    std::uniform_real_distribution<double> in_cell(0.0, 1.0);
    std::uniform_real_distribution<double> yaw_dist(-M_PI, M_PI);
    for (auto& p : cloud.particles) {
        const size_t idx = free_cells_[pick_cell(random_gen)];
        p.pose = geometry_msgs::msg::Pose();
        p.pose.position.x  = free_ox_ + (idx % free_width_ + in_cell(random_gen)) * free_res_;
        p.pose.position.y  = free_oy_ + (idx / free_width_ + in_cell(random_gen)) * free_res_;
        p.pose.orientation = quaternionFromYaw(yaw_dist(random_gen));
        p.weight = 1.0 / n;
    }
    return cloud;
}

// Low-variance (systematic) sampling of n particles from a weighted cloud
nav2_msgs::msg::ParticleCloud ParticleFilter::sample(const nav2_msgs::msg::ParticleCloud& cloud, int n) const
{
    nav2_msgs::msg::ParticleCloud out;
    out.particles.reserve(n);
    std::uniform_real_distribution<double> unif(0.0, 1.0 / n);
    const double offset = unif(random_gen);
    size_t i = 0;
    double c = cloud.particles[0].weight;
    for (int m = 0; m < n; ++m) {
        const double U = offset + static_cast<double>(m) / n;
        while (U > c && i + 1 < cloud.particles.size()) c += cloud.particles[++i].weight;
        out.particles.push_back(cloud.particles[i]);
    }
    return out;
}

nav2_msgs::msg::ParticleCloud ParticleFilter::resampleParticles(const nav2_msgs::msg::ParticleCloud& cloud) const
{
    nav2_msgs::msg::ParticleCloud resampled;
    resampled.particles.reserve(num_particles_);

    std::uniform_real_distribution<double> unif(0.0, 1.0 / num_particles_);
    double random_offset = unif(random_gen);

    int i = 0;
    double c = cloud.particles[0].weight;
    for (int m = 1; m <= num_particles_; ++m) {
        double U = random_offset + (static_cast<double>(m) - 1.0) / num_particles_;
        while (U > c && i < static_cast<int>(cloud.particles.size()) - 1) {
            i++;
            c += cloud.particles[i].weight;
        }
        resampled.particles.push_back(cloud.particles[i]);
    }

    // Resampled particles are equally weighted. Tracking mode multiplies the next
    // likelihood into these weights, so stale weights must not carry over.
    const double w = 1.0 / static_cast<double>(resampled.particles.size());
    for (auto& p : resampled.particles) p.weight = w;

    return resampled;
}

// (Optional) Replace a fraction of low-quality particles with random poses
// to recover from catastrophic localization failure ("kidnapped robot").
void ParticleFilter::reinvigorateParticles(nav2_msgs::msg::ParticleCloud& cloud)
{
    (void)cloud;
}

geometry_msgs::msg::Pose ParticleFilter::computeEstimatePose(const nav2_msgs::msg::ParticleCloud& cloud) const
{
    // Pick the top ESTIMATE_TOP_FRACTION of particles by weight so that
    // low-weight outliers don't drag the estimate.
    const size_t n = cloud.particles.size();
    const size_t k = std::clamp<size_t>(
        static_cast<size_t>(std::ceil(ESTIMATE_TOP_FRACTION * static_cast<double>(n))), 1, n);

    std::vector<size_t> idx(n);
    std::iota(idx.begin(), idx.end(), 0);
    std::partial_sort(idx.begin(), idx.begin() + k, idx.end(),
                      [&](size_t a, size_t b) {
                          return cloud.particles[a].weight > cloud.particles[b].weight;
                      });

    double x=0.0, y=0.0, cos_sum=0.0, sin_sum=0.0, w_sum=0.0;

    for (size_t j = 0; j < k; ++j) {
        const auto& p = cloud.particles[idx[j]];
        const double w = p.weight;
        const double theta = yawFromQuaternion(p.pose.orientation);

        x+= w * p.pose.position.x;
        y+= w * p.pose.position.y;
        cos_sum += w * std::cos(theta);
        sin_sum += w * std::sin(theta);
        w_sum += w;
    }
    x /= w_sum;
    y /= w_sum;
    const double theta = std::atan2(sin_sum, cos_sum);

    geometry_msgs::msg::Pose est;
    est.position.x = x;
    est.position.y = y;
    est.orientation = quaternionFromYaw(theta);
    return est;
}