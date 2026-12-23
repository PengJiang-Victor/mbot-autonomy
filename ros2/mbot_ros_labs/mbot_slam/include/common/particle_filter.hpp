#pragma once

#include "common/action_model.hpp"
#include "common/sensor_model.hpp"
#include "common/mapping.hpp"

#include <geometry_msgs/msg/pose.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav2_msgs/msg/particle_cloud.hpp>

#include <vector>
#include <random>
#include <cmath>
#include <chrono>

// ParticleFilter class
class ParticleFilter
{
public:
    // Configuration constants
    static constexpr int NUM_PARTICLES = 500;

    // Tracking mode: resample only when N_eff < RESAMPLE_NEFF_FRACTION * N; otherwise the
    // particles keep their weights and the next scan's likelihood multiplies into them.
    // 1.0 = resample every update: in replay of the event1 bags this was as good as or
    // better than 0.5 at WEIGHT_TEMPERATURE 2000 (weights are flat enough to not collapse).
    static constexpr double RESAMPLE_NEFF_FRACTION = 1.0;

    // Scan-match refinement (refineEstimate): hill-climb the estimate on a likelihood
    // field of the map, then shift the whole cloud by the same correction.
    // Replay of the event1 bags: mean pose error 2.4 cm -> 1.0-1.3 cm, ~5 ms per scan on the Pi.
    static constexpr double REFINE_SIGMA      = 0.05;   // m, likelihood-field width
    static constexpr int    REFINE_RAY_STRIDE = 2;
    static constexpr double REFINE_MAX_SHIFT  = 0.08;   // m / rad: larger corrections are rejected

    // Global localization defaults (unknown initial pose).
    // Compute budget at ~10 Hz scans is ~600 particles at ray stride 2, i.e.
    // particles / stride <= ~300. 2000 particles at stride 8 = 250, within budget.
    static constexpr int GLOBAL_NUM_PARTICLES   = 2000;
    static constexpr int GLOBAL_RAY_STRIDE      = 8;
    // Cells with occupancy in [0, GLOBAL_FREE_THRESHOLD] are valid spawn locations
    // (-1 = unknown and higher values = likely occupied are excluded).
    static constexpr int GLOBAL_FREE_THRESHOLD  = 20;

    // Convergence: the weighted posterior must have position std-dev below
    // CONVERGED_POS_STD (m) and circular heading std-dev below CONVERGED_YAW_STD (rad)
    // for CONVERGED_COUNT consecutive filter updates, AND the robot must have turned at
    // least CONVERGED_MIN_ROTATION and driven CONVERGED_MIN_TRAVEL since global init
    // (so the scans have had a chance to tell look-alike places apart). The filter then
    // shrinks to NUM_PARTICLES, restores SensorModel::RAY_STRIDE and turns the
    // pass-through penalty off.
    static constexpr double CONVERGED_POS_STD = 0.10;
    static constexpr double CONVERGED_YAW_STD = 10.0 * M_PI / 180.0;
    static constexpr int    CONVERGED_COUNT   = 10;
    static constexpr double CONVERGED_MIN_ROTATION = 1.9 * M_PI;   // rad, ~342 deg
    static constexpr double CONVERGED_MIN_TRAVEL   = 0.6;          // m (two 0.3 m patrol drive cycles)

    // Global mode scoring (see SensorModel::setFieldMode / setPassThrough): likelihood
    // field with GLOBAL_FIELD_SIGMA, weights at GLOBAL_TEMPERATURE, and a penalty for
    // rays passing through walls on every GLOBAL_PASS_EVERY-th scored ray.
    static constexpr double GLOBAL_FIELD_SIGMA  = 0.12;     // m
    static constexpr double GLOBAL_TEMPERATURE  = 20.0;
    static constexpr double GLOBAL_PASS_PENALTY = 6.0;
    static constexpr int    GLOBAL_PASS_EVERY   = 1;
    // Global mode sampling: on the first scan, score GLOBAL_POOL_SIZE random poses and
    // keep num_particles of them (drawn by weight), so particles start near every
    // plausible place, including the truth. Then on every update until convergence,
    // replace GLOBAL_INJECT_FRACTION of the particles with poses drawn (by weight on the
    // current scan) from a fresh pool of GLOBAL_INJECT_POOL random poses, in case the
    // true cluster was missed.
    static constexpr int    GLOBAL_POOL_SIZE       = 30000;
    static constexpr int    GLOBAL_INJECT_POOL     = 1000;     // lower = faster updates (Pi!)
    static constexpr double GLOBAL_INJECT_FRACTION = 0.05;

    ParticleFilter();
    ~ParticleFilter();  // prints the update timing summary

    // Initialize all particles at 'pose' and set the action model odometry baseline.
    // Puts the filter in tracking mode (NUM_PARTICLES, default ray stride, converged).
    void initialize(const geometry_msgs::msg::Pose& pose, const nav_msgs::msg::Odometry& odom);

    // Global localization: spread 'num_particles' particles uniformly over the free
    // cells of 'map' with uniform random headings, and set the odometry baseline.
    // Uses 'ray_stride' until converged, then shrinks to tracking mode.
    // Returns false (and leaves the filter untouched) if the map has no free cells.
    bool initializeGlobal(const nav_msgs::msg::OccupancyGrid& map,
                          const nav_msgs::msg::Odometry& odom,
                          int num_particles = GLOBAL_NUM_PARTICLES,
                          int free_threshold = GLOBAL_FREE_THRESHOLD,
                          int ray_stride = GLOBAL_RAY_STRIDE);

    int  numParticles() const { return num_particles_; }
    // False while a global localization is still searching; true in tracking mode.
    bool isConverged() const { return converged_; }

    // Main update cycle
    // Full MCL step: prediction + measurement + resample
    // Returns best-estimate pose in the map frame
    // odom:            odometry at the END of the scan (last ray)
    // odom_scan_start: odometry pose at the START of the scan (first ray), used for deskewing
    geometry_msgs::msg::Pose update(const nav_msgs::msg::Odometry&      odom,
                                    const geometry_msgs::msg::Pose&     odom_scan_start,
                                    const sensor_msgs::msg::LaserScan&  scan,
                                    const nav_msgs::msg::OccupancyGrid& map);

    // Fine-align the current estimate to `map` with the same scan (call right after an
    // update() whose lastUpdateRan() is true). Moves the particle cloud with it and
    // returns the refined estimate. Returns the estimate unchanged if the correction
    // would exceed REFINE_MAX_SHIFT.
    geometry_msgs::msg::Pose refineEstimate(const nav_msgs::msg::Odometry&      odom,
                                            const geometry_msgs::msg::Pose&     odom_scan_start,
                                            const sensor_msgs::msg::LaserScan&  scan,
                                            const nav_msgs::msg::OccupancyGrid& map);

    // Scan quality check before mapping (see SensorModel::agreement): of the endpoints of
    // the (already deskewed) scan within `near` m of a wall in `map`, the fraction within
    // `tol` m. Uses the refinement's distance field, so no extra work if refineEstimate()
    // already ran on this map.
    double mapAgreement(const MovingLaserScan& scan, const nav_msgs::msg::OccupancyGrid& map,
                        double tol, double near, int& n_near);

    // Getters
    const geometry_msgs::msg::Pose&       poseEstimate() const { return pose_estimate_; }
    // True if the most recent update() call ran a filter step (i.e. pose_estimate_ was recomputed)
    bool                                  lastUpdateRan() const { return last_update_ran_; }
    const nav2_msgs::msg::ParticleCloud&  particleCloud() const { return particle_cloud_; }
    SensorModel&                          sensorModel()        { return sensor_model_; }

private:
    nav2_msgs::msg::ParticleCloud resampleParticles(const nav2_msgs::msg::ParticleCloud& cloud) const;
    geometry_msgs::msg::Pose computeEstimatePose(const nav2_msgs::msg::ParticleCloud& cloud) const;

    // (Optional) Replace a fraction of low-quality particles with random poses
    void reinvigorateParticles(nav2_msgs::msg::ParticleCloud& cloud);

    // Data members
    int                           num_particles_;   // number of particles
    nav2_msgs::msg::ParticleCloud particle_cloud_;  // particle cloud with header (frame_id, timestamp) and particles array
    geometry_msgs::msg::Pose      pose_estimate_;   // single best guess

    ActionModel               action_model_;    // motion model
    SensorModel               sensor_model_;    // laser likelihood
    SensorModel               refine_model_;    // likelihood field used by refineEstimate()

    static constexpr double SIGMA_XY = 0.1;
    static constexpr double SIGMA_THETA = 0.1;

    // Pose estimate = weighted mean of the top fraction of particles by weight
    static constexpr double ESTIMATE_TOP_FRACTION = 0.1;

    // Global localization state
    bool converged_{true};              // false while global localization is searching
    int  converged_streak_{0};          // consecutive updates meeting the convergence thresholds
    double global_rotation_{0.0};       // |rotation| accumulated since global init (rad)
    bool   pool_init_pending_{false};   // score GLOBAL_POOL_SIZE poses on the first scan
    // Free cells of the map (for random poses during global localization)
    std::vector<size_t> free_cells_;
    double   free_res_{0.0}, free_ox_{0.0}, free_oy_{0.0};
    unsigned free_width_{0};
    nav2_msgs::msg::ParticleCloud randomCloud(int n);
    nav2_msgs::msg::ParticleCloud sample(const nav2_msgs::msg::ParticleCloud& cloud, int n) const;
    void setGlobalScoring(bool on);
    double global_travel_{0.0};         // distance driven since global init (m)
    geometry_msgs::msg::Pose last_odom_pose_;
    // Weighted position / heading spread of 'cloud'; shrinks the filter to tracking
    // mode once it has been tight for CONVERGED_COUNT updates.
    void checkConvergence(const nav2_msgs::msg::ParticleCloud& cloud);

    bool last_update_ran_{false};       // set by update(): did this call recompute pose_estimate_?
    bool needs_initial_update_{false};  // true until the first update() call, to allow for initial odometry baseline setup

    mutable std::mt19937      random_gen;       // pseudo-random generator for resampling

    // Update timing (moved-branch only: predict + weight + estimate + resample)
    int    timing_count_{0};
    double timing_sum_ms_{0.0};
    double timing_max_ms_{0.0};
    std::chrono::steady_clock::time_point timing_last_log_{};
    void recordUpdateTime(double ms);
    void logTimingSummary(const char* label) const;

    // Effective sample size N_eff = 1 / sum(w^2) of the normalized posterior weights.
    // Logged (INFO) as mean/min over a 2 s window to help tune WEIGHT_TEMPERATURE.
    static double effectiveSampleSize(const nav2_msgs::msg::ParticleCloud& cloud);
    int    neff_count_{0};
    double neff_sum_{0.0};
    double neff_min_{0.0};
    double neff_last_{0.0};
    std::chrono::steady_clock::time_point neff_last_log_{};
    void recordNeff(double neff);
};