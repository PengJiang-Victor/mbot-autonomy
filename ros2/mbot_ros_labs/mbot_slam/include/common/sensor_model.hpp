#pragma once

#include <sensor_msgs/msg/laser_scan.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <nav2_msgs/msg/particle_cloud.hpp>
#include "common/moving_laser_scan.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <vector>

class SensorModel
{
public:
    static constexpr int RAY_STRIDE = 2;
    static constexpr double ADJACENT_FRACTION = 0.5;
    // Particle weight = exp((score - max_score) / WEIGHT_TEMPERATURE).
    // Smaller = sharper (fewer particles survive resampling); larger = flatter.
    // Tuned by replaying the event1 bags against a ground-truth map (2026-12-15):
    // 100 -> 6.4 cm mean pose error, 500 -> 3.4 cm, 1000 -> 2.9 cm, 2000 -> 2.4 cm,
    // 4000 -> 2.3 cm but worse heading/maps. The hit-or-miss score is too coarse to
    // trust sharply; ParticleFilter::refineEstimate() supplies the fine alignment.
    static constexpr double WEIGHT_TEMPERATURE = 2000;

    explicit SensorModel();

    // Use every Nth ray when scoring. Larger = cheaper per particle, less precise.
    void setRayStride(int stride) { ray_stride_ = std::max(1, stride); }
    int  rayStride() const { return ray_stride_; }

    // Negative evidence: for every `every`-th scored ray, walk the map from the robot to
    // just before the ray's endpoint; if the ray passes through an occupied cell, subtract
    // `penalty` from the score. Without this, a particle whose rays would have to go
    // THROUGH walls (e.g. the mirror image of the true pose in a symmetric arena) scores
    // as well as the true pose, because only endpoints are checked. Costs ~30-60 map
    // lookups per checked ray, so it is meant for global localization. penalty <= 0: off.
    void setPassThrough(double penalty, int every) { pass_penalty_ = penalty; pass_every_ = std::max(1, every); }
    double passThroughPenalty() const { return pass_penalty_; }

    // Global-localization scoring ("likelihood field"): each ray scores by how far its
    // endpoint is from the nearest wall, -min(d, 3 sigma)^2 / (2 sigma^2), instead of
    // hit-or-miss. A particle a few cm / degrees off still scores well, so the true pose
    // is not lost just because no particle landed exactly on it. Weights then use
    // `temperature` instead of WEIGHT_TEMPERATURE. The pass-through check (if enabled)
    // sphere-traces along the ray using the same distance field.
    void setFieldMode(bool on, double sigma = 0.12, double temperature = 20.0)
    { field_mode_ = on; field_sigma_ = sigma; field_temperature_ = temperature; }
    bool fieldMode() const { return field_mode_; }

    double likelihood(const MovingLaserScan& scan,
                      const nav_msgs::msg::OccupancyGrid& map) const;

    // Apply sensor model to a proposal cloud: weight each particle by scan likelihood.
    // scan_start_rel is the robot pose at the scan's first ray expressed in the
    // robot frame at the scan's last ray (from odometry). Each particle's scan is
    // deskewed from (particle ⊕ scan_start_rel) to the particle pose, so the
    // deskew window always matches this scan's sweep, regardless of how much
    // motion accumulated since the last filter update.
    nav2_msgs::msg::ParticleCloud weightParticles(const nav2_msgs::msg::ParticleCloud& proposal,
                                                  const geometry_msgs::msg::Pose&      scan_start_rel,
                                                  const sensor_msgs::msg::LaserScan&   scan,
                                                  const nav_msgs::msg::OccupancyGrid&  map) const;

private:
    // occupancy is probability percentage [0-100]
    double occupancyToLogOdds(int8_t occupancy) const;

    bool worldToGrid(double world_x, double world_y,
                     const nav_msgs::msg::OccupancyGrid& map,
                     int& grid_x, int& grid_y) const;

    bool isCellInGrid(int x, int y, const nav_msgs::msg::OccupancyGrid& map) const;
    int8_t getOccupancy(int x, int y, const nav_msgs::msg::OccupancyGrid& map) const;

    int ray_stride_;
    double pass_penalty_{0.0};
    int pass_every_{4};

    // Likelihood-field mode
    bool   field_mode_{false};
    double field_sigma_{0.12};
    double field_temperature_{20.0};
    double fieldLikelihood(const MovingLaserScan& scan, const nav_msgs::msg::OccupancyGrid& map) const;

    // Distance (m) from each cell to the nearest occupied cell, cached per map
    mutable std::vector<float> dist_;
    mutable uint32_t dist_w_{0}, dist_h_{0};
    mutable double   dist_res_{0.0}, dist_ox_{0.0}, dist_oy_{0.0};
    mutable int32_t  dist_sec_{0};
    mutable uint32_t dist_nsec_{0};
    // Distance to the nearest wall at (x, y); negative if outside the map
    double distanceAt(double x, double y) const;

public:
    // Scan quality against the current map (needs ensureDistanceField first): of the ray
    // endpoints within `near` m of a known wall, the fraction within `tol` m of it.
    // Endpoints farther than `near` are new structure and are not counted. n_near
    // returns how many endpoints were counted.
    double agreement(const MovingLaserScan& scan, double tol, double near, int& n_near) const;

    // Build (or reuse, if the map is unchanged) the distance field used in field mode.
    // weightParticles() calls this itself; call it before likelihood() otherwise.
    void ensureDistanceField(const nav_msgs::msg::OccupancyGrid& map) const;
};
