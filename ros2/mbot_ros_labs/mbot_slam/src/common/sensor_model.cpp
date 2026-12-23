#include "common/sensor_model.hpp"
#include "common/utils.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

SensorModel::SensorModel()
    : ray_stride_{RAY_STRIDE}
{}

double SensorModel::occupancyToLogOdds(int8_t occupancy) const
{
    if (occupancy < 0) return 0.0;  // Unknown cell
    double p = std::clamp(occupancy / 100.0, 0.01, 0.99);
    return std::log(p / (1.0 - p));
}

bool SensorModel::isCellInGrid(int x, int y, const nav_msgs::msg::OccupancyGrid& map) const
{
    return (x >= 0 && x < static_cast<int>(map.info.width) &&
            y >= 0 && y < static_cast<int>(map.info.height));
}

int8_t SensorModel::getOccupancy(int x, int y, const nav_msgs::msg::OccupancyGrid& map) const
{
    if (!isCellInGrid(x, y, map)) return -1;
    return map.data[y * map.info.width + x];
}

bool SensorModel::worldToGrid(double world_x, double world_y,
                              const nav_msgs::msg::OccupancyGrid& map,
                              int& grid_x, int& grid_y) const
{
    const auto& origin = map.info.origin;
    const float res = map.info.resolution;
    grid_x = static_cast<int>(std::floor((world_x - origin.position.x) / res));
    grid_y = static_cast<int>(std::floor((world_y - origin.position.y) / res));
    return isCellInGrid(grid_x, grid_y, map);
}

void SensorModel::ensureDistanceField(const nav_msgs::msg::OccupancyGrid& map) const
{
    const auto& info = map.info;
    if (!dist_.empty() && dist_w_ == info.width && dist_h_ == info.height &&
        dist_res_ == info.resolution && dist_ox_ == info.origin.position.x &&
        dist_oy_ == info.origin.position.y && dist_sec_ == map.header.stamp.sec &&
        dist_nsec_ == map.header.stamp.nanosec) {
        return;   // same map as last time
    }
    const int W = static_cast<int>(info.width), H = static_cast<int>(info.height);
    const float INF = 1e9f, A = 1.0f, B = 1.41421356f;
    dist_.assign(static_cast<size_t>(W) * H, INF);
    for (size_t i = 0; i < dist_.size(); ++i) {
        if (map.data[i] > 50) dist_[i] = 0.0f;           // occupied
    }
    // Two-pass chamfer distance transform (in cells)
    auto at = [&](int x, int y) -> float& { return dist_[static_cast<size_t>(y) * W + x]; };
    for (int y = 0; y < H; ++y) {
        for (int x = 0; x < W; ++x) {
            float& d = at(x, y);
            if (x > 0)              d = std::min(d, at(x - 1, y) + A);
            if (y > 0)              d = std::min(d, at(x, y - 1) + A);
            if (x > 0 && y > 0)     d = std::min(d, at(x - 1, y - 1) + B);
            if (x < W - 1 && y > 0) d = std::min(d, at(x + 1, y - 1) + B);
        }
    }
    for (int y = H - 1; y >= 0; --y) {
        for (int x = W - 1; x >= 0; --x) {
            float& d = at(x, y);
            if (x < W - 1)              d = std::min(d, at(x + 1, y) + A);
            if (y < H - 1)              d = std::min(d, at(x, y + 1) + A);
            if (x < W - 1 && y < H - 1) d = std::min(d, at(x + 1, y + 1) + B);
            if (x > 0 && y < H - 1)     d = std::min(d, at(x - 1, y + 1) + B);
        }
    }
    for (auto& d : dist_) d *= static_cast<float>(info.resolution);
    dist_w_ = info.width;  dist_h_ = info.height;  dist_res_ = info.resolution;
    dist_ox_ = info.origin.position.x;  dist_oy_ = info.origin.position.y;
    dist_sec_ = map.header.stamp.sec;   dist_nsec_ = map.header.stamp.nanosec;
}

double SensorModel::distanceAt(double x, double y) const
{
    const int cx = static_cast<int>(std::floor((x - dist_ox_) / dist_res_));
    const int cy = static_cast<int>(std::floor((y - dist_oy_) / dist_res_));
    if (cx < 0 || cy < 0 || cx >= static_cast<int>(dist_w_) || cy >= static_cast<int>(dist_h_)) return -1.0;
    return dist_[static_cast<size_t>(cy) * dist_w_ + cx];
}

double SensorModel::agreement(const MovingLaserScan& scan, double tol, double near, int& n_near) const
{
    int good = 0;
    n_near = 0;
    for (const auto& ray : scan) {
        const double angle = wrapToPi(ray.theta + M_PI);     // lidar is mounted backward
        const double d = distanceAt(ray.origin.x + ray.range * std::cos(angle),
                                    ray.origin.y + ray.range * std::sin(angle));
        if (d < 0.0 || d > near) continue;
        ++n_near;
        if (d <= tol) ++good;
    }
    return n_near > 0 ? static_cast<double>(good) / n_near : 1.0;
}

double SensorModel::fieldLikelihood(const MovingLaserScan& scan,
                                    const nav_msgs::msg::OccupancyGrid& map) const
{
    const double res = map.info.resolution;
    const double dmax = 3.0 * field_sigma_;
    const double inv_2s2 = 1.0 / (2.0 * field_sigma_ * field_sigma_);
    double score = 0.0;
    int ray_count = 0, scored_count = 0;

    for (const auto& ray : scan) {
        if ((ray_count++ % ray_stride_) != 0) continue;
        const double angle = wrapToPi(ray.theta + M_PI);     // lidar is mounted backward
        const double dx = std::cos(angle), dy = std::sin(angle);

        double d = distanceAt(ray.origin.x + ray.range * dx, ray.origin.y + ray.range * dy);
        d = (d < 0.0) ? dmax : std::min(d, dmax);
        score -= d * d * inv_2s2;

        // Pass-through: sphere-trace from the robot towards the endpoint; hitting a wall
        // well before the endpoint means this pose would have the ray go through a wall.
        if (pass_penalty_ > 0.0 && (scored_count++ % pass_every_) == 0) {
            const double stop = ray.range - 2.0 * res;
            double s = 0.10;
            while (s < stop) {
                const double c = distanceAt(ray.origin.x + s * dx, ray.origin.y + s * dy);
                if (c < 0.0) break;                          // left the map: nothing in the way
                if (c < 0.5 * res) { score -= pass_penalty_; break; }
                s += std::max(c - 1.5 * res, 0.5 * res);
            }
        }
    }
    return score;
}

double SensorModel::likelihood(const MovingLaserScan& scan,
                               const nav_msgs::msg::OccupancyGrid& map) const
{
    if (field_mode_) return fieldLikelihood(scan, map);

    double score = 0.0;
    int ray_count = 0;
    int scored_count = 0;
    const float res = map.info.resolution;

    for (const auto& ray : scan) {
        if ((ray_count++ % ray_stride_) != 0) continue;

        // Lidar is mounted backward (180 degree offset)
        double angle = wrapToPi(ray.theta + M_PI);
        double dx = std::cos(angle);
        double dy = std::sin(angle);

        // Ray endpoint
        double end_x = ray.origin.x + ray.range * dx;
        double end_y = ray.origin.y + ray.range * dy;

        // Negative evidence (global localization only): penalize rays that would pass
        // through an occupied cell before reaching their endpoint.
        if (pass_penalty_ > 0.0 && (scored_count++ % pass_every_) == 0) {
            const double stop = ray.range - 2.0 * res;     // the wall it hits is not "in the way"
            for (double s = 0.10; s < stop; s += res) {
                int cx, cy;
                if (!worldToGrid(ray.origin.x + s * dx, ray.origin.y + s * dy, map, cx, cy)) break;
                if (occupancyToLogOdds(getOccupancy(cx, cy, map)) > 0.0) {
                    score -= pass_penalty_;
                    break;
                }
            }
        }

        // Log odds of the cell `offset` meters from the endpoint along the ray
        // (0 = endpoint, +res = one cell after, -res = one cell before).
        // Returns 0 (no evidence) if that point is outside the map.
        auto logOddsAlongRay = [&](double offset) {
            int cx, cy;
            if (!worldToGrid(end_x + offset * dx, end_y + offset * dy, map, cx, cy)) return 0.0;
            return occupancyToLogOdds(getOccupancy(cx, cy, map));
        };

        // Endpoint hit scores fully; otherwise a hit one cell after, then
        // one cell before, scores a fraction (tolerates small range error).
        // Tune RAY_STRIDE / ADJACENT_FRACTION in sensor_model.hpp.
        if (double lo = logOddsAlongRay(0.0); lo > 0) {
            score += lo;
        } else if (double lo_after = logOddsAlongRay(res); lo_after > 0) {
            score += ADJACENT_FRACTION * lo_after;
        } else if (double lo_before = logOddsAlongRay(-res); lo_before > 0) {
            score += ADJACENT_FRACTION * lo_before;
        }
    }

    return score;
}

nav2_msgs::msg::ParticleCloud SensorModel::weightParticles(const nav2_msgs::msg::ParticleCloud& proposal,
                                                           const geometry_msgs::msg::Pose&      scan_start_rel,
                                                           const sensor_msgs::msg::LaserScan&   scan,
                                                           const nav_msgs::msg::OccupancyGrid&  map) const
{
    nav2_msgs::msg::ParticleCloud posterior = proposal;
    if (posterior.particles.empty()) return posterior;
    if (field_mode_) ensureDistanceField(map);
    const double temperature = field_mode_ ? field_temperature_ : WEIGHT_TEMPERATURE;

    // Score each particle (score is a sum of log-odds, i.e. a log-likelihood)
    double max_score = -std::numeric_limits<double>::infinity();
    for (size_t i = 0; i < posterior.particles.size(); ++i) {
        const auto& end_pose = proposal.particles[i].pose;
        MovingLaserScan deskewed_scan(scan, composePose2D(end_pose, scan_start_rel), end_pose);
        posterior.particles[i].weight = likelihood(deskewed_scan, map);
        max_score = std::max(max_score, posterior.particles[i].weight);
    }

    // Convert log-likelihood scores to weights. Subtracting max_score keeps
    // exp() from overflowing; the best particle gets weight 1 before
    // normalization, so sum_w >= 1 and no zero-division guard is needed.
    double sum_w = 0.0;
    for (auto& p : posterior.particles) {
        p.weight = std::exp((p.weight - max_score) / temperature);
        sum_w += p.weight;
    }

    // Normalize
    for (auto& p : posterior.particles) p.weight /= sum_w;

    return posterior;
}
