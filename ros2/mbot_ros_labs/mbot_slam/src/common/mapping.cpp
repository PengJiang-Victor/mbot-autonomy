#include "common/mapping.hpp"
#include <cmath>
#include <algorithm>

OccupancyGrid::OccupancyGrid(float width_m, float height_m, float resolution, float origin_x, float origin_y)
: resolution_(resolution), origin_x_(origin_x), origin_y_(origin_y)
{
    width_ = static_cast<int>(width_m / resolution);
    height_ = static_cast<int>(height_m / resolution);
    log_odds_.resize(width_ * height_, std::numeric_limits<float>::quiet_NaN());
}

void OccupancyGrid::markCellOccupied(int x, int y)
{
    int idx = gridToIndex(x, y);
    if (idx >= 0 && static_cast<size_t>(idx) < log_odds_.size())
    {
        if (std::isnan(log_odds_[idx])) log_odds_[idx] = 0.0f;
        log_odds_[idx] = std::clamp(log_odds_[idx] + kHitLogOdds, kMinLogOdds, kMaxLogOdds);

    }
}

void OccupancyGrid::markCellFree(int x, int y)
{
    int idx = gridToIndex(x, y);
    if (idx >= 0 && static_cast<size_t>(idx) < log_odds_.size())
    {
        if (std::isnan(log_odds_[idx])) log_odds_[idx] = 0.0f;
        log_odds_[idx] = std::clamp(log_odds_[idx] + kMissLogOdds, kMinLogOdds, kMaxLogOdds);
    }
}

std::vector<int8_t> OccupancyGrid::getOccupancyGrid() const
{
    std::vector<int8_t> result;
    result.reserve(log_odds_.size());

    for (float log_odds : log_odds_)
    {
        if (std::isnan(log_odds)) {
            result.push_back(-1);  // unknown
        } else {
            float prob = 1.0f - 1.0f / (1.0f + std::exp(log_odds));
            result.push_back(static_cast<int8_t>(std::round(prob * 100.0f)));
        }
    }

    return result;
}

std::pair<int, int> OccupancyGrid::worldToGrid(float x, float y) const {
    return {
        static_cast<int>((x - origin_x_) / resolution_),
        static_cast<int>((y - origin_y_) / resolution_)
    };
}

int OccupancyGrid::gridToIndex(int x, int y) const
{
    if (x < 0 || y < 0 || x >= width_ || y >= height_)
        return -1;
    return y * width_ + x;
}

std::vector<int8_t> surfaceOnly(const std::vector<int8_t>& data, int width, int height,
                                int occupied, int free)
{
    std::vector<int8_t> out = data;
    for (int y = 0; y < height; ++y) {
        for (int x = 0; x < width; ++x) {
            const int8_t v = data[static_cast<size_t>(y) * width + x];
            if (v < occupied) continue;
            bool touches_free = false;
            for (int dy = -1; dy <= 1 && !touches_free; ++dy) {
                for (int dx = -1; dx <= 1; ++dx) {
                    const int nx = x + dx, ny = y + dy;
                    if ((dx == 0 && dy == 0) || nx < 0 || ny < 0 || nx >= width || ny >= height) continue;
                    const int8_t n = data[static_cast<size_t>(ny) * width + nx];
                    if (n >= 0 && n < free) { touches_free = true; break; }
                }
            }
            if (!touches_free) out[static_cast<size_t>(y) * width + x] = -1;
        }
    }
    return out;
}

template <typename T>
int sign(T x) {
    return (x > 0) - (x < 0);
}

std::vector<std::pair<int, int>> bresenhamRayTrace(
    float origin_x, float origin_y, float theta, float range, const OccupancyGrid& grid)
{
    std::vector<std::pair<int, int>> cells;

    // Start and end point in world
    float end_x = origin_x + range * std::cos(theta);
    float end_y = origin_y + range * std::sin(theta);

    // Convert to grid coordinates
    auto [x0, y0] = grid.worldToGrid(origin_x, origin_y);
    auto [x1, y1] = grid.worldToGrid(end_x, end_y);

    int dx = std::abs(x1 - x0);
    int dy = std::abs(y1 - y0);
    int sx = sign(x1 - x0);
    int sy = sign(y1 - y0);
    int error = dx - dy;
    int x = x0;
    int y = y0;
    cells.emplace_back(x, y);
    int error2 = 0;
    while (x != x1 || y != y1) {
        error2 = 2*error;
        if (error2 >= -dy) {
            error -= dy;
            x += sx;
        }
        if (error2 <= dx) {
            error += dx;
            y += sy;
        }
        cells.emplace_back(x, y);
    }

    return cells;
}