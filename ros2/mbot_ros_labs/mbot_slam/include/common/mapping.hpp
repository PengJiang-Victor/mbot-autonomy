#pragma once

#include <vector>
#include <utility>
#include <cmath>
#include <limits>
#include <cstdint>

class OccupancyGrid {
public:
    OccupancyGrid(float width_m, float height_m, float resolution, float origin_x, float origin_y);

    void markCellOccupied(int x, int y);
    void markCellFree(int x, int y);

    // Convert log-odds to probability percentage [0-100]
    // -1 for unknown cells (ROS format)
    std::vector<int8_t> getOccupancyGrid() const;

    std::pair<int, int> worldToGrid(float x, float y) const;
    int gridToIndex(int x, int y) const;

    float getResolution() const { return resolution_; }
    int getWidth() const { return width_; }
    int getHeight() const { return height_; }
    float getOriginX() const { return origin_x_; }
    float getOriginY() const { return origin_y_; }

private:
    float resolution_;
    float origin_x_, origin_y_;
    int width_, height_;
    std::vector<float> log_odds_;  // flat row-major grid; NaN = unknown

    // Replay of the event1 bags (with scan-match refinement on): +0.85 / -0.2 / +-7 gave
    // 1.0 cm mean pose error; +0.6 / -0.4 / +-3.5 gave 1.8 cm (walls faded and the
    // matcher lost features).
    // Hit 0.5 (2026-12-16): with 0.85 a single stray lidar point (~6% of points land
    // > 4 cm off the wall) already made a cell 70% = occupied for the planner / map_saver,
    // and strays just outside a wall are never cleared. With 0.5 one hit is 62%, two are
    // needed. Replay: event1 wall thickness 2.98 -> 2.65 cells, pose 0.98 -> 1.04 cm.
    const float kHitLogOdds = 0.5f;
    const float kMissLogOdds = -0.2f;
    const float kMinLogOdds = -7.0f;
    const float kMaxLogOdds = 7.0f;
};

// Published-map cleanup ("surface only"): an occupied cell (>= occupied) that has no
// free neighbour (0 <= value < free, 8-neighbourhood) is set to unknown (-1). Walls keep
// their inner surface; returns seen through / over a wall and extra wall layers go.
// For the published map only: localization keeps using the full grid.
std::vector<int8_t> surfaceOnly(const std::vector<int8_t>& data, int width, int height,
                                int occupied = 50, int free = 25);

// Bresenham-style ray tracing from sensor origin to hit
std::vector<std::pair<int, int>> bresenhamRayTrace(
    float origin_x, float origin_y, float theta, float range, const OccupancyGrid& grid);