#pragma once

#include "geometry_msgs/msg/pose2_d.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "mbot_interfaces/msg/pose2_d_array.hpp"
#include "obstacle_distance_grid.hpp"

#include <vector>
#include <unordered_map>
#include <queue>

struct AStarNode {
    int x, y;         // grid coordinates
    float cost;       // g-cost - cost to get here from the start.
    float priority;   // f-cost = g-cost + h-cost
    bool operator>(const AStarNode& other) const {
        return priority > other.priority;
    }
};

class AStarPlanner {
public:
    AStarPlanner() = default;

    bool planPath(const ObstacleDistanceGrid& dist_grid,
                  const geometry_msgs::msg::Pose2D& start,
                  const geometry_msgs::msg::Pose2D& goal,
                  mbot_interfaces::msg::Pose2DArray& path);

    // Soft obstacle penalty in [0, 1] for a cell at obstacle distance d (meters):
    // 1 at inflation_radius_, falling to 0 at max_cost_dist_ and beyond.
    float obstaclePenalty(float d) const;

    float inflationRadius() const { return inflation_radius_; }

private:
    float heuristic(int x1, int y1, int x2, int y2);

    std::vector<std::pair<int, int>> backtraceWaypoints(
        const std::unordered_map<int, int>& came_from, int goal_idx, int width);

    mbot_interfaces::msg::Pose2DArray smoothPath(
        const ObstacleDistanceGrid& dist_grid,
        const mbot_interfaces::msg::Pose2DArray& raw_path);

    // True if every point on the segment is at least min_clearance from obstacles.
    bool isLineFree(const ObstacleDistanceGrid& dist_grid,
                    float x0, float y0,
                    float x1, float y1,
                    float min_clearance);

    // Obstacle distance at a world point (0 if outside the grid).
    float distanceAt(const ObstacleDistanceGrid& dist_grid, float x, float y) const;

    int toIndex(int x, int y, int width) const { return y * width + x; }

    float inflation_radius_ = 0.13f;  // hard limit: cells closer than this are impassable
    float max_cost_dist_    = 0.40f;  // soft limit: beyond this, walls add no extra cost
    float cost_weight_      = 3.0f;   // step cost multiplier at the hard limit is (1 + weight)
    float cost_exponent_    = 2.0f;   // shape of the penalty falloff (1 = linear)
    float smooth_clearance_ = 0.16f;  // preferred clearance for smoothed shortcuts
};
