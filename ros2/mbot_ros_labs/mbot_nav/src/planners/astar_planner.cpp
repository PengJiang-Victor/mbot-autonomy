#include "planners/astar_planner.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

float AStarPlanner::heuristic(int x1, int y1, int x2, int y2) {
    return std::hypot(x2 - x1, y2 - y1);
}

float AStarPlanner::obstaclePenalty(float d) const {
    if (d >= max_cost_dist_) return 0.0f;
    float t = (max_cost_dist_ - d) / (max_cost_dist_ - inflation_radius_);
    t = std::clamp(t, 0.0f, 1.0f);
    return std::pow(t, cost_exponent_);
}

float AStarPlanner::distanceAt(const ObstacleDistanceGrid& dist_grid, float x, float y) const
{
    int gx = static_cast<int>((x - dist_grid.getOrigin().position.x) / dist_grid.getResolution());
    int gy = static_cast<int>((y - dist_grid.getOrigin().position.y) / dist_grid.getResolution());
    if (!dist_grid.isCellInGrid(gx, gy)) return 0.0f;
    return dist_grid.getDistance(gx, gy);
}

bool AStarPlanner::isLineFree(const ObstacleDistanceGrid& dist_grid, float x0, float y0, float x1, float y1,
                              float min_clearance)
{
    const float step = dist_grid.getResolution() * 0.5f;
    const float dx = x1 - x0;
    const float dy = y1 - y0;
    const float dist = std::hypot(dx, dy);
    const float angle = std::atan2(dy, dx);

    for (float d = 0.0f; d <= dist; d += step) {
        float x = x0 + std::cos(angle) * d;
        float y = y0 + std::sin(angle) * d;
        int grid_x = static_cast<int>((x - dist_grid.getOrigin().position.x) / dist_grid.getResolution());
        int grid_y = static_cast<int>((y - dist_grid.getOrigin().position.y) / dist_grid.getResolution());
        if (!dist_grid.isCellInGrid(grid_x, grid_y) || dist_grid.getDistance(grid_x, grid_y) < min_clearance) {
            return false;
        }
    }
    return true;
}

std::vector<std::pair<int, int>> AStarPlanner::backtraceWaypoints(
    const std::unordered_map<int, int>& came_from, int goal_idx, int width)
{
    std::vector<std::pair<int, int>> path;
    int current = goal_idx;

    while (true) {
        path.emplace_back(current % width, current / width);
        int next = came_from.at(current);
        if (next == current) break; // We found the start node!
        current = next;
    }

    std::reverse(path.begin(), path.end());
    return path;
}

bool AStarPlanner::planPath(const ObstacleDistanceGrid& dist_grid,
                            const geometry_msgs::msg::Pose2D& start,
                            const geometry_msgs::msg::Pose2D& goal,
                            mbot_interfaces::msg::Pose2DArray& path) {
    path.poses.clear();

    mbot_interfaces::msg::Pose2DArray raw_path;

    const float res = dist_grid.getResolution();
    const float origin_x  = dist_grid.getOrigin().position.x;
    const float origin_y  = dist_grid.getOrigin().position.y;
    const int width = dist_grid.getWidth();

    // start and goal in grid coordinates
    int start_x = static_cast<int>((start.x - origin_x) / res);
    int start_y = static_cast<int>((start.y - origin_y) / res);
    int goal_x = static_cast<int>((goal.x - origin_x) / res);
    int goal_y = static_cast<int>((goal.y - origin_y) / res);

    // Min-priority queue
    std::priority_queue<AStarNode, std::vector<AStarNode>, std::greater<>> open;
    // Hash tables, similar to python's dict
    std::unordered_map<int, float> cost_so_far;
    std::unordered_map<int, int> came_from;

    int start_idx = toIndex(start_x, start_y, width);
    int goal_idx = toIndex(goal_x, goal_y, width);

    open.push({start_x, start_y, 0.0f, heuristic(start_x, start_y, goal_x, goal_y)});
    cost_so_far[start_idx] = 0.0f;
    came_from[start_idx] = start_idx;

    struct Offset { int x; int y; };
    const std::vector<Offset> connected_neighbors = {
        {1, 0}, {-1, 0}, {0, 1}, {0, -1},  // Cardinal directions
        {1, 1}, {1, -1}, {-1, 1}, {-1, -1} // Diagonals
    };

    while (!open.empty()) {
        AStarNode current = open.top();
        open.pop();
        int curr_idx = toIndex(current.x, current.y, width);

        if (current.cost > cost_so_far[curr_idx]) continue;

        // If this cell is inside the inflation zone (only possible near the start, e.g.
        // when localization or a wobble puts the robot close to a wall), allow moves to
        // neighbors that are strictly farther from obstacles so the search can climb out.
        const float current_distance = dist_grid.getDistance(current.x, current.y);
        const bool in_inflation = current_distance < inflation_radius_;

        if (curr_idx == goal_idx) {
            // goal reached, generate the path
            auto waypoints_idx = backtraceWaypoints(came_from, goal_idx, width);
            for (size_t i = 0; i < waypoints_idx.size(); ++i) {
                const auto& [x, y] = waypoints_idx[i];
                // generate world frame pose at the cell center
                geometry_msgs::msg::Pose2D pose;
                pose.x = (x + 0.5f) * res + origin_x;
                pose.y = (y + 0.5f) * res + origin_y;
                if (i < waypoints_idx.size() - 1) {
                    const auto& [next_x, next_y] = waypoints_idx[i + 1];
                    pose.theta = std::atan2(next_y - y, next_x - x);
                } else if (i > 0) {
                    const auto& [prev_x, prev_y] = waypoints_idx[i - 1];
                    pose.theta = std::atan2(y - prev_y, x - prev_x);
                } else {
                    pose.theta = 0.0f;
                }
                raw_path.poses.push_back(pose);
            }
            // Anchor the endpoints to the exact start and goal positions instead of
            // their cell centers. smoothPath() recomputes all headings afterwards.
            raw_path.poses.front().x = start.x;
            raw_path.poses.front().y = start.y;
            raw_path.poses.back().x = goal.x;
            raw_path.poses.back().y = goal.y;
            path = smoothPath(dist_grid, raw_path);
            return true;
        }

        for (const auto& offset : connected_neighbors) {
            int nx = current.x + offset.x;
            int ny = current.y + offset.y;

            // TODO: check neighbors, calcualte costs, then update cost_so_far, came_from, and open
            // hints: utilize dist_grid.getDistance() and dist_grid.getOccupancy()
            if (!dist_grid.isCellInGrid(nx, ny)) continue;
            if (dist_grid.getOccupancy(nx, ny) < 0) continue;
            float obstacle_distance = dist_grid.getDistance(nx, ny);
            if (obstacle_distance < inflation_radius_) {
                bool climbing_out = in_inflation && obstacle_distance > current_distance;
                if (!climbing_out) continue;
            }

            // Step length (1 or sqrt(2) cells), inflated near obstacles so A* prefers clearance.
            // Penalty >= 0 keeps the Euclidean heuristic admissible.
            float step = heuristic(current.x, current.y, nx, ny);
            float new_cost = current.cost + step * (1.0f + cost_weight_ * obstaclePenalty(obstacle_distance));
            int neighbor_idx = toIndex(nx, ny, width);
            if (cost_so_far.find(neighbor_idx) == cost_so_far.end() || new_cost < cost_so_far[neighbor_idx]) {
                cost_so_far[neighbor_idx] = new_cost;
                float priority = new_cost + heuristic(nx, ny, goal_x, goal_y);
                open.push({nx, ny, new_cost, priority});
                came_from[neighbor_idx] = curr_idx;
            }
        }
    }

    return false;
}

mbot_interfaces::msg::Pose2DArray AStarPlanner::smoothPath(
    const ObstacleDistanceGrid& dist_grid, const mbot_interfaces::msg::Pose2DArray& raw_path)
{
    mbot_interfaces::msg::Pose2DArray pruned;
    if (raw_path.poses.empty()) return pruned;

    const size_t n = raw_path.poses.size();

    // Clearance of each raw A* point, so a shortcut can be compared against the
    // stretch of A* path it would replace.
    std::vector<float> raw_clearance(n);
    for (size_t k = 0; k < n; ++k) {
        raw_clearance[k] = distanceAt(dist_grid, raw_path.poses[k].x, raw_path.poses[k].y);
    }

    size_t i = 0;
    pruned.poses.push_back(raw_path.poses[0]);

    // If the robot starts inside the inflation zone, A* climbed straight out of it.
    // Go directly to the first point outside the zone, so the start's low clearance
    // doesn't let a shortcut from the start run along the wall.
    if (raw_clearance[0] < inflation_radius_) {
        size_t k = 1;
        while (k < n - 1 && raw_clearance[k] < inflation_radius_) k++;
        if (k < n) {
            pruned.poses.push_back(raw_path.poses[k]);
            i = k;
        }
    }

    while (i < n - 1) {
        size_t j = i + 1;
        // Smallest clearance along the raw A* path from i to the candidate endpoint.
        float raw_min = std::min(raw_clearance[i], raw_clearance[j]);
        while (j + 1 < n) {
            raw_min = std::min(raw_min, raw_clearance[j + 1]);
            // Shortcuts must keep smooth_clearance_ from walls, except where A*'s own
            // path was already tighter; then they must be no tighter than A*'s path.
            // This keeps shortcuts away from walls in open space without breaking
            // narrow passages into a staircase of grid-cell waypoints.
            float required = std::min(smooth_clearance_, raw_min);
            if (!isLineFree(dist_grid, raw_path.poses[i].x, raw_path.poses[i].y,
                            raw_path.poses[j + 1].x, raw_path.poses[j + 1].y, required)) {
                break;
            }
            j++;
        }
        pruned.poses.push_back(raw_path.poses[j]);
        i = j;
    }

    for (size_t k = 0; k + 1 < pruned.poses.size(); ++k) {
        auto& a = pruned.poses[k];
        const auto& b = pruned.poses[k + 1];
        a.theta = std::atan2(b.y - a.y, b.x - a.x);
    }
    if (pruned.poses.size() > 1)
        pruned.poses.back().theta = pruned.poses[pruned.poses.size() - 2].theta;

    return pruned;
}
