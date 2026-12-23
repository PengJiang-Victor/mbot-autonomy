#include "frontier_explorer.hpp"
#include <queue>
#include <map>
#include <limits>
#include "rclcpp/rclcpp.hpp"

std::optional<geometry_msgs::msg::Pose2D> FrontierExplorer::selectGoal(
    const geometry_msgs::msg::Pose2D &robot_pose,
    const ObstacleDistanceGrid &dist_grid)
{
    // Convert robot pose to grid coordinates
    int robot_gx = static_cast<int>((robot_pose.x - dist_grid.getOrigin().position.x) / dist_grid.getResolution());
    int robot_gy = static_cast<int>((robot_pose.y - dist_grid.getOrigin().position.y) / dist_grid.getResolution());

    // Detect frontier cells
    auto raw_frontiers = detectFrontiers(robot_gx, robot_gy, dist_grid);

    if (raw_frontiers.empty()) {
        RCLCPP_INFO(rclcpp::get_logger("frontier_explorer"), "No frontiers found");
        return std::nullopt;
    }

    RCLCPP_INFO(rclcpp::get_logger("frontier_explorer"), "Found %zu frontier points", raw_frontiers.size());

    // Cluster frontiers by distance
    auto clustered = clusterFrontiers(raw_frontiers);

    // Pick the closest frontier cluster
    double closest_distance = std::numeric_limits<double>::max();
    geometry_msgs::msg::Point best_frontier;

    for (const auto& centroid : clustered) {
        double dx = centroid.x - robot_pose.x;
        double dy = centroid.y - robot_pose.y;
        double distance = std::sqrt(dx * dx + dy * dy);

        // Skip if too close to robot
        if (distance < min_frontier_distance) {
            continue;
        }

        if (distance < closest_distance) {
            closest_distance = distance;
            best_frontier = centroid;
        }
    }

    // Check if we found a valid frontier
    if (closest_distance == std::numeric_limits<double>::max()) {
        RCLCPP_INFO(rclcpp::get_logger("frontier_explorer"), "No valid frontiers (all too close)");
        return std::nullopt;
    }

    // Calculate heading toward the frontier
    double dx = best_frontier.x - robot_pose.x;
    double dy = best_frontier.y - robot_pose.y;
    double approach_angle = std::atan2(dy, dx);

    geometry_msgs::msg::Pose2D goal;
    goal.x = best_frontier.x;
    goal.y = best_frontier.y;
    goal.theta = approach_angle;

    return goal;
}

void FrontierExplorer::computeFrontiers(
    const geometry_msgs::msg::Pose2D &robot_pose,
    const ObstacleDistanceGrid &dist_grid,
    std::vector<geometry_msgs::msg::Point> &frontiers,
    std::vector<geometry_msgs::msg::Point> &clusters)
{
    int robot_gx = static_cast<int>((robot_pose.x - dist_grid.getOrigin().position.x) / dist_grid.getResolution());
    int robot_gy = static_cast<int>((robot_pose.y - dist_grid.getOrigin().position.y) / dist_grid.getResolution());
    frontiers = detectFrontiers(robot_gx, robot_gy, dist_grid);
    clusters  = clusterFrontiers(frontiers);
}

std::vector<geometry_msgs::msg::Point> FrontierExplorer::detectFrontiers(
    int robot_gx, int robot_gy,
    const ObstacleDistanceGrid &dist_grid)
{
    int width = dist_grid.getWidth();
    int height = dist_grid.getHeight();
    std::vector<geometry_msgs::msg::Point> frontier_points;

    if (!dist_grid.isCellInGrid(robot_gx, robot_gy)) return frontier_points;

    std::queue<std::pair<int, int>> q;
    std::vector<bool> visited(width * height, false);

    q.emplace(robot_gx, robot_gy);
    visited[robot_gy * width + robot_gx] = true;

    const int dx[8] = {-1, 1, 0, 0, -1, -1, 1, 1};
    const int dy[8] = {0, 0, -1, 1, -1, 1, -1, 1};

    while (!q.empty()) {
        auto [x, y] = q.front();
        q.pop();

        if (isFrontierCell(x, y, dist_grid)) {
            frontier_points.push_back(gridToWorld(x, y, dist_grid));
        }

        for (int i = 0; i < 8; ++i) {
            int nx = x + dx[i];
            int ny = y + dy[i];
            if (!dist_grid.isCellInGrid(nx, ny)) continue;
            int idx = ny * width + nx;
            if (visited[idx]) continue;
            visited[idx] = true;                        // mark as soon as it's tested

            int8_t occ = dist_grid.getOccupancy(nx, ny);
            if (occ < 0 || occ >= 50) continue;
            if (dist_grid.getDistance(nx, ny) < robot_clearance) continue;
            q.emplace(nx, ny);

        }
    }

    return frontier_points;
}


std::vector<geometry_msgs::msg::Point> FrontierExplorer::clusterFrontiers(
    const std::vector<geometry_msgs::msg::Point> &frontiers)
{
    if (frontiers.empty()) return {};

    std::vector<std::vector<geometry_msgs::msg::Point>> clusters;
    std::vector<bool> visited(frontiers.size(), false);

    for (size_t i = 0; i < frontiers.size(); ++i) {
        if (visited[i]) continue;

        std::vector<geometry_msgs::msg::Point> cluster;
        std::queue<size_t> q;
        q.push(i);
        visited[i] = true;

        while (!q.empty()) {
            size_t idx = q.front();
            q.pop();
            cluster.push_back(frontiers[idx]);

            for (size_t j = 0; j < frontiers.size(); ++j) {
                if (visited[j]) continue;
                double dx = frontiers[j].x - frontiers[idx].x;
                double dy = frontiers[j].y - frontiers[idx].y;
                double distance = std::sqrt(dx * dx + dy * dy);
                if (distance <= max_cluster_link_distance) {
                    visited[j] = true;
                    q.push(j);
                }
            }
        }
        clusters.push_back(cluster);
    }

    // Compute point closest to centroid of clusters
    std::vector<geometry_msgs::msg::Point> centroids;
    for (const auto& cluster : clusters) {
        if (cluster.size() < 2) continue;
        double sum_x = 0.0, sum_y = 0.0;
        for (const auto& pt : cluster) {
            sum_x += pt.x;
            sum_y += pt.y;
        }
        geometry_msgs::msg::Point centroid;
        centroid.x = sum_x / cluster.size();
        centroid.y = sum_y / cluster.size();
        centroid.z = 0.0;

        // Find the point in the cluster closest to the centroid
        double closest_distance = std::numeric_limits<double>::max();
        geometry_msgs::msg::Point closest_point;
        for (const auto& pt : cluster) {
            double dx = pt.x - centroid.x;
            double dy = pt.y - centroid.y;
            double distance = std::sqrt(dx * dx + dy * dy);
            if (distance < closest_distance) {
                closest_distance = distance;
                closest_point = pt;
            }
        }
        centroids.push_back(closest_point);
    }

    return centroids;
}

bool FrontierExplorer::isFrontierCell(int x, int y, const ObstacleDistanceGrid &dist_grid)
{
    // Must be in bounds
    if (!dist_grid.isCellInGrid(x, y)) {
        return false;
    }

    // Must be a free cell
    int8_t occ = dist_grid.getOccupancy(x,y);
    if (occ < 0 || occ >= 50) {
        return false;
    }

    // Must be adjacent to unknown cell (8-connectivity)
    const int dx[8] = {-1, 1, 0, 0, -1, -1, 1, 1};
    const int dy[8] = {0, 0, -1, 1, -1, 1, -1, 1};

    for (int i = 0; i < 8; ++i) {
        int nx = x + dx[i];
        int ny = y + dy[i];
        if (dist_grid.isCellInGrid(nx, ny)) {
            if (dist_grid.getOccupancy(nx, ny) == -1) {
                return true;  // Adjacent to unknown
            }
        }
    }

    return false;
}

geometry_msgs::msg::Point FrontierExplorer::gridToWorld(
    int x, int y,
    const ObstacleDistanceGrid &dist_grid)
{
    geometry_msgs::msg::Point pt;
    pt.x = dist_grid.getOrigin().position.x + (x + 0.5) * dist_grid.getResolution();
    pt.y = dist_grid.getOrigin().position.y + (y + 0.5) * dist_grid.getResolution();
    pt.z = 0.0;
    return pt;
}
