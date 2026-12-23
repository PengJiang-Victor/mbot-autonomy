#include <rclcpp/rclcpp.hpp>

#include <sensor_msgs/msg/laser_scan.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <nav_msgs/msg/path.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>

#include <tf2_ros/transform_broadcaster.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

#include "common/particle_filter.hpp"
#include "common/utils.hpp"
#include "common/mapping.hpp"
#include "common/moving_laser_scan.hpp"

class SLAMNode final : public rclcpp::Node
{
public:
    SLAMNode()
    : Node("mbot_slam_node"),
      tf_buffer_(std::make_shared<tf2_ros::Buffer>(this->get_clock())),
      tf_listener_(std::make_shared<tf2_ros::TransformListener>(*tf_buffer_)),
      grid_(10.0, 10.0, 0.02, -5.0, -5.0)
    {
        // Don't add scans to the map while the robot turns faster than this (rad/s,
        // measured by odometry over the scan). The lidar sees 360 deg, so a turn adds
        // little new information, and it is when the pose estimate lags the most.
        // Localization still runs on every scan. <= 0 disables the check.
        max_map_turn_rate_ = this->declare_parameter<double>("max_map_turn_rate", 0.5);

        // Only add a scan to the map when the particle filter ran on it (robot moved
        // enough). Between filter steps the pose is odometry only, and during turns and
        // spins its heading is slightly off: those scans got painted into the map, the
        // filter then matched the shifted map, and the heading drifted (event2_l1: ~5 deg,
        // doubled walls). Replay with this on: event2_l1 end heading error 3.9 -> 0.5 deg,
        // event1 pose 0.94 -> 0.98 cm with thinner walls (2026-12-16).
        map_only_on_filter_update_ = this->declare_parameter<bool>("map_only_on_filter_update", true);

        // Scan quality gate: don't add a scan to the map if, of its points within
        // map_agreement_near of a known wall, less than map_min_agreement lie within
        // map_agreement_tol of it. Catches scans that are shifted or warped as a whole
        // (hard braking tilts the lidar, fast turns): in event1 those bursts had ~16% of
        // points > 4 cm off vs ~6% normally. New structure (> near from any wall) is not
        // counted, so exploring new areas still maps. Needs map_agreement_min_points
        // counted points to apply. 0 disables.
        // OFF by default. Replay (2026-12-16, tol 0): measured against the robot's own map
        // the braking bursts did not stand out (95-98%), and 0.80 / 0.85 rejected the scans
        // that see the BACK of a thin wall (2-4 cm from its mapped front face), so the area
        // behind event2_l1's interior wall was never mapped: a frontier exploration could
        // never clear. 0.88 rejected almost everything (a frozen map). Pose error did drop
        // (event2_l1 1.5 -> 0.7 cm at 0.80), so keep it in mind for runs without thin walls.
        map_min_agreement_ = this->declare_parameter<double>("map_min_agreement", MAP_MIN_AGREEMENT_DEFAULT);
        map_agreement_tol_ = this->declare_parameter<double>("map_agreement_tol", 0.0);
        map_agreement_near_ = this->declare_parameter<double>("map_agreement_near", 0.15);
        map_agreement_min_points_ = this->declare_parameter<int>("map_agreement_min_points", 100);

        // Published /map only: drop occupied cells that touch no free cell (returns seen
        // through / over walls, extra wall layers) so walls are one clean surface. The
        // filter keeps the full map. Note map_saver saves what is published.
        publish_surface_only_ = this->declare_parameter<bool>("publish_surface_only", false);

        // Scan-match refinement of each filter estimate (ParticleFilter::refineEstimate).
        refine_pose_ = this->declare_parameter<bool>("refine_pose", true);

        // Odometry calibration, applied to odom -> base_footprint before the filter uses it.
        // Measured against a lidar ground truth over six event1 runs (2026-12-15): odometry
        // under-reports distance by 3.5% and over-reports turns by ~1%.
        // 1.0 / 1.0 disables. The published map -> odom TF still uses the raw odometry.
        odom_trans_scale_ = this->declare_parameter<double>("odom_trans_scale", 1.035);
        odom_rot_scale_   = this->declare_parameter<double>("odom_rot_scale", 0.99);

        // Lidar mount yaw correction (rad), added to every scan angle. In every event1 run
        // (v3-v7, 0.2 and 0.5 m/s) the robot travelled ~2.8 deg to the left of the
        // heading the lidar gave, which put it 2-4 cm left of every waypoint: the lidar
        // sits ~2.8 deg clockwise of the body's forward axis. 0.0 disables.
        // Note: maps saved before this correction are rotated by 2.8 deg relative to new ones.
        lidar_yaw_offset_ = this->declare_parameter<double>("lidar_yaw_offset", -0.049);

        // Particle filter
        particle_filter_ = std::make_unique<ParticleFilter>();

        // Transform broadcaster for map -> odom
        tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);

        // Publishers
        pose_pub_  = create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>("/estimated_pose", 10);
        cloud_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>("/particle_cloud", 10);
        est_path_pub_ = create_publisher<nav_msgs::msg::Path>("/estimated_path", 10);
        odom_path_pub_ = create_publisher<nav_msgs::msg::Path>("/odom_path", 10);
        map_pub_ = create_publisher<nav_msgs::msg::OccupancyGrid>("/map", rclcpp::QoS(1).transient_local());

        // Timer to periodically publish map
        map_timer_ = create_wall_timer(std::chrono::milliseconds(500),
                                       std::bind(&SLAMNode::publishMap, this));

        // Subscriptions
        scan_sub_ = create_subscription<sensor_msgs::msg::LaserScan>(
            "/scan", 20,
            std::bind(&SLAMNode::scanCallback, this, std::placeholders::_1));

        // RCLCPP_INFO(get_logger(), "SLAM node initialized. Waiting for first scan...");
    }

private:
    std::unique_ptr<ParticleFilter> particle_filter_;
    std::unique_ptr<tf2_ros::TransformBroadcaster>     tf_broadcaster_;
    std::shared_ptr<tf2_ros::Buffer>                   tf_buffer_;
    std::shared_ptr<tf2_ros::TransformListener>        tf_listener_;

    OccupancyGrid                    grid_;
    nav_msgs::msg::OccupancyGrid     map_msg_;

    rclcpp::Publisher<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr pose_pub_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_pub_;
    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr est_path_pub_;
    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr odom_path_pub_;
    rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr map_pub_;

    rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;

    rclcpp::TimerBase::SharedPtr map_timer_;

    nav_msgs::msg::Path est_path_;
    nav_msgs::msg::Path odom_path_;

    geometry_msgs::msg::Pose prev_est_pose_;

    // map -> odom correction from the last filter update. Between updates the
    // estimate is carried forward with odometry: est = tf_map_odom_ * odom.
    tf2::Transform tf_map_odom_{tf2::Transform::getIdentity()};

    bool has_initialized_{false};
    double max_map_turn_rate_{0.5};
    int skipped_map_updates_{0};
    bool map_only_on_filter_update_{true};
    static constexpr double MAP_MIN_AGREEMENT_DEFAULT = 0.0;
    double map_min_agreement_{MAP_MIN_AGREEMENT_DEFAULT};
    double map_agreement_tol_{0.0};
    double map_agreement_near_{0.15};
    int map_agreement_min_points_{100};
    int skipped_bad_scans_{0};
    bool publish_surface_only_{false};
    bool refine_pose_{true};

    // Odometry scale correction: corrected = corr_anchor_ + scaled(raw motion since raw_anchor_)
    double odom_trans_scale_{1.0};
    double lidar_yaw_offset_{0.0};
    double odom_rot_scale_{1.0};
    geometry_msgs::msg::Pose raw_anchor_;
    geometry_msgs::msg::Pose corr_anchor_;

    geometry_msgs::msg::Pose correctOdom(const geometry_msgs::msg::Pose& raw) const
    {
        const double ra = yawFromQuaternion(raw_anchor_.orientation);
        const double ca = yawFromQuaternion(corr_anchor_.orientation);
        const double dx = raw.position.x - raw_anchor_.position.x;
        const double dy = raw.position.y - raw_anchor_.position.y;
        // Motion in the anchor's robot frame, scaled, then placed at the corrected anchor
        const double fx = odom_trans_scale_ * ( std::cos(ra) * dx + std::sin(ra) * dy);
        const double fy = odom_trans_scale_ * (-std::sin(ra) * dx + std::cos(ra) * dy);
        geometry_msgs::msg::Pose out;
        out.position.x = corr_anchor_.position.x + std::cos(ca) * fx - std::sin(ca) * fy;
        out.position.y = corr_anchor_.position.y + std::sin(ca) * fx + std::cos(ca) * fy;
        out.position.z = raw.position.z;
        out.orientation = quaternionFromYaw(wrapToPi(
            ca + odom_rot_scale_ * angleDiff(yawFromQuaternion(raw.orientation), ra)));
        return out;
    }

    // Scan callback
    void scanCallback(const sensor_msgs::msg::LaserScan::SharedPtr scan_in)
    {
        // Copy with the lidar mount yaw correction applied to the scan angles
        auto scan = std::make_shared<sensor_msgs::msg::LaserScan>(*scan_in);
        scan->angle_min += lidar_yaw_offset_;
        scan->angle_max += lidar_yaw_offset_;

        // Lookup odometry transform
        nav_msgs::msg::Odometry odom_msg;
        try {
            const rclcpp::Time scan_end_time = scan->header.stamp + rclcpp::Duration::from_seconds(scan->scan_time);
            geometry_msgs::msg::TransformStamped tf_odom_base =
                tf_buffer_->lookupTransform("odom", "base_footprint", scan_end_time,
                                            rclcpp::Duration::from_seconds(0.1));

            odom_msg.header = tf_odom_base.header;
            odom_msg.pose.pose.position.x = tf_odom_base.transform.translation.x;
            odom_msg.pose.pose.position.y = tf_odom_base.transform.translation.y;
            odom_msg.pose.pose.position.z = tf_odom_base.transform.translation.z;
            odom_msg.pose.pose.orientation = tf_odom_base.transform.rotation;
        } catch (tf2::TransformException &ex) {
            // RCLCPP_WARN(get_logger(), "Failed to lookup odom transform: %s", ex.what());
            return;
        }

        // Odometry at the scan START (first ray), for deskewing in the sensor model.
        // Falls back to the end pose (no deskew) if unavailable.
        geometry_msgs::msg::Pose odom_scan_start = odom_msg.pose.pose;
        try {
            const auto tf_start = tf_buffer_->lookupTransform("odom", "base_footprint", scan->header.stamp);
            odom_scan_start.position.x  = tf_start.transform.translation.x;
            odom_scan_start.position.y  = tf_start.transform.translation.y;
            odom_scan_start.position.z  = tf_start.transform.translation.z;
            odom_scan_start.orientation = tf_start.transform.rotation;
        } catch (tf2::TransformException &ex) {
            // RCLCPP_DEBUG(get_logger(), "No odom at scan start, deskew disabled for this scan: %s", ex.what());
        }

        // Apply the odometry scale correction. Everything below (filter, deskew, turn
        // check, tf_map_odom_) works in the corrected odom frame; only the published
        // map -> odom TF and the odom path use the raw odometry.
        const geometry_msgs::msg::Pose raw_odom_end = odom_msg.pose.pose;
        if (!has_initialized_) {
            raw_anchor_  = raw_odom_end;
            corr_anchor_ = raw_odom_end;
        }
        odom_scan_start    = correctOdom(odom_scan_start);
        odom_msg.pose.pose = correctOdom(raw_odom_end);
        raw_anchor_  = raw_odom_end;
        corr_anchor_ = odom_msg.pose.pose;

        // Auto-initialize on first scan from odometry origin
        if (!has_initialized_) {
            try {
                // Initialize all particles at 'pose' and set the action model odometry baseline.
                particle_filter_->initialize(odom_msg.pose.pose, odom_msg);

                // Initialize grid with initial scan
                MovingLaserScan initial_scan(*scan, odom_msg.pose.pose, odom_msg.pose.pose);
                updateGrid(initial_scan);
                prev_est_pose_ = odom_msg.pose.pose;
                tf_map_odom_.setIdentity();  // particles start at the odom pose

                has_initialized_ = true;
                // RCLCPP_INFO(get_logger(), "Particles are initialized at odometry pose.");
            } catch (tf2::TransformException &ex) {
                // RCLCPP_WARN(get_logger(), "Failed to lookup odom transform at init: %s", ex.what());
                return;
            }
        } else {
            geometry_msgs::msg::Pose est_pose = particle_filter_->update(odom_msg, odom_scan_start, *scan, map_msg_);
            if (refine_pose_ && particle_filter_->lastUpdateRan()) {
                est_pose = particle_filter_->refineEstimate(odom_msg, odom_scan_start, *scan, map_msg_);
            }

            tf2::Transform tf_odom_base;
            tf2::fromMsg(odom_msg.pose.pose, tf_odom_base);
            if (particle_filter_->lastUpdateRan()) {
                // Filter step ran: refresh the map -> odom correction
                tf2::Transform tf_map_base;
                tf2::fromMsg(est_pose, tf_map_base);
                tf_map_odom_ = tf_map_base * tf_odom_base.inverse();
            } else {
                // No filter step: carry the estimate forward with odometry
                tf2::toMsg(tf_map_odom_ * tf_odom_base, est_pose);
            }

            // Turn rate during this scan, from odometry (scan start -> scan end)
            const double scan_dt = scan->scan_time > 0.0 ? scan->scan_time : 0.1;
            const double turn_rate = std::abs(angleDiff(yawFromQuaternion(odom_msg.pose.pose.orientation),
                                                        yawFromQuaternion(odom_scan_start.orientation))) / scan_dt;
            if (map_only_on_filter_update_ && !particle_filter_->lastUpdateRan()) {
                // No filter step (robot stopped or barely moving): the pose is only
                // carried forward by odometry.
            } else if (max_map_turn_rate_ > 0.0 && turn_rate > max_map_turn_rate_) {
                ++skipped_map_updates_;
                // RCLCPP_DEBUG(get_logger(), "Turning at %.2f rad/s: scan not added to the map", turn_rate);
            } else {
                // Interpolate the scan between the last estimate pose and current est pose
                MovingLaserScan deskewed_scan(*scan, prev_est_pose_, est_pose);
                int n_near = 0;
                const double agree = map_min_agreement_ > 0.0
                    ? particle_filter_->mapAgreement(deskewed_scan, map_msg_, map_agreement_tol_,
                                                     map_agreement_near_, n_near)
                    : 1.0;
                if (n_near >= map_agreement_min_points_ && agree < map_min_agreement_) {
                    ++skipped_bad_scans_;   // scan doesn't fit the map: don't paint it in
                } else {
                    updateGrid(deskewed_scan);
                }
            }
            prev_est_pose_ = est_pose;
            // RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 30000,
                                 // "Map updates skipped while turning: %d scans so far", skipped_map_updates_);

            // Stamp outputs with the time the estimate refers to: odometry was
            // looked up at the scan END time (scan->header.stamp is the scan start).
            const rclcpp::Time stamp = odom_msg.header.stamp;

            // Broadcast map -> odom transform
            broadcastTf(est_pose, raw_odom_end, stamp);

            // Publish pose, cloud, paths for visualization
            publishEstPose(est_pose, stamp);
            publishCloud(stamp);
            publishEstPath(est_pose, stamp);
            publishOdomPath(raw_odom_end, stamp);
        }
    }

    void updateGrid(const MovingLaserScan &scan)
    {
        for (const auto& ray : scan)
        {
            auto ray_cells = bresenhamRayTrace(
                ray.origin.x, ray.origin.y, ray.theta + M_PI, ray.range, grid_); // + pi for backward mounted lidar

                if (!ray_cells.empty()) {
                    for (size_t j = 0; j + 1 < ray_cells.size(); ++j) {
                        auto [x, y] = ray_cells[j];
                        grid_.markCellFree(x, y);
                    }
                    auto [x, y] = ray_cells.back();
                    grid_.markCellOccupied(x, y);
                }
        }

        // Cache the map message for the particle filter
        map_msg_ = buildMapMessage();
    }

    nav_msgs::msg::OccupancyGrid buildMapMessage()
    {
        nav_msgs::msg::OccupancyGrid map_msg;
        map_msg.header.frame_id = "map";
        map_msg.header.stamp = this->now();

        map_msg.info.resolution = grid_.getResolution();
        map_msg.info.width = grid_.getWidth();
        map_msg.info.height = grid_.getHeight();
        map_msg.info.origin.position.x = grid_.getOriginX();
        map_msg.info.origin.position.y = grid_.getOriginY();
        map_msg.info.origin.position.z = 0;
        map_msg.info.origin.orientation.w = 1.0;

        map_msg.data = grid_.getOccupancyGrid();
        return map_msg;
    }

    void publishMap()
    {
        nav_msgs::msg::OccupancyGrid map_msg = buildMapMessage();
        if (publish_surface_only_) {
            map_msg.data = surfaceOnly(map_msg.data, map_msg.info.width, map_msg.info.height);
        }
        map_pub_->publish(map_msg);
    }

    // Helpers: publish pose/cloud
    void publishEstPose(const geometry_msgs::msg::Pose &pose, const rclcpp::Time &stamp) const
    {
        geometry_msgs::msg::PoseWithCovarianceStamped msg;
        msg.header.stamp    = stamp;
        msg.header.frame_id = "map";
        msg.pose.pose       = pose;

        pose_pub_->publish(msg);
    }

    void publishCloud(const rclcpp::Time &stamp) const
    {
        const auto &particles = particle_filter_->particleCloud().particles;

        // Downsample: show only every Nth particle
        static constexpr int DOWNSAMPLE = 2;

        sensor_msgs::msg::PointCloud2 cloud;
        cloud.header.frame_id = "map";
        cloud.header.stamp = stamp;
        cloud.height = 1;
        cloud.width = (particles.size() + DOWNSAMPLE - 1) / DOWNSAMPLE;

        // Set fields: X, Y, Z
        sensor_msgs::PointCloud2Modifier modifier(cloud);
        modifier.setPointCloud2Fields(3,
            "x", 1, sensor_msgs::msg::PointField::FLOAT32,
            "y", 1, sensor_msgs::msg::PointField::FLOAT32,
            "z", 1, sensor_msgs::msg::PointField::FLOAT32);
        modifier.resize(cloud.width);

        sensor_msgs::PointCloud2Iterator<float> iter_x(cloud, "x");
        sensor_msgs::PointCloud2Iterator<float> iter_y(cloud, "y");
        sensor_msgs::PointCloud2Iterator<float> iter_z(cloud, "z");

        for (size_t i = 0; i < particles.size(); i += DOWNSAMPLE) {
            *iter_x = particles[i].pose.position.x;
            *iter_y = particles[i].pose.position.y;
            *iter_z = particles[i].pose.position.z + 0.02;  // slight offset for visibility
            ++iter_x; ++iter_y; ++iter_z;
        }

        cloud_pub_->publish(cloud);
    }

    void publishEstPath(const geometry_msgs::msg::Pose &pose, const rclcpp::Time &stamp)
    {
        est_path_.header.frame_id = "map";
        est_path_.header.stamp = stamp;

        geometry_msgs::msg::PoseStamped pose_stamped;
        pose_stamped.header.frame_id = "map";
        pose_stamped.header.stamp = stamp;
        pose_stamped.pose = pose;
        est_path_.poses.push_back(pose_stamped);

        est_path_pub_->publish(est_path_);
    }

    void publishOdomPath(const geometry_msgs::msg::Pose &pose, const rclcpp::Time &stamp)
    {
        odom_path_.header.frame_id = "odom";
        odom_path_.header.stamp = stamp;

        geometry_msgs::msg::PoseStamped pose_stamped;
        pose_stamped.header.frame_id = "odom";
        pose_stamped.header.stamp = stamp;
        pose_stamped.pose = pose;
        odom_path_.poses.push_back(pose_stamped);

        odom_path_pub_->publish(odom_path_);
    }

    void broadcastTf(const geometry_msgs::msg::Pose  &map_base,
                     const geometry_msgs::msg::Pose  &odom_base,
                     const rclcpp::Time              &stamp) const
    {
        tf2::Transform tf_map_base;
        tf2::fromMsg(map_base, tf_map_base);

        tf2::Transform tf_odom_base;
        tf2::fromMsg(odom_base, tf_odom_base);

        const tf2::Transform tf_map_odom = tf_map_base * tf_odom_base.inverse();

        geometry_msgs::msg::TransformStamped out;
        out.header.stamp    = stamp;
        out.header.frame_id = "map";
        out.child_frame_id  = "odom";
        out.transform       = tf2::toMsg(tf_map_odom);

        tf_broadcaster_->sendTransform(out);
    }
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<SLAMNode>());
    rclcpp::shutdown();
    return 0;
}
