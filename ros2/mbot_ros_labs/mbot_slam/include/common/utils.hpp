#pragma once

#include <geometry_msgs/msg/quaternion.hpp>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Matrix3x3.h>
#include <cmath>

// Wrap angle to (-π, π]
inline double wrapToPi(double angle)
{
    while (angle <= -M_PI) angle += 2.0 * M_PI;
    while (angle >   M_PI) angle -= 2.0 * M_PI;
    return angle;
}

// Signed shortest difference a − b, wrapped to (-π, π]
inline double angleDiff(double a, double b)
{
    return wrapToPi(a - b);
}

// Extract planar yaw from quaternion
inline double yawFromQuaternion(const geometry_msgs::msg::Quaternion& q)
{
    tf2::Quaternion q_tf2(q.x, q.y, q.z, q.w);
    double roll, pitch, yaw;
    tf2::Matrix3x3(q_tf2).getRPY(roll, pitch, yaw);
    return yaw;
}

// Build a quaternion from a planar yaw angle
inline geometry_msgs::msg::Quaternion quaternionFromYaw(double yaw)
{
    geometry_msgs::msg::Quaternion q;
    q.x = 0.0;
    q.y = 0.0;
    q.z = std::sin(yaw * 0.5);
    q.w = std::cos(yaw * 0.5);
    return q;
}

// Planar pose composition: a ⊕ b (b expressed in a's frame)
inline geometry_msgs::msg::Pose composePose2D(const geometry_msgs::msg::Pose& a,
                                             const geometry_msgs::msg::Pose& b)
{
    const double ya = yawFromQuaternion(a.orientation);
    const double c = std::cos(ya), s = std::sin(ya);
    geometry_msgs::msg::Pose out;
    out.position.x  = a.position.x + c * b.position.x - s * b.position.y;
    out.position.y  = a.position.y + s * b.position.x + c * b.position.y;
    out.orientation = quaternionFromYaw(wrapToPi(ya + yawFromQuaternion(b.orientation)));
    return out;
}

// Planar relative pose: a⁻¹ ⊕ b (b expressed in a's frame)
inline geometry_msgs::msg::Pose relativePose2D(const geometry_msgs::msg::Pose& a,
                                              const geometry_msgs::msg::Pose& b)
{
    const double ya = yawFromQuaternion(a.orientation);
    const double c = std::cos(ya), s = std::sin(ya);
    const double dx = b.position.x - a.position.x;
    const double dy = b.position.y - a.position.y;
    geometry_msgs::msg::Pose out;
    out.position.x  =  c * dx + s * dy;
    out.position.y  = -s * dx + c * dy;
    out.orientation = quaternionFromYaw(angleDiff(yawFromQuaternion(b.orientation), ya));
    return out;
}
