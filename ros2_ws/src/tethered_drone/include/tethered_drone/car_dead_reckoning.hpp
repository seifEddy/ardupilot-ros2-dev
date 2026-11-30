#pragma once

#include <cmath>
#include <cstdint>
#include <optional>

#include <nav_msgs/msg/odometry.hpp>

// Planar odometry from body-frame velocity. Ground-truth pose is used only to
// initialize the world origin, or to reinitialize after simulation time rewinds.
class CarDeadReckoning
{
    public:
        std::optional<nav_msgs::msg::Odometry> update(const nav_msgs::msg::Odometry &sample)
        {
            const auto &velocity = sample.twist.twist;
            if (sample.header.stamp.nanosec >= 1000000000 ||
                !std::isfinite(velocity.linear.x) || !std::isfinite(velocity.linear.y) ||
                !std::isfinite(velocity.angular.z))
                return std::nullopt;
            const std::int64_t stamp = static_cast<std::int64_t>(sample.header.stamp.sec) *
                1000000000 + sample.header.stamp.nanosec;
            if (!state_ || stamp < stamp_)
            {
                const auto &p = sample.pose.pose.position;
                const auto &q = sample.pose.pose.orientation;
                const double norm = std::hypot(std::hypot(q.x, q.y), std::hypot(q.z, q.w));
                if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z) ||
                    !std::isfinite(norm) || norm < 1e-12)
                    return std::nullopt;
                const double x = q.x / norm, y = q.y / norm;
                const double z = q.z / norm, w = q.w / norm;
                yaw_ = std::atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z));
                state_ = nav_msgs::msg::Odometry{};
                state_->header.frame_id = sample.header.frame_id;
                state_->child_frame_id = sample.child_frame_id;
                state_->pose.pose.position = p;
            }
            else
            {
                if (stamp == stamp_ || sample.header.frame_id != state_->header.frame_id ||
                    sample.child_frame_id != state_->child_frame_id)
                    return std::nullopt;
                const double dt = (stamp - stamp_) * 1e-9;
                // Trapezoidal body velocities; exact circular arc for their mean twist.
                const double vx = 0.5 * (vx_ + velocity.linear.x);
                const double vy = 0.5 * (vy_ + velocity.linear.y);
                const double angle = 0.5 * (yaw_rate_ + velocity.angular.z) * dt;
                const double a = dt * (std::abs(angle) < 1e-6 ?
                    1 - angle * angle / 6 : std::sin(angle) / angle);
                const double b = dt * (std::abs(angle) < 1e-6 ?
                    angle / 2 : (1 - std::cos(angle)) / angle);
                const double dx = a * vx - b * vy;
                const double dy = b * vx + a * vy;
                state_->pose.pose.position.x += std::cos(yaw_) * dx - std::sin(yaw_) * dy;
                state_->pose.pose.position.y += std::sin(yaw_) * dx + std::cos(yaw_) * dy;
                yaw_ = std::remainder(yaw_ + angle, 2 * std::acos(-1.0));
            }
            stamp_ = stamp;
            vx_ = velocity.linear.x;
            vy_ = velocity.linear.y;
            yaw_rate_ = velocity.angular.z;
            state_->header.stamp = sample.header.stamp;
            auto &q = state_->pose.pose.orientation;
            q.z = std::sin(yaw_ / 2);
            q.w = std::cos(yaw_ / 2);
            // The car is constrained to the plane: retain initial height and zero roll/pitch.
            state_->twist.twist.linear.x = vx_;
            state_->twist.twist.linear.y = vy_;
            state_->twist.twist.angular.z = yaw_rate_;
            // No covariance propagation is performed; zero arrays are not a confidence estimate.
            return state_;
        }

    private:
        std::optional<nav_msgs::msg::Odometry> state_;
        std::int64_t stamp_{0};
        double yaw_{0};
        double vx_{0};
        double vy_{0};
        double yaw_rate_{0};
};
