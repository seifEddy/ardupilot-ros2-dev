#pragma once

#include "tethered_drone/relative_state_ekf.hpp"

// MAVROS IMU vectors are already in the FLU body frame. Raw Gazebo imu_link
// vectors need a mounting transform before they can use this conversion.
class ImuAcceleration
{
    public:
        using Vec3 = RelativeStateEkf::Vec3;
        struct Parameters
        {
            Vec3 bias{Vec3::Zero()}; // Calibrated body-frame specific-force bias, m/s^2.
            Vec3 noise_density{0.2, 0.2, 0.2}; // m/s^2/sqrt(Hz); not per-sample std.
            Vec3 attachment_offset{-0.08, 0.0, -0.06}; // IMU -> tether attachment, body m.
            double gravity{9.80665}; // World ENU gravity is (0, 0, -gravity).
        };

        static bool valid(const Parameters &p)
        {
            return p.bias.allFinite() && p.noise_density.allFinite() &&
                (p.noise_density.array() >= 0).all() && p.attachment_offset.allFinite() &&
                std::isfinite(p.gravity) && p.gravity > 0;
        }

        static std::optional<RelativeStateEkf::Acceleration> transform(
            const Vec3 &specific_force, const Eigen::Quaterniond &body_to_world,
            const Vec3 &angular_velocity, const Vec3 &angular_acceleration,
            const Parameters &p)
        {
            if (!valid(p) || !specific_force.allFinite() || !body_to_world.coeffs().allFinite() ||
                body_to_world.norm() < 1e-12 || !angular_velocity.allFinite() ||
                !angular_acceleration.allFinite())
                return std::nullopt;
            const auto rotation = body_to_world.normalized().toRotationMatrix();
            const Vec3 rotational = angular_acceleration.cross(p.attachment_offset) +
                angular_velocity.cross(angular_velocity.cross(p.attachment_offset));
            RelativeStateEkf::Acceleration result;
            result.value = rotation * (specific_force - p.bias + rotational) + Vec3{0, 0, -p.gravity};
            // Station acceleration is assumed zero. A future station IMU supplies
            // world fairlead acceleration to subtract here, before prediction.
            result.spectral_density = rotation * p.noise_density.array().square().matrix().asDiagonal() *
                rotation.transpose();
            if (!result.value.allFinite() || !result.spectral_density.allFinite())
                return std::nullopt;
            return result;
        }
};
