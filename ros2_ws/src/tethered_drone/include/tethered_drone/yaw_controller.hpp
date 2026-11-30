#pragma once

#include <algorithm>
#include <cmath>
#include <optional>

// Heading [rad] -> ROS ENU yaw rate [rad/s]. Matches the XYZ PID's filtered
// conditional-integration anti-windup, with wrapped angular differences. The
// derivative uses measured reference rate minus measured aircraft heading rate,
// avoiding damping the reference motion itself or differentiating reference steps. ArduPilot closes the inner angular-rate loop.
class YawController
{
    public:
        struct Parameters
        {
            double kp{0.8};
            double ki{0.015};
            double kd{1.0};
            double max_rate{0.9};
            double integral_limit{0.08};
            double derivative_tau{0.2};
            double acceleration_feedforward{0.8}; // Inner-rate lag compensation [s].
        };

        struct Output
        {
            double error{0.0};
            double rate{0.0};
            double proportional{0.0};
            double integral{0.0};
            double derivative{0.0};
            double feedforward{0.0};
            double reference_acceleration{0.0};
            bool limited{false};
        };

        static bool valid(const Parameters &p)
        {
            return std::isfinite(p.kp) && p.kp >= 0 &&
                std::isfinite(p.ki) && p.ki >= 0 &&
                std::isfinite(p.kd) && p.kd >= 0 &&
                std::isfinite(p.max_rate) && p.max_rate > 0 &&
                std::isfinite(p.integral_limit) && p.integral_limit >= 0 &&
                std::isfinite(p.derivative_tau) && p.derivative_tau >= 0 &&
                std::isfinite(p.acceleration_feedforward) && p.acceleration_feedforward >= 0;
        }

        static double wrap(double angle)
        {
            return std::remainder(angle, 6.2831853071795864769);
        }

        void reset()
        {
            output_ = {};
            derivative_ = 0.0;
            previous_measurement_.reset();
            previous_reference_rate_.reset();
            reference_acceleration_ = 0.0;
        }

        std::optional<Output> update(const Parameters &p, double reference,
            double measurement, double dt, double reference_rate = 0.0)
        {
            if (!valid(p) || !std::isfinite(reference) || !std::isfinite(measurement) ||
                !std::isfinite(dt) || dt < 0 || !std::isfinite(reference_rate))
            {
                reset();
                return std::nullopt;
            }
            const double angle = wrap(measurement);
            output_.error = wrap(wrap(reference) - angle);
            if (previous_measurement_ && dt > 0)
            {
                const double slope = reference_rate - wrap(angle - *previous_measurement_) / dt;
                derivative_ += dt / (p.derivative_tau + dt) * (slope - derivative_);
            }
            if (previous_reference_rate_ && dt > 0)
            {
                const double acceleration = (reference_rate - *previous_reference_rate_) / dt;
                reference_acceleration_ += dt / (p.derivative_tau + dt) *
                    (acceleration - reference_acceleration_);
            }
            if (dt > 0 || !previous_measurement_)
            {
                previous_measurement_ = angle;
                previous_reference_rate_ = reference_rate;
            }
            output_.proportional = p.kp * output_.error;
            output_.derivative = p.kd * derivative_;
            output_.reference_acceleration = reference_acceleration_;
            output_.feedforward = reference_rate + p.acceleration_feedforward * reference_acceleration_;
            output_.integral = p.ki == 0 ? 0 :
                std::clamp(output_.integral, -p.integral_limit, p.integral_limit);
            const double candidate = std::clamp(output_.integral + p.ki * output_.error * dt,
                -p.integral_limit, p.integral_limit);
            const double base = output_.feedforward + output_.proportional + output_.derivative;
            const double candidate_output = base + candidate;
            const bool windup = (candidate_output > p.max_rate && output_.error > 0) ||
                (candidate_output < -p.max_rate && output_.error < 0);
            if (!windup)
                output_.integral = candidate;
            const double demand = base + output_.integral;
            output_.rate = std::clamp(demand, -p.max_rate, p.max_rate);
            output_.limited = windup || output_.rate != demand;
            return output_;
        }

    private:
        Output output_;
        double derivative_{0.0}; // Filtered reference-minus-measured heading rate [rad/s].
        std::optional<double> previous_measurement_;
        std::optional<double> previous_reference_rate_;
        double reference_acceleration_{0.0};
};
