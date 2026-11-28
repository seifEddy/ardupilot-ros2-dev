#pragma once

#include <algorithm>
#include <cmath>
#include <optional>

// Position error [m] -> velocity command [m/s], one independent instance per axis.
class PID
{
    public:
        struct Parameters
        {
            double kp{0.8};
            double ki{0.12};
            double kd{0.3};
            double min_velocity{-2.0};
            double max_velocity{2.0};
            double integral_limit{1.0};
            double derivative_tau{0.2};
        };

        static bool valid(const Parameters &p)
        {
            return std::isfinite(p.kp) && p.kp >= 0.0 &&
                std::isfinite(p.ki) && p.ki >= 0.0 &&
                std::isfinite(p.kd) && p.kd >= 0.0 &&
                std::isfinite(p.min_velocity) && p.min_velocity < 0.0 &&
                std::isfinite(p.max_velocity) && p.max_velocity > 0.0 &&
                std::isfinite(p.integral_limit) && p.integral_limit >= 0.0 &&
                std::isfinite(p.derivative_tau) && p.derivative_tau >= 0.0;
        }

        bool set_parameters(const Parameters &parameters)
        {
            if (!valid(parameters))
                return false;
            parameters_ = parameters;
            integral_ = parameters_.ki == 0.0 ? 0.0 :
                std::clamp(integral_, -parameters_.integral_limit, parameters_.integral_limit);
            return true;
        }

        void reset()
        {
            integral_ = 0.0;
            derivative_ = 0.0;
            previous_measurement_.reset();
        }

        double update(double target, double measurement, double dt, double feedforward = 0.0)
        {
            if (!std::isfinite(target) || !std::isfinite(measurement) ||
                !std::isfinite(dt) || dt < 0.0 || !std::isfinite(feedforward))
            {
                reset();
                return 0.0;
            }
            const double error = target - measurement;
            // Derivative on measurement avoids a kick when the altitude target changes.
            if (previous_measurement_ && dt > 0.0)
            {
                const double slope = -(measurement - *previous_measurement_) / dt;
                const double alpha = dt / (parameters_.derivative_tau + dt);
                derivative_ += alpha * (slope - derivative_);
            }
            previous_measurement_ = measurement;
            const double proportional_and_derivative =
                feedforward + parameters_.kp * error + parameters_.kd * derivative_;
            const double candidate = std::clamp(integral_ + parameters_.ki * error * dt,
                -parameters_.integral_limit, parameters_.integral_limit);
            const double candidate_output = proportional_and_derivative + candidate;
            // Freeze integration into saturation, but allow it to unwind.
            if (!((candidate_output > parameters_.max_velocity && error > 0.0) ||
                (candidate_output < parameters_.min_velocity && error < 0.0)))
                integral_ = candidate;
            return std::clamp(proportional_and_derivative + integral_,
                parameters_.min_velocity, parameters_.max_velocity);
        }

    private:
        Parameters parameters_;
        double integral_{0.0}; // Integral contribution in m/s.
        double derivative_{0.0};
        std::optional<double> previous_measurement_;
};
