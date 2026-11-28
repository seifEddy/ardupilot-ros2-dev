#pragma once

#include <algorithm>
#include <cmath>
#include <optional>

// Outer tension PI: positive cable velocity means payout.
class WinchController
{
    public:
        struct Parameters
        {
            double tension_reference{0.4}; // N
            double kp{0.6}; // m/(N s)
            double ki{0.2}; // m/(N s^2)
            double integral_limit{0.5}; // m/s
            double max_payout_speed{2.0}; // m/s
            double max_retract_speed{2.0}; // m/s
            double tension_filter_tau{0.04}; // s
            double radial_filter_tau{0.08}; // s
        };
        struct Output
        {
            double command{0.0}, tension{0.0}, radial_rate{0.0}, error{0.0}, integral{0.0};
            bool limited{false};
        };

        static bool valid(const Parameters &p)
        {
            return std::isfinite(p.tension_reference) && p.tension_reference > 0 &&
                std::isfinite(p.kp) && p.kp >= 0 && std::isfinite(p.ki) && p.ki >= 0 &&
                std::isfinite(p.integral_limit) && p.integral_limit >= 0 &&
                std::isfinite(p.max_payout_speed) && p.max_payout_speed > 0 &&
                std::isfinite(p.max_retract_speed) && p.max_retract_speed > 0 &&
                std::isfinite(p.tension_filter_tau) && p.tension_filter_tau >= 0 &&
                std::isfinite(p.radial_filter_tau) && p.radial_filter_tau >= 0;
        }

        void reset()
        {
            tension_.reset();
            radial_.reset();
            output_ = {};
        }

        const Output &output() const { return output_; }

        Output update(const Parameters &p, double tension, double radial_rate,
            double actual_rate, bool motor_saturated, double dt)
        {
            if (!valid(p) || !std::isfinite(tension) || !std::isfinite(radial_rate) ||
                !std::isfinite(actual_rate) || !std::isfinite(dt) || dt < 0)
            {
                reset();
                return output_;
            }
            const auto low_pass = [dt](std::optional<double> &state, double value, double tau)
            {
                if (!state)
                    state = value;
                else if (dt > 0)
                    *state += dt / (tau + dt) * (value - *state);
                return *state;
            };
            output_.tension = std::max(0.0, low_pass(tension_, tension, p.tension_filter_tau));
            output_.radial_rate = low_pass(radial_, radial_rate, p.radial_filter_tau);
            output_.error = output_.tension - p.tension_reference;
            output_.integral = p.ki == 0 ? 0 : std::clamp(output_.integral,
                -p.integral_limit, p.integral_limit);
            const double candidate = std::clamp(output_.integral + p.ki * output_.error * dt,
                -p.integral_limit, p.integral_limit);
            const double base = output_.radial_rate + p.kp * output_.error;
            const double raw = base + candidate;
            const bool rate_windup = (raw > p.max_payout_speed && output_.error > 0) ||
                (raw < -p.max_retract_speed && output_.error < 0);
            // Freeze when the inner motor cannot follow in the correction direction.
            const bool motor_windup = motor_saturated &&
                output_.error * (output_.command - actual_rate) > 0;
            if (!rate_windup && !motor_windup)
                output_.integral = candidate;
            const double demand = base + output_.integral;
            output_.command = std::clamp(demand, -p.max_retract_speed, p.max_payout_speed);
            output_.limited = rate_windup || motor_windup || output_.command != demand;
            return output_;
        }

    private:
        std::optional<double> tension_, radial_;
        Output output_;
};
