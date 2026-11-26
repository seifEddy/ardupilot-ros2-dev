#pragma once

#include <cmath>
#include <stdexcept>
#include <string>
#include <type_traits>

#include <geometry_msgs/msg/vector3.hpp>

enum class FilterType
{
    RAW_SENSOR = 0,
    EMA_FILTER = 1,
};

inline FilterType filter_type_from_string(const std::string &type)
{
    if (type == "RAW")
        return FilterType::RAW_SENSOR;
    if (type == "EMA")
        return FilterType::EMA_FILTER;
    throw std::invalid_argument("filter_type must be RAW or EMA");
}

template<typename State>
class Filter
{
    static_assert(std::is_same_v<State, double> ||
        std::is_same_v<State, geometry_msgs::msg::Vector3>,
        "Filter supports double and Vector3 measurements");

public:
    explicit Filter(FilterType type = FilterType::RAW_SENSOR, double alpha = 0.1,
        bool wrap_angle = false)
        : filter_type_(type), alpha_(alpha), wrap_angle_(wrap_angle)
    {
        if (!std::isfinite(alpha_) || alpha_ <= 0.0 || alpha_ > 1.0)
            throw std::invalid_argument("ema.alpha must be finite and in (0, 1]");
    }

    // RAW and EMA have no motion model. Prediction holds the last corrected state.
    bool predict() const { return initialized_; }

    bool correct(const State &measurement)
    {
        if (!finite(measurement))
            return false;
        State corrected = measurement;
        if (initialized_ && filter_type_ == FilterType::EMA_FILTER && alpha_ < 1.0)
        {
            if constexpr (std::is_same_v<State, double>)
            {
                corrected = average(state_, measurement);
            }
            else
            {
                corrected.x = average(state_.x, measurement.x);
                corrected.y = average(state_.y, measurement.y);
                corrected.z = average(state_.z, measurement.z);
            }
        }
        if (!finite(corrected))
            return false;
        state_ = corrected;
        initialized_ = true;
        return true;
    }

    bool is_initialized() const { return initialized_; }
    FilterType get_filter_type() const { return filter_type_; }
    const State &get_state() const { return state_; }

    bool set_alpha(double alpha)
    {
        if (!std::isfinite(alpha) || alpha <= 0.0 || alpha > 1.0)
            return false;
    
        alpha_ = alpha;
        return true;
    }

private:
    static bool finite(const State &value)
    {
        if constexpr (std::is_same_v<State, double>)
            return std::isfinite(value);
        else
            return std::isfinite(value.x) && std::isfinite(value.y) && std::isfinite(value.z);
    }

    double average(double previous, double measurement) const
    {
        if (wrap_angle_)
        {
            constexpr double two_pi = 6.28318530717958647692;
            const double difference = std::remainder(measurement, two_pi) -
                std::remainder(previous, two_pi);
            return std::remainder(previous + alpha_ * std::remainder(difference, two_pi), two_pi);
        }
        return (1.0 - alpha_) * previous + alpha_ * measurement;
    }

    FilterType filter_type_;
    double alpha_;
    bool wrap_angle_;
    State state_{};
    bool initialized_{false};
};
