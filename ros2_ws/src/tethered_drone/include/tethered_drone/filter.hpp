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
    INTELLIGENT_EMA_FILTER = 2,
};

inline FilterType filter_type_from_string(const std::string &type)
{
    if (type == "RAW")
        return FilterType::RAW_SENSOR;
    if (type == "EMA")
        return FilterType::EMA_FILTER;
    if (type == "INTELLIGENT_EMA")
        return FilterType::INTELLIGENT_EMA_FILTER;
    throw std::invalid_argument("filter_type must be RAW, EMA, or INTELLIGENT_EMA");
}

template<typename State>
class Filter
{
    static_assert(std::is_same_v<State, double> ||
        std::is_same_v<State, geometry_msgs::msg::Vector3>,
        "Filter supports double and Vector3 measurements");

public:
    explicit Filter(FilterType type = FilterType::RAW_SENSOR, double alpha = 0.1,
        bool wrap_angle = false, double lag = 0.0)
        : filter_type_(type), alpha_(alpha), wrap_angle_(wrap_angle), lag_(lag)
    {
        if (!std::isfinite(alpha_) || alpha_ <= 0.0 || alpha_ > 1.0)
            throw std::invalid_argument("Filter alpha must be finite and in (0, 1]");
        if (!std::isfinite(lag_) || lag_ < 0.0)
            throw std::invalid_argument("Intelligent EMA lag must be finite and nonnegative");
    }

    bool predict(const State &velocity = State{})
    {
        prediction_offset_ = State{};
        if (filter_type_ == FilterType::INTELLIGENT_EMA_FILTER)
        {
            if (!finite(velocity))
                return false;
            const State offset = advance(State{}, velocity, lag_);
            if (!finite(offset))
                return false;
            prediction_offset_ = offset;
        }
        return initialized_;
    }

    bool correct(const State &measurement)
    {
        // Consume the lead once. The estimate history contains the EMA output.
        const State offset = prediction_offset_;
        prediction_offset_ = State{};
        if (!finite(measurement))
            return false;
        const State predicted_measurement = filter_type_ == FilterType::INTELLIGENT_EMA_FILTER
            ? advance(measurement, offset, 1.0) : measurement;
        if (!finite(predicted_measurement))
            return false;
        State corrected = predicted_measurement;
        const bool smooth = filter_type_ == FilterType::EMA_FILTER ||
            filter_type_ == FilterType::INTELLIGENT_EMA_FILTER;
        if (initialized_ && smooth && alpha_ < 1.0)
        {
            if constexpr (std::is_same_v<State, double>)
            {
                corrected = average(state_, predicted_measurement);
            }
            else
            {
                corrected.x = average(state_.x, predicted_measurement.x);
                corrected.y = average(state_.y, predicted_measurement.y);
                corrected.z = average(state_.z, predicted_measurement.z);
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

    bool set_lag(double lag)
    {
        if (!std::isfinite(lag) || lag < 0.0)
            return false;
        lag_ = lag;
        return true;
    }

private:
    static State advance(const State &value, const State &velocity, double horizon)
    {
        if constexpr (std::is_same_v<State, double>)
        {
            return value + velocity * horizon;
        }
        else
        {
            State predicted;
            predicted.x = value.x + velocity.x * horizon;
            predicted.y = value.y + velocity.y * horizon;
            predicted.z = value.z + velocity.z * horizon;
            return predicted;
        }
    }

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
    double lag_;
    State prediction_offset_{};
    State state_{};
    bool initialized_{false};
};
