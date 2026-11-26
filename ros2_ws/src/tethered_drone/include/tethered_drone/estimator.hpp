#pragma once

#include "tethered_drone/filter.hpp"

template<typename State>
class Estimator
{
public:
    explicit Estimator(FilterType type = FilterType::RAW_SENSOR, double alpha = 0.1,
        bool wrap_angle = false, double lag = 0.0)
        : filter_(type, alpha, wrap_angle, lag)
    {
    }

    bool is_initialized() const { return filter_.is_initialized(); }
    bool is_valid() const { return filter_.is_initialized(); }
    FilterType get_filter_type() const { return filter_.get_filter_type(); }
    bool predict(const State &velocity = State{}) { return filter_.predict(velocity); }
    bool correct(const State &measurement) { return filter_.correct(measurement); }
    const State &get_state() const { return filter_.get_state(); }
    bool set_lag(double lag) { return filter_.set_lag(lag); }
    bool set_alpha(double alpha)
    {
        return filter_.set_alpha(alpha);
    }

private:
    Filter<State> filter_;
};
