#pragma once

#include <stdexcept>
#include <string>

enum class FilterType
{
    RAW_SENSOR = 0,
    EKF = 1,
};

inline FilterType filter_type_from_string(const std::string &type)
{
    if (type == "RAW")
        return FilterType::RAW_SENSOR;
    if (type == "EKF")
        return FilterType::EKF;
    throw std::invalid_argument("filter_type must be RAW or EKF");
}
