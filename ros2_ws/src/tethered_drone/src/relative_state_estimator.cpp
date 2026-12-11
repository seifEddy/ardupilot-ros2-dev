#include "tethered_drone/winch_supervisor.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

void WinchSupervisor::configure_relative_ekf(const std::string &tether)
{
    rcl_interfaces::msg::ParameterDescriptor startup;
    startup.read_only = true;
    startup.description = "Startup relative-state estimator setting";
    RelativeStateEkf::Parameters parameters;
    const auto vector = [this, &startup](const std::string &name, const RelativeStateEkf::Vec3 &defaults)
    {
        const auto values = this->declare_parameter<std::vector<double>>("relative_ekf." + name,
            {defaults(0), defaults(1), defaults(2)}, startup);
        if (values.size() != 3)
            throw std::invalid_argument("relative_ekf." + name + " requires three values");
        return RelativeStateEkf::Vec3{values[0], values[1], values[2]};
    };
    const auto scalar = [this, &startup](const std::string &name, double value)
    {
        return this->declare_parameter<double>("relative_ekf." + name, value, startup);
    };
    parameters.acceleration_spectral_density = vector("acceleration_spectral_density", parameters.acceleration_spectral_density);
    parameters.tether_std = vector("tether_std", parameters.tether_std);
    parameters.velocity_std = vector("velocity_std", parameters.velocity_std);
    parameters.initial_position_floor = scalar("initial_position_floor", parameters.initial_position_floor);
    parameters.initial_velocity_std = scalar("initial_velocity_std", parameters.initial_velocity_std);
    parameters.minimum_range = scalar("minimum_range", parameters.minimum_range);
    parameters.bearing_noise_floor = scalar("bearing_noise_floor", parameters.bearing_noise_floor);
    parameters.pole_cos_threshold = scalar("pole_cos_threshold", parameters.pole_cos_threshold);
    parameters.max_bearing_innovation = scalar("max_bearing_innovation", parameters.max_bearing_innovation);
    parameters.nis_gate = scalar("nis_gate", parameters.nis_gate);
    ekf_max_input_skew_ = scalar("max_input_skew", ekf_max_input_skew_);
    ekf_max_measurement_age_ = scalar("max_measurement_age", ekf_max_measurement_age_);
    if (!relative_ekf_.set_parameters(parameters) || !std::isfinite(ekf_max_input_skew_) ||
        ekf_max_input_skew_ <= 0 || !std::isfinite(ekf_max_measurement_age_) ||
        ekf_max_measurement_age_ <= 0 || ekf_max_input_skew_ > ekf_max_measurement_age_)
        throw std::invalid_argument("Invalid relative EKF parameters");
    if (filter_type_ != FilterType::EKF)
        return;
    ekf_invalid_reason_pub_ = this->create_publisher<std_msgs::msg::String>(tether + "/ekf/invalid_reason", 1);
    ekf_valid_pub_ = this->create_publisher<std_msgs::msg::Bool>(tether + "/ekf/valid", 1);
    ekf_position_pub_ = this->create_publisher<geometry_msgs::msg::Vector3>(tether + "/ekf/relative_position", 1);
    ekf_velocity_pub_ = this->create_publisher<geometry_msgs::msg::Vector3>(tether + "/relative_velocity_estimated", 1);
    // Keep the original velocity topic for existing layouts and consumers.
    ekf_relative_velocity_pub_ = this->create_publisher<geometry_msgs::msg::Vector3>(tether + "/ekf/relative_velocity", 1);
    const std::array<std::string, 2> states{"position", "velocity"};
    for (std::size_t i = 0; i < states.size(); ++i)
    {
        const auto prefix = tether + "/ekf/";
        ekf_std_pub_[i] = this->create_publisher<geometry_msgs::msg::Vector3>(prefix + states[i] + "_std", 1);
        ekf_envelope_lower_pub_[i] = this->create_publisher<geometry_msgs::msg::Vector3>(prefix + "envelope/" + states[i] + "_lower", 1);
        ekf_envelope_upper_pub_[i] = this->create_publisher<geometry_msgs::msg::Vector3>(prefix + "envelope/" + states[i] + "_upper", 1);
    }
    ekf_tether_basis_pub_ = this->create_publisher<std_msgs::msg::Float64MultiArray>(tether + "/ekf/tether_basis", 1);
    ekf_covariance_pub_ = this->create_publisher<std_msgs::msg::Float64MultiArray>(tether + "/ekf/covariance", 1);
    const std::array<std::string, 2> sensors{"tether", "velocity"};
    for (std::size_t i = 0; i < sensors.size(); ++i)
    {
        const auto prefix = tether + "/ekf/" + sensors[i];
        ekf_innovation_pub_[i] = this->create_publisher<std_msgs::msg::Float64MultiArray>(prefix + "_innovation", 1);
        ekf_nis_pub_[i] = this->create_publisher<std_msgs::msg::Float64>(prefix + "_nis", 1);
        ekf_status_pub_[i] = this->create_publisher<std_msgs::msg::Int32>(prefix + "_status", 1);
    }
    RCLCPP_INFO(this->get_logger(), "Relative EKF enabled: its position and velocity supply controller feedback.");
}

// Use wall-monotonic time: a paused or rewound simulation must not break throttling.
void WinchSupervisor::report_relative_ekf(const std::string &category, const std::string &reason,
    const std::string &detail)
{
    auto &previous = ekf_logs_[category];
    const auto now = std::chrono::steady_clock::now();
    // Include the failure kind, but exclude changing numerical values from the key.
    const auto key = reason.empty() ? std::string{} : reason + "|" + detail.substr(0, detail.find_first_of(":="));
    if (reason.empty())
    {
        if (!previous.reason.empty())
            RCLCPP_INFO(this->get_logger(), "Relative EKF [%s]: condition cleared", category.c_str());
    }
    else if (key != previous.reason || now - previous.last_logged >= std::chrono::seconds(5))
    {
        RCLCPP_WARN(this->get_logger(), "Relative EKF [%s]: %s%s%s", category.c_str(),
            reason.c_str(), detail.empty() ? "" : ": ", detail.c_str());
        previous.last_logged = now;
    }
    previous.reason = key;
}

void WinchSupervisor::publish_relative_ekf()
{
    // Never leave an old valid state available to the controllers after failure.
    ekf_position_.reset();
    ekf_velocity_.reset();
    const auto now = this->now();
    const bool rewound = last_ekf_tick_ && now < *last_ekf_tick_;
    if (rewound)
    {
        report_relative_ekf("clock", "clock moved backwards; resetting filter",
            "previous=" + std::to_string(last_ekf_tick_->seconds()) + " s, now=" + std::to_string(now.seconds()) + " s");
        relative_ekf_.reset();
        ekf_time_.reset();
        last_ekf_tether_time_.reset();
        last_ekf_range_.reset(); last_ekf_azimuth_.reset(); last_ekf_elevation_.reset();
        last_ekf_quad_.reset(); last_ekf_station_.reset();
    }
    else if (this->get_parameter("use_sim_time").as_bool() && now.nanoseconds() == 0)
        report_relative_ekf("clock", "simulation clock is zero; waiting for /clock");
    else
        report_relative_ekf("clock", "");
    last_ekf_tick_ = now;
    // Check each channel separately so simultaneous missing/stale causes remain visible.
    const auto inspect = [this, &now](const std::string &name, const auto &sample)
    {
        if (!sample.message)
            report_relative_ekf(name, "missing input");
        else
        {
            const double age = (now - sample.received_at).seconds();
            const auto detail = "age=" + std::to_string(age) + " s, limit=" +
                std::to_string(ekf_max_measurement_age_) + " s, receipt=" +
                std::to_string(sample.received_at.seconds()) + " s, now=" + std::to_string(now.seconds()) + " s";
            report_relative_ekf(name, age < 0 ? "input receipt is in the future" :
                age > ekf_max_measurement_age_ ? "stale input" : "", detail);
        }
    };
    inspect("range input", tether_.range);
    inspect("azimuth input", tether_.azimuth);
    inspect("elevation input", tether_.elevation);
    inspect("quad odometry", quad_.odometry);
    const auto fresh = [this, &now](const auto &sample)
    {
        const double age = (now - sample.received_at).seconds();
        return sample.message && age >= 0 && age <= ekf_max_measurement_age_;
    };
    const auto &station = car_predictor_->odometry();
    if (!station_odometry_topic_.empty()) inspect("station odometry", station);
    // Existing Float64 tether topics have no acquisition stamps. Do not mix clock
    // domains: associate all inputs by ROS simulation receipt time, approximately.
    bool tether_pending = fresh(tether_.range) && fresh(tether_.azimuth) && fresh(tether_.elevation) &&
        tether_.range.message != last_ekf_range_ && tether_.azimuth.message != last_ekf_azimuth_ &&
        tether_.elevation.message != last_ekf_elevation_;
    rclcpp::Time tether_time = now;
    if (tether_pending)
    {
        tether_time = std::max({tether_.range.received_at, tether_.azimuth.received_at, tether_.elevation.received_at});
        const auto earliest = std::min({tether_.range.received_at, tether_.azimuth.received_at, tether_.elevation.received_at});
        const double skew = (tether_time - earliest).seconds();
        tether_pending = skew <= ekf_max_input_skew_;
        report_relative_ekf("tether timing", tether_pending ? "" : "receipt-time skew exceeds limit",
            "skew=" + std::to_string(skew) + " s, limit=" + std::to_string(ekf_max_input_skew_) + " s");
    }
    else if (!(fresh(tether_.range) && fresh(tether_.azimuth) && fresh(tether_.elevation)))
        report_relative_ekf("tether timing", "");
    bool velocity_pending = fresh(quad_.odometry) && quad_.odometry.message != last_ekf_quad_;
    rclcpp::Time velocity_time = quad_.odometry.received_at;
    bool velocity_available = fresh(quad_.odometry);
    if (!station_odometry_topic_.empty())
    {
        velocity_time = std::max(velocity_time, station.received_at);
        velocity_available = velocity_available && fresh(station) &&
            std::abs((quad_.odometry.received_at - station.received_at).seconds()) <= ekf_max_input_skew_;
        velocity_pending = velocity_pending && station.message != last_ekf_station_;
        const double skew = std::abs((quad_.odometry.received_at - station.received_at).seconds());
        report_relative_ekf("velocity timing", fresh(quad_.odometry) && fresh(station) &&
            skew > ekf_max_input_skew_ ? "receipt-time skew exceeds limit" : "",
            "skew=" + std::to_string(skew) + " s, limit=" + std::to_string(ekf_max_input_skew_) + " s");
    }
    const auto measured_velocity = velocity_available ? this->relative_velocity() : std::nullopt;
    // Diagnose individual odometry faults even when another input is also unavailable.
    const auto inspect_odometry = [this, &now, &fresh](const std::string &name, const auto &sample, double age_limit)
    {
        std::string reason, detail;
        if (fresh(sample))
        {
            const auto &q = sample.message->pose.pose.orientation;
            const auto &v = sample.message->twist.twist;
            const double norm2 = q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w;
            const double age = (now - sample.received_at).seconds();
            if (age > age_limit)
            {
                reason = "input exceeds attachment-velocity helper age limit";
                detail = "age=" + std::to_string(age) + " s, helper limit=" + std::to_string(age_limit) + " s";
            }
            else if (!std::isfinite(q.x) || !std::isfinite(q.y) || !std::isfinite(q.z) || !std::isfinite(q.w) ||
                !std::isfinite(norm2) || norm2 < 1e-12)
            {
                reason = "invalid orientation quaternion";
                detail = "norm squared=" + std::to_string(norm2);
            }
            else if (!std::isfinite(v.linear.x) || !std::isfinite(v.linear.y) || !std::isfinite(v.linear.z) ||
                !std::isfinite(v.angular.x) || !std::isfinite(v.angular.y) || !std::isfinite(v.angular.z))
                reason = "odometry twist contains NaN or infinity";
        }
        report_relative_ekf(name, reason, detail);
        return !reason.empty();
    };
    bool invalid_odometry = inspect_odometry("quad velocity", quad_.odometry, 3.0);
    if (!station_odometry_topic_.empty())
        invalid_odometry = inspect_odometry("station velocity", station, 0.5) || invalid_odometry;
    report_relative_ekf("relative velocity", velocity_available && !measured_velocity && !invalid_odometry ?
        "attachment transformation produced a non-finite velocity" : "");
    velocity_pending = velocity_pending && measured_velocity.has_value();
    std::optional<RelativeStateEkf::Vec3> velocity;
    if (measured_velocity)
        velocity = RelativeStateEkf::Vec3{measured_velocity->x, measured_velocity->y, measured_velocity->z};
    const auto consume_velocity = [&]
    {
        last_ekf_quad_ = quad_.odometry.message;
        last_ekf_station_ = station.message;
        velocity_pending = false;
    };
    struct Event { rclcpp::Time time; bool tether; };
    std::vector<Event> events;
    if (tether_pending) events.push_back({tether_time, true});
    if (velocity_pending) events.push_back({velocity_time, false});
    std::stable_sort(events.begin(), events.end(), [](const auto &a, const auto &b) { return a.time < b.time; });
    for (const auto &event : events)
    {
        if (!event.tether && !velocity_pending)
            continue; // Initialization may already have consumed this velocity prior.
        if (event.tether)
        {
            last_ekf_range_ = tether_.range.message;
            last_ekf_azimuth_ = tether_.azimuth.message;
            last_ekf_elevation_ = tether_.elevation.message;
        }
        if (ekf_time_ && event.time < *ekf_time_)
        {
            report_relative_ekf(event.tether ? "tether event" : "velocity event", "out-of-sequence input discarded",
                "receipt=" + std::to_string(event.time.seconds()) + " s < filter=" + std::to_string(ekf_time_->seconds()) + " s");
            if (!event.tether) consume_velocity();
            continue; // No out-of-sequence replay in this first implementation.
        }
        report_relative_ekf(event.tether ? "tether event" : "velocity event", "");
        if (!relative_ekf_.is_initialized())
        {
            if (!event.tether)
            {
                continue; // Velocity alone cannot initialize; output diagnostics explain the missing tether prior.
            }
            const RelativeStateEkf::Vec3 measurement{tether_.range.message->data,
                tether_.azimuth.message->data, tether_.elevation.message->data};
            // A nearby velocity is used once as an uncertain initial prior.
            const auto initial_velocity = velocity && std::abs((velocity_time - event.time).seconds()) <= ekf_max_input_skew_
                ? velocity : std::nullopt;
            if (relative_ekf_.initialize_tether(measurement, initial_velocity))
            {
                ekf_time_ = event.time;
                last_ekf_tether_time_ = event.time;
                if (initial_velocity) consume_velocity();
                report_relative_ekf("initialization", "");
            }
            else
            {
                const auto &diagnostics = relative_ekf_.tether_diagnostics();
                report_relative_ekf("initialization", "failed (status " + std::to_string(static_cast<int>(diagnostics.result)) + ")",
                    diagnostics.reason);
            }
            continue;
        }
        if (!relative_ekf_.predict((event.time - *ekf_time_).seconds()))
        {
            report_relative_ekf("prediction", "failed; resetting filter", relative_ekf_.prediction_error());
            relative_ekf_.reset();
            ekf_time_.reset();
            last_ekf_tether_time_.reset();
            continue;
        }
        report_relative_ekf("prediction", "");
        ekf_time_ = event.time; // Prediction succeeded even if the correction is rejected.
        if (event.tether)
        {
            if (relative_ekf_.correct_tether({tether_.range.message->data,
                    tether_.azimuth.message->data, tether_.elevation.message->data}))
                last_ekf_tether_time_ = event.time;
        }
        else
        {
            consume_velocity();
            relative_ekf_.correct_velocity(*velocity);
        }
        const auto &diagnostics = event.tether ? relative_ekf_.tether_diagnostics() : relative_ekf_.velocity_diagnostics();
        report_relative_ekf(event.tether ? "tether correction" : "velocity correction",
            diagnostics.result == RelativeStateEkf::Result::Accepted ? "" :
                "rejected (status " + std::to_string(static_cast<int>(diagnostics.result)) + ")", diagnostics.reason);
    }
    std::optional<geometry_msgs::msg::Vector3> position;
    auto current = relative_ekf_; // Publishing at control time must not advance stored history.
    std::string invalid_code, invalid_detail;
    if (!current.is_initialized())
    {
        invalid_code = "filter is not initialized";
        invalid_detail = relative_ekf_.tether_diagnostics().reason;
        if (invalid_detail.empty()) invalid_detail = "waiting for a complete fresh tether triple";
    }
    else if (!ekf_time_ || !last_ekf_tether_time_)
        invalid_code = "missing filter or accepted-tether timestamp";
    else if (now < *ekf_time_ || now < *last_ekf_tether_time_)
    {
        invalid_code = "filter or accepted-tether timestamp is in the future";
        invalid_detail = "now=" + std::to_string(now.seconds()) + " s, filter=" +
            std::to_string(ekf_time_->seconds()) + " s, tether=" + std::to_string(last_ekf_tether_time_->seconds()) + " s";
    }
    else if ((now - *last_ekf_tether_time_).seconds() > ekf_max_measurement_age_)
    {
        invalid_code = "last accepted tether measurement is stale";
        invalid_detail = "age=" + std::to_string((now - *last_ekf_tether_time_).seconds()) +
            " s > limit=" + std::to_string(ekf_max_measurement_age_) + " s";
    }
    else if (!current.predict((now - *ekf_time_).seconds()))
    {
        invalid_code = "output prediction failed";
        invalid_detail = current.prediction_error();
    }
    else if (!RelativeStateEkf::observation(current.state(), current.parameters()))
    {
        invalid_code = "output geometry is invalid";
        invalid_detail = RelativeStateEkf::geometry_error(current.state(), current.parameters());
    }
    if (invalid_code.empty())
    {
        geometry_msgs::msg::Vector3 output;
        output.x = current.state()(0); output.y = current.state()(1); output.z = current.state()(2);
        position = output;
        ekf_position_ = output;
        ekf_position_pub_->publish(output);
        output.x = current.state()(3); output.y = current.state()(4); output.z = current.state()(5);
        ekf_velocity_ = output;
        ekf_velocity_pub_->publish(output);
        ekf_relative_velocity_pub_->publish(output);
        // Marginal 2-sigma bounds use the same predicted state and P as the output.
        // These are per-component intervals, not a joint six-dimensional region.
        for (int block = 0; block < 2; ++block)
        {
            geometry_msgs::msg::Vector3 deviation, lower, upper;
            const auto sigma = current.covariance().diagonal().segment<3>(3 * block).array().sqrt().eval();
            const auto mean = current.state().segment<3>(3 * block).eval();
            deviation.x = sigma(0); deviation.y = sigma(1); deviation.z = sigma(2);
            lower.x = mean(0) - 2 * sigma(0); lower.y = mean(1) - 2 * sigma(1); lower.z = mean(2) - 2 * sigma(2);
            upper.x = mean(0) + 2 * sigma(0); upper.y = mean(1) + 2 * sigma(1); upper.z = mean(2) + 2 * sigma(2);
            ekf_std_pub_[block]->publish(deviation);
            ekf_envelope_lower_pub_[block]->publish(lower);
            ekf_envelope_upper_pub_[block]->publish(upper);
        }
        std_msgs::msg::Float64MultiArray covariance;
        covariance.layout.dim.resize(2);
        covariance.layout.dim[0].label = "rows: rx ry rz vx vy vz";
        covariance.layout.dim[0].size = 6; covariance.layout.dim[0].stride = 36;
        covariance.layout.dim[1].label = "columns: rx ry rz vx vy vz";
        covariance.layout.dim[1].size = 6; covariance.layout.dim[1].stride = 6;
        for (int row = 0; row < 6; ++row)
            for (int column = 0; column < 6; ++column)
                covariance.data.push_back(current.covariance()(row, column));
        ekf_covariance_pub_->publish(covariance);
    }
    report_relative_ekf("estimate unavailable", invalid_code, invalid_detail);
    std_msgs::msg::String reason;
    reason.data = invalid_code;
    if (!invalid_detail.empty()) reason.data += ": " + invalid_detail;
    ekf_invalid_reason_pub_->publish(reason);
    std_msgs::msg::Bool valid;
    valid.data = position.has_value();
    ekf_valid_pub_->publish(valid);
    const std::array<RelativeStateEkf::Diagnostics, 2> diagnostics{
        relative_ekf_.tether_diagnostics(), relative_ekf_.velocity_diagnostics()};
    for (std::size_t i = 0; i < diagnostics.size(); ++i)
    {
        std_msgs::msg::Int32 status;
        status.data = static_cast<int>(diagnostics[i].result);
        ekf_status_pub_[i]->publish(status);
        if (i == 0)
        {
            std_msgs::msg::Float64MultiArray basis;
            for (int row = 0; row < 2; ++row)
                for (int column = 0; column < 3; ++column)
                    basis.data.push_back(diagnostics[i].basis(row, column));
            ekf_tether_basis_pub_->publish(basis);
        }
        if (std::isfinite(diagnostics[i].nis))
        {
            std_msgs::msg::Float64 nis;
            nis.data = diagnostics[i].nis;
            ekf_nis_pub_[i]->publish(nis);
            std_msgs::msg::Float64MultiArray innovation;
            innovation.data = {diagnostics[i].innovation(0), diagnostics[i].innovation(1), diagnostics[i].innovation(2)};
            ekf_innovation_pub_[i]->publish(innovation);
        }
    }
}
