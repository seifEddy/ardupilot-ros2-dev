#include "tethered_drone/winch_supervisor.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace
{
    std::optional<RelativeStateEkf::Vec3> imu_specific_force_world(
        const sensor_msgs::msg::Imu &imu)
        {
            if (imu.orientation_covariance[0] < 0 ||
                imu.linear_acceleration_covariance[0] < 0)
                return std::nullopt;

            const auto &orientation = imu.orientation;
            const auto &linear = imu.linear_acceleration;

            Eigen::Quaterniond rotation(
                orientation.w, orientation.x, orientation.y, orientation.z);

            const RelativeStateEkf::Vec3 specific_force(
                linear.x, linear.y, linear.z);

            const double norm_squared = rotation.squaredNorm();
            if (!rotation.coeffs().allFinite() ||
                !std::isfinite(norm_squared) || norm_squared < 1e-12 ||
                !specific_force.allFinite())
                return std::nullopt;

            rotation.normalize();
            const RelativeStateEkf::Vec3 world_force =
                rotation * specific_force;

            if (!world_force.allFinite())
                return std::nullopt;

            return world_force;
        }
    std::optional<RelativeStateEkf::Mat3>
    imu_acceleration_covariance_sensor(
        const sensor_msgs::msg::Imu &imu,
        const RelativeStateEkf::Vec3 &fallback_std)
        {
            if (imu.linear_acceleration_covariance[0] < 0)
                return std::nullopt;

        RelativeStateEkf::Mat3 covariance;
        for (int row = 0; row < 3; row++)
            for (int column = 0; column < 3; column++)
                covariance(row, column) =
                    imu.linear_acceleration_covariance[row * 3 + column];

        if (covariance.isZero(0.0))
            covariance =
                fallback_std.array().square().matrix().asDiagonal();

        if (!covariance.allFinite() ||
            !covariance.isApprox(covariance.transpose(), 1e-10) ||
            Eigen::LLT<RelativeStateEkf::Mat3>(covariance).info() != Eigen::Success)
                return std::nullopt;
        
        return covariance;
    }

    RelativeStateEkf::Vec3 point_acceleration_correction(
        const RelativeStateEkf::Vec3 &angular_velocity,
        const RelativeStateEkf::Vec3 &angular_acceleration,
        const RelativeStateEkf::Vec3 &sensor_to_point)
    {
        // all inputs and the returned correction use sensor-frame axes
        // sensor_to_point is a vector pointing from the IMU to:
        //  - the attachment
        //  - or the fairlead
        
        return angular_acceleration.cross(sensor_to_point) +
            angular_velocity.cross(
                angular_velocity.cross(sensor_to_point));
    }
}

std::optional<RelativeStateEkf::Vec3>
WinchSupervisor::imu_angular_acceleration(
    const sensor_msgs::msg::Imu &imu,
    std::optional<ImuAngularHistory> &history)
{
    const auto &angular = imu.angular_velocity;
    const RelativeStateEkf::Vec3 omega(
        angular.x, angular.y, angular.z);
    const auto &header_stamp = imu.header.stamp;

    if (imu.angular_velocity_covariance[0] < 0 ||
        !omega.allFinite() ||
        header_stamp.sec < 0 ||
        header_stamp.nanosec >= 1000000000u)
    {
        history.reset();
        return std::nullopt;
    }

    const rclcpp::Time stamp(header_stamp, RCL_ROS_TIME);
    if (stamp.nanoseconds() == 0)
    {
        history.reset();
        return std::nullopt;
    }

    if (!history)
    {
        // The first sample seeds history; no derivative is available yet.
        history = ImuAngularHistory{omega, stamp, std::nullopt};
        return std::nullopt;
    }

    const double dt = (stamp - history->stamp).seconds();

    // we don't want to account repeated samples, i.e. prevbent divisions by 0
    if (dt == 0.0)
        return history->angular_acceleration;

    // if we are having backward time, reset history
    if (dt < 0.0 || dt > ekf_max_measurement_age_)
    {
        history = ImuAngularHistory{omega, stamp, std::nullopt};
        return std::nullopt;
    }

    // Differentiate angular_velocity to get angular_acceleration
    const RelativeStateEkf::Vec3 angular_acceleration =
        (omega - history->angular_velocity) / dt;

    history = ImuAngularHistory{omega, stamp, std::nullopt};

    if (!angular_acceleration.allFinite())
        return std::nullopt;

    history->angular_acceleration = angular_acceleration;
    return angular_acceleration;
}

std::optional<WinchSupervisor::RelativeAccelerationMeasurement>
    WinchSupervisor::relative_acceleration_measurement(const rclcpp::Time &now)
    {
        const auto &quad = quad_.imu;
        const auto &station = station_imu_;

        if (!quad.message || !station.message)
            return std::nullopt;

        // Share the estimator tick's time snapshot for freshness and output validity.
        const auto fresh = [&](const auto &sample)
        {
            const double age = (now - sample.received_at).seconds();
            return age >= 0.0 && age <= ekf_max_measurement_age_;
        };

        if (!fresh(quad) || !fresh(station))
            return std::nullopt;

        const auto &quad_header = quad.message->header.stamp;
        const auto &station_header = station.message->header.stamp;

        if (quad_header.sec < 0 || station_header.sec < 0 ||
            quad_header.nanosec >= 1000000000u ||
            station_header.nanosec >= 1000000000u)
            return std::nullopt;

        const rclcpp::Time quad_stamp(quad_header, RCL_ROS_TIME);
        const rclcpp::Time station_stamp(station_header, RCL_ROS_TIME);

        if (quad_stamp.nanoseconds() == 0 ||
            station_stamp.nanoseconds() == 0)
            return std::nullopt;

        const double quad_age = (now - quad_stamp).seconds();
        const double station_age = (now - station_stamp).seconds();

        if (quad_age < 0.0 || quad_age > ekf_max_measurement_age_ ||
            station_age < 0.0 || station_age > ekf_max_measurement_age_)
            return std::nullopt;

        const double skew = std::abs((quad_stamp - station_stamp).seconds());
        if (skew > ekf_max_input_skew_)
            return std::nullopt;

        // Require a newer sample from both sensors than the last returned pair.
        if ((last_acceleration_quad_stamp_ &&
            quad_stamp <= *last_acceleration_quad_stamp_) ||
            (last_acceleration_station_stamp_ &&
            station_stamp <= *last_acceleration_station_stamp_))
            return std::nullopt;
        
        const auto quad_force = imu_specific_force_world(*quad.message);
        const auto station_force = imu_specific_force_world(*station.message);

        if (!quad_force || !station_force)
            return std::nullopt;

        const auto quad_covariance = imu_acceleration_covariance_sensor(
            *quad.message, ekf_quad_acceleration_std_);

        const auto station_covariance = imu_acceleration_covariance_sensor(
            *station.message, ekf_station_acceleration_std_);

        if (!quad_covariance || !station_covariance)
            return std::nullopt;

        const auto rotation_world = [](const sensor_msgs::msg::Imu &imu)
            -> RelativeStateEkf::Mat3
        {
            const auto &q = imu.orientation;
            Eigen::Quaterniond rotation(q.w, q.x, q.y, q.z);
            rotation.normalize();
            return rotation.toRotationMatrix();
        };

        const RelativeStateEkf::Mat3 quad_rotation = rotation_world(*quad.message);
        const RelativeStateEkf::Mat3 station_rotation = rotation_world(*station.message);
        
        const auto quad_angular_acceleration =
            imu_angular_acceleration(*quad.message, quad_angular_history_);
        const auto station_angular_acceleration =
            imu_angular_acceleration(*station.message, station_angular_history_);
        if (!quad_angular_acceleration || !station_angular_acceleration)
            return std::nullopt;

        const auto &quad_angular = quad.message->angular_velocity;
        const RelativeStateEkf::Vec3 quad_omega(
            quad_angular.x, quad_angular.y, quad_angular.z);
        
        const auto &station_angular = station.message->angular_velocity;
        const RelativeStateEkf::Vec3 station_omega(
            station_angular.x, station_angular.y, station_angular.z);

        // IMU z = 0.10 m; tether anchor z = 0.32 m, in station axes.
        // [d_s = [0, 0, 0.32-0.10]' = [0, 0, 0.22]' m.
        // For simulation, it is like this.
        // for different setup, you have to match this.
        // TODO: make this configurable through yaml.

        const RelativeStateEkf::Vec3 d_s(0.0, 0.0, 0.22);

        const RelativeStateEkf::Vec3 station_correction =
            point_acceleration_correction(
                station_omega,
                *station_angular_acceleration,
                d_s);
        
        // Same for UAV correction
        // current simulation: IMU at base origin; attachment offset in ROS FLU axes
        const RelativeStateEkf::Vec3 d_q(-0.08, 0.0, -0.06);

        const RelativeStateEkf::Vec3 quad_correction =
                point_acceleration_correction(
                    quad_omega,
                    *quad_angular_acceleration,
                    d_q);

        RelativeAccelerationMeasurement measurement;
        measurement.stamp = std::max(quad_stamp, station_stamp);
        // correct both IMU measurements to the tether endpoints in world axes.
        // relative acceleration:
        // a_A - a_F = (R_q*f_q + R_q*c_q) - (R_s*f_s + R_s*c_s)
        //
        // a_A: UAV attachment acceleration in world axes [m/s²].
        // a_F: station fairlead acceleration in world axes [m/s²].
        // R_q: rotation from UAV IMU axes to world axes.
        // R_s: rotation from station IMU axes to world axes.
        // f_q: UAV IMU specific force in its sensor axes [m/s²].
        // f_s: station IMU specific force in its sensor axes [m/s²].
        // c_q: rotational acceleration correction from UAV IMU to attachment.
        // c_s: rotational acceleration correction from station IMU to fairlead.
        // Both corrections use their respective sensor axes and have units m/s².
        //
        // c = angular_acceleration × d + omega × (omega × d)
        // d: sensor-to-endpoint displacement in sensor axes [m].
        // omega: angular velocity in sensor axes [rad/s].
        // angular_acceleration: angular-velocity derivative [rad/s²].
        //
        // Gravity cancels because both accelerations use the same world frame.
        // quad_force and station_force already represent R_q*f_q and R_s*f_s.
        measurement.acceleration =
            (*quad_force + quad_rotation * quad_correction) -
            (*station_force + station_rotation * station_correction);

        // Rotate covariances to world frame
        measurement.covariance =
            quad_rotation * (*quad_covariance) * quad_rotation.transpose() +
            station_rotation * (*station_covariance) * station_rotation.transpose();

        // approximate additional uncertainty for unmodelled effects
        measurement.covariance.diagonal().array() +=
            ekf_acceleration_model_std_ * ekf_acceleration_model_std_;

        if (!measurement.acceleration.allFinite() ||
            !measurement.covariance.allFinite() ||
            !measurement.covariance.isApprox(
                measurement.covariance.transpose(), 1e-10) ||
            Eigen::LLT<RelativeStateEkf::Mat3>(
                measurement.covariance).info() != Eigen::Success)
            return std::nullopt;
        
        // mark samples as consumed after validation
        last_acceleration_quad_stamp_ = quad_stamp;
        last_acceleration_station_stamp_ = station_stamp;

        return measurement;
    }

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
    ekf_update_rate_hz_ = scalar("update_rate_hz", ekf_update_rate_hz_);
    if (!std::isfinite(ekf_update_rate_hz_) || ekf_update_rate_hz_ < 1.0 || ekf_update_rate_hz_ > 500.0)
        throw std::invalid_argument("relative_ekf.update_rate_hz must be in [1, 500]");
    parameters.jerk_spectral_density =
        vector("jerk_spectral_density",
                parameters.jerk_spectral_density);
    parameters.tether_std = vector("tether_std", parameters.tether_std);
    parameters.velocity_std = vector("velocity_std", parameters.velocity_std);
    parameters.initial_position_floor = scalar("initial_position_floor", parameters.initial_position_floor);
    parameters.initial_velocity_std = scalar("initial_velocity_std", parameters.initial_velocity_std);
    parameters.initial_acceleration_std =
        scalar("initial_acceleration_std",
                parameters.initial_acceleration_std);
    parameters.minimum_range = scalar("minimum_range", parameters.minimum_range);
    parameters.bearing_noise_floor = scalar("bearing_noise_floor", parameters.bearing_noise_floor);
    parameters.pole_cos_threshold = scalar("pole_cos_threshold", parameters.pole_cos_threshold);
    parameters.max_bearing_innovation = scalar("max_bearing_innovation", parameters.max_bearing_innovation);
    parameters.nis_gate = scalar("nis_gate", parameters.nis_gate);
    ekf_max_input_skew_ = scalar("max_input_skew", ekf_max_input_skew_);
    ekf_max_measurement_age_ = scalar("max_measurement_age", ekf_max_measurement_age_);
    ekf_quad_acceleration_std_ =
        vector("imu.quad_acceleration_std",
               ekf_quad_acceleration_std_);
    ekf_station_acceleration_std_ =
        vector("imu.station_acceleration_std",
               ekf_station_acceleration_std_);
    ekf_acceleration_model_std_ =
        scalar("imu.acceleration_model_std",
               ekf_acceleration_model_std_);
    if (!ekf_quad_acceleration_std_.allFinite() ||
        (ekf_quad_acceleration_std_.array() <= 0.0).any() ||
        !ekf_station_acceleration_std_.allFinite() ||
        (ekf_station_acceleration_std_.array() <= 0.0).any() ||
        !std::isfinite(ekf_acceleration_model_std_) ||
        ekf_acceleration_model_std_ < 0.0)
        throw std::invalid_argument(
            "Invalid relative IMU acceleration uncertainty");
    if (!relative_ekf_.set_parameters(parameters) || !std::isfinite(ekf_max_input_skew_) ||
        ekf_max_input_skew_ <= 0 || !std::isfinite(ekf_max_measurement_age_) ||
        ekf_max_measurement_age_ <= 0 || ekf_max_input_skew_ > ekf_max_measurement_age_)
        throw std::invalid_argument("Invalid relative EKF parameters");
    if (filter_type_ != FilterType::EKF)
        return;
    ekf_invalid_reason_pub_ = this->create_publisher<std_msgs::msg::String>(tether + "/ekf/invalid_reason", 1);
    ekf_valid_pub_ = this->create_publisher<std_msgs::msg::Bool>(tether + "/ekf/valid", 1);
    ekf_position_pub_ = this->create_publisher<geometry_msgs::msg::Vector3>(tether + "/ekf/relative_position", 1);
    ekf_velocity_pub_ = this->create_publisher<geometry_msgs::msg::Vector3>(tether + "/ekf/relative_velocity", 1);
    ekf_acceleration_pub_ =
    this->create_publisher<geometry_msgs::msg::Vector3>(
        tether + "/ekf/relative_acceleration", 1);
    const std::array<std::string, 3> states{"position", "velocity", "acceleration"};
    for (std::size_t i = 0; i < states.size(); ++i)
    {
        const auto prefix = tether + "/ekf/";
        ekf_std_pub_[i] = this->create_publisher<geometry_msgs::msg::Vector3>(prefix + states[i] + "_std", 1);
        ekf_envelope_lower_pub_[i] = this->create_publisher<geometry_msgs::msg::Vector3>(prefix + "envelope/" + states[i] + "_lower", 1);
        ekf_envelope_upper_pub_[i] = this->create_publisher<geometry_msgs::msg::Vector3>(prefix + "envelope/" + states[i] + "_upper", 1);
    }
    ekf_acceleration_measurement_pub_ = this->create_publisher<geometry_msgs::msg::Vector3Stamped>(
        tether + "/ekf/acceleration_measurement", 1);
    ekf_tether_basis_pub_ = this->create_publisher<std_msgs::msg::Float64MultiArray>(tether + "/ekf/tether_basis", 1);
    ekf_covariance_pub_ = this->create_publisher<std_msgs::msg::Float64MultiArray>(tether + "/ekf/covariance", 1);
    const std::array<std::string, 3> sensors{
        "tether", "velocity", "acceleration"};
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

void WinchSupervisor::publish_relative_ekf(const rclcpp::Time &now)
{
    // Never leave an old valid state available to the controllers after failure.
    ekf_position_.reset();
    ekf_velocity_.reset();
    const bool rewound = last_ekf_tick_ && now < *last_ekf_tick_;
    if (rewound)
    {
        report_relative_ekf("clock", "clock moved backwards; resetting filter",
            "previous=" + std::to_string(last_ekf_tick_->seconds()) + " s, now=" + std::to_string(now.seconds()) + " s");
        relative_ekf_.reset();
        quad_angular_history_.reset();
        station_angular_history_.reset();
        last_acceleration_quad_stamp_.reset();
        last_acceleration_station_stamp_.reset();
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
    // Only the existing Float64 tether topics lack acquisition stamps: associate
    // their components by ROS simulation receipt time, approximately.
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
    // Acquisition time, rather than DDS callback arrival time, identifies the
    // physical samples being paired. Delayed or future-dated samples remain invalid.
    const auto odometry_time = [&now, this](const auto &sample) -> std::optional<rclcpp::Time>
    {
        if (!sample.message)
            return std::nullopt;
        const auto &header = sample.message->header.stamp;
        if (header.sec < 0 || header.nanosec >= 1000000000u)
            return std::nullopt;
        const rclcpp::Time stamp(header, RCL_ROS_TIME);
        const double age = (now - stamp).seconds();
        if (stamp.nanoseconds() == 0 || age < 0.0 || age > ekf_max_measurement_age_)
            return std::nullopt;
        return stamp;
    };
    const auto quad_time = odometry_time(quad_.odometry);
    const auto station_time = odometry_time(station);
    bool velocity_pending = fresh(quad_.odometry) && quad_.odometry.message != last_ekf_quad_;
    rclcpp::Time velocity_time = quad_time.value_or(now);
    bool velocity_available = fresh(quad_.odometry) && quad_time.has_value();
    std::string velocity_timing_reason = fresh(quad_.odometry) && !quad_time ?
        "quad acquisition timestamp is invalid, stale or in the future" : "";
    double velocity_skew = 0.0;
    if (!station_odometry_topic_.empty())
    {
        if (station_time)
            velocity_time = std::max(velocity_time, *station_time);
        if (quad_time && station_time)
            velocity_skew = std::abs((*quad_time - *station_time).seconds());
        velocity_available = velocity_available && fresh(station) && station_time &&
            velocity_skew <= ekf_max_input_skew_;
        velocity_pending = velocity_pending && station.message != last_ekf_station_;
        if (fresh(station) && !station_time)
            velocity_timing_reason = "station acquisition timestamp is invalid, stale or in the future";
        else if (quad_time && station_time && velocity_skew > ekf_max_input_skew_)
            velocity_timing_reason = "acquisition-time skew exceeds limit";
    }
    report_relative_ekf("velocity timing", velocity_timing_reason,
        "skew=" + std::to_string(velocity_skew) + " s, limit=" + std::to_string(ekf_max_input_skew_) + " s");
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
    const auto acceleration = this->relative_acceleration_measurement(now);
    if (acceleration)
    {
        // Prepared endpoint-relative IMU observation, including observations rejected by the NIS gate.
        geometry_msgs::msg::Vector3Stamped measured;
        measured.header.stamp = acceleration->stamp;
        measured.header.frame_id = "tether_fairlead_world";
        measured.vector.x = acceleration->acceleration.x();
        measured.vector.y = acceleration->acceleration.y();
        measured.vector.z = acceleration->acceleration.z();
        ekf_acceleration_measurement_pub_->publish(measured);
    }
    enum class EventType
    {
        Tether,
        Velocity,
        Acceleration
    };
    struct Event
    {
        rclcpp::Time time;
        EventType type;
    };
    std::vector<Event> events;
    if (tether_pending) events.push_back({tether_time, EventType::Tether});
    if (velocity_pending) events.push_back({velocity_time, EventType::Velocity});
    if (acceleration)
        events.push_back({acceleration->stamp, EventType::Acceleration});
    std::stable_sort(events.begin(), events.end(), [](const auto &a, const auto &b) { return a.time < b.time; });
    for (const auto &event : events)
    {
        const bool is_tether = event.type == EventType::Tether;
        const bool is_velocity = event.type == EventType::Velocity;
        const char *event_name =
            is_tether ? "tether event" :
            is_velocity ? "velocity event" : "acceleration event";

        if (is_velocity && !velocity_pending)
            continue; // Initialization may already have consumed this velocity prior.
        if (is_tether)
        {
            last_ekf_range_ = tether_.range.message;
            last_ekf_azimuth_ = tether_.azimuth.message;
            last_ekf_elevation_ = tether_.elevation.message;
        }
        if (ekf_time_ && event.time < *ekf_time_)
        {
            report_relative_ekf(event_name, "out-of-sequence input discarded",
                "event time=" + std::to_string(event.time.seconds()) + " s < filter=" + std::to_string(ekf_time_->seconds()) + " s");
            if (is_velocity) consume_velocity();
            continue; // No out-of-sequence replay in this first implementation.
        }
        report_relative_ekf(event_name, "");
        if (!relative_ekf_.is_initialized())
        {
            if (!is_tether)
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
        if (is_tether)
        {
            if (relative_ekf_.correct_tether({tether_.range.message->data,
                    tether_.azimuth.message->data, tether_.elevation.message->data}))
                last_ekf_tether_time_ = event.time;
        }
        else if (is_velocity)
        {
            consume_velocity();
            relative_ekf_.correct_velocity(*velocity);
        }
        else if (event.type == EventType::Acceleration && acceleration)
        {
            relative_ekf_.correct_acceleration(
                acceleration->acceleration,
                acceleration->covariance);
        }
        const auto &diagnostics =
            is_tether ? relative_ekf_.tether_diagnostics() :
            is_velocity ? relative_ekf_.velocity_diagnostics() :
            relative_ekf_.acceleration_diagnostics();

        const char *correction_name =
            is_tether ? "tether correction" :
            is_velocity ? "velocity correction" : "acceleration correction";

        report_relative_ekf(correction_name,
            diagnostics.result == RelativeStateEkf::Result::Accepted ? "" :
            "rejected (status " +
                std::to_string(static_cast<int>(diagnostics.result)) + ")",
            diagnostics.reason);
    }
    std::optional<geometry_msgs::msg::Vector3> position;
    auto current = relative_ekf_; // Publishing at the estimator tick must not advance stored history.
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
        output.x = current.state()(RelativeStateEkf::POSITION_INDEX);
        output.y = current.state()(RelativeStateEkf::POSITION_INDEX + 1);
        output.z = current.state()(RelativeStateEkf::POSITION_INDEX + 2);
        position = output;
        ekf_position_ = output;
        ekf_position_pub_->publish(output);
        output.x = current.state()(RelativeStateEkf::VELOCITY_INDEX);
        output.y = current.state()(RelativeStateEkf::VELOCITY_INDEX + 1);
        output.z = current.state()(RelativeStateEkf::VELOCITY_INDEX + 2);
        ekf_velocity_ = output;
        ekf_velocity_pub_->publish(output);
        output.x = current.state()(RelativeStateEkf::ACCELERATION_INDEX);
        output.y = current.state()(RelativeStateEkf::ACCELERATION_INDEX + 1);
        output.z = current.state()(RelativeStateEkf::ACCELERATION_INDEX + 2);
        ekf_acceleration_pub_->publish(output);
        // Marginal 2-sigma bounds use the same predicted state and P as the output.
        // These are per-component intervals, not a joint nine-dimensional region.
        for (int block = 0; block < 3; ++block)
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
        constexpr int size = RelativeStateEkf::State::RowsAtCompileTime;
        covariance.layout.dim[0].label = "rows: rx ry rz vx vy vz ax ay az";
        covariance.layout.dim[0].size = size; covariance.layout.dim[0].stride = size * size;
        covariance.layout.dim[1].label = "columns: rx ry rz vx vy vz ax ay az";
        covariance.layout.dim[1].size = size; covariance.layout.dim[1].stride = size;
        for (int row = 0; row < size; ++row)
            for (int column = 0; column < size; ++column)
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
    const std::array<RelativeStateEkf::Diagnostics, 3> diagnostics{
        relative_ekf_.tether_diagnostics(),
        relative_ekf_.velocity_diagnostics(),
        relative_ekf_.acceleration_diagnostics()};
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
