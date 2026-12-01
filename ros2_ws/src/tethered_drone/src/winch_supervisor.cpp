#include "tethered_drone/winch_supervisor.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <stdexcept>
#include <utility>

#include <rcl_interfaces/msg/parameter_descriptor.hpp>
#include <rcl_interfaces/msg/set_parameters_result.hpp>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Vector3.h>
#include <tf2/utils.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

namespace
{
using PositionTarget = mavros_msgs::msg::PositionTarget;
constexpr auto ignore_acceleration_and_yaw =
    PositionTarget::IGNORE_AFX | PositionTarget::IGNORE_AFY | PositionTarget::IGNORE_AFZ |
    PositionTarget::IGNORE_YAW | PositionTarget::IGNORE_YAW_RATE;

std::optional<geometry_msgs::msg::Vector3> relative_position(
    const WinchSupervisor::TetherTelemetry &telemetry)
{
    if (!telemetry.range.message || !telemetry.azimuth.message || !telemetry.elevation.message)
        return std::nullopt;
    const double range = telemetry.range.message->data;
    const double azimuth = telemetry.azimuth.message->data;
    const double elevation = telemetry.elevation.message->data;
    if (!std::isfinite(range) || range < 0.0 ||
        !std::isfinite(azimuth) || !std::isfinite(elevation))
        return std::nullopt;
    geometry_msgs::msg::Vector3 position;
    position.x = range * std::cos(elevation) * std::cos(azimuth);
    position.y = range * std::cos(elevation) * std::sin(azimuth);
    position.z = range * std::sin(elevation);
    return position;
}

std::optional<geometry_msgs::msg::Vector3> attachment_velocity(
    const nav_msgs::msg::Odometry &odometry, const tf2::Vector3 &offset)
{
    const auto &orientation = odometry.pose.pose.orientation;
    const auto &linear = odometry.twist.twist.linear;
    const auto &angular = odometry.twist.twist.angular;
    const std::array<double, 10> values{orientation.x, orientation.y, orientation.z,
        orientation.w, linear.x, linear.y, linear.z, angular.x, angular.y, angular.z};
    if (!std::all_of(values.begin(), values.end(), [](double v) { return std::isfinite(v); }))
        return std::nullopt;
    tf2::Quaternion rotation(orientation.x, orientation.y, orientation.z, orientation.w);
    if (rotation.length2() < 1e-12)
        return std::nullopt;
    rotation.normalize();
    const tf2::Vector3 velocity(linear.x, linear.y, linear.z);
    const tf2::Vector3 rate(angular.x, angular.y, angular.z);
    // Odometry twist is body-frame. Include rotation of the attachment offset.
    const auto world_velocity = tf2::quatRotate(rotation, velocity + rate.cross(offset));
    geometry_msgs::msg::Vector3 result;
    result.x = world_velocity.x();
    result.y = world_velocity.y();
    result.z = world_velocity.z();
    if (!std::isfinite(result.x) || !std::isfinite(result.y) || !std::isfinite(result.z))
        return std::nullopt;
    return result;
}

template<typename Service>
WinchSupervisor::PendingRequest<Service> send_request(
    const std::shared_ptr<rclcpp::Client<Service>> &client,
    const std::shared_ptr<typename Service::Request> &request)
{
    // Clear old unanswered requests when a new command is attempted.
    client->prune_requests_older_than(std::chrono::system_clock::now() - std::chrono::seconds(10));
    if (!client->service_is_ready())
    {
        return std::nullopt;
    }
    return client->async_send_request(request);
}
}

WinchSupervisor::WinchSupervisor() : Node("winch_supervisor")
{
    const auto mavros = this->declare_parameter<std::string>("mavros_namespace", "/mavros");
    const auto tether = this->declare_parameter<std::string>("tether_namespace", "/gz/tether");
    this->declare_parameter<double>("target_altitude_z", 15.0);
    // Independent world-ENU position PID loops output bounded velocity commands.
    for (const auto &axis : {"x", "y", "z"})
    {
        const bool vertical = std::string(axis) == "z";
        const std::string prefix = std::string("pid.") + axis + ".";
        this->declare_parameter<double>(prefix + "kp", vertical ? 0.7 : 0.8);
        this->declare_parameter<double>(prefix + "ki", vertical ? 0.04 : 0.12);
        this->declare_parameter<double>(prefix + "kd", vertical ? 0.15 : 0.3);
        this->declare_parameter<double>(prefix + "min_velocity", vertical ? -1.0 : -2.0);
        this->declare_parameter<double>(prefix + "max_velocity", 2.0);
        this->declare_parameter<double>(prefix + "integral_limit", vertical ? 0.3 : 1.0);
        this->declare_parameter<double>(prefix + "derivative_tau", 0.2);
        if (!PID::valid(this->pid_parameters(axis)))
            throw std::invalid_argument("Invalid PID parameters for " + std::string(axis));
    }
    this->declare_parameter<bool>("yaw.enabled", true);
    const YawController::Parameters yaw_defaults;
    this->declare_parameter<double>("yaw.kp", yaw_defaults.kp);
    this->declare_parameter<double>("yaw.ki", yaw_defaults.ki);
    this->declare_parameter<double>("yaw.kd", yaw_defaults.kd);
    this->declare_parameter<double>("yaw.integral_limit", yaw_defaults.integral_limit);
    this->declare_parameter<double>("yaw.derivative_tau", yaw_defaults.derivative_tau);
    this->declare_parameter<double>("yaw.max_rate", yaw_defaults.max_rate);
    this->declare_parameter<bool>("yaw.rate_feedforward", true);
    this->declare_parameter<double>("yaw.acceleration_feedforward", yaw_defaults.acceleration_feedforward);
    if (!YawController::valid(this->yaw_parameters()))
        throw std::invalid_argument("Invalid yaw controller parameters");
    this->declare_parameter<bool>("station_velocity_feedforward", true);
    this->declare_parameter<bool>("winch.enabled", false);
    const WinchController::Parameters defaults;
    this->declare_parameter<double>("winch.tension_reference", defaults.tension_reference);
    this->declare_parameter<double>("winch.kp", defaults.kp);
    this->declare_parameter<double>("winch.ki", defaults.ki);
    this->declare_parameter<double>("winch.integral_limit", defaults.integral_limit);
    this->declare_parameter<double>("winch.max_payout_speed", defaults.max_payout_speed);
    this->declare_parameter<double>("winch.max_retract_speed", defaults.max_retract_speed);
    this->declare_parameter<double>("winch.tension_filter_tau", defaults.tension_filter_tau);
    this->declare_parameter<double>("winch.radial_filter_tau", defaults.radial_filter_tau);
    if (!WinchController::valid(this->winch_parameters()))
        throw std::invalid_argument("Invalid winch controller parameters");
    pid_parameter_callback_ = this->add_on_set_parameters_callback(
        [this](const std::vector<rclcpp::Parameter> &updates)
        {
            rcl_interfaces::msg::SetParametersResult result;
            result.successful = true;
            try
            {
                for (const auto &axis : {"x", "y", "z"})
                    if (!PID::valid(this->pid_parameters(axis, updates)))
                        result.successful = false;
                if (!YawController::valid(this->yaw_parameters(updates)))
                    result.successful = false;
                if (!WinchController::valid(this->winch_parameters(updates)))
                    result.successful = false;
            }
            catch (const rclcpp::ParameterTypeException &)
            {
                result.successful = false;
            }
            if (!result.successful)
                result.reason = "PID gains, integral limit and derivative tau must be finite and "
                    "nonnegative; velocity limits must straddle zero. Winch tension and speeds "
                    "must be positive, and winch gains, limits and filter times nonnegative. "
                    "Yaw gains, integral limit and derivative tau must be finite and nonnegative, "
                    "yaw acceleration feed-forward must be finite and nonnegative, "
                    "and max_rate finite and positive.";
            return result;
        });
    rcl_interfaces::msg::ParameterDescriptor filter_descriptor;
    filter_descriptor.description = "Startup tether measurement filter selection";
    filter_descriptor.read_only = true;
    const auto filter_type = this->declare_parameter<std::string>(
        "filter_type", "RAW", filter_descriptor);
    filter_type_ = filter_type_from_string(filter_type);
    ema_alpha_ = this->declare_parameter<double>("ema.alpha", 0.1);
    const double intelligent_alpha = this->declare_parameter<double>("intelligent_ema.alpha", 0.1);
    const double lag = this->declare_parameter<double>("intelligent_ema.lag", 0.0);
    station_odometry_topic_ = this->declare_parameter<std::string>(
        "station_odometry_topic", "", filter_descriptor);
    this->configure_relative_ekf(tether);
    if (filter_type_ == FilterType::INTELLIGENT_EMA_FILTER)
    {
        alpha_parameter_ = "intelligent_ema.alpha";
        ema_alpha_ = intelligent_alpha;
        position_estimator_ = std::make_unique<Estimator<geometry_msgs::msg::Vector3>>(
            filter_type_, intelligent_alpha, false, lag);
    }
    // The predictor owns the station state and command subscriptions.
    // Measured station velocity still drives the winch and intelligent EMA.
    car_predictor_ = std::make_unique<CarStatePredictor>(*this, station_odometry_topic_);
    car_preview_velocity_pub_ = this->create_publisher<geometry_msgs::msg::Vector3>(
        "/car/prediction_velocity", 1);


    this->subscribe_to(mavros + "/state", quad_.state);
    this->subscribe_to(mavros + "/extended_state", quad_.extended_state);
    this->subscribe_to(mavros + "/estimator_status", quad_.estimator_status);
    this->subscribe_to(mavros + "/local_position/odom", quad_.odometry);
    this->subscribe_to(mavros + "/local_position/velocity_local", quad_.local_velocity);
    this->subscribe_to(mavros + "/global_position/rel_alt", quad_.relative_altitude);

    this->subscribe_to_tether(tether + "/length", tether_.length, corrected_tether_.length);
    this->subscribe_to_tether(tether + "/range", tether_.range, corrected_tether_.range);
    this->subscribe_to_tether(tether + "/extension", tether_.extension, corrected_tether_.extension);
    this->subscribe_to_tether(tether + "/payout_rate", tether_.payout_rate, corrected_tether_.payout_rate);
    this->subscribe_to_tether(tether + "/tension", tether_.tension, corrected_tether_.tension);
    this->subscribe_to_tether(tether + "/azimuth", tether_.azimuth, corrected_tether_.azimuth, true);
    this->subscribe_to_tether(tether + "/elevation", tether_.elevation, corrected_tether_.elevation);
    this->subscribe_to_tether(tether + "/drum_load_torque", tether_.drum_load_torque, corrected_tether_.drum_load_torque);
    this->subscribe_to_tether(tether + "/anchor_force", tether_.anchor_force, corrected_tether_.anchor_force);

    this->subscribe_to(tether + "/motor_saturated", motor_saturated_);
    this->subscribe_to(tether + "/motor_torque", motor_torque_);
    winch_rate_pub_ = this->create_publisher<std_msgs::msg::Float64>(tether + "/cmd_rate", 1);
    winch_release_pub_ = this->create_publisher<std_msgs::msg::Bool>(tether + "/cmd_release", 1);
    const std::array<std::string, 5> diagnostics{
        "tension_filtered", "radial_rate", "tension_error", "integral", "motor_torque"};
    for (std::size_t i = 0; i < diagnostics.size(); ++i)
        winch_diagnostics_[i] = this->create_publisher<std_msgs::msg::Float64>(
            tether + "/winch/" + diagnostics[i], 1);
    winch_limited_pub_ = this->create_publisher<std_msgs::msg::Bool>(
        tether + "/winch/limited", 1);
    winch_timer_ = this->create_wall_timer(std::chrono::milliseconds(20),
        std::bind(&WinchSupervisor::control_winch, this));

    const std::array<std::string, 9> yaw_diagnostics{
        "reference", "measurement", "error", "rate_command",
        "proportional", "integral", "derivative", "feedforward", "reference_acceleration"};
    for (std::size_t i = 0; i < yaw_diagnostics.size(); ++i)
        yaw_diagnostics_[i] = this->create_publisher<std_msgs::msg::Float64>(
            tether + "/yaw/" + yaw_diagnostics[i], 1);
    yaw_valid_pub_ = this->create_publisher<std_msgs::msg::Bool>(tether + "/yaw/valid", 1);
    yaw_limited_pub_ = this->create_publisher<std_msgs::msg::Bool>(tether + "/yaw/limited", 1);

    local_setpoint_pub_ = this->create_publisher<PositionTarget>(
        mavros + "/setpoint_raw/local", 1);
    winch_length_pub_ = this->create_publisher<std_msgs::msg::Float64>(
        tether + "/cmd_length", 1);
    relative_position_pub_ = this->create_publisher<geometry_msgs::msg::Vector3>(
        tether + "/relative_position", 1);
    corrected_position_pub_ = this->create_publisher<geometry_msgs::msg::Vector3>(
        tether + "/relative_position_corrected", 1);

    mode_client_ = this->create_client<mavros_msgs::srv::SetMode>(mavros + "/set_mode");
    arm_client_ = this->create_client<mavros_msgs::srv::CommandBool>(mavros + "/cmd/arming");
    takeoff_client_ = this->create_client<mavros_msgs::srv::CommandTOL>(mavros + "/cmd/takeoff");
    land_client_ = this->create_client<mavros_msgs::srv::CommandTOL>(mavros + "/cmd/land");

    // Attach the control timer to this->follow_station_at
    control_timer_ = this->create_wall_timer(
        std::chrono::milliseconds(100), std::bind(&WinchSupervisor::follow_station_at, this)
    );

    // Initialize demo station position
    demo_station_position.x = -1.4;
    demo_station_position.y = 0.0;
    demo_station_position.z = 0.0;

    RCLCPP_INFO(this->get_logger(), "WinchSupervisor monitoring %s and %s with %s filtering.",
        mavros.c_str(), tether.c_str(), filter_type.c_str());
}

template<typename Message>
void WinchSupervisor::subscribe_to(const std::string &topic, Received<Message> &sample)
{
    subscriptions_.push_back(this->create_subscription<Message>(
        topic, rclcpp::SensorDataQoS(),
        [this, &sample](std::shared_ptr<const Message> message)
        {
            sample.message = std::move(message);
            sample.received_at = this->now();
        }));
}

template<typename Message>
void WinchSupervisor::subscribe_to_tether(const std::string &topic, Received<Message> &raw,
    Received<Message> &corrected, bool wrap_angle)
{
    using State = std::conditional_t<std::is_same_v<Message, std_msgs::msg::Float64>,
        double, geometry_msgs::msg::Vector3>;
    // Velocity propagates the Cartesian position estimate. Other telemetry uses EMA.
    const auto measurement_filter = filter_type_ == FilterType::INTELLIGENT_EMA_FILTER
        ? FilterType::EMA_FILTER : filter_type_;
    auto estimator = std::make_shared<Estimator<State>>(measurement_filter, ema_alpha_, wrap_angle);
    auto publisher = this->create_publisher<Message>(topic + "_corrected", 1);
    subscriptions_.push_back(this->create_subscription<Message>(
        topic, rclcpp::SensorDataQoS(),
        [this, &raw, &corrected, estimator, publisher](std::shared_ptr<const Message> message)
        {
            raw.message = std::move(message);
            raw.received_at = this->now();
            State measurement;
            if constexpr (std::is_same_v<Message, std_msgs::msg::Float64>)
                measurement = raw.message->data;
            else
                measurement = *raw.message;
            const double alpha = this->get_parameter(alpha_parameter_).as_double();

            if (estimator->set_alpha(alpha))
            {
                ema_alpha_ = alpha;
            }
            estimator->predict();
            if (!estimator->correct(measurement))
                return;
            auto output = std::make_shared<Message>();
            if constexpr (std::is_same_v<Message, std_msgs::msg::Float64>)
                output->data = estimator->get_state();
            else
                *output = estimator->get_state();
            corrected.message = output;
            corrected.received_at = raw.received_at;
            publisher->publish(*output);
        }));
}

std::optional<geometry_msgs::msg::Vector3> WinchSupervisor::relative_velocity() const
{
    const auto fresh = [this](const Received<nav_msgs::msg::Odometry> &sample)
    {
        if (!sample.message)
            return false;
        const auto age = this->now() - sample.received_at;
        return age.nanoseconds() >= 0 && age <= rclcpp::Duration::from_seconds(3.0);
    };
    if (!fresh(quad_.odometry))
        return std::nullopt;
    // Attachment offsets match the current Quad X and roof-mounted station models.
    auto velocity = attachment_velocity(*quad_.odometry.message, {-0.08, 0.0, -0.06});
    if (!velocity || station_odometry_topic_.empty())
        return velocity;
    const auto station = this->station_velocity();
    if (!station)
        return std::nullopt;
    velocity->x -= station->x;
    velocity->y -= station->y;
    velocity->z -= station->z;
    return velocity;
}

std::optional<geometry_msgs::msg::Vector3> WinchSupervisor::station_velocity() const
{
    if (station_odometry_topic_.empty())
        return geometry_msgs::msg::Vector3{};
    const auto &station = car_predictor_->odometry();
    const double age = (this->now() - station.received_at).seconds();
    if (!station.message || age < 0 || age > 0.5)
        return std::nullopt;
    return attachment_velocity(*station.message, {0.0, 0.0, 1.82});
}

std::optional<geometry_msgs::msg::Vector3>
WinchSupervisor::aircraft_attachment_rotation_velocity() const
{
    if (!quad_.odometry.message)
        return std::nullopt;
    const double age = (this->now() - quad_.odometry.received_at).seconds();
    if (age < 0 || age > 0.5)
        return std::nullopt;
    auto rotation_only = *quad_.odometry.message;
    rotation_only.twist.twist.linear = geometry_msgs::msg::Vector3{};
    return attachment_velocity(rotation_only, {-0.08, 0.0, -0.06});
}

WinchController::Parameters WinchSupervisor::winch_parameters(
    const std::vector<rclcpp::Parameter> &updates) const
{
    const auto value = [this, &updates](const std::string &name)
    {
        const auto key = "winch." + name;
        for (const auto &parameter : updates)
            if (parameter.get_name() == key)
                return parameter.as_double();
        return this->get_parameter(key).as_double();
    };
    return {value("tension_reference"), value("kp"), value("ki"), value("integral_limit"),
        value("max_payout_speed"), value("max_retract_speed"),
        value("tension_filter_tau"), value("radial_filter_tau")};
}

void WinchSupervisor::release_winch()
{
    if (winch_active_)
    {
        std_msgs::msg::Bool release;
        release.data = true;
        winch_release_pub_->publish(release);
    }
    winch_active_ = false;
    winch_controller_.reset();
    last_winch_time_.reset();
    last_winch_tension_.reset();
}

void WinchSupervisor::control_winch()
{
    const auto time = this->now();
    const auto fresh = [&time](const auto &sample)
    {
        const double age = (time - sample.received_at).seconds();
        return sample.message && age >= 0 && age <= 0.25;
    };
    const auto position = relative_position(tether_);
    const auto velocity = this->relative_velocity();
    const double odometry_age = (time - quad_.odometry.received_at).seconds();
    if (!this->get_parameter("winch.enabled").as_bool() || !this->guided_and_armed() ||
        !fresh(tether_.range) || !fresh(tether_.azimuth) || !fresh(tether_.elevation) ||
        !fresh(tether_.tension) || !fresh(tether_.payout_rate) || !fresh(motor_saturated_) ||
        !position || !velocity || odometry_age < 0 || odometry_age > 0.5 ||
        !std::isfinite(tether_.tension.message->data) ||
        !std::isfinite(tether_.payout_rate.message->data))
    {
        this->release_winch();
        return;
    }
    const double range = std::hypot(std::hypot(position->x, position->y), position->z);
    if (range < 0.1)
    {
        this->release_winch();
        return;
    }
    double dt = last_winch_time_ ? (time - *last_winch_time_).seconds() : 0.0;
    if (last_winch_time_ && dt == 0)
        return;
    if (dt < 0 || dt > 0.25)
    {
        this->release_winch();
        return;
    }
    // Consume each tension sample once. Keep the rate-command lease alive between samples.
    if (last_winch_tension_ != tether_.tension.message)
    {
        const double radial_rate = (position->x * velocity->x + position->y * velocity->y +
            position->z * velocity->z) / range;
        winch_controller_.update(this->winch_parameters(), tether_.tension.message->data,
            radial_rate, tether_.payout_rate.message->data, motor_saturated_.message->data, dt);
        last_winch_time_ = time;
        last_winch_tension_ = tether_.tension.message;
    }
    const auto &output = winch_controller_.output();
    std_msgs::msg::Float64 command;
    command.data = output.command;
    winch_rate_pub_->publish(command);
    winch_active_ = true;
    const std::array<double, 5> values{output.tension, output.radial_rate,
        output.error, output.integral, motor_torque_.message ? motor_torque_.message->data : 0.0};
    for (std::size_t i = 0; i < values.size(); ++i)
    {
        std_msgs::msg::Float64 message;
        message.data = values[i];
        winch_diagnostics_[i]->publish(message);
    }
    std_msgs::msg::Bool limited;
    limited.data = output.limited;
    winch_limited_pub_->publish(limited);
}

bool WinchSupervisor::fcu_connected() const
{
    const auto &state = quad_.state;
    if (!state.message || !state.message->connected)
    {
        return false;
    }
    const auto age = this->now() - state.received_at;
    return age.nanoseconds() >= 0 && age <= rclcpp::Duration::from_seconds(3.0);
}

bool WinchSupervisor::guided_and_armed() const
{
    return this->fcu_connected() && quad_.state.message->armed &&
        quad_.state.message->mode == mavros_msgs::msg::State::MODE_APM_COPTER_GUIDED;
}

bool WinchSupervisor::publish_local_position(const geometry_msgs::msg::Point &position_enu_m)
{
    if (!std::isfinite(position_enu_m.x) || !std::isfinite(position_enu_m.y) ||
        !std::isfinite(position_enu_m.z))
    {
        return false;
    }
    PositionTarget setpoint;
    setpoint.type_mask = ignore_acceleration_and_yaw |
        PositionTarget::IGNORE_VX | PositionTarget::IGNORE_VY | PositionTarget::IGNORE_VZ;
    setpoint.position = position_enu_m;
    return this->publish_setpoint(setpoint);
}

bool WinchSupervisor::publish_local_velocity(const geometry_msgs::msg::Vector3 &velocity_enu_mps)
{
    if (!std::isfinite(velocity_enu_mps.x) || !std::isfinite(velocity_enu_mps.y) ||
        !std::isfinite(velocity_enu_mps.z))
    {
        this->reset_yaw();
        return false;
    }
    PositionTarget setpoint;
    // Default to zero yaw rate, including fixed stations or unavailable car orientation.
    setpoint.type_mask =
        (ignore_acceleration_and_yaw |
         PositionTarget::IGNORE_PX |
         PositionTarget::IGNORE_PY |
         PositionTarget::IGNORE_PZ) &
        ~PositionTarget::IGNORE_YAW_RATE;
    setpoint.velocity = velocity_enu_mps;
    setpoint.yaw_rate = 0.0;
    const auto heading = [](const geometry_msgs::msg::Quaternion &orientation) -> std::optional<double>
    {
        const std::array<double, 4> values{
            orientation.x, orientation.y, orientation.z, orientation.w};
        if (!std::all_of(values.begin(), values.end(), [](double v) { return std::isfinite(v); }))
            return std::nullopt;
        tf2::Quaternion rotation;
        tf2::fromMsg(orientation, rotation);
        const double norm_squared = rotation.length2();
        if (!std::isfinite(norm_squared) || norm_squared < 1e-12)
            return std::nullopt;
        rotation.normalize();
        return tf2::getYaw(rotation);
    };
    const auto &station = car_predictor_->odometry();
    const auto &aircraft = quad_.odometry;
    const auto time = this->now();
    const auto fresh = [&time](const auto &sample)
    {
        const double age = (time - sample.received_at).seconds();
        return sample.message && age >= 0 && age <= 0.5;
    };
    std::optional<YawController::Output> yaw_control;
    double reference = 0.0, measurement = 0.0;
    if (this->get_parameter("yaw.enabled").as_bool() && !station_odometry_topic_.empty() &&
        fresh(station) && fresh(aircraft) && this->guided_and_armed() &&
        local_setpoint_pub_->get_subscription_count() > 0)
    {
        const auto car_heading = heading(station.message->pose.pose.orientation);
        const auto quad_heading = heading(aircraft.message->pose.pose.orientation);
        if (car_heading && quad_heading)
        {
            reference = *car_heading;
            measurement = *quad_heading;
            // The car model is planar: body angular Z approximates heading rate.
            const double car_rate = station.message->twist.twist.angular.z;
            const bool feedforward_enabled = this->get_parameter("yaw.rate_feedforward").as_bool();
            if (feedforward_enabled != yaw_rate_feedforward_ ||
                (feedforward_enabled && !std::isfinite(car_rate)))
                this->reset_yaw();
            yaw_rate_feedforward_ = feedforward_enabled;
            const double feedforward = feedforward_enabled && std::isfinite(car_rate) ? car_rate : 0.0;
            double dt = last_yaw_time_ ? (time - *last_yaw_time_).seconds() : 0.0;
            if (dt < 0 || dt > 0.5)
            {
                this->reset_yaw();
                dt = 0.0;
            }
            yaw_control = yaw_controller_.update(this->yaw_parameters(), reference, measurement, dt, feedforward);
            if (yaw_control)
            {
                last_yaw_time_ = time;
                setpoint.yaw_rate = yaw_control->rate;
            }
        }
    }
    if (!yaw_control)
        this->reset_yaw();
    // Yaw angle stays ignored: send velocity and yaw rate in the same setpoint.
    const std::array<double, 9> values{reference, measurement,
        yaw_control ? yaw_control->error : 0.0, setpoint.yaw_rate,
        yaw_control ? yaw_control->proportional : 0.0,
        yaw_control ? yaw_control->integral : 0.0,
        yaw_control ? yaw_control->derivative : 0.0,
        yaw_control ? yaw_control->feedforward : 0.0,
        yaw_control ? yaw_control->reference_acceleration : 0.0};
    for (std::size_t i = 0; i < values.size(); ++i)
    {
        std_msgs::msg::Float64 message;
        message.data = values[i];
        yaw_diagnostics_[i]->publish(message);
    }
    std_msgs::msg::Bool valid;
    valid.data = yaw_control.has_value();
    yaw_valid_pub_->publish(valid);
    std_msgs::msg::Bool limited;
    limited.data = yaw_control && yaw_control->limited;
    yaw_limited_pub_->publish(limited);
    const bool published = this->publish_setpoint(setpoint);
    if (!published)
        this->reset_yaw();
    return published;
}

YawController::Parameters WinchSupervisor::yaw_parameters(
    const std::vector<rclcpp::Parameter> &updates) const
{
    const auto value = [this, &updates](const std::string &name)
    {
        const auto key = "yaw." + name;
        for (const auto &parameter : updates)
            if (parameter.get_name() == key)
                return parameter.as_double();
        return this->get_parameter(key).as_double();
    };
    return {value("kp"), value("ki"), value("kd"), value("max_rate"),
        value("integral_limit"), value("derivative_tau"), value("acceleration_feedforward")};
}

bool WinchSupervisor::publish_setpoint(PositionTarget &setpoint)
{
    if (!this->guided_and_armed() || local_setpoint_pub_->get_subscription_count() == 0)
    {
        return false;
    }
    setpoint.header.stamp = this->now();
    setpoint.coordinate_frame = PositionTarget::FRAME_LOCAL_NED;
    local_setpoint_pub_->publish(setpoint);
    return true;
}

bool WinchSupervisor::publish_winch_length(double length_m)
{
    if (!std::isfinite(length_m) || length_m <= 0.0 ||
        winch_length_pub_->get_subscription_count() == 0)
    {
        return false;
    }
    std_msgs::msg::Float64 command;
    command.data = length_m;
    winch_length_pub_->publish(command);
    return true;
}

WinchSupervisor::PendingRequest<mavros_msgs::srv::SetMode>
WinchSupervisor::request_mode(const std::string &mode)
{
    if (!this->fcu_connected() || mode.empty())
    {
        return std::nullopt;
    }
    auto request = std::make_shared<mavros_msgs::srv::SetMode::Request>();
    request->custom_mode = mode;
    return send_request(mode_client_, request);
}

WinchSupervisor::PendingRequest<mavros_msgs::srv::CommandBool>
WinchSupervisor::request_arm(bool arm)
{
    if (!this->fcu_connected())
    {
        return std::nullopt;
    }
    auto request = std::make_shared<mavros_msgs::srv::CommandBool::Request>();
    request->value = arm;
    return send_request(arm_client_, request);
}

WinchSupervisor::PendingRequest<mavros_msgs::srv::CommandTOL>
WinchSupervisor::request_takeoff(float relative_altitude_m)
{
    if (!this->guided_and_armed() || !std::isfinite(relative_altitude_m) ||
        relative_altitude_m <= 0.0F)
    {
        return std::nullopt;
    }
    auto request = std::make_shared<mavros_msgs::srv::CommandTOL::Request>();
    request->altitude = relative_altitude_m;
    return send_request(takeoff_client_, request);
}

WinchSupervisor::PendingRequest<mavros_msgs::srv::CommandTOL>
WinchSupervisor::request_land()
{
    if (!this->fcu_connected())
    {
        return std::nullopt;
    }
    auto request = std::make_shared<mavros_msgs::srv::CommandTOL::Request>();
    return send_request(land_client_, request);
}

PID::Parameters WinchSupervisor::pid_parameters(const std::string &axis,
    const std::vector<rclcpp::Parameter> &updates) const
{
    const auto value = [this, &axis, &updates](const std::string &name)
    {
        const auto key = "pid." + axis + "." + name;
        for (const auto &parameter : updates)
            if (parameter.get_name() == key)
                return parameter.as_double();
        return this->get_parameter(key).as_double();
    };
    return {value("kp"), value("ki"), value("kd"), value("min_velocity"),
        value("max_velocity"), value("integral_limit"), value("derivative_tau")};
}

void WinchSupervisor::reset_yaw()
{
    yaw_controller_.reset();
    last_yaw_time_.reset();
}

void WinchSupervisor::reset_pid()
{
    this->reset_yaw();
    for (auto &pid : position_pid_)
        pid.reset();
    last_control_time_.reset();
}

void WinchSupervisor::follow_station_at()
{
    // EKF runs in parallel for inspection; it never supplies control feedback.
    if (relative_ekf_enabled_)
        this->publish_relative_ekf();
    // Update diagnostics even when flight control is not active or inputs expire.
    const auto prediction = car_predictor_->prediction();
    geometry_msgs::msg::Vector3 preview_velocity;
    if (prediction)
    {
        if (this->get_parameter("car_prediction.velocity_feedforward").as_bool())
        {
            const auto current = this->station_velocity();
            const auto future = attachment_velocity(prediction->state, {0.0, 0.0, 1.82});
            if (current && future)
            {
                preview_velocity.x = future->x - current->x;
                preview_velocity.y = future->y - current->y;
            }
        }
        else
        {
            // Legacy position-lead formulation retained for comparison.
            preview_velocity.x = this->pid_parameters("x").kp * prediction->displacement.x;
            preview_velocity.y = this->pid_parameters("y").kp * prediction->displacement.y;
        }
    }
    car_preview_velocity_pub_->publish(preview_velocity);
    // Use corrected range and angles to calculate world ENU velocity commands.
    // This velocity can then be used to publish a local velocity setpoint to:
    //   -  Regulate the quad's XY position by minimizing the XY position error.
    //   -  Control its altitude relative to the station.
    //   -  Preview the car trajectory with the command-driven bicycle model.
    const double relative_altitude_m = this->get_parameter("target_altitude_z").as_double();
    if (!std::isfinite(relative_altitude_m) || relative_altitude_m <= 0.5)
    {
        this->reset_pid();
        this->publish_local_velocity(geometry_msgs::msg::Vector3{});
        return;
    }
    const auto control_time = this->now();
    const auto fresh = [&control_time](const auto &sample)
    {
        const double age = (control_time - sample.received_at).seconds();
        return sample.message && age >= 0.0 && age <= 1.0;
    };
    if (!fresh(tether_.range) || !fresh(tether_.azimuth) || !fresh(tether_.elevation) ||
        !fresh(tether_.length))
    {
        this->reset_pid();
        this->publish_local_velocity(geometry_msgs::msg::Vector3{});
        return;
    }
    const auto raw_position = relative_position(tether_);
    if (!raw_position)
    {
        this->reset_pid();
        this->publish_local_velocity(geometry_msgs::msg::Vector3{});
        return;
    }
    relative_position_pub_->publish(*raw_position);
    auto corrected_position = relative_position(corrected_tether_);
    if (position_estimator_)
    {
        corrected_position.reset();
        if (raw_position)
        {
            if (last_position_range_ != tether_.range.message)
            {
                position_estimator_->set_alpha(this->get_parameter(alpha_parameter_).as_double());
                position_estimator_->set_lag(this->get_parameter("intelligent_ema.lag").as_double());
                const auto velocity = this->relative_velocity();
                if (!velocity)
                    RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
                        "Intelligent EMA has no fresh attachment velocity; applying EMA without lead.");
                position_estimator_->predict(velocity.value_or(geometry_msgs::msg::Vector3{}));
                if (position_estimator_->correct(*raw_position))
                    last_position_range_ = tether_.range.message;
            }
            if (position_estimator_->is_valid())
                corrected_position = position_estimator_->get_state();
        }
    }
    if (corrected_position)
        corrected_position_pub_->publish(*corrected_position);
    if (!corrected_tether_.length.message || !corrected_tether_.anchor_force.message ||
        !corrected_position)
    {
        this->reset_pid();
        this->publish_local_velocity(geometry_msgs::msg::Vector3{});
        return;
    }
    // arm the quad if not already armed, and ensure it is in guided mode before attempting to control its position.
    if (!this->guided_and_armed())
    {
        this->reset_pid();
        RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
            "Requesting GUIDED mode and arming.");
        this->request_mode("GUIDED");
        this->request_arm(true);
        return;
    }
    // when it is guided and armed, takeoff until reaching a third of the desired relative altitude.
    if (corrected_tether_.length.message->data < relative_altitude_m / 3.0)
    {
        this->reset_pid();
        RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
            "Taking off to a third of the desired relative altitude.");
        this->request_takeoff(10);
        return;
    }
    double dt = last_control_time_ ? (control_time - *last_control_time_).seconds() : 0.0;
    if (last_control_time_ && dt == 0.0)
        return; // Gazebo is paused. Do not integrate wall time.
    if (dt < 0.0 || dt > 0.5)
    {
        this->reset_pid();
        dt = 0.0;
    }
    last_control_time_ = control_time;
    const std::array<std::string, 3> axes{"x", "y", "z"};
    for (std::size_t i = 0; i < axes.size(); ++i)
        position_pid_[i].set_parameters(this->pid_parameters(axes[i]));
    geometry_msgs::msg::Vector3 feedforward;
    if (this->get_parameter("station_velocity_feedforward").as_bool())
    {
        const auto station = this->station_velocity();
        const auto rotation = this->aircraft_attachment_rotation_velocity();
        if (!station || !rotation)
        {
            this->reset_pid();
            this->publish_local_velocity(geometry_msgs::msg::Vector3{});
            return;
        }
        feedforward.x = station->x - rotation->x;
        feedforward.y = station->y - rotation->y;
        feedforward.z = station->z - rotation->z;
    }
    // Add only the predicted change in station velocity: constant-speed motion
    // receives no extra bias, and predicted deceleration can brake the quad early.
    feedforward.x += preview_velocity.x;
    feedforward.y += preview_velocity.y;
    geometry_msgs::msg::Vector3 velocity_pid_control;
    velocity_pid_control.x = position_pid_[0].update(0.0, corrected_position->x, dt, feedforward.x);
    velocity_pid_control.y = position_pid_[1].update(0.0, corrected_position->y, dt, feedforward.y);
    velocity_pid_control.z = position_pid_[2].update(relative_altitude_m, corrected_position->z, dt, feedforward.z);
    if (!this->publish_local_velocity(velocity_pid_control))
        this->reset_pid();
}
