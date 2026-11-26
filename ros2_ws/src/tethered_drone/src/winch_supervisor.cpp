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
            }
            catch (const rclcpp::ParameterTypeException &)
            {
                result.successful = false;
            }
            if (!result.successful)
                result.reason = "PID gains, integral limit and derivative tau must be finite and "
                    "nonnegative; velocity limits must straddle zero.";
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
    if (filter_type_ == FilterType::INTELLIGENT_EMA_FILTER)
    {
        alpha_parameter_ = "intelligent_ema.alpha";
        ema_alpha_ = intelligent_alpha;
        position_estimator_ = std::make_unique<Estimator<geometry_msgs::msg::Vector3>>(
            filter_type_, intelligent_alpha, false, lag);
        if (!station_odometry_topic_.empty())
            this->subscribe_to(station_odometry_topic_, station_odometry_);
    }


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

    // Attach the control timer to this->hover_above_drum_at
    control_timer_ = this->create_wall_timer(
        std::chrono::milliseconds(100), std::bind(&WinchSupervisor::hover_above_drum_at, this)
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
    if (!fresh(station_odometry_))
        return std::nullopt;
    const auto station = attachment_velocity(*station_odometry_.message, {0.0, 0.0, 1.82});
    if (!station)
        return std::nullopt;
    velocity->x -= station->x;
    velocity->y -= station->y;
    velocity->z -= station->z;
    return velocity;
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
        return false;
    }
    PositionTarget setpoint;
    setpoint.type_mask = ignore_acceleration_and_yaw |
        PositionTarget::IGNORE_PX | PositionTarget::IGNORE_PY | PositionTarget::IGNORE_PZ;
    setpoint.velocity = velocity_enu_mps;
    return this->publish_setpoint(setpoint);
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

void WinchSupervisor::reset_pid()
{
    for (auto &pid : position_pid_)
        pid.reset();
    last_control_time_.reset();
}

void WinchSupervisor::hover_above_drum_at()
{
    // Use corrected range and angles to calculate world ENU velocity commands.
    // This velocity can then be used to publish a local velocity setpoint to:
    //   -  Regulate the quad's XY position by minimizing the XY position error.
    //   -  Control its altitude relative to the drum.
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
    geometry_msgs::msg::Vector3 velocity_pid_control;
    velocity_pid_control.x = position_pid_[0].update(0.0, corrected_position->x, dt);
    velocity_pid_control.y = position_pid_[1].update(0.0, corrected_position->y, dt);
    velocity_pid_control.z = position_pid_[2].update(relative_altitude_m, corrected_position->z, dt);
    if (!this->publish_local_velocity(velocity_pid_control))
        this->reset_pid();
}
