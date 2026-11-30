#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include <geometry_msgs/msg/twist.hpp>
#include <geometry_msgs/msg/vector3.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rcl_interfaces/msg/parameter_descriptor.hpp>
#include <rcl_interfaces/msg/set_parameters_result.hpp>
#include <std_msgs/msg/bool.hpp>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Vector3.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

// Short-horizon, no-slip bicycle prediction. Each prediction starts from the latest
// measured state; this class does not filter measurements or dead-reckon forever.
// Access from the supervisor's single-threaded ROS executor.
class CarStatePredictor
{
    public:
        struct Parameters
        {
            double wheelbase{2.86};
            double rear_axle_offset{1.45}; // Chassis origin ahead of rear axle [m].
            double max_speed{2.0};
            double max_acceleration{1.0};
            double max_steering{0.5};
            double max_steering_rate{1.0}; // Virtual steering slew limit [rad/s].
        };

        struct Received
        {
            std::shared_ptr<const nav_msgs::msg::Odometry> message;
            rclcpp::Time received_at{0, 0, RCL_ROS_TIME};
        };

        struct Prediction
        {
            nav_msgs::msg::Odometry state;
            geometry_msgs::msg::Vector3 displacement; // Fairlead, world axes [m].
        };

        CarStatePredictor(rclcpp::Node &node, const std::string &state_topic) : node_(node)
        {
            node_.declare_parameter<bool>("car_prediction.enabled", true);
            node_.declare_parameter<bool>("car_prediction.velocity_feedforward", true);
            const double horizon = node_.declare_parameter<double>("car_prediction.horizon", 0.5);
            if (!valid_horizon(horizon))
                throw std::invalid_argument("Car prediction horizon must be in [0, 2] seconds");
            rcl_interfaces::msg::ParameterDescriptor startup;
            startup.read_only = true;
            startup.description = "Startup car model / subscription setting";
            const auto command_topic = node_.declare_parameter<std::string>(
                "car_prediction.command_topic", "/car/cmd_vel", startup);
            model_.wheelbase = node_.declare_parameter<double>(
                "car_prediction.wheelbase", model_.wheelbase, startup);
            model_.rear_axle_offset = node_.declare_parameter<double>(
                "car_prediction.rear_axle_offset", model_.rear_axle_offset, startup);
            model_.max_speed = node_.declare_parameter<double>(
                "car_prediction.max_speed", model_.max_speed, startup);
            model_.max_acceleration = node_.declare_parameter<double>(
                "car_prediction.max_acceleration", model_.max_acceleration, startup);
            model_.max_steering = node_.declare_parameter<double>(
                "car_prediction.max_steering", model_.max_steering, startup);
            model_.max_steering_rate = node_.declare_parameter<double>(
                "car_prediction.max_steering_rate", model_.max_steering_rate, startup);
            if (!valid(model_))
                throw std::invalid_argument("Invalid car prediction model parameters");
            parameter_callback_ = node_.add_on_set_parameters_callback(
                [](const std::vector<rclcpp::Parameter> &updates)
                {
                    rcl_interfaces::msg::SetParametersResult result;
                    result.successful = true;
                    for (const auto &parameter : updates)
                        if (parameter.get_name() == "car_prediction.horizon" &&
                            (parameter.get_type() != rclcpp::ParameterType::PARAMETER_DOUBLE ||
                             !valid_horizon(parameter.as_double())))
                        {
                            result.successful = false;
                            result.reason = "Car prediction horizon must be finite and in [0, 2] seconds";
                        }
                    return result;
                });
            if (!state_topic.empty())
            {
                state_subscription_ = node_.create_subscription<nav_msgs::msg::Odometry>(
                    state_topic, rclcpp::SensorDataQoS(),
                    [this](std::shared_ptr<const nav_msgs::msg::Odometry> message)
                    {
                        state_.message = std::move(message);
                        state_.received_at = node_.now();
                    });
                command_subscription_ = node_.create_subscription<geometry_msgs::msg::Twist>(
                    command_topic, rclcpp::SensorDataQoS(),
                    [this](std::shared_ptr<const geometry_msgs::msg::Twist> message)
                    {
                        command_ = std::move(message);
                        command_received_at_ = node_.now();
                    });
            }
            predicted_state_pub_ = node_.create_publisher<nav_msgs::msg::Odometry>(
                "/car/predicted_state", 1);
            displacement_pub_ = node_.create_publisher<geometry_msgs::msg::Vector3>(
                "/car/prediction_offset", 1);
            valid_pub_ = node_.create_publisher<std_msgs::msg::Bool>("/car/prediction_valid", 1);
        }

        const Received &odometry() const { return state_; }

        static bool valid_horizon(double horizon)
        {
            return std::isfinite(horizon) && horizon >= 0.0 && horizon <= 2.0;
        }

        static bool valid(const Parameters &p)
        {
            const std::array<double, 6> values{p.wheelbase, p.rear_axle_offset,
                p.max_speed, p.max_acceleration, p.max_steering, p.max_steering_rate};
            return std::all_of(values.begin(), values.end(), [](double v) { return std::isfinite(v); }) &&
                p.wheelbase > 0 && p.rear_axle_offset >= 0 && p.max_speed > 0 &&
                p.max_acceleration > 0 && p.max_steering > 0 && p.max_steering < 1.5707963267948966 &&
                p.max_steering_rate > 0;
        }

        static std::optional<Prediction> predict(const nav_msgs::msg::Odometry &measured,
            const geometry_msgs::msg::Twist &command, double horizon, const Parameters &p)
        {
            const auto &pose = measured.pose.pose;
            const auto &q = pose.orientation;
            const double speed = measured.twist.twist.linear.x;
            const double yaw_rate = measured.twist.twist.angular.z;
            const std::array<double, 11> values{pose.position.x, pose.position.y, pose.position.z,
                q.x, q.y, q.z, q.w, speed, yaw_rate, command.linear.x, command.angular.z};
            if (!valid(p) || !valid_horizon(horizon) ||
                !std::all_of(values.begin(), values.end(), [](double v) { return std::isfinite(v); }))
                return std::nullopt;
            tf2::Quaternion rotation(q.x, q.y, q.z, q.w);
            if (!std::isfinite(rotation.length2()) || rotation.length2() < 1e-12)
                return std::nullopt;
            rotation.normalize();
            if (horizon == 0)
            {
                Prediction result;
                result.state = measured;
                result.state.pose.pose.orientation = tf2::toMsg(rotation);
                return result;
            }
            double roll, pitch, yaw;
            tf2::Matrix3x3(rotation).getRPY(roll, pitch, yaw);
            // Twist commands are forward speed and yaw rate, not steering angle.
            const double target_steering = std::abs(command.linear.x) > 1e-6 ?
                std::clamp(std::atan(p.wheelbase * command.angular.z / command.linear.x),
                    -p.max_steering, p.max_steering) : 0.0;
            // Infer current virtual steering from measured motion. Avoid amplifying
            // yaw-rate noise through division by a nearly stationary forward speed.
            const double initial_steering = std::abs(speed) >= 0.1 ?
                std::clamp(std::atan(p.wheelbase * yaw_rate / speed),
                    -p.max_steering, p.max_steering) : 0.0;
            const auto steering_at = [&](double t)
            {
                return initial_steering + std::clamp(target_steering - initial_steering,
                    -p.max_steering_rate * t, p.max_steering_rate * t);
            };
            const double target_speed = std::clamp(command.linear.x, -p.max_speed, p.max_speed);
            const double ramp = std::min(horizon, std::abs(target_speed - speed) / p.max_acceleration);
            const double acceleration = target_speed > speed ? p.max_acceleration : -p.max_acceleration;
            const double future_speed = speed + acceleration * ramp;
            const auto distance_at = [&](double t)
            {
                const double ramp_time = std::min(t, ramp);
                return speed * ramp_time + 0.5 * acceleration * ramp_time * ramp_time +
                    target_speed * (t - ramp_time);
            };
            // Steering varies during the preview. Integrate short rear-axle arcs
            // using midpoint steering; speed-ramp distance remains analytic.
            const int steps = static_cast<int>(std::ceil(horizon / 0.01));
            const double step = horizon / steps;
            double future_yaw = yaw, dx = 0.0, dy = 0.0;
            for (int i = 0; i < steps; ++i)
            {
                const double start = i * step, end = (i + 1) * step;
                const double distance = distance_at(end) - distance_at(start);
                const double curvature = std::tan(steering_at(0.5 * (start + end))) / p.wheelbase;
                const double next_yaw = future_yaw + curvature * distance;
                dx += std::abs(curvature) > 1e-9 ?
                    (std::sin(next_yaw) - std::sin(future_yaw)) / curvature :
                    distance * std::cos(future_yaw);
                dy += std::abs(curvature) > 1e-9 ?
                    (std::cos(future_yaw) - std::cos(next_yaw)) / curvature :
                    distance * std::sin(future_yaw);
                future_yaw = next_yaw;
            }
            const double future_curvature = std::tan(steering_at(horizon)) / p.wheelbase;
            Prediction result;
            result.state.header = measured.header;
            result.state.header.stamp = rclcpp::Time(measured.header.stamp) +
                rclcpp::Duration::from_seconds(horizon);
            result.state.child_frame_id = measured.child_frame_id;
            result.state.pose.pose.position = pose.position;
            result.state.pose.pose.position.x += dx + p.rear_axle_offset *
                (std::cos(future_yaw) - std::cos(yaw));
            result.state.pose.pose.position.y += dy + p.rear_axle_offset *
                (std::sin(future_yaw) - std::sin(yaw));
            tf2::Quaternion future_rotation;
            future_rotation.setRPY(roll, pitch, future_yaw);
            result.state.pose.pose.orientation = tf2::toMsg(future_rotation);
            result.state.twist.twist.linear.x = future_speed;
            result.state.twist.twist.linear.y = future_speed * future_curvature * p.rear_axle_offset;
            result.state.twist.twist.angular.z = future_speed * future_curvature;
            const auto offset_change = tf2::quatRotate(future_rotation, tf2::Vector3(0, 0, 1.82)) -
                tf2::quatRotate(rotation, tf2::Vector3(0, 0, 1.82));
            result.displacement.x = result.state.pose.pose.position.x - pose.position.x + offset_change.x();
            result.displacement.y = result.state.pose.pose.position.y - pose.position.y + offset_change.y();
            result.displacement.z = 0.0; // Planar preview only; keep the current altitude target.
            return result;
        }

        std::optional<Prediction> prediction()
        {
            std::optional<Prediction> result;
            const auto time = node_.now();
            const double state_age = (time - state_.received_at).seconds();
            const double command_age = (time - command_received_at_).seconds();
            if (node_.get_parameter("car_prediction.enabled").as_bool() && state_.message && command_ &&
                state_age >= 0 && state_age <= 0.5 && command_age >= 0 && command_age <= 0.5)
                result = predict(*state_.message, *command_,
                    node_.get_parameter("car_prediction.horizon").as_double(), model_);
            std_msgs::msg::Bool valid_message;
            valid_message.data = result.has_value();
            valid_pub_->publish(valid_message);
            displacement_pub_->publish(result ? result->displacement : geometry_msgs::msg::Vector3{});
            if (result)
                predicted_state_pub_->publish(result->state);
            return result;
        }

    private:
        rclcpp::Node &node_;
        Parameters model_;
        Received state_;
        std::shared_ptr<const geometry_msgs::msg::Twist> command_;
        rclcpp::Time command_received_at_{0, 0, RCL_ROS_TIME};
        rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr state_subscription_;
        rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr command_subscription_;
        rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr predicted_state_pub_;
        rclcpp::Publisher<geometry_msgs::msg::Vector3>::SharedPtr displacement_pub_;
        rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr valid_pub_;
        rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr parameter_callback_;
};
