#include "tethered_drone/winch_supervisor.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

void WinchSupervisor::configure_imu_prediction(const std::string &tether)
{
    rcl_interfaces::msg::ParameterDescriptor startup;
    startup.read_only = true;
    startup.description = "Startup IMU acceleration prediction setting; station acceleration is zero";
    const std::string prefix = "relative_ekf.imu.";
    imu_enabled_ = this->declare_parameter<bool>(prefix + "enabled", true, startup);
    auto topic = this->declare_parameter<std::string>(prefix + "topic", "", startup);
    if (topic.empty()) topic = this->get_parameter("mavros_namespace").as_string() + "/imu/data_raw";
    imu_body_frame_ = this->declare_parameter<std::string>(prefix + "body_frame", "base_link", startup);
    const auto vector = [this, &startup, &prefix](const std::string &name, const RelativeStateEkf::Vec3 &value)
    {
        const auto values = this->declare_parameter<std::vector<double>>(prefix + name,
            {value(0), value(1), value(2)}, startup);
        if (values.size() != 3) throw std::invalid_argument(prefix + name + " requires three values");
        return RelativeStateEkf::Vec3{values[0], values[1], values[2]};
    };
    imu_parameters_.bias = vector("bias", imu_parameters_.bias);
    imu_parameters_.noise_density = vector("noise_density", imu_parameters_.noise_density);
    imu_parameters_.attachment_offset = vector("attachment_offset", imu_parameters_.attachment_offset);
    imu_parameters_.gravity = this->declare_parameter<double>(prefix + "gravity", imu_parameters_.gravity, startup);
    imu_max_age_ = this->declare_parameter<double>(prefix + "max_age", imu_max_age_, startup);
    imu_max_attitude_skew_ = this->declare_parameter<double>(prefix + "max_attitude_skew", imu_max_attitude_skew_, startup);
    imu_angular_acceleration_tau_ = this->declare_parameter<double>(prefix + "angular_acceleration_tau",
        imu_angular_acceleration_tau_, startup);
    if (!ImuAcceleration::valid(imu_parameters_) || imu_body_frame_.empty() ||
        !std::isfinite(imu_max_age_) || imu_max_age_ <= 0 ||
        !std::isfinite(imu_max_attitude_skew_) || imu_max_attitude_skew_ <= 0 ||
        !std::isfinite(imu_angular_acceleration_tau_) || imu_angular_acceleration_tau_ < 0)
        throw std::invalid_argument("Invalid relative EKF IMU parameters");
    imu_acceleration_pub_ = this->create_publisher<geometry_msgs::msg::Vector3>(tether + "/ekf/imu_acceleration", 1);
    imu_valid_pub_ = this->create_publisher<std_msgs::msg::Bool>(tether + "/ekf/imu_valid", 1);
    if (!imu_enabled_) return;
    subscriptions_.push_back(this->create_subscription<sensor_msgs::msg::Imu>(topic,
        rclcpp::SensorDataQoS(), [this](sensor_msgs::msg::Imu::ConstSharedPtr message)
        {
            imu_samples_.push_back({message, this->now()});
            // Bound memory even if a high-rate source outruns the control timer.
            while (imu_samples_.size() > 4096) imu_samples_.pop_front();
        }));
    RCLCPP_INFO(this->get_logger(), "Relative EKF IMU input %s; station acceleration assumed zero.", topic.c_str());
}

void WinchSupervisor::prepare_imu_inputs()
{
    const auto now = this->now();
    using Vec3 = RelativeStateEkf::Vec3;
    const auto quaternion = [](const geometry_msgs::msg::Quaternion &q)
    {
        return Eigen::Quaterniond(q.w, q.x, q.y, q.z);
    };
    while (!imu_samples_.empty())
    {
        const auto sample = imu_samples_.front();
        imu_samples_.pop_front();
        const auto &message = *sample.message;
        if (message.header.stamp.sec < 0 || message.header.stamp.nanosec >= 1000000000 ||
            (message.header.stamp.sec == 0 && message.header.stamp.nanosec == 0))
        {
            report_relative_ekf("IMU input", "missing or invalid acquisition timestamp");
            continue;
        }
        const rclcpp::Time stamp(message.header.stamp);
        if (stamp > now)
        {
            report_relative_ekf("IMU input", "acquisition timestamp is in the future");
            continue;
        }
        if (!acceleration_inputs_.empty() && stamp <= acceleration_inputs_.back().time)
        {
            if (stamp < acceleration_inputs_.back().time)
                report_relative_ekf("IMU input", "out-of-sequence acquisition timestamp discarded");
            continue; // Duplicate samples never become additional prediction intervals.
        }
        AccelerationInput input{stamp, std::nullopt};
        std::string reason;
        const Vec3 force{message.linear_acceleration.x, message.linear_acceleration.y, message.linear_acceleration.z};
        const Vec3 rate{message.angular_velocity.x, message.angular_velocity.y, message.angular_velocity.z};
        if ((now - stamp).seconds() > ekf_max_measurement_age_ ||
            (now - sample.received_at).seconds() > ekf_max_measurement_age_)
            reason = "acceleration acquisition or receipt is stale";
        else if (message.header.frame_id != imu_body_frame_)
            reason = "IMU frame does not match configured FLU body_frame";
        else if (!force.allFinite() || !rate.allFinite())
            reason = "specific force or angular velocity contains NaN or infinity";
        else if (!std::isfinite(message.linear_acceleration_covariance[0]) ||
            message.linear_acceleration_covariance[0] < 0 ||
            !std::isfinite(message.angular_velocity_covariance[0]) || message.angular_velocity_covariance[0] < 0)
            reason = "IMU marks acceleration or angular velocity unavailable";
        // Match acquisition times, not callback order. Prefer SLERP between bracketing
        // odometry attitudes; a single nearby attitude is a bounded approximation.
        const nav_msgs::msg::Odometry *before = nullptr, *after = nullptr;
        double before_time = 0, after_time = 0;
        if (reason.empty())
        {
            for (const auto &attitude : imu_attitudes_)
            {
                const auto &odom = *attitude.message;
                if (odom.child_frame_id != imu_body_frame_ || odom.header.stamp.sec < 0 ||
                    odom.header.stamp.nanosec >= 1000000000)
                    continue;
                const rclcpp::Time time(odom.header.stamp);
                const double skew = (time - stamp).seconds();
                const auto q = quaternion(odom.pose.pose.orientation);
                if (time.nanoseconds() == 0 || time > now || std::abs(skew) > imu_max_attitude_skew_ ||
                    !q.coeffs().allFinite() || q.norm() < 1e-12)
                    continue;
                if (skew <= 0 && (!before || time.seconds() > before_time))
                {
                    before = &odom; before_time = time.seconds();
                }
                if (skew >= 0 && (!after || time.seconds() < after_time))
                {
                    after = &odom; after_time = time.seconds();
                }
            }
            if (!before && !after)
                reason = "no valid body-frame odometry attitude within acquisition-time skew limit";
        }
        if (reason.empty())
        {
            auto orientation = quaternion((before ? before : after)->pose.pose.orientation).normalized();
            if (before && after && after_time > before_time)
            {
                if (before->header.frame_id != after->header.frame_id)
                    reason = "bracketing odometry attitudes use different world frames";
                else
                    orientation = orientation.slerp((stamp.seconds() - before_time) / (after_time - before_time),
                        quaternion(after->pose.pose.orientation).normalized());
            }
            if (reason.empty())
            {
                const double dt = last_imu_time_ ? (stamp - *last_imu_time_).seconds() : 0;
                if (dt > 0 && dt <= imu_max_age_)
                {
                    const double alpha = dt / (imu_angular_acceleration_tau_ + dt);
                    imu_angular_acceleration_ += alpha * ((rate - last_imu_rate_) / dt - imu_angular_acceleration_);
                }
                else imu_angular_acceleration_.setZero();
                input.acceleration = ImuAcceleration::transform(force, orientation, rate,
                    imu_angular_acceleration_, imu_parameters_);
                if (!input.acceleration) reason = "attachment acceleration transformation is non-finite";
                last_imu_time_ = stamp;
                last_imu_rate_ = rate;
            }
        }
        if (!reason.empty())
        {
            last_imu_time_.reset();
            imu_angular_acceleration_.setZero();
        }
        report_relative_ekf("IMU input", reason);
        // An invalid input ends the previous hold immediately, rather than silently
        // extending a previously valid acceleration through a bad sample.
        acceleration_inputs_.push_back(input);
        while (acceleration_inputs_.size() > 4096) acceleration_inputs_.pop_front();
    }
    const auto acceleration = this->acceleration_at(now);
    std_msgs::msg::Bool valid;
    valid.data = acceleration.has_value();
    imu_valid_pub_->publish(valid);
    if (acceleration)
    {
        geometry_msgs::msg::Vector3 output;
        output.x = acceleration->value(0); output.y = acceleration->value(1); output.z = acceleration->value(2);
        imu_acceleration_pub_->publish(output);
    }
    report_relative_ekf("IMU availability", imu_enabled_ && !acceleration ?
        "no usable fresh acceleration; using constant-velocity prediction" : "");
}

std::optional<RelativeStateEkf::Acceleration> WinchSupervisor::acceleration_at(const rclcpp::Time &time) const
{
    if (!imu_enabled_) return std::nullopt;
    for (auto sample = acceleration_inputs_.rbegin(); sample != acceleration_inputs_.rend(); ++sample)
        if (sample->time <= time)
            return (time - sample->time).seconds() <= imu_max_age_ ? sample->acceleration : std::nullopt;
    return std::nullopt;
}

bool WinchSupervisor::predict_relative_ekf(RelativeStateEkf &filter,
    const rclcpp::Time &from, const rclcpp::Time &to) const
{
    if (!imu_enabled_ || to <= from) return filter.predict((to - from).seconds());
    auto cursor = from;
    const AccelerationInput *active = nullptr;
    const auto advance = [&](const rclcpp::Time &end)
    {
        if (active && active->acceleration)
        {
            const auto expiry = active->time + rclcpp::Duration::from_seconds(imu_max_age_);
            const auto until = std::min(end, expiry);
            if (until > cursor)
            {
                if (!filter.predict((until - cursor).seconds(), *active->acceleration)) return false;
                cursor = until;
            }
        }
        if (end > cursor)
        {
            if (!filter.predict((end - cursor).seconds())) return false;
            cursor = end;
        }
        return true;
    };
    for (const auto &input : acceleration_inputs_)
    {
        if (input.time > to) break;
        if (input.time > cursor && !advance(input.time)) return false;
        active = &input;
    }
    return advance(to);
}
