#pragma once

#include <array>
#include <chrono>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "tethered_drone/car_state_predictor.hpp"
#include "tethered_drone/filter.hpp"
#include "tethered_drone/relative_state_ekf.hpp"
#include "tethered_drone/pid.hpp"
#include "tethered_drone/winch_controller.hpp"
#include "tethered_drone/yaw_controller.hpp"

#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/point.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <geometry_msgs/msg/vector3.hpp>
#include <geometry_msgs/msg/vector3_stamped.hpp>
#include <mavros_msgs/msg/estimator_status.hpp>
#include <mavros_msgs/msg/extended_state.hpp>
#include <mavros_msgs/msg/position_target.hpp>
#include <mavros_msgs/msg/state.hpp>
#include <mavros_msgs/srv/command_bool.hpp>
#include <mavros_msgs/srv/command_tol.hpp>
#include <mavros_msgs/srv/set_mode.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <std_msgs/msg/float64.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <std_msgs/msg/int32.hpp>
#include <std_msgs/msg/string.hpp>
#include <sensor_msgs/msg/imu.hpp>

class WinchSupervisor : public rclcpp::Node
{
    public:
        template<typename Message>
        struct Received
        {
            std::shared_ptr<const Message> message;
            rclcpp::Time received_at{0, 0, RCL_ROS_TIME};
        };

        struct QuadTelemetry
        {
            Received<mavros_msgs::msg::State> state;
            Received<mavros_msgs::msg::ExtendedState> extended_state;
            Received<mavros_msgs::msg::EstimatorStatus> estimator_status;
            Received<nav_msgs::msg::Odometry> odometry;
            Received<geometry_msgs::msg::TwistStamped> local_velocity;
            Received<std_msgs::msg::Float64> relative_altitude;
            Received<sensor_msgs::msg::Imu> imu;
        };

        struct TetherTelemetry
        {
            Received<std_msgs::msg::Float64> length;
            Received<std_msgs::msg::Float64> range;
            Received<std_msgs::msg::Float64> extension;
            Received<std_msgs::msg::Float64> payout_rate;
            Received<std_msgs::msg::Float64> tension;
            Received<std_msgs::msg::Float64> azimuth;
            Received<std_msgs::msg::Float64> elevation;
            Received<std_msgs::msg::Float64> drum_load_torque;
            Received<geometry_msgs::msg::Vector3> anchor_force;
        };

        template<typename Service>
        using PendingRequest = std::optional<typename rclcpp::Client<Service>::FutureAndRequestId>;

        WinchSupervisor();

        // Read from callbacks in this node's single-threaded executor.
        const QuadTelemetry &quad_telemetry() const { return quad_; }
        const TetherTelemetry &tether_telemetry() const { return tether_; }
        bool fcu_connected() const;
        bool guided_and_armed() const;

        // MAVROS converts the local ROS ENU values to MAVLink NED.
        bool publish_local_position(const geometry_msgs::msg::Point &position_enu_m);
        bool publish_local_velocity(const geometry_msgs::msg::Vector3 &velocity_enu_mps);
        bool publish_winch_length(double length_m);

        PendingRequest<mavros_msgs::srv::SetMode> request_mode(const std::string &mode);
        PendingRequest<mavros_msgs::srv::CommandBool> request_arm(bool arm);
        PendingRequest<mavros_msgs::srv::CommandTOL> request_takeoff(float relative_altitude_m);
        PendingRequest<mavros_msgs::srv::CommandTOL> request_land();
        void follow_station_at();
        // create an rclcpp Timer for periodically controlling the relative position above the drum
        rclcpp::TimerBase::SharedPtr control_timer_;

    private:
        struct RelativeAccelerationMeasurement
        {
            RelativeStateEkf::Vec3 acceleration{
                RelativeStateEkf::Vec3::Zero()};

            RelativeStateEkf::Mat3 covariance{
                RelativeStateEkf::Mat3::Zero()};

            rclcpp::Time stamp{0,  0, RCL_ROS_TIME};
        };
        struct ImuAngularHistory
        {
            RelativeStateEkf::Vec3 angular_velocity{
                RelativeStateEkf::Vec3::Zero()};
            rclcpp::Time stamp{0, 0, RCL_ROS_TIME};
            std::optional<RelativeStateEkf::Vec3> angular_acceleration;
        };
        std::optional<ImuAngularHistory> quad_angular_history_,
                                         station_angular_history_;
        // Sensor timestamps used by the last returned acceleration measurement.
        std::optional<rclcpp::Time> last_acceleration_quad_stamp_,
                                    last_acceleration_station_stamp_;

        std::optional<RelativeStateEkf::Vec3> imu_angular_acceleration(
            const sensor_msgs::msg::Imu &imu,
            std::optional<ImuAngularHistory> &history);

        template<typename Message>
        void subscribe_to(const std::string &topic, Received<Message> &sample);
        void update_relative_state();
        std::optional<RelativeAccelerationMeasurement>
            relative_acceleration_measurement(const rclcpp::Time &now);
        std::optional<geometry_msgs::msg::Vector3> relative_velocity() const;
        std::optional<geometry_msgs::msg::Vector3> station_velocity() const;
        std::optional<geometry_msgs::msg::Vector3> aircraft_attachment_rotation_velocity() const;
        void control_winch();
        void release_winch();
        WinchController::Parameters winch_parameters(
            const std::vector<rclcpp::Parameter> &updates = {}) const;
        bool publish_setpoint(mavros_msgs::msg::PositionTarget &setpoint);

        YawController::Parameters yaw_parameters(
            const std::vector<rclcpp::Parameter> &updates = {}) const;
        std::array<rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr, 9> yaw_diagnostics_;
        rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr yaw_valid_pub_;

        void reset_yaw();
        YawController yaw_controller_;
        bool yaw_rate_feedforward_{true};
        rclcpp::Publisher<geometry_msgs::msg::Vector3>::SharedPtr car_preview_velocity_pub_;
        std::optional<rclcpp::Time> last_yaw_time_;
        rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr yaw_limited_pub_;

        void reset_pid();
        PID::Parameters pid_parameters(const std::string &axis,
            const std::vector<rclcpp::Parameter> &updates = {}) const;
        std::array<PID, 3> position_pid_;
        std::optional<rclcpp::Time> last_control_time_;
        rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr pid_parameter_callback_;

        WinchController winch_controller_;
        rclcpp::TimerBase::SharedPtr winch_timer_;
        std::optional<rclcpp::Time> last_winch_time_;
        std::shared_ptr<const std_msgs::msg::Float64> last_winch_tension_;
        bool winch_active_{false};
        Received<std_msgs::msg::Bool> motor_saturated_;
        Received<std_msgs::msg::Float64> motor_torque_;
        rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr winch_rate_pub_;
        rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr winch_release_pub_;
        std::array<rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr, 5> winch_diagnostics_;
        rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr winch_limited_pub_;

        QuadTelemetry quad_;
        TetherTelemetry tether_;
        Received<sensor_msgs::msg::Imu> station_imu_;
        FilterType filter_type_{FilterType::RAW_SENSOR};
        std::unique_ptr<CarStatePredictor> car_predictor_;
        std::string station_odometry_topic_;
        std::optional<geometry_msgs::msg::Vector3> selected_position_, selected_velocity_;
        std::optional<geometry_msgs::msg::Vector3> ekf_position_, ekf_velocity_;
        rclcpp::Time selected_state_time_{0, 0, RCL_ROS_TIME};
        rclcpp::Publisher<geometry_msgs::msg::Vector3>::SharedPtr selected_velocity_pub_;
        rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr selected_state_valid_pub_;
        void configure_relative_ekf(const std::string &tether);
        void publish_relative_ekf(const rclcpp::Time &now);
        void report_relative_ekf(const std::string &category, const std::string &reason,
            const std::string &detail = "");
        struct EkfLog
        {
            std::string reason;
            std::chrono::steady_clock::time_point last_logged{};
        };
        std::map<std::string, EkfLog> ekf_logs_;
        rclcpp::Publisher<std_msgs::msg::String>::SharedPtr ekf_invalid_reason_pub_;
        RelativeStateEkf relative_ekf_;
        rclcpp::TimerBase::SharedPtr estimator_timer_;
        double ekf_update_rate_hz_{50.0};
        RelativeStateEkf::Vec3 ekf_quad_acceleration_std_{
            0.1, 0.1, 0.1}; // m/s^2; fallback in UAV IMU axes.

        RelativeStateEkf::Vec3 ekf_station_acceleration_std_{
            0.02, 0.02, 0.02}; // m/s^2; fallback in station IMU axes.

        double ekf_acceleration_model_std_{0.1}; // m/s^2; extra model uncertainty.
        double ekf_max_input_skew_{0.05}, ekf_max_measurement_age_{0.5};
        std::optional<rclcpp::Time> ekf_time_, last_ekf_tick_, last_ekf_tether_time_;
        std::shared_ptr<const std_msgs::msg::Float64> last_ekf_range_, last_ekf_azimuth_, last_ekf_elevation_;
        std::shared_ptr<const nav_msgs::msg::Odometry> last_ekf_quad_, last_ekf_station_;
        rclcpp::Publisher<geometry_msgs::msg::Vector3Stamped>::SharedPtr ekf_acceleration_measurement_pub_;
        rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr ekf_valid_pub_;
        rclcpp::Publisher<geometry_msgs::msg::Vector3>::SharedPtr ekf_position_pub_, ekf_velocity_pub_, ekf_acceleration_pub_;
        // Blocks are relative position, velocity and acceleration.
        std::array<rclcpp::Publisher<geometry_msgs::msg::Vector3>::SharedPtr, 3> ekf_std_pub_;
        std::array<rclcpp::Publisher<geometry_msgs::msg::Vector3>::SharedPtr, 3> ekf_envelope_lower_pub_, ekf_envelope_upper_pub_;
        rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr ekf_covariance_pub_, ekf_tether_basis_pub_;
        std::array<rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr, 3> ekf_innovation_pub_;
        std::array<rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr, 3> ekf_nis_pub_;
        std::array<rclcpp::Publisher<std_msgs::msg::Int32>::SharedPtr, 3> ekf_status_pub_;

        // For demonstrations purposes
        geometry_msgs::msg::Vector3 demo_station_position;

        std::vector<rclcpp::SubscriptionBase::SharedPtr> subscriptions_;
        rclcpp::Publisher<mavros_msgs::msg::PositionTarget>::SharedPtr local_setpoint_pub_;
        rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr winch_length_pub_;
        rclcpp::Publisher<geometry_msgs::msg::Vector3>::SharedPtr relative_position_pub_;
        rclcpp::Publisher<geometry_msgs::msg::Vector3>::SharedPtr corrected_position_pub_;

        rclcpp::Client<mavros_msgs::srv::SetMode>::SharedPtr mode_client_;
        rclcpp::Client<mavros_msgs::srv::CommandBool>::SharedPtr arm_client_;
        rclcpp::Client<mavros_msgs::srv::CommandTOL>::SharedPtr takeoff_client_;
        rclcpp::Client<mavros_msgs::srv::CommandTOL>::SharedPtr land_client_;
};
