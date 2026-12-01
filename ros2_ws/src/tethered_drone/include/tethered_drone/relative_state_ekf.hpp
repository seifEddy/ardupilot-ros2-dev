#pragma once

#include <Eigen/Core>
#include <Eigen/Cholesky>
#include <cmath>
#include <limits>
#include <optional>
#include <string>

// Coupled world-ENU attachment position/velocity. Raw spherical observations use
// elevation above horizontal. The vertical-axis singularity is deliberately unsolved.
class RelativeStateEkf
{
    public:
        using Vec3 = Eigen::Vector3d;
        using Mat3 = Eigen::Matrix3d;
        using State = Eigen::Matrix<double, 6, 1>;
        using Covariance = Eigen::Matrix<double, 6, 6>;
        using StateJacobian = Covariance;
        using ObservationJacobian = Eigen::Matrix<double, 3, 6>;
        using Gain = Eigen::Matrix<double, 6, 3>;

        struct Parameters
        {
            Vec3 acceleration_spectral_density{0.5, 0.5, 0.25}; // m^2/s^3
            Vec3 tether_std{0.08, 0.08, 0.08}; // m, rad, rad
            Vec3 velocity_std{0.3, 0.3, 0.2}; // World relative velocity, m/s.
            double initial_position_floor{0.25}; // m
            double initial_velocity_std{1.0}; // m/s when no velocity is available.
            double minimum_range{0.1}; // m
            double minimum_horizontal_range{0.05}; // m; model-domain check, not a pole fix.
            double nis_gate{11.345}; // Three residual dimensions; zero disables gating.
        };
        enum class Result
        {
            Uninitialized = 0, Initialized, Accepted, InvalidInput,
            InvalidGeometry, Outlier, NumericalFailure
        };
        struct Diagnostics
        {
            Vec3 innovation{Vec3::Zero()};
            Mat3 covariance{Mat3::Zero()};
            double nis{std::numeric_limits<double>::quiet_NaN()};
            Result result{Result::Uninitialized};
            std::string reason;
        };
        struct Observation
        {
            Vec3 measurement;
            ObservationJacobian jacobian;
        };

        static bool valid(const Parameters &p)
        {
            return p.acceleration_spectral_density.allFinite() &&
                (p.acceleration_spectral_density.array() >= 0).all() &&
                p.tether_std.allFinite() && (p.tether_std.array() > 0).all() &&
                p.velocity_std.allFinite() && (p.velocity_std.array() > 0).all() &&
                std::isfinite(p.initial_position_floor) && p.initial_position_floor > 0 &&
                std::isfinite(p.initial_velocity_std) && p.initial_velocity_std > 0 &&
                std::isfinite(p.minimum_range) && p.minimum_range > 0 &&
                std::isfinite(p.minimum_horizontal_range) && p.minimum_horizontal_range > 0 &&
                std::isfinite(p.nis_gate) && p.nis_gate >= 0;
        }

        bool set_parameters(const Parameters &p)
        {
            if (!valid(p))
                return false;
            parameters_ = p;
            reset();
            return true;
        }

        void reset()
        {
            initialized_ = false;
            prediction_error_.clear();
            x.setZero();
            F.setIdentity();
            Q.setZero();
            P.setZero();
            tether_diagnostics_ = {};
            velocity_diagnostics_ = {};
        }

        bool initialize(const State &state, const Covariance &covariance)
        {
            if (!observation(state, parameters_) || !positive_covariance(covariance))
            {
                tether_diagnostics_.result = Result::NumericalFailure;
                tether_diagnostics_.reason = !observation(state, parameters_) ? geometry_error(state, parameters_) :
                    "initial covariance is non-finite, asymmetric or not positive definite";
                return false;
            }
            x = state;
            P = (0.5 * (covariance + covariance.transpose())).eval();
            initialized_ = true;
            tether_diagnostics_ = {};
            velocity_diagnostics_ = {};
            tether_diagnostics_.result = Result::Initialized;
            return true;
        }

        bool initialize_tether(const Vec3 &measurement,
            const std::optional<Vec3> &velocity = std::nullopt)
        {
            tether_diagnostics_ = {};
            if (!valid_measurement(measurement) || (velocity && !velocity->allFinite()))
            {
                tether_diagnostics_.result = Result::InvalidInput;
                tether_diagnostics_.reason = measurement_error(measurement);
                if (tether_diagnostics_.reason.empty())
                    tether_diagnostics_.reason = "initial velocity contains NaN or infinity";
                return false;
            }
            const double range = measurement(0), azimuth = measurement(1), elevation = measurement(2);
            const double ca = std::cos(azimuth), sa = std::sin(azimuth);
            const double ce = std::cos(elevation), se = std::sin(elevation);
            const Vec3 direction{ce * ca, ce * sa, se};
            State initial = State::Zero();
            initial.head<3>() = range * direction;
            if (velocity)
                initial.tail<3>() = *velocity;
            if (!observation(initial, parameters_))
            {
                tether_diagnostics_.result = Result::InvalidGeometry;
                tether_diagnostics_.reason = geometry_error(initial, parameters_);
                return false;
            }
            Mat3 J;
            J.col(0) = direction;
            J.col(1) = range * Vec3{-ce * sa, ce * ca, 0};
            J.col(2) = range * Vec3{-se * ca, -se * sa, ce};
            Covariance covariance = Covariance::Zero();
            covariance.topLeftCorner<3, 3>() = J * tether_covariance() * J.transpose() +
                parameters_.initial_position_floor * parameters_.initial_position_floor * Mat3::Identity();
            covariance.bottomRightCorner<3, 3>() = velocity ? velocity_covariance() :
                Mat3(parameters_.initial_velocity_std * parameters_.initial_velocity_std * Mat3::Identity());
            if (!initialize(initial, covariance))
            {
                tether_diagnostics_.result = Result::NumericalFailure;
                return false;
            }
            return true;
        }

        bool predict(double dt)
        {
            prediction_error_.clear();
            if (!initialized_ || !std::isfinite(dt) || dt < 0)
            {
                prediction_error_ = !initialized_ ? "filter is not initialized" :
                    "prediction dt must be finite and nonnegative; dt=" + std::to_string(dt) + " s";
                return false;
            }
            const Mat3 Qa = parameters_.acceleration_spectral_density.asDiagonal();
            StateJacobian transition = StateJacobian::Identity();
            transition.topRightCorner<3, 3>() = dt * Mat3::Identity();
            Covariance process = Covariance::Zero();
            process.topLeftCorner<3, 3>() = (dt * dt * dt / 3.0) * Qa;
            process.topRightCorner<3, 3>() = (dt * dt / 2.0) * Qa;
            process.bottomLeftCorner<3, 3>() = process.topRightCorner<3, 3>();
            process.bottomRightCorner<3, 3>() = dt * Qa;
            const State candidate = transition * x;
            Covariance covariance = transition * P * transition.transpose() + process;
            covariance = (0.5 * (covariance + covariance.transpose())).eval();
            if (!candidate.allFinite() || !positive_covariance(covariance))
            {
                prediction_error_ = !candidate.allFinite() ? "predicted state contains NaN or infinity" :
                    "predicted covariance is non-finite, asymmetric or not positive definite";
                return false;
            }
            x = candidate;
            P = covariance;
            F = transition;
            Q = process;
            return true;
        }

        const std::string &prediction_error() const { return prediction_error_; }

        static std::string geometry_error(const State &state, const Parameters &p)
        {
            if (!valid(p)) return "invalid observation parameters";
            if (!state.allFinite()) return "state contains NaN or infinity";
            const double horizontal = std::hypot(state(0), state(1));
            const double range = std::hypot(horizontal, state(2));
            if (!std::isfinite(range)) return "non-finite geometric range";
            if (range < p.minimum_range)
                return "range below minimum: " + std::to_string(range) + " < " + std::to_string(p.minimum_range) + " m";
            if (horizontal < p.minimum_horizontal_range)
                return "overhead/near-vertical geometry: horizontal range " + std::to_string(horizontal) +
                    " < " + std::to_string(p.minimum_horizontal_range) + " m; azimuth is ill-conditioned";
            return "spherical observation Jacobian contains NaN or infinity";
        }

        static std::optional<Observation> observation(const State &state, const Parameters &p)
        {
            if (!valid(p) || !state.allFinite())
                return std::nullopt;
            const double rx = state(0), ry = state(1), rz = state(2);
            const double horizontal = std::hypot(rx, ry), range = std::hypot(horizontal, rz);
            if (!std::isfinite(range) || range < p.minimum_range ||
                horizontal < p.minimum_horizontal_range)
                return std::nullopt;
            const double s2 = horizontal * horizontal, rho2 = range * range;
            Observation output;
            output.measurement = Vec3{range, std::atan2(ry, rx), std::atan2(rz, horizontal)};
            output.jacobian.setZero();
            output.jacobian.block<1, 3>(0, 0) << rx / range, ry / range, rz / range;
            output.jacobian.block<1, 3>(1, 0) << -ry / s2, rx / s2, 0;
            output.jacobian.block<1, 3>(2, 0) << -rx * rz / (rho2 * horizontal),
                -ry * rz / (rho2 * horizontal), horizontal / rho2;
            if (!output.jacobian.allFinite())
                return std::nullopt;
            return output;
        }

        bool correct_tether(const Vec3 &measurement)
        {
            tether_diagnostics_ = {};
            if (!initialized_)
            {
                tether_diagnostics_.reason = "filter is not initialized";
                return false;
            }
            if (!valid_measurement(measurement))
            {
                tether_diagnostics_.result = Result::InvalidInput;
                tether_diagnostics_.reason = measurement_error(measurement);
                return false;
            }
            const auto predicted = observation(x, parameters_);
            if (!predicted)
            {
                tether_diagnostics_.result = Result::InvalidGeometry;
                tether_diagnostics_.reason = geometry_error(x, parameters_);
                return false;
            }
            Vec3 innovation = measurement - predicted->measurement;
            innovation(1) = std::atan2(std::sin(innovation(1)), std::cos(innovation(1)));
            return update(innovation, predicted->jacobian, tether_covariance(), tether_diagnostics_);
        }

        bool correct_velocity(const Vec3 &velocity)
        {
            return correct_velocity(velocity, velocity_covariance());
        }

        bool correct_velocity(const Vec3 &velocity, const Mat3 &covariance)
        {
            velocity_diagnostics_ = {};
            if (!initialized_)
            {
                velocity_diagnostics_.reason = "filter is not initialized";
                return false;
            }
            ObservationJacobian H = ObservationJacobian::Zero();
            H.rightCols<3>().setIdentity();
            return update(velocity - x.tail<3>(), H, covariance, velocity_diagnostics_);
        }

        bool is_initialized() const { return initialized_; }
        const State &state() const { return x; }
        const Covariance &covariance() const { return P; }
        const StateJacobian &transition() const { return F; }
        const Covariance &process_covariance() const { return Q; }
        const Parameters &parameters() const { return parameters_; }
        const Diagnostics &tether_diagnostics() const { return tether_diagnostics_; }
        const Diagnostics &velocity_diagnostics() const { return velocity_diagnostics_; }

    private:
        template<typename Matrix>
        static bool positive_covariance(const Matrix &covariance)
        {
            return covariance.allFinite() && covariance.isApprox(covariance.transpose(), 1e-10) &&
                Eigen::LLT<Matrix>(covariance).info() == Eigen::Success;
        }

        std::string measurement_error(const Vec3 &measurement) const
        {
            const char *names[] = {"range", "azimuth", "elevation"};
            for (int i = 0; i < 3; ++i)
                if (!std::isfinite(measurement(i)))
                    return std::string(names[i]) + " measurement contains NaN or infinity";
            if (measurement(0) < parameters_.minimum_range)
                return "measured range below minimum: " + std::to_string(measurement(0)) + " < " +
                    std::to_string(parameters_.minimum_range) + " m";
            if (std::abs(measurement(2)) > 0.5 * std::acos(-1.0))
                return "elevation outside [-pi/2, pi/2]: " + std::to_string(measurement(2)) + " rad";
            return {};
        }
        bool valid_measurement(const Vec3 &measurement) const
        {
            return measurement.allFinite() && measurement(0) >= parameters_.minimum_range &&
                std::abs(measurement(2)) <= 0.5 * std::acos(-1.0);
        }
        Mat3 tether_covariance() const { return parameters_.tether_std.array().square().matrix().asDiagonal(); }
        Mat3 velocity_covariance() const { return parameters_.velocity_std.array().square().matrix().asDiagonal(); }

        bool update(const Vec3 &innovation, const ObservationJacobian &H, const Mat3 &R,
            Diagnostics &diagnostics)
        {
            diagnostics.innovation = innovation;
            if (!innovation.allFinite() || !positive_covariance(R))
            {
                diagnostics.result = Result::InvalidInput;
                diagnostics.reason = !innovation.allFinite() ? "innovation contains NaN or infinity" :
                    "measurement covariance is non-finite, asymmetric or not positive definite";
                return false;
            }
            const Mat3 S = H * P * H.transpose() + R;
            diagnostics.covariance = S;
            if (!S.allFinite())
            {
                diagnostics.result = Result::NumericalFailure;
                diagnostics.reason = "innovation covariance contains NaN or infinity";
                return false;
            }
            const Eigen::LLT<Mat3> decomposition(S);
            if (decomposition.info() != Eigen::Success)
            {
                diagnostics.result = Result::NumericalFailure;
                diagnostics.reason = "innovation covariance is not positive definite (LLT failed)";
                return false;
            }
            diagnostics.nis = innovation.dot(decomposition.solve(innovation));
            if (!std::isfinite(diagnostics.nis) || diagnostics.nis < 0)
            {
                diagnostics.result = Result::NumericalFailure;
                diagnostics.reason = "NIS is non-finite or negative: " + std::to_string(diagnostics.nis);
                return false;
            }
            if (parameters_.nis_gate > 0 && diagnostics.nis > parameters_.nis_gate)
            {
                diagnostics.result = Result::Outlier;
                diagnostics.reason = "outlier: NIS=" + std::to_string(diagnostics.nis) +
                    " exceeds gate=" + std::to_string(parameters_.nis_gate);
                return false;
            }
            const Gain K = decomposition.solve(H * P).transpose();
            const State candidate = x + K * innovation;
            const StateJacobian A = StateJacobian::Identity() - K * H;
            Covariance covariance = A * P * A.transpose() + K * R * K.transpose();
            covariance = (0.5 * (covariance + covariance.transpose())).eval();
            if (!candidate.allFinite() || !positive_covariance(covariance))
            {
                diagnostics.result = Result::NumericalFailure;
                diagnostics.reason = !candidate.allFinite() ? "corrected state contains NaN or infinity" :
                    "corrected covariance is non-finite, asymmetric or not positive definite";
                return false;
            }
            x = candidate;
            P = covariance;
            diagnostics.result = Result::Accepted;
            return true;
        }

        std::string prediction_error_;
        Parameters parameters_;
        bool initialized_{false};
        State x{State::Zero()};
        StateJacobian F{StateJacobian::Identity()};
        Covariance Q{Covariance::Zero()}, P{Covariance::Zero()};
        Diagnostics tether_diagnostics_, velocity_diagnostics_;
};
