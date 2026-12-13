#pragma once

#include <Eigen/Core>
#include <Eigen/Cholesky>
#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
#include <limits>
#include <optional>
#include <string>

// Coupled world-ENU attachment position/velocity. Range and a projected unit-bearing
// residual avoid the azimuth coordinate singularity. Raw angles use elevation.
class RelativeStateEkf
{
    public:
        using Vec3 = Eigen::Vector3d;
        using Mat3 = Eigen::Matrix3d;
        using State = Eigen::Matrix<double, 9, 1>;
        using Covariance = Eigen::Matrix<double, 9, 9>;
        using StateJacobian = Covariance;
        using ObservationJacobian = Eigen::Matrix<double, 3, 9>;
        using Gain = Eigen::Matrix<double, 9, 3>;
        using BearingBasis = Eigen::Matrix<double, 2, 3>;
        static constexpr int POSITION_INDEX = 0;
        static constexpr int VELOCITY_INDEX = 3;
        static constexpr int ACCELERATION_INDEX = 6;

        struct Parameters
        {
            Vec3 tether_std{0.08, 0.08, 0.08}; // m, rad, rad
            Vec3 velocity_std{0.3, 0.3, 0.2}; // World relative velocity, m/s.
            Vec3 jerk_spectral_density{1.0, 1.0, 1.0}; // m²/s⁵, provisional value, not tuned.
            double initial_position_floor{0.25}; // m
            double initial_velocity_std{1.0}; // m/s when no velocity is available.
            double initial_acceleration_std{1.0}; // m/s²; initial acceleration uncertainty
            double minimum_range{0.1}; // m
            double bearing_noise_floor{0.02}; // rad; extra direction-model uncertainty.
            double pole_cos_threshold{0.2}; // Blend to a conservative isotropic bearing model.
            double max_bearing_innovation{1.0471975511965976}; // rad; local update limited to 60 deg.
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
            BearingBasis basis{BearingBasis::Zero()};
            Mat3 measurement_covariance{Mat3::Zero()};
        };
        struct Observation
        {
            Vec3 measurement;
            ObservationJacobian jacobian;
            Vec3 direction;
            BearingBasis basis;
        };

        static bool valid(const Parameters &p)
        {
            return p.tether_std.allFinite() && (p.tether_std.array() > 0).all() &&
                p.velocity_std.allFinite() && (p.velocity_std.array() > 0).all() &&
                p.jerk_spectral_density.allFinite() &&
                (p.jerk_spectral_density.array() >= 0).all() &&
                std::isfinite(p.initial_position_floor) && p.initial_position_floor > 0 &&
                std::isfinite(p.initial_velocity_std) && p.initial_velocity_std > 0 &&
                std::isfinite(p.initial_acceleration_std) && p.initial_acceleration_std > 0 &&
                std::isfinite(p.minimum_range) && p.minimum_range > 0 &&
                std::isfinite(p.bearing_noise_floor) && p.bearing_noise_floor > 0 &&
                std::isfinite(p.pole_cos_threshold) && p.pole_cos_threshold > 0 && p.pole_cos_threshold <= 1 &&
                std::isfinite(p.max_bearing_innovation) && p.max_bearing_innovation > 0 &&
                p.max_bearing_innovation < 0.5 * std::acos(-1.0) &&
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
            acceleration_diagnostics_ = {};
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
            acceleration_diagnostics_ = {};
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
                initial.segment<3>(VELOCITY_INDEX) = *velocity;
            if (!observation(initial, parameters_))
            {
                tether_diagnostics_.result = Result::InvalidGeometry;
                tether_diagnostics_.reason = geometry_error(initial, parameters_);
                return false;
            }
            const auto reference = observation(initial, parameters_);
            Mat3 conversion;
            conversion.col(0) = direction;
            conversion.rightCols<2>() = range * reference->basis.transpose();
            Covariance covariance = Covariance::Zero();
            const Mat3 R = projected_covariance(measurement, *reference, parameters_);
            covariance.topLeftCorner<3, 3>() = conversion * R * conversion.transpose() +
                parameters_.initial_position_floor * parameters_.initial_position_floor * Mat3::Identity();
            covariance.block<3, 3>(VELOCITY_INDEX, VELOCITY_INDEX) = velocity ? velocity_covariance() :
                Mat3(parameters_.initial_velocity_std * parameters_.initial_velocity_std * Mat3::Identity());
            covariance.block<3, 3>(ACCELERATION_INDEX, ACCELERATION_INDEX) =
                parameters_.initial_acceleration_std *
                parameters_.initial_acceleration_std * Mat3::Identity();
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
            const Mat3 Qj = parameters_.jerk_spectral_density.asDiagonal();

            StateJacobian transition = StateJacobian::Identity();
            transition.block<3, 3>(POSITION_INDEX, VELOCITY_INDEX) =
                dt * Mat3::Identity();
            transition.block<3, 3>(POSITION_INDEX, ACCELERATION_INDEX) =
                0.5 * dt * dt * Mat3::Identity();
            transition.block<3, 3>(VELOCITY_INDEX, ACCELERATION_INDEX) =
                dt * Mat3::Identity();
            Covariance process = Covariance::Zero();
            const double dt2 = dt * dt;
            const double dt3 = dt2 * dt;
            const double dt4 = dt3 * dt;
            const double dt5 = dt4 * dt;

            process.block<3, 3>(POSITION_INDEX, POSITION_INDEX) =
                (dt5 / 20.0) * Qj;
            process.block<3, 3>(POSITION_INDEX, VELOCITY_INDEX) =
                (dt4 / 8.0) * Qj;
            process.block<3, 3>(POSITION_INDEX, ACCELERATION_INDEX) =
                (dt3 / 6.0) * Qj;
            process.block<3, 3>(VELOCITY_INDEX, POSITION_INDEX) =
                process.block<3, 3>(POSITION_INDEX, VELOCITY_INDEX).transpose();
            process.block<3, 3>(VELOCITY_INDEX, VELOCITY_INDEX) =
                (dt3 / 3.0) * Qj;
            process.block<3, 3>(VELOCITY_INDEX, ACCELERATION_INDEX) =
                (dt2 / 2.0) * Qj;
            process.block<3, 3>(ACCELERATION_INDEX, POSITION_INDEX) =
                process.block<3, 3>(POSITION_INDEX, ACCELERATION_INDEX).transpose();
            process.block<3, 3>(ACCELERATION_INDEX, VELOCITY_INDEX) =
                process.block<3, 3>(VELOCITY_INDEX, ACCELERATION_INDEX).transpose();
            process.block<3, 3>(ACCELERATION_INDEX, ACCELERATION_INDEX) =
                dt * Qj;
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
            return "non-finite projected bearing observation";
        }

        static Vec3 measured_direction(const Vec3 &measurement)
        {
            const double azimuth = measurement(1), elevation = measurement(2);
            return {std::cos(elevation) * std::cos(azimuth),
                std::cos(elevation) * std::sin(azimuth), std::sin(elevation)};
        }

        static BearingBasis tangent_basis(const Vec3 &direction)
        {
            // H and R uses this basis:
            // to project onto the tangent plane of the unit sphere.
            // this projection will also be considered in the computation of the innovation.
            Eigen::Index axis;
            direction.cwiseAbs().minCoeff(&axis);
            const Vec3 seed = Vec3::Unit(axis);
            const Vec3 first = (seed - direction * direction.dot(seed)).normalized();
            BearingBasis basis;
            basis.row(0) = first.transpose();
            basis.row(1) = direction.cross(first).transpose();
            return basis;
        }

        static std::optional<Observation> observation(const State &state, const Parameters &p)
        {
            if (!valid(p) || !state.allFinite())
                return std::nullopt;
            const double range = state.head<3>().stableNorm();
            if (!std::isfinite(range) || range < p.minimum_range)
                return std::nullopt;
            Observation output;
            output.direction = state.head<3>() / range;
            output.basis = tangent_basis(output.direction);
            output.measurement = Vec3{range, 0, 0}; // B*u is zero at this frozen reference.
            output.jacobian.setZero();
            output.jacobian.block<1, 3>(0, 0) = output.direction.transpose();
            output.jacobian.block<2, 3>(1, 0) = output.basis / range;
            if (!output.basis.allFinite() || !output.jacobian.allFinite())
                return std::nullopt;
            return output;
        }

        static Mat3 projected_covariance(const Vec3 &measurement, const Observation &reference,
            const Parameters &p)
        {
            const double ca = std::cos(measurement(1)), sa = std::sin(measurement(1));
            const double ce = std::cos(measurement(2)), se = std::sin(measurement(2));
            Eigen::Matrix<double, 3, 2> angles;
            angles << -ce * sa, -se * ca, ce * ca, -se * sa, 0, ce;
            const Eigen::Matrix2d angular = p.tether_std.tail<2>().array().square().matrix().asDiagonal();
            const Eigen::Matrix2d projected = reference.basis * angles * angular * angles.transpose() * reference.basis.transpose();
            // A first-order angle model loses a bearing variance at the pole. Blend
            // to an explicit conservative envelope, not a tiny numerical epsilon.
            const double cosine = std::min(std::abs(ce), reference.direction.head<2>().norm());
            const double weight = std::clamp(1.0 - cosine / p.pole_cos_threshold, 0.0, 1.0);
            const double envelope = angular.trace();
            Mat3 covariance = Mat3::Zero();
            covariance(0, 0) = p.tether_std(0) * p.tether_std(0);
            covariance.bottomRightCorner<2, 2>() = (1 - weight) * projected +
                (weight * envelope + p.bearing_noise_floor * p.bearing_noise_floor) * Eigen::Matrix2d::Identity();
            return (0.5 * (covariance + covariance.transpose())).eval();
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
            tether_diagnostics_.basis = predicted->basis;
            const Vec3 direction = measured_direction(measurement);
            const double alignment = std::clamp(predicted->direction.dot(direction), -1.0, 1.0);
            const double angle = std::acos(alignment);
            if (angle > parameters_.max_bearing_innovation)
            {
                tether_diagnostics_.result = Result::Outlier;
                tether_diagnostics_.reason = "bearing disagreement exceeds local projection limit: angle=" +
                    std::to_string(angle) + " rad, limit=" + std::to_string(parameters_.max_bearing_innovation) + " rad";
                return false;
            }
            Vec3 innovation;
            // nu = [ rho_m - rho_pred ]
            //      [  B(u_m - u_pred) ]
            // B is the basis matrix, so the innovation is no azimuth/elevation residuals.
            innovation(0) = measurement(0) - predicted->measurement(0);
            innovation.tail<2>() = predicted->basis * (direction - predicted->direction);
            return update(innovation, predicted->jacobian,
                projected_covariance(measurement, *predicted, parameters_), tether_diagnostics_);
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
            H.block<3, 3>(0, VELOCITY_INDEX).setIdentity();
            return update(velocity - x.segment<3>(VELOCITY_INDEX), H, covariance, velocity_diagnostics_);
        }

        bool correct_acceleration(const Vec3 &acceleration, const Mat3 &covariance)
        {
            acceleration_diagnostics_ = {};
            if (!initialized_)
            {
                acceleration_diagnostics_.reason = "EKF not initialized";
                return false;
            }

            ObservationJacobian H = ObservationJacobian::Zero();
            H.block<3, 3>(0, ACCELERATION_INDEX).setIdentity();

            return update(
                acceleration - x.segment<3>(ACCELERATION_INDEX),
                H, covariance, acceleration_diagnostics_);
        }

        bool is_initialized() const { return initialized_; }
        const State &state() const { return x; }
        const Covariance &covariance() const { return P; }
        const StateJacobian &transition() const { return F; }
        const Covariance &process_covariance() const { return Q; }
        const Parameters &parameters() const { return parameters_; }
        const Diagnostics &tether_diagnostics() const { return tether_diagnostics_; }
        const Diagnostics &velocity_diagnostics() const { return velocity_diagnostics_; }
        const Diagnostics &acceleration_diagnostics() const {return acceleration_diagnostics_; }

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
            return {};
        }
        bool valid_measurement(const Vec3 &measurement) const
        {
            // The plugin adds Gaussian noise before publishing; noisy elevation can
            // cross +/-pi/2. Periodic trigonometric conversion preserves those samples.
            return measurement.allFinite() && measurement(0) >= parameters_.minimum_range;
        }
        Mat3 velocity_covariance() const { return parameters_.velocity_std.array().square().matrix().asDiagonal(); }

        bool update(const Vec3 &innovation, const ObservationJacobian &H, const Mat3 &R,
            Diagnostics &diagnostics)
        {
            diagnostics.innovation = innovation;
            diagnostics.measurement_covariance = R;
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
        Diagnostics tether_diagnostics_, velocity_diagnostics_,
                    acceleration_diagnostics_;
};
