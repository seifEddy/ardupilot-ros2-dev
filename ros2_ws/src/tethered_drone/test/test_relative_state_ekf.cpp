#include <gtest/gtest.h>
#include <Eigen/Eigenvalues>
#include <limits>
#include <random>

#include "tethered_drone/relative_state_ekf.hpp"
#include "tethered_drone/imu_acceleration.hpp"

namespace
{
using Ekf = RelativeStateEkf;
Ekf::State state()
{
    Ekf::State result = Ekf::State::Zero();
    result.head<3>() = Ekf::Vec3{3, 4, 12};
    return result;
}
Ekf::Vec3 raw_measurement(const Ekf::State &value)
{
    const double s = std::hypot(value(0), value(1));
    return {std::hypot(s, value(2)), std::atan2(value(1), value(0)), std::atan2(value(2), s)};
}
Ekf::Covariance coupled_covariance()
{
    Ekf::Covariance result = Ekf::Covariance::Identity();
    result.bottomRightCorner<3, 3>() *= .25;
    result.topRightCorner<3, 3>() = .2 * Ekf::Mat3::Identity();
    result.bottomLeftCorner<3, 3>() = result.topRightCorner<3, 3>();
    return result;
}
void expect_covariance(const Ekf &filter)
{
    EXPECT_TRUE(filter.covariance().isApprox(filter.covariance().transpose(), 1e-12));
    EXPECT_GT(Eigen::SelfAdjointEigenSolver<Ekf::Covariance>(filter.covariance()).eigenvalues().minCoeff(), 0);
}
}

TEST(RelativeEkf, ProjectedJacobianMatchesFiniteDifferencesWithFrozenBasis)
{
    const Ekf::Parameters parameters;
    for (const Ekf::Vec3 &position : {Ekf::Vec3{3, 4, 12}, Ekf::Vec3{0, 0, 15}, Ekf::Vec3{0, 0, -15}, Ekf::Vec3{8, -2, 1}})
    {
        auto measured = state(); measured.head<3>() = position;
        const auto result = Ekf::observation(measured, parameters);
        ASSERT_TRUE(result);
        EXPECT_NEAR((result->basis * result->direction).norm(), 0, 1e-14);
        EXPECT_TRUE((result->basis * result->basis.transpose()).isApprox(Eigen::Matrix2d::Identity(), 1e-12));
        EXPECT_TRUE((result->basis.transpose() * result->basis).isApprox(
            Ekf::Mat3::Identity() - result->direction * result->direction.transpose(), 1e-12));
        const auto h = [&result](const Ekf::State &value) -> Ekf::Vec3
        {
            Ekf::Vec3 output;
            const double range = value.head<3>().norm();
            output(0) = range;
            output.tail<2>() = result->basis * (value.head<3>() / range);
            return output;
        };
        for (int column = 0; column < 6; ++column)
        {
            auto plus = measured, minus = measured;
            plus(column) += 1e-5; minus(column) -= 1e-5;
            EXPECT_LT(((h(plus) - h(minus)) / 2e-5 - result->jacobian.col(column)).norm(), 1e-8);
        }
        EXPECT_DOUBLE_EQ(result->jacobian.rightCols<3>().norm(), 0);
    }
}

TEST(RelativeEkf, ProjectedCorrectionChangesPositionAndVelocity)
{
    Ekf filter;
    ASSERT_TRUE(filter.initialize(state(), coupled_covariance()));
    auto measurement = raw_measurement(state());
    measurement += Ekf::Vec3{.1, .02, -.01};
    ASSERT_TRUE(filter.correct_tether(measurement));
    EXPECT_GT((filter.state().head<3>() - state().head<3>()).norm(), 0);
    EXPECT_GT(filter.state().tail<3>().norm(), 0);
    EXPECT_EQ(filter.tether_diagnostics().result, Ekf::Result::Accepted);
    EXPECT_TRUE(filter.tether_diagnostics().basis.allFinite());
    expect_covariance(filter);
}

TEST(RelativeEkf, PredictionUsesElapsedTimeAndCorrelatedAccelerationNoise)
{
    Ekf filter;
    auto initial = state(); initial.tail<3>() = Ekf::Vec3{1, -.5, .2};
    ASSERT_TRUE(filter.initialize(initial, Ekf::Covariance::Identity()));
    ASSERT_TRUE(filter.predict(.2));
    EXPECT_TRUE(filter.state().head<3>().isApprox(Ekf::Vec3{3.2, 3.9, 12.04}, 1e-12));
    EXPECT_TRUE(filter.state().tail<3>().isApprox(initial.tail<3>()));
    EXPECT_GT(filter.covariance()(0, 3), 0);
    EXPECT_GT(filter.process_covariance()(0, 3), 0);
    EXPECT_GT(Eigen::SelfAdjointEigenSolver<Ekf::Covariance>(filter.process_covariance()).eigenvalues().minCoeff(), 0);
    const auto previous = filter.state(); const auto covariance = filter.covariance();
    EXPECT_FALSE(filter.predict(-.1));
    EXPECT_FALSE(filter.predict(std::numeric_limits<double>::infinity()));
    EXPECT_FALSE(filter.predict(std::numeric_limits<double>::max()));
    EXPECT_TRUE(filter.state().isApprox(previous));
    EXPECT_TRUE(filter.covariance().isApprox(covariance));
    ASSERT_TRUE(filter.predict(0));
    EXPECT_TRUE(filter.covariance().isApprox(covariance));
    expect_covariance(filter);
}

TEST(RelativeEkf, VelocityUpdateCanCorrectPositionThroughCrossCovariance)
{
    Ekf filter;
    ASSERT_TRUE(filter.initialize(state(), Ekf::Covariance::Identity()));
    ASSERT_TRUE(filter.predict(.5));
    ASSERT_TRUE(filter.correct_velocity({.5, 0, 0}));
    EXPECT_GT(filter.state()(0), 3);
    EXPECT_GT(filter.state()(3), 0);
    EXPECT_LT(filter.state()(3), .5);
    expect_covariance(filter);
}

TEST(RelativeEkf, RawInitializationUsesGeometryAndUncertainVelocityPrior)
{
    Ekf filter;
    const auto measurement = raw_measurement(state());
    ASSERT_TRUE(filter.initialize_tether(measurement));
    EXPECT_TRUE(filter.state().head<3>().isApprox(state().head<3>(), 1e-12));
    EXPECT_DOUBLE_EQ(filter.state().tail<3>().norm(), 0);
    EXPECT_DOUBLE_EQ(filter.covariance()(3, 3), 1);
    expect_covariance(filter);
    filter.reset();
    ASSERT_TRUE(filter.initialize_tether(measurement, Ekf::Vec3{.1, -.2, .3}));
    EXPECT_TRUE(filter.state().tail<3>().isApprox(Ekf::Vec3{.1, -.2, .3}));
    EXPECT_NEAR(filter.covariance()(3, 3), .09, 1e-12);
    EXPECT_EQ(filter.tether_diagnostics().result, Ekf::Result::Initialized);
}

TEST(RelativeEkf, DirectionResidualRemainsSmallAcrossAzimuthSeam)
{
    Ekf filter;
    auto initial = state(); initial.head<3>() = Ekf::Vec3{-10, .01, 2};
    ASSERT_TRUE(filter.initialize(initial, Ekf::Covariance::Identity()));
    auto measured = raw_measurement(initial);
    measured(1) = -std::acos(-1.0) + .001;
    ASSERT_TRUE(filter.correct_tether(measured));
    EXPECT_LT(filter.tether_diagnostics().innovation.tail<2>().norm(), .003);
    EXPECT_LT(filter.tether_diagnostics().nis, .01);
}

TEST(RelativeEkf, OutlierAndInvalidCovariancesDoNotCorruptPrior)
{
    Ekf filter;
    ASSERT_TRUE(filter.initialize(state(), coupled_covariance()));
    const auto initial = filter.state(); const auto covariance = filter.covariance();
    auto measurement = raw_measurement(initial);
    measurement(0) += 100;
    EXPECT_FALSE(filter.correct_tether(measurement));
    EXPECT_EQ(filter.tether_diagnostics().result, Ekf::Result::Outlier);
    EXPECT_TRUE(filter.state().isApprox(initial));
    EXPECT_TRUE(filter.covariance().isApprox(covariance));
    auto invalid = Ekf::Mat3::Identity().eval(); invalid(0, 1) = .5;
    EXPECT_FALSE(filter.correct_velocity(Ekf::Vec3::Zero(), invalid));
    EXPECT_EQ(filter.velocity_diagnostics().result, Ekf::Result::InvalidInput);
    invalid.setZero();
    EXPECT_FALSE(filter.correct_velocity(Ekf::Vec3::Zero(), invalid));
    EXPECT_TRUE(filter.covariance().isApprox(covariance));
    measurement(0) = std::numeric_limits<double>::quiet_NaN();
    EXPECT_FALSE(filter.correct_tether(measurement));
    EXPECT_TRUE(filter.state().isApprox(initial));
}

TEST(RelativeEkf, SupportsOverheadInitializationAndCrossingTheVerticalAxis)
{
    Ekf filter;
    auto initial = state(); initial.head<3>() = Ekf::Vec3{0, 0, 15};
    ASSERT_TRUE(filter.initialize_tether(raw_measurement(initial)));
    EXPECT_TRUE(filter.state().head<3>().isApprox(initial.head<3>(), 1e-12));
    ASSERT_TRUE(filter.correct_tether(raw_measurement(initial)));
    expect_covariance(filter);
    initial.head<3>() = Ekf::Vec3{1, 0, 15}; initial(3) = -1;
    ASSERT_TRUE(filter.initialize(initial, Ekf::Covariance::Identity()));
    for (int step = 0; step < 20; ++step)
    {
        ASSERT_TRUE(filter.predict(.1));
        initial(0) -= .1;
        ASSERT_TRUE(filter.correct_tether(raw_measurement(initial)));
        EXPECT_TRUE(Ekf::observation(filter.state(), filter.parameters()).has_value());
        expect_covariance(filter);
    }
}

TEST(RelativeEkf, RejectsOppositeAndLargeBearingErrorsBeforeProjectedResidualCanAlias)
{
    Ekf filter;
    auto initial = state(); initial.head<3>() = Ekf::Vec3{0, 0, 15};
    ASSERT_TRUE(filter.initialize(initial, Ekf::Covariance::Identity()));
    const auto P = filter.covariance();
    EXPECT_FALSE(filter.correct_tether({15, 0, -.5 * std::acos(-1.0)}));
    EXPECT_EQ(filter.tether_diagnostics().result, Ekf::Result::Outlier);
    EXPECT_NE(filter.tether_diagnostics().reason.find("local projection limit"), std::string::npos);
    EXPECT_TRUE(filter.state().isApprox(initial));
    EXPECT_TRUE(filter.covariance().isApprox(P));
}

TEST(RelativeEkf, AllowsNoisyElevationAcrossPoleWithoutClippingHalfTheSamples)
{
    Ekf filter;
    auto initial = state(); initial.head<3>() = Ekf::Vec3{0, 0, 15};
    ASSERT_TRUE(filter.initialize(initial, Ekf::Covariance::Identity()));
    EXPECT_TRUE(filter.correct_tether({15, .3, .5 * std::acos(-1.0) + .01}));
    expect_covariance(filter);
}

TEST(RelativeEkf, RejectsInvalidParametersAndUninitializedUpdates)
{
    Ekf filter;
    EXPECT_FALSE(filter.predict(.1));
    EXPECT_FALSE(filter.correct_tether({13, .5, .5}));
    EXPECT_FALSE(filter.correct_velocity(Ekf::Vec3::Zero()));
    auto parameters = filter.parameters(); parameters.acceleration_spectral_density(0) = -1;
    EXPECT_FALSE(filter.set_parameters(parameters));
    parameters = filter.parameters(); parameters.tether_std(2) = 0;
    EXPECT_FALSE(filter.set_parameters(parameters));
    parameters = filter.parameters(); parameters.velocity_std(1) = std::numeric_limits<double>::quiet_NaN();
    EXPECT_FALSE(filter.set_parameters(parameters));
    parameters = filter.parameters(); parameters.bearing_noise_floor = 0;
    EXPECT_FALSE(filter.set_parameters(parameters));
    EXPECT_FALSE(filter.initialize_tether({0, .5, 2}));
    EXPECT_FALSE(filter.initialize(state(), Ekf::Covariance::Zero()));
    EXPECT_FALSE(filter.is_initialized());
}

TEST(RelativeEkf, CoupledFilterReducesNoisyPositionErrorOnDeterministicOffAxisReplay)
{
    Ekf filter;
    auto parameters = filter.parameters(); parameters.acceleration_spectral_density.setConstant(.01);
    ASSERT_TRUE(filter.set_parameters(parameters));
    std::mt19937 generator(11);
    std::normal_distribution<double> normal(0, 1);
    const Ekf::Vec3 velocity{.2, -.1, .05};
    auto truth = state(); truth.tail<3>() = velocity;
    double raw_error = 0, estimated_error = 0;
    for (int step = 0; step < 300; ++step)
    {
        if (step > 0) truth.head<3>() += .05 * velocity;
        auto measurement = raw_measurement(truth);
        for (int axis = 0; axis < 3; ++axis) measurement(axis) += .08 * normal(generator);
        auto measured_velocity = velocity;
        for (int axis = 0; axis < 3; ++axis) measured_velocity(axis) += .2 * normal(generator);
        if (step == 0)
            ASSERT_TRUE(filter.initialize_tether(measurement, measured_velocity));
        else
        {
            ASSERT_TRUE(filter.predict(.05));
            filter.correct_tether(measurement);
            filter.correct_velocity(measured_velocity);
        }
        const Ekf::Vec3 raw = measurement(0) * Ekf::Vec3{
            std::cos(measurement(2)) * std::cos(measurement(1)),
            std::cos(measurement(2)) * std::sin(measurement(1)), std::sin(measurement(2))};
        if (step >= 50)
        {
            raw_error += (raw - truth.head<3>()).squaredNorm();
            estimated_error += (filter.state().head<3>() - truth.head<3>()).squaredNorm();
        }
        expect_covariance(filter);
    }
    EXPECT_LT(estimated_error, .5 * raw_error);
}

TEST(RelativeEkf, ExplainsEveryFailureCategoryAndClearsReasonsAfterRecovery)
{
    Ekf filter;
    EXPECT_FALSE(filter.predict(.1));
    EXPECT_NE(filter.prediction_error().find("not initialized"), std::string::npos);
    EXPECT_FALSE(filter.initialize_tether({13, 0, std::numeric_limits<double>::quiet_NaN()}));
    EXPECT_NE(filter.tether_diagnostics().reason.find("elevation measurement"), std::string::npos);
    EXPECT_FALSE(filter.initialize_tether({0, 0, 0}));
    EXPECT_NE(filter.tether_diagnostics().reason.find("measured range"), std::string::npos);
    EXPECT_FALSE(filter.initialize_tether({.01, 0, .5}));
    EXPECT_NE(filter.tether_diagnostics().reason.find("measured range"), std::string::npos);
    EXPECT_FALSE(filter.initialize(state(), Ekf::Covariance::Zero()));
    EXPECT_NE(filter.tether_diagnostics().reason.find("initial covariance"), std::string::npos);
    ASSERT_TRUE(filter.initialize(state(), Ekf::Covariance::Identity()));
    EXPECT_TRUE(filter.tether_diagnostics().reason.empty());
    EXPECT_FALSE(filter.predict(-.1));
    EXPECT_NE(filter.prediction_error().find("dt="), std::string::npos);
    EXPECT_FALSE(filter.predict(std::numeric_limits<double>::max()));
    EXPECT_NE(filter.prediction_error().find("covariance"), std::string::npos);
    ASSERT_TRUE(filter.predict(.1));
    EXPECT_TRUE(filter.prediction_error().empty());
    EXPECT_FALSE(filter.correct_velocity(Ekf::Vec3::Zero(), Ekf::Mat3::Zero()));
    EXPECT_NE(filter.velocity_diagnostics().reason.find("measurement covariance"), std::string::npos);
    EXPECT_FALSE(filter.correct_velocity(Ekf::Vec3::Constant(std::numeric_limits<double>::infinity())));
    EXPECT_NE(filter.velocity_diagnostics().reason.find("innovation"), std::string::npos);
    auto outlier = raw_measurement(filter.state()); outlier(0) = 1000;
    EXPECT_FALSE(filter.correct_tether(outlier));
    EXPECT_NE(filter.tether_diagnostics().reason.find("exceeds gate="), std::string::npos);
    ASSERT_TRUE(filter.correct_tether(raw_measurement(filter.state())));
    EXPECT_TRUE(filter.tether_diagnostics().reason.empty());
}

TEST(RelativeEkf, BearingCovarianceIsPositiveAtPoleAndTransformsWithBasis)
{
    const Ekf::Parameters parameters;
    for (const Ekf::Vec3 &position : {Ekf::Vec3{0,0,15}, Ekf::Vec3{.1,.2,15}, Ekf::Vec3{3,4,12}})
    {
        auto value = state(); value.head<3>() = position;
        auto reference = *Ekf::observation(value, parameters);
        const auto measurement = raw_measurement(value);
        const auto R = Ekf::projected_covariance(measurement, reference, parameters);
        EXPECT_GT(Eigen::SelfAdjointEigenSolver<Ekf::Mat3>(R).eigenvalues().minCoeff(), 0);
        const double angle = .7;
        Eigen::Matrix2d rotation;
        rotation << std::cos(angle), -std::sin(angle), std::sin(angle), std::cos(angle);
        reference.basis = (rotation * reference.basis).eval();
        Ekf::Mat3 transform = Ekf::Mat3::Identity(); transform.bottomRightCorner<2,2>() = rotation;
        EXPECT_TRUE(Ekf::projected_covariance(measurement, reference, parameters).isApprox(transform*R*transform.transpose(), 1e-12));
    }
}

TEST(RelativeEkf, PoleCovarianceConservativelyCoversGaussianAngleMonteCarlo)
{
    const Ekf::Parameters parameters;
    auto value = state(); value.head<3>() = Ekf::Vec3{0,0,15};
    const auto reference = *Ekf::observation(value, parameters);
    const auto measurement = raw_measurement(value);
    std::mt19937 generator(42);
    std::normal_distribution<double> normal(0, .08);
    Eigen::Vector2d sum = Eigen::Vector2d::Zero();
    Eigen::Matrix2d second = Eigen::Matrix2d::Zero();
    constexpr int count = 20000;
    for (int i = 0; i < count; ++i)
    {
        auto sample = measurement; sample(1) += normal(generator); sample(2) += normal(generator);
        const Eigen::Vector2d residual = reference.basis * (Ekf::measured_direction(sample) - reference.direction);
        sum += residual; second += residual * residual.transpose();
    }
    const Eigen::Matrix2d empirical = second/count - (sum/count) * (sum/count).transpose();
    const Eigen::Matrix2d modeled = Ekf::projected_covariance(measurement, reference, parameters).bottomRightCorner<2,2>();
    EXPECT_GT(Eigen::SelfAdjointEigenSolver<Eigen::Matrix2d>(empirical).eigenvalues().minCoeff(), 1e-5);
    EXPECT_GT(Eigen::SelfAdjointEigenSolver<Eigen::Matrix2d>(modeled-empirical).eigenvalues().minCoeff(), 0);
}

TEST(RelativeEkf, OverheadCorrectionMatchesIndependentNumericalExample)
{
    Ekf filter;
    auto initial = state(); initial.head<3>() = Ekf::Vec3{0,0,15};
    ASSERT_TRUE(filter.initialize(initial, coupled_covariance()));
    auto measured = initial; measured.head<3>() = Ekf::Vec3{.3,-.15,15.1};
    ASSERT_TRUE(filter.correct_tether(raw_measurement(measured)));
    Ekf::State expected;
    expected << .07504779658637631, -.037523898293188154, 15.103065089604145,
        .015009559317275262, -.007504779658637631, .02061301792082911;
    EXPECT_TRUE(filter.state().isApprox(expected, 1e-12));
    EXPECT_NEAR(filter.tether_diagnostics().measurement_covariance(1,1), .0132, 1e-14);
    expect_covariance(filter);
}

TEST(RelativeEkf, StationaryNoisyOverheadReplayRetainsAccuracyAndAcceptsPoleCrossingNoise)
{
    Ekf filter;
    auto parameters = filter.parameters(); parameters.acceleration_spectral_density.setConstant(.01);
    ASSERT_TRUE(filter.set_parameters(parameters));
    std::mt19937 generator(11); std::normal_distribution<double> normal(0, .08);
    double error = 0, raw_error = 0;
    int accepted = 0;
    for (int step = 0; step < 1000; ++step)
    {
        Ekf::Vec3 measurement{15,0,.5*std::acos(-1.0)};
        for (int axis = 0; axis < 3; ++axis)
            measurement(axis) += normal(generator);
        if (!filter.is_initialized())
            accepted += filter.initialize_tether(measurement, Ekf::Vec3::Zero());
        else
        {
            ASSERT_TRUE(filter.predict(.05));
            accepted += filter.correct_tether(measurement);
            ASSERT_TRUE(filter.correct_velocity(Ekf::Vec3::Zero()));
        }
        ASSERT_TRUE(Ekf::observation(filter.state(),parameters));
        if (step >= 100)
        {
            error+=(filter.state().head<3>()-Ekf::Vec3{0,0,15}).squaredNorm();
            raw_error+=(measurement(0)*Ekf::measured_direction(measurement)-Ekf::Vec3{0,0,15}).squaredNorm();
        }
    }
    EXPECT_GT(accepted,990);
    EXPECT_LT(std::sqrt(error/900),.2);
    EXPECT_LT(error,.1*raw_error);
    expect_covariance(filter);
}

TEST(RelativeEkf, AccelerationInputIntegratesPositionVelocityAndContinuousNoise)
{
    Ekf filter;
    auto initial = state();
    initial.tail<3>() = Ekf::Vec3{1, -2, 0.5};
    const auto prior = coupled_covariance();
    ASSERT_TRUE(filter.initialize(initial, prior));
    Ekf::Acceleration input;
    input.value = {2, -1, 0.25};
    input.spectral_density << 0.3, 0.1, 0, 0.1, 0.2, 0, 0, 0, 0.4;
    const double dt = 0.2;
    ASSERT_TRUE(filter.predict(dt, input));
    EXPECT_TRUE(filter.state().head<3>().isApprox(
        initial.head<3>() + dt * initial.tail<3>() + 0.5 * dt * dt * input.value, 1e-12));
    EXPECT_TRUE(filter.state().tail<3>().isApprox(initial.tail<3>() + dt * input.value, 1e-12));
    const Ekf::Mat3 density = filter.parameters().acceleration_spectral_density.asDiagonal().toDenseMatrix() +
        input.spectral_density;
    EXPECT_TRUE((filter.process_covariance().topLeftCorner<3, 3>().isApprox(dt*dt*dt/3 * density, 1e-12)));
    EXPECT_TRUE((filter.process_covariance().topRightCorner<3, 3>().isApprox(dt*dt/2 * density, 1e-12)));
    EXPECT_TRUE((filter.process_covariance().bottomRightCorner<3, 3>().isApprox(dt * density, 1e-12)));
    expect_covariance(filter);
    Ekf split;
    ASSERT_TRUE(split.initialize(initial, prior));
    ASSERT_TRUE(split.predict(0.07, input));
    ASSERT_TRUE(split.predict(0.13, input));
    EXPECT_TRUE(split.state().isApprox(filter.state(), 1e-12));
    EXPECT_TRUE(split.covariance().isApprox(filter.covariance(), 1e-12));
    ASSERT_TRUE(split.predict(0, input));
    EXPECT_TRUE(split.state().isApprox(filter.state(), 1e-12));
}

TEST(RelativeEkf, RejectsInvalidAccelerationWithoutChangingState)
{
    Ekf filter;
    ASSERT_TRUE(filter.initialize(state(), coupled_covariance()));
    const auto prior = filter.state();
    const auto covariance = filter.covariance();
    Ekf::Acceleration input;
    input.value(0) = std::numeric_limits<double>::quiet_NaN();
    EXPECT_FALSE(filter.predict(0.1, input));
    input.value.setZero(); input.spectral_density(0, 0) = -0.1;
    EXPECT_FALSE(filter.predict(0.1, input));
    input.spectral_density.setIdentity(); input.spectral_density(0, 1) = .2;
    EXPECT_FALSE(filter.predict(0.1, input));
    EXPECT_TRUE(filter.state().isApprox(prior));
    EXPECT_TRUE(filter.covariance().isApprox(covariance));
    EXPECT_FALSE(filter.prediction_error().empty());
}

TEST(ImuAcceleration, GravityCompensationWorksWhenLevelAndTilted)
{
    ImuAcceleration::Parameters p;
    p.bias = {0.01, -0.02, 0.03};
    for (const auto &rotation : {Eigen::Quaterniond::Identity(),
        Eigen::Quaterniond(Eigen::AngleAxisd(.4, Ekf::Vec3::UnitX()) * Eigen::AngleAxisd(.7, Ekf::Vec3::UnitY()))})
    {
        const Ekf::Vec3 force = rotation.conjugate() * Ekf::Vec3{0, 0, p.gravity} + p.bias;
        const auto result = ImuAcceleration::transform(force, rotation, Ekf::Vec3::Zero(), Ekf::Vec3::Zero(), p);
        ASSERT_TRUE(result);
        EXPECT_LT(result->value.norm(), 1e-12);
    }
}

TEST(ImuAcceleration, RotatesAccelerationNoiseAndCorrectsAttachmentMotion)
{
    ImuAcceleration::Parameters p;
    p.noise_density = {0.1, 0.3, 0.2};
    const Eigen::Quaterniond yaw(Eigen::AngleAxisd(.25 * std::acos(-1.0), Ekf::Vec3::UnitZ()));
    const auto result = ImuAcceleration::transform({1, 0, p.gravity}, yaw, {0, 0, 2}, {0, 0, 3}, p);
    ASSERT_TRUE(result);
    EXPECT_TRUE(result->value.isApprox(yaw * Ekf::Vec3{1.32, -.24, 0}, 1e-12));
    EXPECT_NEAR(result->spectral_density(0, 0), .05, 1e-12);
    EXPECT_NEAR(result->spectral_density(0, 1), -.04, 1e-12);
    EXPECT_NEAR(result->spectral_density(1, 1), .05, 1e-12);
    EXPECT_NEAR(result->spectral_density(2, 2), .04, 1e-12);
    EXPECT_FALSE(ImuAcceleration::transform({0, 0, p.gravity}, Eigen::Quaterniond(0,0,0,0),
        Ekf::Vec3::Zero(), Ekf::Vec3::Zero(), p));
}
