#include <gtest/gtest.h>
#include <Eigen/Eigenvalues>
#include <limits>
#include <random>

#include "tethered_drone/relative_state_ekf.hpp"

namespace
{
using Ekf = RelativeStateEkf;
Ekf::State state()
{
    Ekf::State result = Ekf::State::Zero();
    result.head<3>() = Ekf::Vec3{3, 4, 12};
    return result;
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

TEST(RelativeEkf, ReproducesDocumentedSphericalCorrectionAndVelocityCoupling)
{
    Ekf filter;
    ASSERT_TRUE(filter.initialize(state(), coupled_covariance()));
    const double radians = std::acos(-1.0) / 180;
    ASSERT_TRUE(filter.correct_tether({13.1, 55 * radians, 68 * radians}));
    Ekf::State expected;
    expected << 2.87297218, 4.06508266, 12.11770714, -.02540556, .01301653, .02354143;
    EXPECT_TRUE(filter.state().isApprox(expected, 1e-8));
    EXPECT_NEAR(filter.tether_diagnostics().nis, .04239365906138, 1e-12);
    EXPECT_EQ(filter.tether_diagnostics().result, Ekf::Result::Accepted);
    expect_covariance(filter);
}

TEST(RelativeEkf, SphericalJacobianMatchesFiniteDifferencesAndHasNoVelocityColumns)
{
    const Ekf::Parameters parameters;
    for (const Ekf::Vec3 &position : {Ekf::Vec3{3, 4, 12}, Ekf::Vec3{-5, 3, 7}, Ekf::Vec3{8, -2, 1}})
    {
        auto measured = state(); measured.head<3>() = position;
        const auto result = Ekf::observation(measured, parameters);
        ASSERT_TRUE(result);
        for (int column = 0; column < 6; ++column)
        {
            auto plus = measured, minus = measured;
            plus(column) += 1e-5; minus(column) -= 1e-5;
            const auto upper = Ekf::observation(plus, parameters), lower = Ekf::observation(minus, parameters);
            ASSERT_TRUE(upper); ASSERT_TRUE(lower);
            const Ekf::Vec3 difference = (upper->measurement - lower->measurement) / 2e-5;
            EXPECT_TRUE(result->jacobian.col(column).isApprox(difference, 1e-7) ||
                (result->jacobian.col(column) - difference).norm() < 1e-9);
        }
        EXPECT_DOUBLE_EQ(result->jacobian.rightCols<3>().norm(), 0);
    }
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
    const auto measurement = Ekf::observation(state(), filter.parameters())->measurement;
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

TEST(RelativeEkf, WrapsAzimuthInnovationAcrossPi)
{
    Ekf filter;
    auto initial = state(); initial.head<3>() = Ekf::Vec3{-10, .01, 2};
    ASSERT_TRUE(filter.initialize(initial, Ekf::Covariance::Identity()));
    auto measured = Ekf::observation(initial, filter.parameters())->measurement;
    measured(1) = -std::acos(-1.0) + .001;
    ASSERT_TRUE(filter.correct_tether(measured));
    EXPECT_NEAR(filter.tether_diagnostics().innovation(1), .002, 1e-8);
    EXPECT_LT(filter.tether_diagnostics().nis, .01);
}

TEST(RelativeEkf, OutlierAndInvalidCovariancesDoNotCorruptPrior)
{
    Ekf filter;
    ASSERT_TRUE(filter.initialize(state(), coupled_covariance()));
    const auto initial = filter.state(); const auto covariance = filter.covariance();
    auto measurement = Ekf::observation(initial, filter.parameters())->measurement;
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

TEST(RelativeEkf, GeneralCaseDomainRejectsVerticalAxisWithoutInventingPoleFix)
{
    Ekf filter;
    auto initial = state(); initial.head<3>() = Ekf::Vec3{0, 0, 15};
    EXPECT_FALSE(filter.initialize(initial, Ekf::Covariance::Identity()));
    EXPECT_FALSE(filter.initialize_tether({15, 0, .5 * std::acos(-1.0)}));
    EXPECT_EQ(filter.tether_diagnostics().result, Ekf::Result::InvalidGeometry);
    EXPECT_FALSE(filter.is_initialized());
    initial.head<3>() = Ekf::Vec3{1, 0, 15}; initial(3) = -1;
    ASSERT_TRUE(filter.initialize(initial, Ekf::Covariance::Identity()));
    ASSERT_TRUE(filter.predict(1));
    EXPECT_FALSE(filter.correct_tether({15, 0, .5 * std::acos(-1.0)}));
    EXPECT_EQ(filter.tether_diagnostics().result, Ekf::Result::InvalidGeometry);
    EXPECT_TRUE(filter.state().allFinite());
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
    parameters = filter.parameters(); parameters.minimum_horizontal_range = 0;
    EXPECT_FALSE(filter.set_parameters(parameters));
    EXPECT_FALSE(filter.initialize_tether({13, .5, 2}));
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
        auto measurement = Ekf::observation(truth, parameters)->measurement;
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
    EXPECT_FALSE(filter.initialize_tether({13, 0, 2}));
    EXPECT_NE(filter.tether_diagnostics().reason.find("outside"), std::string::npos);
    EXPECT_FALSE(filter.initialize_tether({15, 0, .5 * std::acos(-1.0)}));
    EXPECT_NE(filter.tether_diagnostics().reason.find("overhead/near-vertical"), std::string::npos);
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
    EXPECT_FALSE(filter.correct_tether({1000, 0, 0}));
    EXPECT_NE(filter.tether_diagnostics().reason.find("exceeds gate="), std::string::npos);
    ASSERT_TRUE(filter.correct_tether(Ekf::observation(filter.state(), filter.parameters())->measurement));
    EXPECT_TRUE(filter.tether_diagnostics().reason.empty());
}
