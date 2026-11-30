#include <gtest/gtest.h>
#include <limits>

#include "tethered_drone/car_state_predictor.hpp"
#include "tethered_drone/pid.hpp"

namespace
{
nav_msgs::msg::Odometry state(double speed = 1.0, double yaw = 0.0)
{
    nav_msgs::msg::Odometry result;
    result.header.frame_id = "world";
    result.child_frame_id = "car/chassis";
    result.header.stamp.sec = 10;
    result.pose.pose.position.x = 10.0;
    result.pose.pose.position.y = -2.0;
    result.pose.pose.position.z = 0.03;
    tf2::Quaternion rotation;
    rotation.setRPY(0, 0, yaw);
    result.pose.pose.orientation = tf2::toMsg(rotation);
    result.twist.twist.linear.x = speed;
    return result;
}
geometry_msgs::msg::Twist command(double speed, double yaw_rate = 0.0)
{
    geometry_msgs::msg::Twist result;
    result.linear.x = speed;
    result.angular.z = yaw_rate;
    return result;
}
const CarStatePredictor::Parameters model;
}

TEST(CarPrediction, StraightMotionUsesWorldAxesAndFutureTimestamp)
{
    const auto forward = CarStatePredictor::predict(state(), command(1), 0.5, model);
    ASSERT_TRUE(forward);
    EXPECT_NEAR(forward->displacement.x, .5, 1e-12);
    EXPECT_NEAR(forward->displacement.y, 0, 1e-12);
    EXPECT_DOUBLE_EQ(forward->displacement.z, 0);
    EXPECT_NEAR(forward->state.pose.pose.position.x, 10.5, 1e-12);
    EXPECT_EQ(forward->state.header.frame_id, "world");
    EXPECT_EQ(forward->state.child_frame_id, "car/chassis");
    EXPECT_EQ(forward->state.header.stamp.sec, 10);
    EXPECT_EQ(forward->state.header.stamp.nanosec, 500000000u);
    const auto north = CarStatePredictor::predict(state(1, 1.5707963267948966), command(1), .5, model);
    ASSERT_TRUE(north);
    EXPECT_NEAR(north->displacement.x, 0, 1e-12);
    EXPECT_NEAR(north->displacement.y, .5, 1e-12);
}

TEST(CarPrediction, ReverseDoesNotRotateHeadingByPi)
{
    const auto result = CarStatePredictor::predict(state(-1), command(-1), .5, model);
    ASSERT_TRUE(result);
    EXPECT_NEAR(result->displacement.x, -.5, 1e-12);
    EXPECT_NEAR(result->state.pose.pose.orientation.z, 0, 1e-12);
    EXPECT_NEAR(result->state.pose.pose.orientation.w, 1, 1e-12);
    const auto turn = CarStatePredictor::predict(state(-1), command(-1, .1), .5, model);
    ASSERT_TRUE(turn);
    EXPECT_GT(turn->state.twist.twist.angular.z, 0); // Twist requests positive yaw rate in reverse too.
}

TEST(CarPrediction, TurnsIntegrateRearAxleAndRecoverChassisPosition)
{
    auto measured = state();
    measured.twist.twist.angular.z = .1; // Already turning at the commanded curvature.
    const auto result = CarStatePredictor::predict(measured, command(1, .1), 1.0, model);
    ASSERT_TRUE(result);
    EXPECT_NEAR(result->displacement.x, std::sin(.1) / .1 +
        model.rear_axle_offset * (std::cos(.1) - 1), 1e-12);
    EXPECT_NEAR(result->displacement.y, (1 - std::cos(.1)) / .1 +
        model.rear_axle_offset * std::sin(.1), 1e-12);
    EXPECT_NEAR(result->state.twist.twist.angular.z, .1, 1e-12);
    EXPECT_NEAR(result->state.twist.twist.linear.y, model.rear_axle_offset * .1, 1e-12);
}

TEST(CarPrediction, CarLimitsBoundSpeedSteeringAndAcceleration)
{
    const auto accelerating = CarStatePredictor::predict(state(0), command(3), .3, model);
    ASSERT_TRUE(accelerating);
    EXPECT_NEAR(accelerating->displacement.x, .045, 1e-12);
    EXPECT_NEAR(accelerating->state.twist.twist.linear.x, .3, 1e-12);
    const auto limited = CarStatePredictor::predict(state(2), command(3, 1), 1, model);
    ASSERT_TRUE(limited);
    EXPECT_DOUBLE_EQ(limited->state.twist.twist.linear.x, 2);
    EXPECT_NEAR(limited->state.twist.twist.angular.z, 2 * std::tan(.5) / 2.86, 1e-12);
}

TEST(CarPrediction, StopAndReverseCommandsRespectBrakingDistance)
{
    const auto braking = CarStatePredictor::predict(state(2), command(0), 1, model);
    ASSERT_TRUE(braking);
    EXPECT_NEAR(braking->displacement.x, 1.5, 1e-12);
    EXPECT_NEAR(braking->state.twist.twist.linear.x, 1, 1e-12);
    const auto stopped = CarStatePredictor::predict(state(2), command(0), 2, model);
    ASSERT_TRUE(stopped);
    EXPECT_NEAR(stopped->displacement.x, 2, 1e-12);
    EXPECT_NEAR(stopped->state.twist.twist.linear.x, 0, 1e-12);
    const auto reversing = CarStatePredictor::predict(state(2), command(-2), 1, model);
    ASSERT_TRUE(reversing);
    EXPECT_NEAR(reversing->displacement.x, 1.5, 1e-12);
    const auto stationary = CarStatePredictor::predict(state(0), command(0, 1), 1, model);
    ASSERT_TRUE(stationary);
    EXPECT_DOUBLE_EQ(stationary->displacement.x, 0);
    EXPECT_DOUBLE_EQ(stationary->state.twist.twist.angular.z, 0);
}

TEST(CarPrediction, ZeroHorizonInvalidInputAndQuaternionNormalization)
{
    const auto zero = CarStatePredictor::predict(state(), command(1, .1), 0, model);
    ASSERT_TRUE(zero);
    EXPECT_NEAR(zero->displacement.x, 0, 1e-12);
    EXPECT_NEAR(zero->displacement.y, 0, 1e-12);
    EXPECT_FALSE(CarStatePredictor::predict(state(), command(1), -.1, model));
    EXPECT_FALSE(CarStatePredictor::predict(state(), command(1), 3, model));
    EXPECT_FALSE(CarStatePredictor::predict(state(), command(std::numeric_limits<double>::quiet_NaN()), .3, model));
    auto invalid = state(); invalid.pose.pose.orientation.w = 0;
    EXPECT_FALSE(CarStatePredictor::predict(invalid, command(1), .3, model));
    invalid.pose.pose.orientation.w = 2;
    EXPECT_TRUE(CarStatePredictor::predict(invalid, command(1), .3, model));
    auto parameters = model; parameters.wheelbase = 0;
    EXPECT_FALSE(CarStatePredictor::predict(state(), command(1), .3, parameters));
}

TEST(CarPrediction, PreviewContributionUsesAircraftSaturationAndAntiwindup)
{
    const auto result = CarStatePredictor::predict(state(2), command(2), .3, model);
    ASSERT_TRUE(result);
    PID pid;
    const PID::Parameters p{.8, .12, .3, -5, 5, 1, .2};
    ASSERT_TRUE(pid.set_parameters(p));
    const double preview = p.kp * result->displacement.x;
    EXPECT_NEAR(pid.update(0, 0, 0, 2 + preview), 2.48, 1e-12);
    for (int i = 0; i < 100; ++i)
        EXPECT_DOUBLE_EQ(pid.update(1, 0, .1, 5 + preview), 5);
    EXPECT_DOUBLE_EQ(pid.update(0, 0, .1, 0), 0);
}

TEST(CarPrediction, FutureVelocityRemovesConstantSpeedLeadBias)
{
    const auto steady = CarStatePredictor::predict(state(2), command(2), .5, model);
    ASSERT_TRUE(steady);
    // Straight-line preview is a difference of future and current world velocity.
    EXPECT_DOUBLE_EQ(steady->state.twist.twist.linear.x - 2, 0);
    const auto braking = CarStatePredictor::predict(state(2), command(0), .5, model);
    ASSERT_TRUE(braking);
    EXPECT_NEAR(braking->state.twist.twist.linear.x - 2, -.5, 1e-12);
}

TEST(CarPrediction, ZeroHorizonPreservesMeasuredVelocityDuringSteeringChanges)
{
    auto measured = state(1);
    measured.twist.twist.linear.y = .1;
    measured.twist.twist.angular.z = .25;
    const auto result = CarStatePredictor::predict(measured, command(1, -.2), 0, model);
    ASSERT_TRUE(result);
    EXPECT_DOUBLE_EQ(result->state.twist.twist.linear.y, .1);
    EXPECT_DOUBLE_EQ(result->state.twist.twist.angular.z, .25);
    EXPECT_DOUBLE_EQ(result->displacement.x, 0);
}

TEST(CarPrediction, StopCommandPreservesMeasuredTurnDuringBraking)
{
    auto measured = state(2);
    measured.twist.twist.angular.z = .2;
    const auto result = CarStatePredictor::predict(measured, command(0), .2, model);
    ASSERT_TRUE(result);
    EXPECT_NEAR(result->state.twist.twist.linear.x, 1.8, 1e-12);
    EXPECT_GT(result->state.twist.twist.angular.z, 0);
    EXPECT_LT(result->state.twist.twist.angular.z, .2);
    EXPECT_GT(result->state.pose.pose.orientation.z, 0);
    EXPECT_GT(result->displacement.y, 0);
}

TEST(CarPrediction, SteeringReversalDoesNotInstantlyReverseMeasuredTurn)
{
    auto measured = state(1);
    measured.twist.twist.angular.z = .1;
    const auto result = CarStatePredictor::predict(measured, command(1, -.1), .1, model);
    ASSERT_TRUE(result);
    EXPECT_GT(result->state.twist.twist.angular.z, 0);
    EXPECT_GT(result->state.pose.pose.orientation.z, 0);
    const auto later = CarStatePredictor::predict(measured, command(1, -.1), 1, model);
    ASSERT_TRUE(later);
    EXPECT_NEAR(later->state.twist.twist.angular.z, -.1, 1e-12);
}

TEST(CarPrediction, ReverseMotionUsesSignedSpeedToInferCurrentSteering)
{
    auto measured = state(-1);
    measured.twist.twist.angular.z = .1;
    const auto result = CarStatePredictor::predict(measured, command(0), .1, model);
    ASSERT_TRUE(result);
    EXPECT_NEAR(result->state.twist.twist.linear.x, -.9, 1e-12);
    EXPECT_GT(result->state.twist.twist.angular.z, 0);
    EXPECT_GT(result->state.pose.pose.orientation.z, 0);
}

TEST(CarPrediction, NearZeroSpeedDoesNotTurnYawRateNoiseIntoSteering)
{
    auto measured = state(.001);
    measured.twist.twist.angular.z = 10;
    const auto result = CarStatePredictor::predict(measured, command(0), .1, model);
    ASSERT_TRUE(result);
    EXPECT_DOUBLE_EQ(result->state.twist.twist.angular.z, 0);
    EXPECT_DOUBLE_EQ(result->state.pose.pose.orientation.z, 0);
    measured.twist.twist.angular.z = std::numeric_limits<double>::quiet_NaN();
    EXPECT_FALSE(CarStatePredictor::predict(measured, command(0), .1, model));
    auto invalid = model; invalid.max_steering_rate = 0;
    EXPECT_FALSE(CarStatePredictor::predict(state(), command(0), .1, invalid));
}
