#include <cmath>
#include <limits>

#include <gtest/gtest.h>
#include "tethered_drone/car_dead_reckoning.hpp"

namespace
{
nav_msgs::msg::Odometry sample(int seconds, double vx = 0, double vy = 0, double rate = 0)
{
    nav_msgs::msg::Odometry msg;
    msg.header.stamp.sec = seconds;
    msg.header.frame_id = "world";
    msg.child_frame_id = "car/chassis";
    msg.pose.pose.position.x = 10;
    msg.pose.pose.position.y = -2;
    msg.pose.pose.position.z = .5;
    msg.pose.pose.orientation.w = 1;
    msg.twist.twist.linear.x = vx;
    msg.twist.twist.linear.y = vy;
    msg.twist.twist.angular.z = rate;
    return msg;
}
}

TEST(CarDeadReckoning, IntegratesVelocityWithoutFollowingSubsequentTruePose)
{
    CarDeadReckoning odometry;
    ASSERT_TRUE(odometry.update(sample(0, 2)));
    auto next = sample(1, 2);
    next.pose.pose.position.x = 1000;
    next.pose.pose.position.z = 100;
    next.pose.pose.orientation.z = 1;
    next.pose.pose.orientation.w = 0;
    const auto state = odometry.update(next);
    ASSERT_TRUE(state);
    EXPECT_DOUBLE_EQ(state->pose.pose.position.x, 12);
    EXPECT_DOUBLE_EQ(state->pose.pose.position.z, .5);
    EXPECT_DOUBLE_EQ(state->pose.pose.orientation.w, 1);
}

TEST(CarDeadReckoning, RotatesBodyVelocityUsingIntegratedHeading)
{
    CarDeadReckoning odometry;
    auto first = sample(0, 1, .5);
    first.pose.pose.orientation.z = std::sin(std::acos(-1.0) / 4);
    first.pose.pose.orientation.w = std::cos(std::acos(-1.0) / 4);
    ASSERT_TRUE(odometry.update(first));
    const auto state = odometry.update(sample(2, 1, .5));
    ASSERT_TRUE(state);
    EXPECT_NEAR(state->pose.pose.position.x, 9, 1e-12);
    EXPECT_NEAR(state->pose.pose.position.y, 0, 1e-12);
}

TEST(CarDeadReckoning, IntegratesCircularArcAndReverse)
{
    for (double speed : {-1.0, 1.0})
    {
        CarDeadReckoning odometry;
        ASSERT_TRUE(odometry.update(sample(0, speed, 0, .5)));
        const auto state = odometry.update(sample(2, speed, 0, .5));
        ASSERT_TRUE(state);
        EXPECT_NEAR(state->pose.pose.position.x, 10 + speed * 2 * std::sin(1), 1e-12);
        EXPECT_NEAR(state->pose.pose.position.y, -2 + speed * 2 * (1 - std::cos(1)), 1e-12);
        EXPECT_NEAR(state->pose.pose.orientation.z, std::sin(.5), 1e-12);
    }
}

TEST(CarDeadReckoning, AccumulatesVelocityErrorInsteadOfResettingPose)
{
    CarDeadReckoning odometry;
    for (int t = 0; t <= 10; ++t)
    {
        const auto state = odometry.update(sample(t, .2));
        ASSERT_TRUE(state);
        EXPECT_NEAR(state->pose.pose.position.x, 10 + .2 * t, 1e-12);
    }
}

TEST(CarDeadReckoning, UsesSimulationTimestampsAndReinitializesOnRewind)
{
    CarDeadReckoning odometry;
    ASSERT_TRUE(odometry.update(sample(5, 1)));
    EXPECT_FALSE(odometry.update(sample(5, 1)));
    const auto integrated = odometry.update(sample(6, 1));
    ASSERT_TRUE(integrated);
    EXPECT_DOUBLE_EQ(integrated->pose.pose.position.x, 11);
    const auto reset = odometry.update(sample(0, 1));
    ASSERT_TRUE(reset);
    EXPECT_DOUBLE_EQ(reset->pose.pose.position.x, 10);
    auto invalid = sample(1, std::numeric_limits<double>::quiet_NaN());
    EXPECT_FALSE(odometry.update(invalid));
    invalid = sample(1); invalid.header.frame_id = "different_origin";
    EXPECT_FALSE(odometry.update(invalid));
    const auto valid = odometry.update(sample(1, 1));
    ASSERT_TRUE(valid);
    EXPECT_DOUBLE_EQ(valid->pose.pose.position.x, 11);
}

TEST(CarDeadReckoning, AveragesSuccessiveTwistsAndConstrainsMotionToPlane)
{
    CarDeadReckoning odometry;
    ASSERT_TRUE(odometry.update(sample(0)));
    auto input = sample(1, 2);
    input.twist.twist.linear.z = 1;
    input.twist.twist.angular.x = 1;
    input.twist.twist.angular.y = 1;
    const auto state = odometry.update(input);
    ASSERT_TRUE(state);
    EXPECT_DOUBLE_EQ(state->pose.pose.position.x, 11);
    EXPECT_DOUBLE_EQ(state->pose.pose.position.z, .5);
    EXPECT_DOUBLE_EQ(state->pose.pose.orientation.x, 0);
    EXPECT_DOUBLE_EQ(state->pose.pose.orientation.y, 0);
    EXPECT_DOUBLE_EQ(state->twist.twist.linear.z, 0);
}
